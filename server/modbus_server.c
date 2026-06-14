#include "modbus_server.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <poll.h>
#include <fcntl.h>
#include <time.h>

/* ================================================================
 *  内部辅助
 * ================================================================ */

/* 把 16 位值写入 buf，大端序 */
static inline void put16(uint8_t *buf, uint16_t v) {
    buf[0] = (uint8_t)(v >> 8);
    buf[1] = (uint8_t)(v);
}

/* 从 buf 读 16 位大端值 */
static inline uint16_t get16(const uint8_t *buf) {
    return (uint16_t)((uint16_t)buf[0] << 8) | buf[1];
}

/* 设置 socket 为非阻塞 */
static int set_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) return -1;
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

/* ================================================================
 *  Modbus 协议处理
 * ================================================================ */

/*
 * 组装 Modbus 异常响应
 * req_mbap[0..6] 来自请求，需回填: txn id, proto=0, len, unit_id
 * req_mbap[4..5] 会被重写为(2)  (func(1) + exc_code(1) + unit_id(1) = 3, 减 unit_id 得 2)
 * 返回 PDU 长度 (func + exc_code = 2)
 */
static int build_exception(uint8_t *req_mbap, uint8_t fc, uint8_t exc_code,
                           uint8_t *resp_mbap)
{
    memcpy(resp_mbap, req_mbap, 7);
    /* remaining length = unit_id(1) + fc(1) + exc_code(1) = 3, 存 2 */
    resp_mbap[4] = 0;
    resp_mbap[5] = 2;
    resp_mbap[7] = fc | 0x80;   /* exception marker */
    resp_mbap[8] = exc_code;
    return 2;                    /* PDU len = fc + exc_code */
}

/* 处理一个完整的 Modbus ADU 请求 (mbap[0..6] + pdu).
 * 写入 resp 返回响应 MBAP + PDU.
 * 返回响应总长度 (含 MBAP header). */
static int handle_request(modbus_mapping_t *map,
                          const uint8_t *req, int req_len,
                          uint8_t *resp, int max_resp)
{
    if (req_len < 8) return -1;  /* MBAP(7) + 至少 fc(1) */

    uint8_t fc   = req[7];
    uint8_t *pdu = (uint8_t *)req + 7;
    int pdu_len  = req_len - 7;

    /* 预留最小响应: MBAP(7) + PDU 空间 */
    if (max_resp < 7 + 2) return -1;

    uint8_t *resp_pdu = resp + 7;
    int resp_pdu_len  = 0;

    switch (fc) {

    /* ---- 读线圈 0x01 ---- */
    case MODBUS_FC_READ_COILS: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        if (cnt < 1 || cnt > 2000)           goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_COILS) goto exc_addr;

        uint8_t byte_cnt = (uint8_t)((cnt + 7) / 8);
        if (7 + 2 + byte_cnt > max_resp) goto exc_fail;

        resp_pdu[0] = fc;
        resp_pdu[1] = byte_cnt;
        memset(resp_pdu + 2, 0, byte_cnt);
        for (uint16_t i = 0; i < cnt; i++) {
            if (map->coils[addr + i])
                resp_pdu[2 + i / 8] |= (uint8_t)(1 << (i % 8));
        }
        resp_pdu_len = 2 + byte_cnt;
        break;
    }

    /* ---- 读离散输入 0x02 ---- */
    case MODBUS_FC_READ_DISCRETE_INPUTS: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        if (cnt < 1 || cnt > 2000)                        goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_DISCRETE_INPUTS)   goto exc_addr;

        uint8_t byte_cnt = (uint8_t)((cnt + 7) / 8);
        if (7 + 2 + byte_cnt > max_resp) goto exc_fail;

        resp_pdu[0] = fc;
        resp_pdu[1] = byte_cnt;
        memset(resp_pdu + 2, 0, byte_cnt);
        for (uint16_t i = 0; i < cnt; i++) {
            if (map->discrete_inputs[addr + i])
                resp_pdu[2 + i / 8] |= (uint8_t)(1 << (i % 8));
        }
        resp_pdu_len = 2 + byte_cnt;
        break;
    }

    /* ---- 读保持寄存器 0x03 ---- */
    case MODBUS_FC_READ_HOLDING_REGS: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        if (cnt < 1 || cnt > 125)                        goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_HOLDING_REGS)     goto exc_addr;

        if (7 + 2 + cnt * 2 > max_resp) goto exc_fail;

        resp_pdu[0] = fc;
        resp_pdu[1] = (uint8_t)(cnt * 2);
        for (uint16_t i = 0; i < cnt; i++)
            put16(resp_pdu + 2 + i * 2, map->holding_regs[addr + i]);
        resp_pdu_len = 2 + cnt * 2;
        break;
    }

    /* ---- 读输入寄存器 0x04 ---- */
    case MODBUS_FC_READ_INPUT_REGS: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        if (cnt < 1 || cnt > 125)                       goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_INPUT_REGS)      goto exc_addr;

        if (7 + 2 + cnt * 2 > max_resp) goto exc_fail;

        resp_pdu[0] = fc;
        resp_pdu[1] = (uint8_t)(cnt * 2);
        for (uint16_t i = 0; i < cnt; i++)
            put16(resp_pdu + 2 + i * 2, map->input_regs[addr + i]);
        resp_pdu_len = 2 + cnt * 2;
        break;
    }

    /* ---- 写单线圈 0x05 ---- */
    case MODBUS_FC_WRITE_SINGLE_COIL: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t val  = get16(pdu + 3);
        if (val != 0x0000 && val != 0xFF00)  goto exc_val;
        if (addr >= MODBUS_SERVER_COILS)     goto exc_addr;

        map->coils[addr] = (val == 0xFF00) ? 1 : 0;

        /* 回显请求 PDU 作为响应 */
        memcpy(resp_pdu, pdu, 5);
        resp_pdu_len = 5;
        break;
    }

    /* ---- 写单寄存器 0x06 ---- */
    case MODBUS_FC_WRITE_SINGLE_REG: {
        if (pdu_len < 5) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        if (addr >= MODBUS_SERVER_HOLDING_REGS) goto exc_addr;

        map->holding_regs[addr] = get16(pdu + 3);

        memcpy(resp_pdu, pdu, 5);
        resp_pdu_len = 5;
        break;
    }

    /* ---- 写多线圈 0x0F ---- */
    case MODBUS_FC_WRITE_MULTI_COILS: {
        if (pdu_len < 6) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        uint8_t  byte_cnt = pdu[5];
        if (cnt < 1 || cnt > 1968)                    goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_COILS)          goto exc_addr;
        if (byte_cnt != (cnt + 7) / 8)                goto exc_val;
        if (6 + byte_cnt > pdu_len)                   goto exc_arg;

        for (uint16_t i = 0; i < cnt; i++) {
            map->coils[addr + i] = (pdu[6 + i / 8] >> (i % 8)) & 1;
        }

        resp_pdu[0] = fc;
        put16(resp_pdu + 1, addr);
        put16(resp_pdu + 3, cnt);
        resp_pdu_len = 5;
        break;
    }

    /* ---- 写多寄存器 0x10 ---- */
    case MODBUS_FC_WRITE_MULTI_REGS: {
        if (pdu_len < 6) goto exc_arg;
        uint16_t addr = get16(pdu + 1);
        uint16_t cnt  = get16(pdu + 3);
        uint8_t  byte_cnt = pdu[5];
        if (cnt < 1 || cnt > 123)                     goto exc_arg;
        if (addr + cnt > MODBUS_SERVER_HOLDING_REGS)   goto exc_addr;
        if (byte_cnt != cnt * 2)                      goto exc_val;
        if (6 + byte_cnt > pdu_len)                   goto exc_arg;

        for (uint16_t i = 0; i < cnt; i++)
            map->holding_regs[addr + i] = get16(pdu + 6 + i * 2);

        resp_pdu[0] = fc;
        put16(resp_pdu + 1, addr);
        put16(resp_pdu + 3, cnt);
        resp_pdu_len = 5;
        break;
    }

    default:
        /* 不支持的功能码 */
        resp_pdu_len = build_exception((uint8_t *)req, fc,
                                        MODBUS_EX_ILLEGAL_FUNCTION, resp);
        goto done;
    }

    /* 填充 MBAP (复用请求的 txn id 和 unit_id) */
    memcpy(resp, req, 7);
    /* remaining length = unit_id(1) + PDU */
    put16(resp + 4, (uint16_t)(1 + resp_pdu_len));
    return 7 + resp_pdu_len;

exc_addr:
    resp_pdu_len = build_exception((uint8_t *)req, fc,
                                    MODBUS_EX_ILLEGAL_DATA_ADDR, resp);
    goto done;
exc_arg:
    resp_pdu_len = build_exception((uint8_t *)req, fc,
                                    MODBUS_EX_ILLEGAL_DATA_VALUE, resp);
    goto done;
exc_val:
    resp_pdu_len = build_exception((uint8_t *)req, fc,
                                    MODBUS_EX_ILLEGAL_DATA_VALUE, resp);
    goto done;
exc_fail:
    resp_pdu_len = build_exception((uint8_t *)req, fc,
                                    MODBUS_EX_SERVER_DEVICE_FAILURE, resp);
    goto done;
done:
    memcpy(resp, req, 7);
    put16(resp + 4, (uint16_t)(1 + resp_pdu_len));
    return 7 + resp_pdu_len;
}

/* ================================================================
 *  内存映射
 * ================================================================ */

modbus_mapping_t *modbus_mapping_new(void) {
    modbus_mapping_t *m = (modbus_mapping_t *)calloc(1, sizeof(modbus_mapping_t));
    if (!m) return NULL;

    /* 给离散输入和输入寄存器填充一些默认值便于测试 */
    for (int i = 0; i < MODBUS_SERVER_DISCRETE_INPUTS; i++)
        m->discrete_inputs[i] = (uint8_t)(i % 2);

    for (int i = 0; i < MODBUS_SERVER_INPUT_REGS; i++)
        m->input_regs[i] = (uint16_t)(i * 10);

    return m;
}

void modbus_mapping_free(modbus_mapping_t *mapping) {
    free(mapping);
}

/* ================================================================
 *  服务器生命周期
 * ================================================================ */

modbus_server_t *modbus_server_new(uint16_t port) {
    modbus_server_t *srv = (modbus_server_t *)calloc(1, sizeof(modbus_server_t));
    if (!srv) return NULL;

    srv->listen_fd  = -1;
    srv->port       = port ? port : MODBUS_SERVER_DEFAULT_PORT;
    srv->num_clients = 0;
    srv->running    = 0;

    for (int i = 0; i < MODBUS_SERVER_MAX_CLIENTS; i++)
        srv->client_fds[i] = -1;

    srv->mapping = modbus_mapping_new();
    if (!srv->mapping) {
        free(srv);
        return NULL;
    }

    return srv;
}

int modbus_server_start(modbus_server_t *srv) {
    if (!srv) return -1;

    /* 已有监听 socket */
    if (srv->listen_fd >= 0) return 0;

    srv->listen_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (srv->listen_fd < 0) {
        perror("socket");
        return -1;
    }

    /* SO_REUSEADDR 允许快速重启 */
    int opt = 1;
    setsockopt(srv->listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    set_nonblock(srv->listen_fd);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons(srv->port);

    if (bind(srv->listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        close(srv->listen_fd);
        srv->listen_fd = -1;
        return -1;
    }

    if (listen(srv->listen_fd, 8) < 0) {
        perror("listen");
        close(srv->listen_fd);
        srv->listen_fd = -1;
        return -1;
    }

    srv->running = 1;
    return 0;
}

/* 接受新连接 */
static int accept_client(modbus_server_t *srv) {
    struct sockaddr_in cli_addr;
    socklen_t addrlen = sizeof(cli_addr);

    int fd = accept(srv->listen_fd, (struct sockaddr *)&cli_addr, &addrlen);
    if (fd < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK)
            perror("accept");
        return -1;
    }

    /* TCP_NODELAY */
    int flag = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
    set_nonblock(fd);

    /* 找空位 */
    int slot = -1;
    for (int i = 0; i < MODBUS_SERVER_MAX_CLIENTS; i++) {
        if (srv->client_fds[i] < 0) { slot = i; break; }
    }
    if (slot < 0) {
        /* 客户端满了，拒绝 */
        close(fd);
        return -1;
    }

    srv->client_fds[slot] = fd;
    srv->num_clients++;

    char ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &cli_addr.sin_addr, ip, sizeof(ip));
    printf("[连接] %s:%d  (slot %d, fd %d)\n", ip, ntohs(cli_addr.sin_port), slot, fd);

    return fd;
}

/* 关闭一个客户端连接 */
static void close_client(modbus_server_t *srv, int slot) {
    if (slot < 0 || slot >= MODBUS_SERVER_MAX_CLIENTS) return;
    int fd = srv->client_fds[slot];
    if (fd < 0) return;

    printf("[断开] slot %d, fd %d\n", slot, fd);
    close(fd);
    srv->client_fds[slot] = -1;
    srv->num_clients--;
}

/* ================================================================
 *  事件循环
 * ================================================================ */

int modbus_server_poll(modbus_server_t *srv, int timeout_ms) {
    if (!srv || !srv->running) return -1;

    /* 构建 pollfd 数组 */
    /* index 0 = listen_fd, 1..MAX = client_fds */
    struct pollfd fds[1 + MODBUS_SERVER_MAX_CLIENTS];
    int slot_of[MODBUS_SERVER_MAX_CLIENTS];  /* 映射 poll index -> slot */

    int nfds = 0;

    fds[nfds].fd     = srv->listen_fd;
    fds[nfds].events = POLLIN;
    nfds++;

    for (int i = 0; i < MODBUS_SERVER_MAX_CLIENTS; i++) {
        if (srv->client_fds[i] < 0) continue;
        fds[nfds].fd     = srv->client_fds[i];
        fds[nfds].events = POLLIN;
        slot_of[nfds]    = i;
        nfds++;
    }

    if (nfds <= 1) {
        /* 只有 listen socket，无客户端，poll 超时就返回 */
        if (poll(fds, 1, timeout_ms) < 0) return -1;
        if (fds[0].revents & POLLIN) {
            accept_client(srv);
        }
        return 0;
    }

    int rc = poll(fds, nfds, timeout_ms);
    if (rc < 0) return -1;
    if (rc == 0) return 0;

    int handled = 0;

    /* 检查 listen socket */
    if (fds[0].revents & (POLLIN | POLLERR)) {
        accept_client(srv);
        handled++;
    }

    /* 检查客户端 */
    for (int i = 1; i < nfds; i++) {
        if (!(fds[i].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)))
            continue;

        int slot = slot_of[i];
        int fd   = fds[i].fd;

        if (fds[i].revents & (POLLHUP | POLLERR | POLLNVAL)) {
            close_client(srv, slot);
            continue;
        }

        /* 读请求 */
        uint8_t buf[MODBUS_SERVER_READ_BUF_SIZE];
        int n = (int)read(fd, buf, sizeof(buf));
        if (n <= 0) {
            close_client(srv, slot);
            continue;
        }

        /* 处理请求 (支持粘包: 可能一个 buf 里有多个 ADU,
         * 但简化版只处理第一个, 剩余丢弃) */
        uint8_t resp[MODBUS_SERVER_READ_BUF_SIZE];
        int resp_len = handle_request(srv->mapping, buf, n, resp, (int)sizeof(resp));
        if (resp_len > 0) {
            write(fd, resp, (size_t)resp_len);
        }

        handled++;
    }

    return handled;
}

void modbus_server_stop(modbus_server_t *srv) {
    if (!srv) return;

    srv->running = 0;

    for (int i = 0; i < MODBUS_SERVER_MAX_CLIENTS; i++) {
        if (srv->client_fds[i] >= 0) {
            close(srv->client_fds[i]);
            srv->client_fds[i] = -1;
        }
    }

    if (srv->listen_fd >= 0) {
        close(srv->listen_fd);
        srv->listen_fd = -1;
    }

    srv->num_clients = 0;
}

void modbus_server_free(modbus_server_t *srv) {
    if (!srv) return;
    modbus_server_stop(srv);
    modbus_mapping_free(srv->mapping);
    free(srv);
}

modbus_mapping_t *modbus_server_get_mapping(modbus_server_t *srv) {
    return srv ? srv->mapping : NULL;
}
