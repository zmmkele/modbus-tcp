#include "modbus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <time.h>

/* ================================================================
 *  Internal helpers
 * ================================================================ */

/* host-to-network (big-endian) — we use system htons() from <arpa/inet.h> */

static int set_recv_timeout(int fd, int ms) {
    struct timeval tv;
    tv.tv_sec  = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    return setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

/* Send exactly `len` bytes (retry on partial send) */
static int send_all(int fd, const uint8_t *buf, int len) {
    int sent = 0;
    while (sent < len) {
        int r = (int)write(fd, buf + sent, (size_t)(len - sent));
        if (r < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        sent += r;
    }
    return 0;
}

/* Receive exactly `len` bytes */
static int recv_all(int fd, uint8_t *buf, int len) {
    int got = 0;
    while (got < len) {
        int r = (int)read(fd, buf + got, (size_t)(len - got));
        if (r < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (r == 0) {           /* peer closed */
            errno = ECONNRESET;
            return -1;
        }
        got += r;
    }
    return 0;
}

/* Build MBAP header at `buf[0..6]`, update txn_id */
static void build_mbap(modbus_t *ctx, uint8_t *buf, uint16_t pdu_len) {
    uint16_t txn = ctx->txn_id++;
    buf[0] = (uint8_t)(txn >> 8);
    buf[1] = (uint8_t)(txn);
    buf[2] = 0; buf[3] = 0;                        /* protocol = 0 */
    buf[4] = (uint8_t)((pdu_len + 1) >> 8);         /* remaining len (unit_id + PDU) */
    buf[5] = (uint8_t)(pdu_len + 1);
    buf[6] = ctx->unit_id;
}

/* Validate MBAP reply and extract PDU length */
static int parse_mbap(modbus_t *ctx, uint8_t *buf, uint16_t expected_txn) {
    uint16_t rx_txn = (uint16_t)(buf[0] << 8) | buf[1];
    if (rx_txn != expected_txn) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "transaction mismatch: sent %u, got %u",
                 expected_txn, rx_txn);
        return -1;
    }
    uint16_t proto = (uint16_t)(buf[2] << 8) | buf[3];
    if (proto != 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "protocol field non-zero: 0x%04x", proto);
        return -1;
    }
    uint16_t remain = (uint16_t)(buf[4] << 8) | buf[5];
    if (remain < 1) {           /* at least unit_id + fc/code */
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "response too short: len=%u", remain);
        return -1;
    }
    ctx->unit_id = buf[6];      /* echo back */
    return (int)remain - 1;     /* PDU length (excl unit_id) */
}

/* ================================================================
 *  Core send-recv
 * ================================================================ */

/* Send PDU, receive and validate response PDU.
 * Returns PDU payload length (excluding fc byte) on success, < 0 on error. */
static int modbus_send_recv(modbus_t *ctx, const uint8_t *pdu_req, int pdu_req_len,
                            uint8_t *pdu_resp, int max_pdu_resp)
{
    if (ctx->sock < 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf), "not connected");
        return -1;
    }

    uint8_t adu[MODBUS_TCP_MAX_ADU_LEN];
    uint16_t txn = ctx->txn_id;

    build_mbap(ctx, adu, (uint16_t)pdu_req_len);
    memcpy(adu + MODBUS_TCP_HEADER_LEN, pdu_req, (size_t)pdu_req_len);
    int adu_len = MODBUS_TCP_HEADER_LEN + pdu_req_len;

    if (send_all(ctx->sock, adu, adu_len) < 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "send error: %s", strerror(errno));
        return -1;
    }

    /* Read MBAP header first */
    if (recv_all(ctx->sock, adu, MODBUS_TCP_HEADER_LEN) < 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "recv header error: %s", strerror(errno));
        return -1;
    }

    int pdu_len = parse_mbap(ctx, adu, txn);
    if (pdu_len < 0) return -1;

    if (pdu_len > max_pdu_resp) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "response PDU too large: %d (max %d)", pdu_len, max_pdu_resp);
        return -1;
    }

    if (recv_all(ctx->sock, pdu_resp, pdu_len) < 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "recv PDU error: %s", strerror(errno));
        return -1;
    }

    /* Check exception flag */
    if (pdu_resp[0] & 0x80) {
        uint8_t exc = (pdu_len > 1) ? pdu_resp[1] : 0;
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "Modbus exception 0x%02x: %s", exc, modbus_exception_str(exc));
        return -1;
    }

    return pdu_len;             /* whole PDU length (fc + data) */
}

/* ================================================================
 *  Public API
 * ================================================================ */

/* --- Lifecycle --- */

modbus_t *modbus_new(const char *host, uint16_t port, uint8_t unit_id) {
    modbus_t *ctx = (modbus_t *)calloc(1, sizeof(modbus_t));
    if (!ctx) return NULL;

    ctx->sock       = -1;
    ctx->unit_id    = unit_id;
    ctx->timeout_ms = MODBUS_DEFAULT_TIMEOUT_MS;
    ctx->port       = port;
    ctx->errbuf[0]  = '\0';

    size_t hlen = strlen(host);
    if (hlen >= sizeof(ctx->host)) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf), "hostname too long");
        free(ctx);
        return NULL;
    }
    memcpy(ctx->host, host, hlen + 1);

    return ctx;
}

void modbus_free(modbus_t *ctx) {
    if (!ctx) return;
    if (ctx->sock >= 0) close(ctx->sock);
    free(ctx);
}

/* --- Connection --- */

int modbus_connect(modbus_t *ctx) {
    if (ctx->sock >= 0) { close(ctx->sock); ctx->sock = -1; }

    char port_str[8];
    snprintf(port_str, sizeof(port_str), "%u", ctx->port);

    struct addrinfo hints, *ai, *rp;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_protocol = IPPROTO_TCP;

    int rc = getaddrinfo(ctx->host, port_str, &hints, &ai);
    if (rc != 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "getaddrinfo(%s): %s", ctx->host, gai_strerror(rc));
        return -1;
    }

    for (rp = ai; rp; rp = rp->ai_next) {
        ctx->sock = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (ctx->sock < 0) continue;

        /* disable Nagle */
        int flag = 1;
        setsockopt(ctx->sock, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
        set_recv_timeout(ctx->sock, ctx->timeout_ms);

        if (connect(ctx->sock, rp->ai_addr, rp->ai_addrlen) == 0)
            break;              /* success */

        close(ctx->sock);
        ctx->sock = -1;
    }

    freeaddrinfo(ai);

    if (ctx->sock < 0) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "connect(%s:%u): %s", ctx->host, ctx->port, strerror(errno));
        return -1;
    }

    ctx->errbuf[0] = '\0';
    return 0;
}

void modbus_close(modbus_t *ctx) {
    if (ctx && ctx->sock >= 0) {
        close(ctx->sock);
        ctx->sock = -1;
    }
}

/* --- Read functions --- */

int modbus_read_bits(modbus_t *ctx, uint16_t addr, uint16_t count, uint8_t *dest) {
    if (count < 1 || count > 2000) { errno = EINVAL; return -1; }
    uint8_t req[5] = { MODBUS_FC_READ_COILS,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(count >> 8), (uint8_t)(count) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    if (rlen < 0) return -1;

    uint8_t byte_count = resp[1];
    if (byte_count + 2 > rlen) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "malformed response: byte_count=%u, pdu_len=%d", byte_count, rlen);
        return -1;
    }
    for (uint16_t i = 0; i < count; i++) {
        int byte_idx = (int)(i / 8) + 2; /* skip fc + byte_count */
        int bit_idx  = i % 8;
        dest[i] = (resp[byte_idx] >> bit_idx) & 1;
    }
    return (int)count;
}

int modbus_read_input_bits(modbus_t *ctx, uint16_t addr, uint16_t count, uint8_t *dest) {
    if (count < 1 || count > 2000) { errno = EINVAL; return -1; }
    uint8_t req[5] = { MODBUS_FC_READ_DISCRETE_INPUTS,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(count >> 8), (uint8_t)(count) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    if (rlen < 0) return -1;

    uint8_t byte_count = resp[1];
    if (byte_count + 2 > rlen) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "malformed response: byte_count=%u, pdu_len=%d", byte_count, rlen);
        return -1;
    }
    for (uint16_t i = 0; i < count; i++) {
        int byte_idx = (int)(i / 8) + 2;
        int bit_idx  = i % 8;
        dest[i] = (resp[byte_idx] >> bit_idx) & 1;
    }
    return (int)count;
}

int modbus_read_registers(modbus_t *ctx, uint16_t addr, uint16_t count, uint16_t *dest) {
    if (count < 1 || count > 125) { errno = EINVAL; return -1; }
    uint8_t req[5] = { MODBUS_FC_READ_HOLDING_REGS,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(count >> 8), (uint8_t)(count) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    if (rlen < 0) return -1;

    uint8_t byte_count = resp[1];
    if (byte_count != count * 2) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "expected %d bytes, got %d", count * 2, byte_count);
        return -1;
    }
    for (uint16_t i = 0; i < count; i++) {
        dest[i] = (uint16_t)(resp[2 + i * 2] << 8) | resp[3 + i * 2];
    }
    return (int)count;
}

int modbus_read_input_registers(modbus_t *ctx, uint16_t addr, uint16_t count, uint16_t *dest) {
    if (count < 1 || count > 125) { errno = EINVAL; return -1; }
    uint8_t req[5] = { MODBUS_FC_READ_INPUT_REGS,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(count >> 8), (uint8_t)(count) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    if (rlen < 0) return -1;

    uint8_t byte_count = resp[1];
    if (byte_count != count * 2) {
        snprintf(ctx->errbuf, sizeof(ctx->errbuf),
                 "expected %d bytes, got %d", count * 2, byte_count);
        return -1;
    }
    for (uint16_t i = 0; i < count; i++) {
        dest[i] = (uint16_t)(resp[2 + i * 2] << 8) | resp[3 + i * 2];
    }
    return (int)count;
}

/* --- Write functions --- */

int modbus_write_bit(modbus_t *ctx, uint16_t addr, uint8_t value) {
    uint16_t val = value ? 0xFF00 : 0x0000;
    uint8_t req[5] = { MODBUS_FC_WRITE_SINGLE_COIL,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(val >> 8), (uint8_t)(val) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    return (rlen < 0) ? -1 : 0;
}

int modbus_write_register(modbus_t *ctx, uint16_t addr, uint16_t value) {
    uint8_t req[5] = { MODBUS_FC_WRITE_SINGLE_REG,
                       (uint8_t)(addr >> 8), (uint8_t)(addr),
                       (uint8_t)(value >> 8), (uint8_t)(value) };
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, 5, resp, sizeof(resp));
    return (rlen < 0) ? -1 : 0;
}

int modbus_write_bits(modbus_t *ctx, uint16_t addr, uint16_t count, const uint8_t *src) {
    if (count < 1 || count > 1968) { errno = EINVAL; return -1; }
    uint8_t byte_count = (uint8_t)((count + 7) / 8);
    uint8_t req[6 + 256];       /* max coils data: 256 bytes */
    req[0] = MODBUS_FC_WRITE_MULTI_COILS;
    req[1] = (uint8_t)(addr >> 8);  req[2] = (uint8_t)(addr);
    req[3] = (uint8_t)(count >> 8); req[4] = (uint8_t)(count);
    req[5] = byte_count;
    memset(req + 6, 0, byte_count);
    for (uint16_t i = 0; i < count; i++) {
        if (src[i]) req[6 + i / 8] |= (uint8_t)(1 << (i % 8));
    }
    uint16_t req_len = (uint16_t)(6 + byte_count);
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, req_len, resp, sizeof(resp));
    return (rlen < 0) ? -1 : 0;
}

int modbus_write_registers(modbus_t *ctx, uint16_t addr, uint16_t count, const uint16_t *src) {
    if (count < 1 || count > 123) { errno = EINVAL; return -1; }
    uint8_t byte_count = (uint8_t)(count * 2);
    uint8_t req[6 + 246];
    req[0] = MODBUS_FC_WRITE_MULTI_REGS;
    req[1] = (uint8_t)(addr >> 8);  req[2] = (uint8_t)(addr);
    req[3] = (uint8_t)(count >> 8); req[4] = (uint8_t)(count);
    req[5] = byte_count;
    for (uint16_t i = 0; i < count; i++) {
        req[6 + i * 2]     = (uint8_t)(src[i] >> 8);
        req[7 + i * 2]     = (uint8_t)(src[i]);
    }
    uint16_t req_len = (uint16_t)(6 + byte_count);
    uint8_t resp[MODBUS_TCP_MAX_ADU_LEN];
    int rlen = modbus_send_recv(ctx, req, req_len, resp, sizeof(resp));
    return (rlen < 0) ? -1 : 0;
}

/* ================================================================
 *  Error helpers
 * ================================================================ */

const char *modbus_error_str(modbus_t *ctx) {
    return ctx ? ctx->errbuf : "null context";
}

const char *modbus_exception_str(uint8_t exc) {
    switch (exc) {
    case MODBUS_EX_ILLEGAL_FUNCTION:      return "Illegal Function";
    case MODBUS_EX_ILLEGAL_DATA_ADDR:     return "Illegal Data Address";
    case MODBUS_EX_ILLEGAL_DATA_VALUE:    return "Illegal Data Value";
    case MODBUS_EX_SERVER_DEVICE_FAILURE: return "Server Device Failure";
    case MODBUS_EX_ACKNOWLEDGE:           return "Acknowledge";
    case MODBUS_EX_SERVER_DEVICE_BUSY:    return "Server Device Busy";
    case MODBUS_EX_GATEWAY_PATH:          return "Gateway Path Unavailable";
    case MODBUS_EX_GATEWAY_TARGET:        return "Gateway Target Failed to Respond";
    default:                              return "Unknown Exception";
    }
}
