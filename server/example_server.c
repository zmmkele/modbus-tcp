/**
 * example_server.c — Modbus TCP 服务器示例
 *
 * 使用方法:
 *   gcc -std=c99 -Wall -o modbus_server_example modbus_server.c example_server.c
 *   ./modbus_server_example [port]
 *
 * 默认监听 5020 端口 (普通用户无需 root).
 *
 * 测试 (另开终端):
 *   python3 -c "
 * from pymodbus.client import ModbusTcpClient
 * c = ModbusTcpClient('127.0.0.1', 5020)
 * c.connect()
 * print('Regs:', c.read_holding_registers(0, 5).registers)
 * print('Coils:', c.read_coils(0, 8).bits)
 * c.write_register(100, 0xABCD)
 * print('After write:', c.read_holding_registers(100, 1).registers)
 * c.close()
 *   "
 */

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include "modbus_server.h"

static modbus_server_t *g_srv = NULL;

static void handle_signal(int sig) {
    (void)sig;
    printf("\n[收到信号 %d, 正在关闭...]\n", sig);
    if (g_srv) modbus_server_stop(g_srv);
}

static void print_mapping_stats(modbus_server_t *srv) {
    modbus_mapping_t *m = modbus_server_get_mapping(srv);
    if (!m) return;

    /* 统计线圈中 ON 的数量 */
    int coils_on = 0;
    for (int i = 0; i < MODBUS_SERVER_COILS; i++)
        if (m->coils[i]) coils_on++;

    printf("内存映射: 线圈 ON=%d/%d, 保持寄存器已用=%d/%d, "
           "连接数=%d\n",
           coils_on, MODBUS_SERVER_COILS,
           MODBUS_SERVER_HOLDING_REGS, MODBUS_SERVER_HOLDING_REGS,
           g_srv->num_clients);
}

int main(int argc, char *argv[]) {
    uint16_t port = (argc >= 2) ? (uint16_t)atoi(argv[1]) : 5020;

    signal(SIGINT,  handle_signal);
    signal(SIGTERM, handle_signal);

    g_srv = modbus_server_new(port);
    if (!g_srv) {
        fprintf(stderr, "创建服务器失败\n");
        return 1;
    }

    if (modbus_server_start(g_srv) < 0) {
        fprintf(stderr, "启动服务器失败 (端口 %u 可能被占用)\n", port);
        modbus_server_free(g_srv);
        return 1;
    }

    printf(" Modbus TCP 服务器已启动\n");
    printf("   地址: 0.0.0.0:%u\n", port);
    printf("   线圈:       %d 个 (addr 0~%d)\n",
           MODBUS_SERVER_COILS, MODBUS_SERVER_COILS - 1);
    printf("   离散输入:   %d 个 (addr 0~%d)\n",
           MODBUS_SERVER_DISCRETE_INPUTS, MODBUS_SERVER_DISCRETE_INPUTS - 1);
    printf("   保持寄存器: %d 个 (addr 0~%d)\n",
           MODBUS_SERVER_HOLDING_REGS, MODBUS_SERVER_HOLDING_REGS - 1);
    printf("   输入寄存器: %d 个 (addr 0~%d)\n",
           MODBUS_SERVER_INPUT_REGS, MODBUS_SERVER_INPUT_REGS - 1);
    printf("   最大连接数: %d\n", MODBUS_SERVER_MAX_CLIENTS);
    printf("   按 Ctrl+C 停止\n\n");

    /* 事件循环 */
    int tick = 0;
    while (g_srv->running) {
        int rc = modbus_server_poll(g_srv, 1000);  /* 1s 超时 */
        if (rc < 0 && g_srv->running) {
            fprintf(stderr, "poll 错误: %s\n", strerror(errno));
            break;
        }

        /* 每 10 秒打印一次状态 */
        if (++tick % 10 == 0) {
            print_mapping_stats(g_srv);
        }
    }

    modbus_server_free(g_srv);
    printf("服务器已关闭。\n");
    return 0;
}
