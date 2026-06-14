/**
 * example.c — Modbus TCP 客户端示例
 *
 * 使用方法:
 *   gcc -o modbus_example modbus.c example.c
 *   ./modbus_example <host> [port]
 *
 * 示例:
 *   ./modbus_example 127.0.0.1          # 默认端口 502
 *   ./modbus_example 192.168.1.100 502  # 指定端口
 *
 * 注: 连接实际设备前请确保地址和端口正确。
 *     如需测试可先运行 modsim 或 pymodbus 模拟器。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "modbus.h"

static void print_usage(const char *prog) {
    fprintf(stderr, "用法: %s <host> [port]\n", prog);
    fprintf(stderr, "  host   Modbus TCP 设备地址 (IP 或域名)\n");
    fprintf(stderr, "  port   端口号 (默认: %d)\n", MODBUS_TCP_DEFAULT_PORT);
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    const char *host = argv[1];
    uint16_t port = (argc >= 3) ? (uint16_t)atoi(argv[2]) : MODBUS_TCP_DEFAULT_PORT;

    /* ---------- 创建上下文 ---------- */
    modbus_t *ctx = modbus_new(host, port, 1);  /* unit_id = 1 */
    if (!ctx) {
        fprintf(stderr, "modbus_new 失败\n");
        return 1;
    }

    /* ---------- 连接 ---------- */
    printf("正在连接 %s:%u ...\n", host, port);
    if (modbus_connect(ctx) < 0) {
        fprintf(stderr, "连接失败: %s\n", modbus_error_str(ctx));
        modbus_free(ctx);
        return 1;
    }
    printf("✓ 连接成功\n\n");

    /* ---------- 读保持寄存器 ---------- */
    uint16_t regs[10];
    int rc = modbus_read_registers(ctx, 0, 10, regs);
    if (rc < 0) {
        printf("[!] 读寄存器失败: %s\n", modbus_error_str(ctx));
    } else {
        printf("--- 保持寄存器 (addr 0~9) ---\n");
        for (int i = 0; i < rc; i++) {
            printf("  reg[%d] = 0x%04X (%u)\n", i, regs[i], regs[i]);
        }
        printf("\n");
    }

    /* ---------- 读线圈 ---------- */
    uint8_t coils[16];
    rc = modbus_read_bits(ctx, 0, 16, coils);
    if (rc < 0) {
        printf("[!] 读线圈失败: %s\n", modbus_error_str(ctx));
    } else {
        printf("--- 线圈 (addr 0~15) ---\n");
        for (int i = 0; i < rc; i++) {
            printf("  coil[%d] = %d\n", i, coils[i]);
        }
        printf("\n");
    }

    /* ---------- 写单个寄存器 ---------- */
    printf("写入寄存器 addr=100, value=0x1234 ...\n");
    rc = modbus_write_register(ctx, 100, 0x1234);
    if (rc < 0) {
        printf("[!] 写寄存器失败: %s\n", modbus_error_str(ctx));
    } else {
        printf("✓ 写入成功\n\n");
    }

    /* ---------- 写单个线圈 ---------- */
    printf("设置线圈 addr=0, value=1 ...\n");
    rc = modbus_write_bit(ctx, 0, 1);
    if (rc < 0) {
        printf("[!] 写线圈失败: %s\n", modbus_error_str(ctx));
    } else {
        printf("✓ 写入成功\n\n");
    }

    /* ---------- 批量写 ---------- */
    uint16_t batch[4] = {0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD};
    printf("批量写入寄存器 addr=200, count=4 ...\n");
    rc = modbus_write_registers(ctx, 200, 4, batch);
    if (rc < 0) {
        printf("[!] 批量写失败: %s\n", modbus_error_str(ctx));
    } else {
        printf("✓ 批量写入成功\n\n");
    }

    /* ---------- 清理 ---------- */
    modbus_close(ctx);
    modbus_free(ctx);
    printf("Done.\n");
    return 0;
}
