#ifndef MODBUS_SERVER_H
#define MODBUS_SERVER_H

#include <stdint.h>
#include <stddef.h>

/* 默认配置 */
#define MODBUS_SERVER_DEFAULT_PORT      502
#define MODBUS_SERVER_MAX_CLIENTS       16
#define MODBUS_SERVER_COILS             1024      /* 线圈数量 */
#define MODBUS_SERVER_DISCRETE_INPUTS   1024      /* 离散输入 */
#define MODBUS_SERVER_HOLDING_REGS      1024      /* 保持寄存器 */
#define MODBUS_SERVER_INPUT_REGS        1024      /* 输入寄存器 */
#define MODBUS_SERVER_READ_BUF_SIZE     2048
#define MODBUS_SERVER_TIMEOUT_SEC       30        /* 空闲超时 */

/* Modbus 功能码 (与客户端共用) */
#define MODBUS_FC_READ_COILS            0x01
#define MODBUS_FC_READ_DISCRETE_INPUTS  0x02
#define MODBUS_FC_READ_HOLDING_REGS     0x03
#define MODBUS_FC_READ_INPUT_REGS       0x04
#define MODBUS_FC_WRITE_SINGLE_COIL     0x05
#define MODBUS_FC_WRITE_SINGLE_REG      0x06
#define MODBUS_FC_WRITE_MULTI_COILS     0x0F
#define MODBUS_FC_WRITE_MULTI_REGS      0x10

/* 异常码 */
#define MODBUS_EX_ILLEGAL_FUNCTION      0x01
#define MODBUS_EX_ILLEGAL_DATA_ADDR     0x02
#define MODBUS_EX_ILLEGAL_DATA_VALUE    0x03
#define MODBUS_EX_SERVER_DEVICE_FAILURE 0x04
#define MODBUS_EX_BUSY                  0x06

/* ---- 内存映射 (数据存储) ---- */

typedef struct {
    uint8_t  coils[MODBUS_SERVER_COILS];
    uint8_t  discrete_inputs[MODBUS_SERVER_DISCRETE_INPUTS];
    uint16_t holding_regs[MODBUS_SERVER_HOLDING_REGS];
    uint16_t input_regs[MODBUS_SERVER_INPUT_REGS];
} modbus_mapping_t;

/* ---- 服务器上下文 ---- */

typedef struct {
    int                 listen_fd;
    int                 client_fds[MODBUS_SERVER_MAX_CLIENTS];
    int                 num_clients;
    uint16_t            port;
    modbus_mapping_t   *mapping;
    int                 running;
} modbus_server_t;

/* ---- API ---- */

/* 创建默认内存映射 (全部初始化为 0) */
modbus_mapping_t *modbus_mapping_new(void);

/* 释放内存映射 */
void modbus_mapping_free(modbus_mapping_t *mapping);

/* 创建服务器 (不启动) */
modbus_server_t *modbus_server_new(uint16_t port);

/* 启动服务器 (监听端口, 开始 accept) */
int modbus_server_start(modbus_server_t *srv);

/* 单次事件循环: poll 所有客户端, 处理请求.
 * 返回已处理的客户端数量; 返回 0 表示无活动; < 0 表示错误. */
int modbus_server_poll(modbus_server_t *srv, int timeout_ms);

/* 停止服务器 (关闭所有 socket) */
void modbus_server_stop(modbus_server_t *srv);

/* 释放服务器 */
void modbus_server_free(modbus_server_t *srv);

/* 获取内存映射指针 (用于读取/修改数据) */
modbus_mapping_t *modbus_server_get_mapping(modbus_server_t *srv);

#endif /* MODBUS_SERVER_H */
