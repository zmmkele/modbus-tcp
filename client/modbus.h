#ifndef MODBUS_H
#define MODBUS_H

#include <stdint.h>
#include <stddef.h>

/* Modbus function codes */
#define MODBUS_FC_READ_COILS            0x01
#define MODBUS_FC_READ_DISCRETE_INPUTS  0x02
#define MODBUS_FC_READ_HOLDING_REGS     0x03
#define MODBUS_FC_READ_INPUT_REGS       0x04
#define MODBUS_FC_WRITE_SINGLE_COIL     0x05
#define MODBUS_FC_WRITE_SINGLE_REG      0x06
#define MODBUS_FC_WRITE_MULTI_COILS     0x0F
#define MODBUS_FC_WRITE_MULTI_REGS      0x10

/* Modbus exception codes */
#define MODBUS_EX_ILLEGAL_FUNCTION      0x01
#define MODBUS_EX_ILLEGAL_DATA_ADDR     0x02
#define MODBUS_EX_ILLEGAL_DATA_VALUE    0x03
#define MODBUS_EX_SERVER_DEVICE_FAILURE 0x04
#define MODBUS_EX_ACKNOWLEDGE           0x05
#define MODBUS_EX_SERVER_DEVICE_BUSY    0x06
#define MODBUS_EX_GATEWAY_PATH          0x0A
#define MODBUS_EX_GATEWAY_TARGET        0x0B

#define MODBUS_TCP_DEFAULT_PORT     502
#define MODBUS_TCP_HEADER_LEN       7   /* MBAP: 2(txn) + 2(proto) + 2(len) + 1(unit) */
#define MODBUS_TCP_MAX_ADU_LEN      260 /* MBAP(7) + PDU(253) */
#define MODBUS_DEFAULT_TIMEOUT_MS   3000

typedef struct {
    int         sock;
    uint16_t    txn_id;     /* transaction ID, auto-increment */
    uint8_t     unit_id;    /* unit/slave ID */
    int         timeout_ms; /* socket recv timeout */
    char        errbuf[256];/* last error message */
    char        host[256];  /* target host (stored by modbus_new) */
    uint16_t    port;       /* target port */
} modbus_t;

/* --- Lifecycle --- */
modbus_t *modbus_new(const char *host, uint16_t port, uint8_t unit_id);
void      modbus_free(modbus_t *ctx);

/* --- Connection --- */
int modbus_connect(modbus_t *ctx);
void modbus_close(modbus_t *ctx);

/* --- Read functions (return < 0 on error, or count of items read) --- */
int modbus_read_bits(modbus_t *ctx, uint16_t addr, uint16_t count, uint8_t *dest);
int modbus_read_input_bits(modbus_t *ctx, uint16_t addr, uint16_t count, uint8_t *dest);
int modbus_read_registers(modbus_t *ctx, uint16_t addr, uint16_t count, uint16_t *dest);
int modbus_read_input_registers(modbus_t *ctx, uint16_t addr, uint16_t count, uint16_t *dest);

/* --- Write functions (return 0 on success, < 0 on error) --- */
int modbus_write_bit(modbus_t *ctx, uint16_t addr, uint8_t value);
int modbus_write_register(modbus_t *ctx, uint16_t addr, uint16_t value);
int modbus_write_bits(modbus_t *ctx, uint16_t addr, uint16_t count, const uint8_t *src);
int modbus_write_registers(modbus_t *ctx, uint16_t addr, uint16_t count, const uint16_t *src);

/* --- Utility --- */
const char *modbus_error_str(modbus_t *ctx);
const char *modbus_exception_str(uint8_t exc_code);

#endif /* MODBUS_H */
