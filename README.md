# Modbus TCP — 纯 C 实现

Modbus TCP 客户端 & 服务器，纯 C 语言实现，零外部依赖。

## 项目结构

```
modbus-tcp/
├── client/          # Modbus TCP 客户端库 + 示例
│   ├── modbus.h     # 客户端头文件
│   ├── modbus.c     # 客户端实现
│   └── example.c    # 使用示例
├── server/          # Modbus TCP 服务器库 + 示例
│   ├── modbus_server.h  # 服务器头文件
│   ├── modbus_server.c  # 服务器实现
│   └── example_server.c # 使用示例
├── README.md
└── .gitignore
```

## 功能介绍

### 客户端 (`client/`)

支持 8 个 Modbus 功能码：

| 函数 | 功能 | 功能码 |
|---|---|---|
| `modbus_read_bits()` | 读线圈 | 0x01 |
| `modbus_read_input_bits()` | 读离散输入 | 0x02 |
| `modbus_read_registers()` | 读保持寄存器 | 0x03 |
| `modbus_read_input_registers()` | 读输入寄存器 | 0x04 |
| `modbus_write_bit()` | 写单线圈 | 0x05 |
| `modbus_write_register()` | 写单寄存器 | 0x06 |
| `modbus_write_bits()` | 写多线圈 | 0x0F |
| `modbus_write_registers()` | 写多寄存器 | 0x10 |

### 服务器 (`server/`)

- 单线程 `poll()` 事件循环，支持多客户端并发
- 内存映射：线圈 1K / 离散输入 1K / 保持寄存器 1K / 输入寄存器 1K
- 完整 Modbus 异常处理
- TCP_NODELAY 低延迟

## 编译与运行

```bash
# 编译客户端
cd client
gcc -std=c99 -Wall -o modbus_example modbus.c example.c
./modbus_example 127.0.0.1 5020

# 编译服务器
cd server
gcc -std=c99 -Wall -o modbus_server_example modbus_server.c example_server.c
./modbus_server_example 5020
```

服务器默认监听 5020 端口（普通用户无需 root）。

## 端到端测试

```bash
# 终端 1：启动服务器
cd server && ./modbus_server_example 5020

# 终端 2：连接测试
cd client && ./modbus_example 127.0.0.1 5020
```

## 协议细节

- **传输层**：TCP/IP，默认端口 502
- **帧格式**：MBAP header (7 bytes) + PDU
- **字节序**：大端序 (Big-Endian)
- **依赖**：仅 POSIX socket API
- **标准**：C99
