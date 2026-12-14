# TCP / UDP C++ 接收示例

两个独立的 Linux / Windows x64 C++17 server，仅依赖编译器和系统 socket 库，不依赖 glove core、
SOEM、FTXUI 或 JSON 库，也不访问手套硬件。tool DEB 只分发此目录源码，不安装这两个可执行文件。

## 独立编译

在仓库根目录执行（CMake ≥ 3.16）：

```sh
cmake -S examples/stream_server -B build/stream_server
cmake --build build/stream_server -j2
```

DEB 安装后可直接从文档目录编译，无需 SDK 开发依赖：

```sh
cmake -S /usr/share/doc/ec-glove-tool/examples/stream_server -B stream-server-build
cmake --build stream-server-build -j2
```

## 启动和连接

分别启动需要的协议（也可以同时运行，TCP 和 UDP 端口互相独立）：

```sh
./build/stream_server/tcp_server --host 0.0.0.0 --port 8080
./build/stream_server/udp_server --host 0.0.0.0 --port 8080
```

两个程序都支持 `--host`、`--port` 和 `--help`，默认监听 `0.0.0.0:8080`。
`--host` 为本机数字 IPv4 地址；端口范围为 1–65535。只接受本机连接时使用
`--host 127.0.0.1`。Ctrl-C 退出并释放监听和客户端 socket。

在发送端的交互式终端运行：

```sh
ec-glove-tool stream
```

在 `Network connection` 中填写接收机的 IP 地址。本机测试可用 `127.0.0.1`。
将端口设为 `8080`，选择与接收端一致的 TCP 或 UDP 协议，然后点击 `Connect`。
目标 IP 不能填监听通配地址 `0.0.0.0`。
需要输出姿态时，在界面启用对应手并选择输出数据；双手均禁用时也可发送状态帧。
详细客户端配置参见 [stream-client.md](../../docs/stream-client.md)
（DEB 中位于 `/usr/share/doc/ec-glove-tool/stream-client.md`）。

stdout 仅包含完整 JSON 原文，每帧追加一个换行并立即刷新。可保存为文件：

```sh
./build/stream_server/tcp_server > frames.jsonl
```

不解析 JSON，不筛选字段，不重排或重新格式化；双手数据、数组、未知字段、`null`、
原有空格和 UTF-8 字节全部保留。如果输入本身包含换行，也原样保留；tool 默认发送紧凑 JSON，
因此每帧输出一行。运行状态和错误写入 stderr。

## 帧校验与连接行为

```text
0xEC | 0x01 | sequence:uint32 little-endian | payload_length:uint16 little-endian
     | payload: 0x11 + UTF-8 JSON | CRC8:uint8 | 0xCE
```

校验帧头 `0xEC`、二进制版本 `0x01`、长度、类型 `0x11`、CRC8 和帧尾 `0xCE`。
payload 长度包含类型字节，必须还包含非空正文；完整帧长度为 `payload_length + 10`。
CRC8 多项式 `0x07`、初始值 `0`、无反射、无结果异或，仅覆盖 payload。
二进制序号不参与 CRC，也不与 JSON 内部字段比较。此示例只校验二进制外壳，
不检查正文的 JSON 语法、版本、序号或字段含义。

TCP 按长度处理分帧、合帧，逐个服务客户端；客户端断开后继续接受新连接，并清空旧缓存。
遇到可判定的非法帧时向后寻找帧头恢复同步；长度指示的帧未收齐时等待后续字节，
断开时丢弃残帧。长度损坏时可能需要断开重连才能恢复。UDP 每个数据报必须恰好是一个完整帧，
截断、拼接多个帧或附带额外字节的数据报均丢弃。

仓库内独立构建后可运行本机网络回归检查（需要 Python 3 标准库，不连接硬件）：

```sh
ctest --test-dir build/stream_server --output-on-failure
```
