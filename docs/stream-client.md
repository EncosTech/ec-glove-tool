# 双手 TCP/UDP 数据客户端

运行 `ec-glove-tool stream` 打开 FTXUI 终端界面。需要交互式终端，支持 Tab、方向键、Enter、空格和鼠标；Esc/Ctrl-C 退出并释放设备。DEB 安装继续使用已有网络 capabilities，无需额外用户组。

界面使用英文。每手的 `Enabled` 与 `Glove version` 分行显示；`Output data` 内框只显示输出选项，`Relative-angle zero capture` 内框单独提供标零按钮，并在下一行显示 `Status: Not captured / Captured`。`Network connection` 中 IP、端口、协议和频率各占一行。界面不显示常驻说明段落，操作进度和错误信息仅在需要时显示。

1. 启用需要使用的左手或右手，分别选择 V1/V2、网卡并扫描选择 slave。同网口双手共用一个主站，不能重复选择同一个 slave；不同网口各自建立主站。
2. 分别选择原始角度、增量角度、MediaPipe，可多选，也可以全部关闭而只发送状态。
3. 需要增量时，摆好参考手势，点击对应手的 `Capture zero pose`。按钮临时以 100 Hz 读取设备，最多等待 3 秒，取得一帧 50 通道全部有效的数据后释放主站。不是固件标定，不写编码器或 YAML。
4. 设置接收端 IPv4、端口、协议和频率，点击 `Connect`。没有标零的已启用增量输出会阻止启动；未启用的手不参与检查。
5. 连接及 TCP 自动重连期间禁止更改配置、扫描和标零。`Disconnect` 停止网络和设备采集，之后可修改配置或重新标零。

初始双手均禁用、输出未选。默认 V2、TCP、127.0.0.1:8080、100 Hz。每次启动使用默认配置。
一个网口只能由一个 EtherCAT 主站使用。

临时零位仅保存在进程内，断开和网络重连后仍可使用。
修改网卡、从站、版本或停用该手会清除其参考值，退出程序后所有参考值清除。
标零失败时保留上次成功的参考值。

临时标零结束、停止采集或退出时，工具在每条已连接的 EtherCAT 总线上请求所有从站进入 `PRE_OP`。
固件会保存此前待写入的编码器零点。临时标零只读取角度，不会产生新的固件零点。
仅 TCP 连接中断重连时，EtherCAT 采集继续运行。

## 频率和同步

统一设置 **1–1000 Hz 整数**，0、负数、超过 1000 或非法文本不能启动。该范围对三类数据一致，MediaPipe 没有单独的 100 Hz 硬上限。

设置值是目标频率，不是实时性能保证。实际频率受设备采样、MediaPipe 计算和网络性能限制，界面显示最近一秒实际完成发送的频率。启用 MediaPipe 后计算量增加；达不到目标会显示提示。

每个 EtherCAT 周期结束后复制完整快照。同一帧中每只手的原始角度、增量和 MediaPipe 都基于该手的同一份快照；不会用新角度拼接上一帧的 MediaPipe。同网口双手共享总线周期和采样时间戳；不同网口分别保留时间戳，不保证物理同时采样。

网络和计算只保留最新待处理快照，处理不足时丢弃中间帧，不积压、不通过重复旧姿态凑频率，序号可能跳跃。无设备在线时仍发送状态帧。主站在线状态的超时阈值为 `max(100 ms, 3 / 配置频率 秒)`；超时、WKC 不完整或失去有效编码器数据时按离线处理，不把缓存姿态作为有效新数据发送。计算和网络会增加延迟，帧中保留原始采样时间戳；较慢的计算仍发送完整结果，发送前再次检查主站是否仍在线。

## 数据含义

- `angles`：PDO 换算出的原始弧度，不应用版本取反或 YAML offset。
- `delta_angles`：`remainder(sign * (当前原始角度 - 零位原始角度), 2*pi)`，单位弧度，范围 [-pi, pi]，按最短角差处理跨界，不累计多圈。V1 每指零基 CS 0/1/3/4 取反，V2 为 3/6/9；正方向与对应模型一致，固定 offset 在做差时抵消。
- 两类角度均为 5×10 数组，行顺序 thumb、fore、middle、ring、pinky，列顺序零基 CS 0–9。
- `mediapipe`：21×3，MediaPipe 点序，单位米，URDF 根坐标系，直接采用 core 输出，不进行 Quest 的坐标转换。需要对应版本、手侧已完成手型标定；缺少标定时该段为 null，界面显示原因，角度仍可发送。临时增量零位不会改变 MediaPipe。

每帧始终有 `left`、`right` 对象，每个对象含 `enabled`、`connected`、`glove_type`、`sample_sequence`、`timestamp_us`、`valid`、`angles`、`delta_angles`、`mediapipe`。`valid` 为 5×10 布尔矩阵。未选择/未启用/整手离线的数据段为 JSON `null`，局部无效角度元素为 `null`，通道不完整时整段 MediaPipe 为 `null`。`connected` 描述手套有效数据，不是 TCP 状态。

顶层含 `version: 1`、`sequence`、`timestamp_us`、`left`、`right`。时间戳为相对本次进程启动的单调微秒数；顶层表示本帧处理开始时间，各手表示各自采样时间，不能作为跨机器 UTC 时间。顶层序号为 uint32，回绕；重连不重置。每次启动设备时各手采样序号可以重新开始。

## 帧格式与连接状态

```text
0xEC | 0x01 | sequence:uint32 little-endian | payload_length:uint16 little-endian
     | payload: 0x11 + compact UTF-8 JSON | CRC8:uint8 | 0xCE
```

payload 长度包含消息类型字节 `0x11`，不含头尾。CRC8 多项式 0x07、初始 0、无反射、无结果异或，仅覆盖 payload。结构沿用 Quest，手套 JSON 与 Quest 控制器 JSON 不兼容，需要专门接收解析。

TCP 连续写完整帧，接收端按长度拆帧；发送端处理部分写入，超时后关闭整条连接，重连不会接着发送旧半帧。连接超时 2 秒，发送超时 500 ms，失败后每秒自动重连。重连中继续采样，成功后使用最新帧；界面显示连接中、连接正常或错误及重连状态。

UDP 每个数据报为一个完整帧，本地发送成功显示 `Sending OK`，不代表接收端确认收到。发送错误显示原因并重试。单手启动失败时对应数据为 null，另一只手仍可发送；同总线故障可能影响该总线两只手。

## 接收示例

仅依赖系统 socket 的 C++17 TCP/UDP server 位于
[`examples/stream_server/`](../examples/stream_server/README.md)。它们校验二进制外壳后原样打印完整
JSON，不解析或重新格式化；默认监听 `0.0.0.0:8080`：

```sh
cmake -S examples/stream_server -B build/stream_server
cmake --build build/stream_server -j2
./build/stream_server/tcp_server --host 0.0.0.0 --port 8080
./build/stream_server/udp_server --host 0.0.0.0 --port 8080
```

DEB 仅分发源码至 `/usr/share/doc/ec-glove-tool/examples/stream_server/`，不增加示例可执行文件。
TCP/UDP 启动命令任选其一，客户端选择对应协议；运行状态和错误输出到 stderr。

仅依赖 Python 标准库，在接收机器运行：

```sh
python3 examples/receive_stream.py --protocol tcp --port 8080
python3 examples/receive_stream.py --protocol udp --port 8080 --json
```

DEB 安装后示例位于 `/usr/share/doc/ec-glove-tool/examples/receive_stream.py`。将客户端目标 IP 设为接收机器的真实地址，不能使用监听地址 `0.0.0.0`。示例验证帧类型、长度和 CRC，TCP 支持分帧/合帧及多次重连；Ctrl-C 停止。

开发构建需先运行 `python3 scripts/build-static-deps.py` 获取锁定的静态 FTXUI 7.0.3，也可通过 `ftxui_DIR` 指定相同版本的静态安装。FTXUI 静态链接到原有 tool 可执行文件，运行不需要额外共享库。
