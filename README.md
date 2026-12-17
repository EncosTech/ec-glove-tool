# ec-glove-tool

**Ec Glove 数采手套工具**\
通过子命令扫描设备、监控角度，或启动 Web 页面进行编码器零点标定和 MediaPipe 姿态标定。\
在终端 UI 中通过 TCP/UDP 发送双手数据。

## 构建

内部（默认 SOURCE 模式）源码构建需要两个子模块。[SOEM](https://github.com/OpenEtherCATsociety/SOEM) 可公开下载。
拉取 [Core SDK](https://github.com/EncosTech/lib-ec-glove-core) 需要有该仓库读取权限的 GitHub 账号。
请先为 Git 配置 HTTPS 身份验证。

需要 CMake ≥ 3.28（当前 SOEM 的最低要求）。\
Ubuntu 22.04 用户可参考[打包说明](docs/deb-packaging.md)。

```bash
git submodule update --init --recursive
python3 scripts/build-static-deps.py --jobs 2  # 锁定依赖，包括静态 FTXUI 7.0.3；首次需联网
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/out/deps/install"
cmake --build build -j
ctest --test-dir build --output-on-failure
```

### 外部 SDK 构建

外部用户只需初始化公开的 SOEM 子模块，并自行获取与目标平台、架构和工具链兼容的 Core SDK（包含头文件、库、CMake 配置和资源）。不要递归初始化私有 Core 子模块。SDK 模式使用与项目版本兼容的 CMake 包。

```bash
git submodule update --init thirdparty/SOEM
cmake -S . -B build-sdk -DEC_GLOVE_CORE_MODE=SDK -DEC_GLOVE_BUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="/path/to/sdk;/path/to/deps"
cmake --build build-sdk -j
```

将示例路径替换为 SDK 安装前缀及已有依赖前缀；其余依赖和 FTXUI 要求同上。也可用 ec_glove_core_DIR 指向 SDK 的 CMake 配置目录。默认资源路径为 SDK 前缀下 share/ec_glove/resources；非标准布局请设置 EC_GLOVE_CORE_RESOURCE_DIR。SDK 模式不构建依赖 Core 内部接口的测试。

使用共享 Core SDK 时，Core 共享库随工具安装；Core 的传递动态依赖仍须与 SDK 匹配并由系统加载器找到（例如 Linux 上的 Pinocchio 库）。安装结果并非自包含运行包。

DEB 发布构建、安装及 SDK 用法见 [打包说明](docs/deb-packaging.md)。
支持 Ubuntu 22.04 / 24.04 的 amd64 / arm64，按发行版和架构分别构建。

Windows 11 x64 使用 ZIP 发布包，解压后可直接运行。网卡选择、Npcap 安装及验收步骤见 [Windows 使用说明](docs/windows.md)。

Linux 源码构建的 SOEM 需要 root，或同时赋予 `CAP_NET_RAW`、`CAP_NET_ADMIN`：

```bash
sudo setcap cap_net_raw,cap_net_admin=ep build/ec-glove-tool
```

## 使用

```bash
# 1. 列出总线上的从站，找到手套（vendor 0xffea / product 0x201）
ec-glove-tool scan eth0

# 2. 实时角度流（! 前缀表示该编码器离线）
ec-glove-tool monitor eth0 --slave 1 --side left --rate 100

# 3. 编码器零点标定（Web，默认端口 8137；网卡和从站可在页面扫描选择）
ec-glove-tool calibrate-encoder
# 也可通过启动参数预选，原命令继续兼容：
# ec-glove-tool calibrate-encoder eth0 --slave 1 --side left

# 4. 姿态标定（Web，默认端口 8138）
ec-glove-tool calibrate-pose
# 可选预选参数：eth0 --slave 1 --side left --output out.yaml
```

**2.2.1** 扩大了 V2 手套的接触补偿范围，提高了手势偏离标定姿势时的指尖接触定位精度。
例如，用弯曲的食指完成标定后，伸直食指与拇指接触时也能获得更充分的补偿。

Core 根据拇指和目标手指共 20 路编码器角度相对接触姿势的均方根误差（RMS）计算残差补偿强度。
误差在 30° 以内时全量补偿，随后平滑衰减，60° 及以上补偿为零。
阈值固定在 Core 中。指尖收拢已禁用，旧标定文件中的收拢开关和角度阈值不再生效。

运行 `ec-glove-tool calibrate-pose --debug-tip-distance` 可在预览下方查看四组指尖距离。

双手 TCP/UDP 数据发送终端：运行 `ec-glove-tool stream`，分别选择左右手的网卡、slave、版本和输出类型（原始角度、临时零位增量、MediaPipe）。\
频率统一为 **1–1000 Hz**，默认 100 Hz；实际频率受采样、MediaPipe 和网络性能限制，同帧各类数据始终使用同一份采样。\
使用增量模式时，开始发送前需要标零，参考值仅本次启动有效，不写入固件或 YAML。详见 [客户端和协议说明](docs/stream-client.md)。

编码器标定和 MediaPipe 手型标定服务都绑定 `0.0.0.0`，接受所有 IPv4 网卡上的连接。\
本机可访问 `http://127.0.0.1:8137`（编码器）和 `http://127.0.0.1:8138`（手型）；\
其他电脑将 `127.0.0.1` 替换为运行工具的服务器 IP。`--port` 可分别修改端口。

### 断开总线与保存标定

工具释放 EtherCAT 总线前会请求所有从站进入 `PRE_OP`，并逐个确认状态。\
这一流程也适用于扫描结束、只读采集、SDK 示例及程序处理 Ctrl+C 时的正常退出。\
如果状态切换失败，工具会报告错误并释放总线。

- **编码器零点**在点击“校准该关节”后由固件应用到 RAM。
  点“断开并保存”后，固件在 `PRE_OP` 下将待保存的零点写入 Flash。
  没有待保存的修改时会跳过写入。网页确认的是总线状态，Flash 写入结果由固件在后续 PDO 通信时回报。
- **姿态标定**页面的“断开总线”保留当前会话进度，可重连继续标定。
  点“保存姿态并退出”才会将本次标定结果写入 YAML。各版本和手侧分别保存。\
  V1 写入 `config/calibration/left.yaml`、`config/calibration/right.yaml`；\
  V2 写入 `config/calibration/v2/left.yaml`、`config/calibration/v2/right.yaml`。\
  `--output` 会覆盖默认保存路径；需要保留两套时，不要给两个版本指定同一个文件。

两个标定服务的 `POST /api/master/disconnect` 均接受空请求体、`{}` 或 `{"persist":true}`。\
旧客户端发送 `{"persist":false}` 时，服务返回 HTTP 400 并保持连接。

# EcGlove SDK 示例

两个最小示例

| 示例 | 演示 |
|---|---|
| `read_angles.cpp` | 连接 EtherCAT 总线、读 50 路关节角(弧度)与通道有效性 |
| `landmarks.cpp` | 关节角 → MediaPipe 21 点(手腕 + 每指 mcp/pip/dip/tip,米) |

## 运行

```bash
sudo setcap cap_net_raw,cap_net_admin=ep build/examples/ec_glove_example_read_angles
sudo setcap cap_net_raw,cap_net_admin=ep build/examples/ec_glove_example_landmarks

./build/examples/ec_glove_example_read_angles eth0 1 left
./build/examples/ec_glove_example_landmarks eth0 1 left
```

从站号用 `ec-glove-tool scan eth0` 查;`!` 前缀的角度表示该编码器通道无效。

### 编码器静态 / 动态检查

```bash
ec-glove-tool check static eth0 --slave 1
ec-glove-tool check dynamic eth0 --slave 1
```

网卡和从站号必填；从站号为 1 基，输出 SPI 0–4、Cs 0–9 为 0 基。
从启动起累计全部 50 个通道的最小值、最大值及跨度（度）。静态检查跨度大于 5°
为红色；动态检查跨度不超过 5° 为红色，其他为绿色。Ctrl+C 停止并列出该模式红色通道。
原始编码器角度连续展开跨零点，不应用模型 offset 或个人标定；目标采样 1000 Hz，
终端刷新 10 Hz，重定向输出每秒一份无颜色快照。采样不保证硬实时，相邻有效采样
默认运动小于半圈。无效采样不计入极值；无数据、离线及曾中断通道单独列出，
断线期间的运动无法还原。命令不会发送编码器校准请求。
