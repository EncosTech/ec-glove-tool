# DEB 发布与 SDK

同一工具提交及其固定的 core/SOEM 子模块生成两份包：

| 包 | 内容 | 动态依赖 |
|---|---|---|
| `libecglovecore` | `libec_glove_core.so.2`、公共 C++17 头文件、CMake config、V1/V2 双手模型和默认标定 | 系统库 |
| `ec-glove-tool` | CLI/Web、两个示例程序、SOEM 适配器及 SOEM 静态 SDK、示例源码 | 同一发布系列的 core 包及系统库 |

两个 DEB 包的发布版本均为 `2.0.0`。tool 要求 `libecglovecore >= 2.0.0, < 2.1.0`。
Core SDK 版本为 `2.0.0`，动态库的 SONAME 为 `libec_glove_core.so.2`。
请配套安装两个包。依赖 `libec_glove_core.so.1` 的应用需要使用新版 SDK 重新链接。
SDK 不包含 SOEM；客户可以自行实现 `ec_glove::PdoDevice` 接入其他 EtherCAT 主站。
使用随 tool 提供的 SOEM 适配器时，遵守随包附带的 SOEM 许可证。

## 构建

支持 **Ubuntu 22.04 jammy、24.04 noble × amd64、arm64**；在目标发行版及架构上原生构建。
拉取子模块前，请确认 GitHub 账号具有 [Core SDK](https://github.com/EncosTech/lib-ec-glove-core) 的读取权限。
构建机需安装：

```bash
sudo apt-get install build-essential cmake python3 ca-certificates dpkg-dev pkg-config libgtest-dev
git submodule update --init --recursive
python3 scripts/setup-ci-cmake.py
export PATH="$PWD/out/ci-cmake/install/cmake/data/bin:$PATH"
python3 scripts/build-deb.py --jobs 2
```

完整工具构建要求 CMake ≥ 3.28（当前 SOEM 的最低要求），Ubuntu 22.04 自带的 3.22 不满足。
`setup-ci-cmake.py` 使用 `packaging/ci-cmake.lock.json` 中固定的 CMake 3.28.4 amd64/arm64
PyPI wheel，校验 SHA256 后解包到工作目录，直接使用其中的原生 cmake/ctest/cpack，
不依赖 pip，也不修改系统软件。
已有下载缓存时同样支持 `--offline`。该工具链只用于构建，不进入两份 deb 的运行时依赖。

脚本构建固定版本的静态 PIC 依赖、编译、运行测试、生成两份 deb，然后检查 ELF 和独立 SDK 消费程序。
首次下载需要网络；已有源码缓存时可加 `--offline`。
默认目录：`out/deps`（源码、日志和依赖前缀）、`out/release`（构建）、`out/packages`（两份 deb）。
可用 `--work /path/to/work` 指定独立输出目录；切换架构、发行版或编译器时使用新的工作目录。
两个子模块的提交均由当前工具版本固定。

例如 noble amd64 输出：

```text
libecglovecore_2.0.0_amd64_noble.deb
ec-glove-tool_2.0.0_amd64_noble.deb
```

依赖版本、下载地址和 SHA256 由 `packaging/deps.lock.json` 固定。
Pinocchio 4.1.0、URDFDOM 4.0.1 写死了 SHARED，构建脚本对固定源码实施局部静态补丁；
URDFDOM 配置额外补齐静态传递依赖。Boost 仅编译 filesystem/serialization。
禁用 Pinocchio 的碰撞、Python、CasADi、自动微分、代码生成、OpenMP 等可选组件。
core 通过导出白名单隐藏第三方模板和内部实现，客户不需安装 Pinocchio/Eigen/yaml-cpp 开发包。
终端数据客户端使用固定版本 FTXUI 7.0.3，静态链接进 tool，其许可证归入 tool 的文档目录。
运行 `ec-glove-tool stream` 可发送双手 TCP/UDP 数据，频率 1–1000 Hz；详见 `stream-client.md`。
默认源码开发构建仍使用原来的依赖查找方式；发布模式由 `EC_GLOVE_PACKAGE_BUILD=ON` 单独开启。

## 安装与免 sudo

下载与本机 Ubuntu 版本、CPU 架构匹配的两份包，然后执行：

```bash
sudo apt install ./libecglovecore_2.0.0_amd64_noble.deb ./ec-glove-tool_2.0.0_amd64_noble.deb
```

tool 的 `postinst` 将 `/usr/bin/ec-glove-tool` 设置为
`root:root 0755`，并设置 **`cap_net_raw,cap_net_admin=ep`**。
SOEM 使用原始套接字并修改网卡标志，需要这两项权限。
安装不创建用户组、不修改用户成员关系，所有本机用户安装后即可直接运行，无需注销或重新登录：

```bash
ec-glove-tool calibrate-encoder
ec-glove-tool calibrate-pose
```

安装不自动启动主站或 HTTP 服务。启动后仍在页面选择版本、左右手、Interface 和 Slave。
Web 服务沿用 `0.0.0.0:8137/8138`。免 sudo 权限只授予 tool，SDK 库、示例和客户应用都不自动授权。
示例实时访问硬件可明确使用 `sudo`，或由管理员单独设置同样的 capability。

可检查安装结果：

```bash
getcap /usr/bin/ec-glove-tool
stat -c '%U:%G %a' /usr/bin/ec-glove-tool
```

升级会重新设置 tool 权限。若文件系统不支持 file capability，包仍完成安装并打印修复提示：

```bash
sudo setcap cap_net_raw,cap_net_admin=ep /usr/bin/ec-glove-tool
```

## 模型、默认值与个人标定

| 内容 | DEB 安装路径 |
|---|---|
| 模型、网格、默认标定、Web 资源 | `/usr/share/ec_glove/resources` |
| V2 版本级 offset（度） | `/etc/ec-glove/calibration/v2.yaml` |
| V1 个人标定 | `~/.config/ec-glove/calibration/<side>.yaml` |
| V2 个人标定 | `~/.config/ec-glove/calibration/v2/<side>.yaml` |

`/etc` 下的 V2 YAML 是 dpkg conffile，可直接微调，重启工具后读取，无需编译。
dpkg 升级按 conffile 规则保留管理员修改。包不携带个人标定文件；升级、remove 和 purge 都保留
用户目录中的个人结果。设置绝对路径 `XDG_CONFIG_HOME` 时，个人目录改为
`$XDG_CONFIG_HOME/ec-glove`。每个用户独立保存，通过临时文件和原子替换写入。
V1/V2 个人文件仍分开，V2 默认 offset 与个人 `pose_offsets` 的合成规则保持不变。

升级保留旧 `/var/lib/ec-glove` 数据；当当前用户尚无对应个人文件时，只读加载旧目录中
同版本、同手侧的标定作为起点，保存时写入当前用户目录。显式 `EC_GLOVE_CONFIG_DIR`
覆盖不使用此回退。旧版本已创建的 `ecglove` 组保留，新版本不再使用该组，也不修改其成员。

环境变量 `EC_GLOVE_RESOURCE_DIR`、`EC_GLOVE_CONFIG_DIR` 继续支持独立资源和个人数据根目录。
显式指定资源根目录时，V2 默认值也从该资源目录读取。`--output` 可指定个人导出路径。
源码开发构建继续读取构建目录中的资源，默认保存到项目 `config/`；原 README 中的相对路径说明适用于该模式。

## 客户侧 CMake

只需 core 的应用：

```cmake
cmake_minimum_required(VERSION 3.16)
project(glove_app LANGUAGES CXX)
find_package(ec_glove_core CONFIG REQUIRED)
add_executable(glove_app main.cpp)
target_link_libraries(glove_app PRIVATE ec_glove_core::ec_glove_core)
```

公共 `ec_glove/resources.h` 提供版本和手侧对应的模型/初始 YAML，
`PoseDetector` 接收 50 通道弧度与有效性，输出 21 个 MediaPipe xyz 点（米）。
V2 的完整骨架输出需要先完成对应版本、手侧的姿态标定。

使用 tool 提供的静态 SOEM 适配器时额外：

```cmake
find_package(ec_glove_soem CONFIG REQUIRED)
target_link_libraries(glove_app PRIVATE ec_glove_soem::adapter)
```

可独立编译安装包中的示例：

```bash
cmake -S /usr/share/doc/ec-glove-tool/examples -B examples-build
cmake --build examples-build -j2
./examples-build/ec_glove_example_read_angles --help
./examples-build/ec_glove_example_landmarks --help
```

包中预编译的示例命令：

```bash
sudo ec-glove-demo-read-angles --interface eth0 --slave 1 --side right --glove-type v2 --frames 100
sudo ec-glove-demo-landmarks --interface eth0 --slave 1 --side right --glove-type v2
```

角度示例输出 PDO 原始弧度和有效性；MediaPipe 示例通过 core 加载对应版本与个人标定，
再输出 21 点和通道有效性。两个示例结束时均调用 `master.Stop()`，
请求所有从站进入 `PRE_OP` 后释放总线。固件仅在有待保存的编码器零点时写入 Flash。
使用旧版 `Stop(false)` 的应用请改用无参数的 `Stop()` 并重新编译。

## 验证安装包

`tests/check_packages.py out/packages` 解包两份 deb，并验证：

- core 不携带 SOEM、个人标定或第三方动态依赖。
- tool/示例只动态链接 core 和系统库，安装后无构建目录 RPATH。
- core 导出只有公共 SDK，不暴露内部 Impl 或第三方类型。
- 仅 core 解包时可独立编译运行消费程序，覆盖 V1/V2 双手及标定 API。
- tool 的静态适配器可供安装后的示例独立编译。
- V2 各手 50 个活动关节唯一，所有引用网格存在。

`ctest` 包含离线 HTTP/UI、运动学回归和 maintainer 脚本模拟测试。

如需验证安装、升级、卸载时的标定文件保留情况，以及普通用户能否启动离线界面，
可在一次性 Docker 容器中运行以下测试。容器需要 `NET_ADMIN` 权限才能运行已授权的工具。

```bash
docker run --rm --cap-add NET_ADMIN \
  -v "$PWD:/src:ro" -v "$PWD/out/packages:/packages:ro" \
  ubuntu:24.04 bash /src/scripts/test-deb-install.sh
```
