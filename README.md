# UMA_Control

UMA_Control 是 AgileX 机械臂遥操作控制套件：通过 UMA 示教手柄，经 CAN 控制 Piper / Piper X / Piper L / Piper H / Nero 系列机械臂。

- **支持环境**：Ubuntu 22.04（ROS 2 Humble）或 Ubuntu 24.04（ROS 2 Jazzy）
- **适用对象**：首次部署设备、日常使用设备，以及需要按现场调整配置的用户
- **启动原则**：一个终端只运行一条启动命令；启动脚本会按所选型号加载驱动、手柄桥接、IK、可视化（部分型号）和采集控制
- **使用顺序**：接线 → 配 CAN → 选择安装方式与 profile → 运行一条启动命令 → 确认遥操起始姿态 → 操作
- **系统建议**：使用原生 Ubuntu；Windows、macOS 和虚拟机需要额外配置 USB-CAN 与 ROS 环境，不属于本文的快速启动范围

> 不要同时运行 `_cpp.sh` 与 `_python.sh`，也不要在启动脚本之后再手动启动另一套 `ros2 launch`。重复启动可能占用相同 CAN 接口并导致节点互相干扰。
>
> 下面命令假设代码放在 `~/uma`；若目录不同，请相应替换路径。

## 文档导航

| 我想做什么 | 从这里开始 |
| --- | --- |
| 第一次安装和配置环境 | [设备初次环境配置](#initial-setup) |
| 每次开机启动设备 | [每次开机使用](#every-boot) |
| 了解手柄起始姿态和按键 | [遥操起始姿态与按键操作](#handle-controls) |
| 修改机械臂、末端执行器或遥操参数 | [设备配置说明](docs/设备配置说明.md) |
| 编辑安全空间 | [安全空间编辑器使用指南](docs/安全空间编辑器.md) |
| 接入第三方机械臂 | [机械臂适配指南](arm_adaptance_guide.md) |
| 查看版本变化 | [更新日志](CHANGELOG.md) |
| 查找故障处理 | [常见问题 FAQ](#faq) |
| English setup instructions | [English Quick Start](#english-quick-start) |

---

<a id="initial-setup"></a>

## 一、设备初次环境配置（只做一次）

### 1. 安装 Ubuntu 和 ROS 2

| Ubuntu 版本 | ROS 2 版本 |
| --- | --- |
| Ubuntu 22.04 | ROS 2 Humble |
| Ubuntu 24.04 | ROS 2 Jazzy |

按 ROS 官方文档安装 **Desktop 版**：

- Ubuntu 22.04：<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>
- Ubuntu 24.04：<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>

安装完成后确认：

```bash
ls /opt/ros
```

应该能看到 `humble` 或 `jazzy`。

> 如果还没安装 ROS 2，也可以先运行后面的 `build.sh`：它会在检查阶段打印出需要执行的 ROS 2 安装命令，复制执行后再重新运行 `build.sh`。

### 2. 安装 Miniconda

如果电脑上已经有 Conda，可以跳过这一步。

```bash
mkdir -p ~/Downloads
curl -fsSL https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -o ~/Downloads/miniconda.sh
bash ~/Downloads/miniconda.sh -b -p ~/miniconda3
~/miniconda3/bin/conda init bash
```

安装完成后，**关闭当前终端，再重新打开一个终端**，确认：

```bash
conda --version
```

> 如果你的 Conda 安装在 `~/anaconda3` 或其他目录，启动时需要用 `CONDA_BASE` 指定路径，见[常见问题](#faq-conda)。

### 3. 下载代码并构建

先确认 `git` 和 `curl` 已经安装：

```bash
sudo apt update
sudo apt install -y git curl
```

然后下载代码并构建：

```bash
mkdir -p ~/uma/src
cd ~/uma/src
git clone https://github.com/agilexrobotics/UMA_Control.git
git clone https://github.com/agilexrobotics/UMA_SDK.git
cd ~/uma
bash src/UMA_Control/build.sh
```

构建脚本会依次询问两个菜单：

1. **选择构建方式**：直接按回车（完整构建）
2. **选择桥接类型**：直接按回车（C++ 和 Python 都安装）

之后脚本会自动安装依赖、创建 `uma` Conda 环境并编译。过程中需要输入 Ubuntu 密码，这是正常的。

看到下面这行就表示构建成功：

```text
构建与校验通过。
```

> 构建失败时，先看终端最后几行报错，日志在 `~/uma/log/build_*.log`。最常见的原因是 ROS 2 没装好、Conda 路径不对或网络连不上 GitHub。

### 4. 配置 CAN（第一次需要编辑一次）

#### 4.1 固定 USB 口

把每个 USB-CAN 适配器插到**固定的 USB 口**，并贴上标签：

- 左臂 / 右臂
- 左手柄 / 右手柄

以后每次使用都插回同一个口。USB 口一变，`bus-info` 就会变，CAN 配置也要跟着改。

#### 4.2 查看每个适配器的 `bus-info`

一次只插一个 USB-CAN，运行：

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/find_all_can_port.sh
```

终端会打印类似：

```text
接口 can0 插入在 USB 端口 1-5:1.0
```

记下“哪个设备 → 哪个 `bus-info`”。对每个适配器重复一次。

#### 4.3 编辑 `can_config.sh`

```bash
nano ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
```

> `nano` 操作提示：用方向键移动光标，在行首加/删 `#` 可以注释/取消注释；`Ctrl+O` 保存，回车确认，`Ctrl+X` 退出。

文件里有四行，分别对应左臂、左手柄、右臂、右手柄。下面是这四行的含义（**不是让你四行全部保留**）：

```bash
bash "$SCRIPT_DIR/can_activate.sh" left_arm  1000000 "左臂的 bus-info"
bash "$SCRIPT_DIR/can_activate.sh" left_uma  1000000 "左手柄的 bus-info"
bash "$SCRIPT_DIR/can_activate.sh" right_arm 1000000 "右臂的 bus-info"
bash "$SCRIPT_DIR/can_activate.sh" right_uma 1000000 "右手柄的 bus-info"
```

规则：

- **只保留你实际接了的设备**，没接的行前面加 `#` 注释掉。
- 把引号里的内容换成 4.2 记录的 `bus-info`。**每台电脑的 `bus-info` 都不一样，必须换成你自己看到的，不要照抄示例。**

| 接口名 | 连接设备 |
| --- | --- |
| `left_arm` | 左机械臂 |
| `left_uma` | 左手柄 |
| `right_arm` | 右机械臂 |
| `right_uma` | 右手柄 |

例如只有**右侧单臂**，文件应该类似：

```bash
#bash "$SCRIPT_DIR/can_activate.sh" left_arm  1000000 "1-2.1:1.0"
#bash "$SCRIPT_DIR/can_activate.sh" left_uma  1000000 "1-4:1.0"
bash "$SCRIPT_DIR/can_activate.sh" right_arm 1000000 "1-5:1.0"
bash "$SCRIPT_DIR/can_activate.sh" right_uma 1000000 "1-4:1.0"
```

例如**左侧单臂**，就把左边两行取消注释，右边两行注释掉，并填入自己的 `bus-info`。

例如**双臂**，四行都保留，填入四个 `bus-info`。

#### 4.4 启用 CAN

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
```

需要输入 Ubuntu 密码。脚本会把 CAN 接口重命名为 `left_arm`、`left_uma`、`right_arm`、`right_uma`，并设置 1 Mbps。

确认结果：

```bash
ip -details link show type can
```

你应该能看到你启用的那些接口名，状态是 `UP`，并且 `bitrate 1000000`。

> **以后每次重启电脑、重新插拔 USB-CAN，都要重新运行一次 `can_config.sh`。** 如果 USB 口没有变，`can_config.sh` 的内容不需要再改。

### 5. 核对机械臂安装方式和末端执行器

启动前先确认实物安装方式与默认 profile 相符。示例 profile 的默认设置如下；如果设备安装方向或末端执行器不同，请复制 profile 后按现场配置修改，不要只靠 `side:=left/right` 改安装方向。

| 设备 | 示例 profile | 默认安装方式 | 示例末端执行器 |
| --- | --- | --- | --- |
| Piper / Piper X / Piper L / Piper H | 对应型号的 `*_profile.yaml` | 正装（`horizontal`） | AGX 夹爪 |
| Nero 单臂 | `nero_herizontal.yaml` | 正装（`horizontal`） | AGX 夹爪 |
| Nero 双臂 | `nero_profile.yaml` | 左右侧装（`left` / `right`） | AGX 夹爪 |

profile 中的 `robot.installation_pos` 表示安装方向，`robot.effector_type` 表示末端执行器类型。当前示例支持值及修改说明见[设备配置说明](docs/设备配置说明.md)；第三方型号或更完整的字段说明见[机械臂适配指南](arm_adaptance_guide.md)。

---

<a id="every-boot"></a>

## 二、每次开机使用（3 步）

```text
1. 接线：机械臂、手柄、USB-CAN 都插好，机械臂上电。
2. 配 CAN：运行 can_config.sh。
3. 启动：按设备型号和安装方式选一条命令，只运行这一条。
```

### 1. 配 CAN

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
```

### 启动环境和后端

启动脚本会自动加载 Conda 环境、ROS 和工作区，通常不需要手动 `conda activate` 或 `source`。默认 Conda 环境名为 `uma`，默认路径为 `~/miniconda3`；安装位置或环境名不同，可在启动命令前设置 `CONDA_BASE` / `CONDA_ENV`，示例见文末[常见问题](#faq-conda)。

启动脚本表默认使用 C++ 桥接。若构建时只安装了 Python 桥接，把命令中的 `_cpp.sh` 换成 `_python.sh`；Piper X 双臂目前只有 C++ 启动脚本。两种后端都使用 `uma` 环境，每次只能运行一个启动脚本。

<a id="launch-script-selection"></a>

### 启动脚本选择

| 设备与默认安装方式 | 默认 profile / 示例末端 | 只运行这一条命令 |
| --- | --- | --- |
| Piper 单臂（右侧，正装） | `piper_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh` |
| Piper X 单臂（右侧，正装） | `piper_x_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_x_cpp.sh` |
| Piper L 单臂（右侧，正装） | `piper_l_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_l_cpp.sh` |
| Piper H 单臂（右侧，正装） | `piper_h_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_h_cpp.sh` |
| Piper X 双臂（正装） | `piper_x_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_x_cpp.sh` |
| Piper L 双臂（正装） | `piper_l_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_l_cpp.sh` |
| Piper H 双臂（正装） | `piper_h_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_h_cpp.sh` |
| Nero 单臂（右侧，正装） | `nero_herizontal.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh` |
| Nero 双臂（侧装） | `nero_profile.yaml` / AGX 夹爪 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_nero_cpp.sh` |

表中 profile 是仓库内示例配置。若实际安装或末端执行器不同，应先核对并修改 profile；`side` 只决定走左侧还是右侧通道，不代表正装或侧装。正装 Nero 双臂没有单独的启动脚本；该配置不属于普通客户快速启动范围，可联系技术支持确认适用方案。

### 常用启动参数

启动脚本后可附加 `key:=value` 参数。常用项如下；双臂或 Nero 启动入口的端口参数可能不同，改动前请先核对对应 profile 和启动入口。

| 参数 | 常见默认值 | 用途 |
| --- | --- | --- |
| `backend` | `cpp` | 手柄桥接后端；通常通过选择 `_cpp.sh` / `_python.sh` 脚本决定 |
| `profile_path` | 表中对应示例 profile | 指定自定义 YAML profile |
| `side` | `right` | 单臂左右路由，不表示机械臂安装方向 |
| `arm_port` / `port_name` | `right_arm` / `right_uma` | Piper 单臂的机械臂 / 手柄 CAN 接口 |
| `start_arm` | `true` | 是否启动仓库提供的示例机械臂驱动 |
| `start_rviz` | `true` | 是否启动 Piper 单臂 RViz |

使用自定义 profile 的示例：

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh \
  profile_path:=/absolute/path/my_profile.yaml
```

无图形界面启动 Piper 单臂：

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh start_rviz:=false
```

单臂默认启动右侧。Piper / Piper X / Piper L / Piper H 单臂切换到左侧时：

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh \
  arm_port:=left_arm port_name:=left_uma
```

把脚本名换成对应型号，并确认 `can_config.sh` 已启用 `left_arm` 和 `left_uma`。Nero 单臂左侧启动示例：

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh
```

启动后不要关闭终端。停止时按 `Ctrl+C`，等程序完全退出后再关闭机械臂电源；运行期间不要拔插 USB-CAN，也不要另开终端重复启动。

### 3. 确认启动成功

- 启动终端没有红色报错，最后停在节点运行的日志。
- Piper 单臂会弹出 RViz 窗口；Nero 和双臂示例默认可能不弹出 RViz，这不代表失败。

新开一个终端，检查手柄数据（这个终端只用来检查，不要再运行启动脚本；按 Ubuntu 版本二选一）：

```bash
source /opt/ros/humble/setup.bash    # Ubuntu 22.04
# source /opt/ros/jazzy/setup.bash   # Ubuntu 24.04
source ~/uma/install/setup.bash
ros2 topic hz /right_handle_pose
```

如果有持续的输出频率，说明手柄数据正常。左侧把 `right` 换成 `left`。

如果没有数据，先不要操作机械臂，按[常见问题](#faq-can)检查 CAN。

### 启动前检查清单

- [ ] 构建时看到了 `构建与校验通过。`
- [ ] `can_config.sh` 已运行，`ip -details link show type can` 能看到接口且是 `UP` / `1000000`。
- [ ] 只运行了**一条**启动命令，没有同时开多个终端启动。
- [ ] 手柄处于对应安装方式要求的遥操起始姿态，机械臂运动路径无障碍。

---

### 常用 ROS 话题

启动后可用下表查看遥操数据和状态；单臂默认使用右侧话题，双臂分别使用 `left` / `right`。

| 话题 | 类型 | 含义 |
| --- | --- | --- |
| `/left_handle_pose`、`/right_handle_pose` | `geometry_msgs/msg/PoseStamped` | 左/右手柄末端位姿 |
| `/feedback/joint_states_left`、`/feedback/joint_states_right` | `sensor_msgs/msg/JointState` | 机械臂实时关节反馈 |
| `/control/joint_states_left_raw`、`/control/joint_states_right_raw` | `sensor_msgs/msg/JointState` | IK 生成的原始关节目标 |
| `/control/move_js_left`、`/control/move_js_right` | `sensor_msgs/msg/JointState` | 发给机械臂驱动的目标关节状态 |
| `/left_teleop_enable`、`/right_teleop_enable` | `std_msgs/msg/Bool` | 对应侧遥操是否开启 |

<a id="handle-controls"></a>

## 三、遥操起始姿态与按键操作

在遥操开始前，先确认机械臂周围无人、无障碍，现场安全空间配置与实际安装相符。第一次操作应从小幅移动开始，确认方向正确后再继续。Piper 单臂示例的默认速度可能较高，初次测试尤其要控制在小幅、低风险动作范围内。

### 遥操起始姿态

“遥操起始姿态”是每次开启遥操时用于建立本次手柄—机械臂映射的手柄姿态；它**不是**机械臂回零目标。开启遥操时机械臂以当时的实时关节反馈为起点，不会自动移动到 profile 的回零位置。

- **正装**（Piper 全系、Nero 正装）：初次配置时按上图放平手柄并朝向机械臂前方；每次双击开启前，将手柄保持大致水平并朝向本次希望的操作前方。方向在开启时确定，开启后手柄底座不要移动。
- **Nero 侧装**：按设备安装说明中的手柄参考姿态放置，并确认 profile 的 `robot.installation_pos` 对应实际左/右侧装方向。
- **机械臂回零目标**：由 profile 的 `robot.arm_home_state` 设置。遥操关闭时长按内侧键会让机械臂向该目标移动；这不是开启遥操所需的手柄姿态。回零会产生机械臂运动，操作前清空运动路径。

不要在遥操开启时重置 IMU。正装时，若手柄前向接近竖直，系统可能拒绝开启；放平并确认实时手柄与关节数据有效后重试。

### 按键、动作与反馈

| 控件 | 触发动作 | 生效条件 | 动作 / 反馈 |
| --- | --- | --- | --- |
| 内侧键：左手柄 K2 / 右手柄 K1 | 双击 | 手柄位姿和机械臂反馈有效；手柄符合安装姿态要求 | 切换对应侧遥操；开启时一次短振提示，关闭时两次短振提示,摇操关闭失败时三次振动提示，此时机械臂仍处于摇操状态 |
| 内侧键：左手柄 K2 / 右手柄 K1 | 长按 | 遥操已关闭，且机械臂反馈有效 | 手柄震动期间，机械臂向 profile 的 `arm_home_state` 平滑移动；先确认路径无障碍 |
| 外侧键：左手柄 K1 / 右手柄 K2 | 双击 | 启动了采集控制；实际采集还需接入 Web 采集端 | 切换全局采集请求；实际采集状态以采集端为准 |
| 扳机 | 按下 / 松开 | profile 和驱动配置了兼容的夹爪 | 控制夹爪开合；具体映射取决于设备配置 |

---

<a id="configuration"></a>

## 四、配置、编辑器与适配

这里的 profile、启动参数和机械臂适配接口面向需要按现场设备调整配置的用户。建议先复制示例 profile，再修改副本。

- [设备配置说明](docs/设备配置说明.md)：正装 / 侧装、Nero 末端执行器、遥操参数和回零目标的说明。
- [安全空间编辑器使用指南](docs/安全空间编辑器.md)：安全空间概念、RViz 编辑器启动和保存方法。
- [机械臂适配指南](arm_adaptance_guide.md)：第三方机械臂接入、完整 YAML 字段、驱动和接口说明。
- [更新日志](CHANGELOG.md)：查看版本变更。

<a id="english-quick-start"></a>

## English Quick Start

UMA_Control lets a UMA teaching handle teleoperate AgileX Piper / Piper X / Piper L / Piper H / Nero arms over CAN.

> ⚠️ **Run only ONE start command at a time.** The start scripts already launch the arm driver, handle bridge, IK, RViz (when applicable) and recording control. Do not run the `_cpp.sh` and `_python.sh` scripts together, and do not run a manual `ros2 launch` after a start script. Starting twice will occupy the same CAN interface and the teleoperation will not work.

### First-time setup (once)

1. Install Ubuntu 22.04 + ROS 2 Humble, or Ubuntu 24.04 + ROS 2 Jazzy (Desktop). See the official ROS 2 installation docs: <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html> (Humble) or <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> (Jazzy).
2. Install Miniconda:

   ```bash
   mkdir -p ~/Downloads
   curl -fsSL https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -o ~/Downloads/miniconda.sh
   bash ~/Downloads/miniconda.sh -b -p ~/miniconda3
   ~/miniconda3/bin/conda init bash
   ```

   Close and reopen the terminal afterwards.

3. Clone and build (install `git` and `curl` first if they are missing):

   ```bash
   mkdir -p ~/uma/src
   cd ~/uma/src
   git clone https://github.com/agilexrobotics/UMA_Control.git
   git clone https://github.com/agilexrobotics/UMA_SDK.git
   cd ~/uma
   bash src/UMA_Control/build.sh
   ```

   Press Enter twice at the prompts (full build, both bridges). Wait for `构建与校验通过`.

4. Configure CAN:

   ```bash
   bash ~/uma/src/UMA_Control/uma_bringup/scripts/find_all_can_port.sh
   ```

   Plug in one USB-CAN adapter at a time and record its `bus-info`. Then edit:

   ```bash
   nano ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
   ```

   Keep only the lines for connected devices and replace each `bus-info` with the recorded value. For example, for a right-side single arm:

   ```bash
   bash "$SCRIPT_DIR/can_activate.sh" right_arm 1000000 "1-5:1.0"
   bash "$SCRIPT_DIR/can_activate.sh" right_uma 1000000 "1-4:1.0"
   ```

   `left_arm` / `left_uma` are the left arm / handle; `right_arm` / `right_uma` are the right arm / handle. Comment out unused lines with `#`. Then run:

   ```bash
   bash ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
   ip -details link show type can
   ```

   The interfaces should be `UP` at `bitrate 1000000`. Re-run `can_config.sh` after every reboot or USB re-plug.

### Every boot (3 steps)

1. Connect the arm(s), handle(s) and USB-CAN adapters to the same USB ports.
2. Run `bash ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh`.
3. Run **one** command from the table below.

The scripts automatically load Conda, ROS and the workspace. The default bridge is C++; if you built only the Python bridge, replace `_cpp.sh` with `_python.sh` (dual Piper X currently has only a C++ script). If Conda is installed outside `~/miniconda3` or the environment has a different name, set `CONDA_BASE` or `CONDA_ENV`; see the [FAQ](#faq).

| Device / default mounting | Default profile / end effector | Run only this command |
| --- | --- | --- |
| Piper single arm (right, upright) | `piper_profile.yaml` / AGX gripper | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh` |
| Piper X single arm (right, upright) | `piper_x_profile.yaml` / AGX gripper | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_x_cpp.sh` |
| Piper L single arm (right, upright) | `piper_l_profile.yaml` / AGX gripper | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_l_cpp.sh` |
| Piper H single arm (right, upright) | `piper_h_profile.yaml` / AGX gripper | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_h_cpp.sh` |
| Piper X dual arm (upright) | `piper_x_profile.yaml` / AGX grippers | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_x_cpp.sh` |
| Piper L dual arm (upright) | `piper_l_profile.yaml` / AGX grippers | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_l_cpp.sh` |
| Piper H dual arm (upright) | `piper_h_profile.yaml` / AGX grippers | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_h_cpp.sh` |
| Nero single arm (right, upright) | `nero_herizontal.yaml` / AGX gripper | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh` |
| Nero dual arm (side-mounted) | `nero_profile.yaml` / AGX grippers | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_nero_cpp.sh` |

For the left side of a Piper / Piper X / Piper L / Piper H single arm, use the matching model script and add the left port arguments:

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh \
  arm_port:=left_arm port_name:=left_uma
```

Replace `start_single_piper_cpp.sh` with the script for your model (`start_single_piper_x_cpp.sh`, `start_single_piper_l_cpp.sh`, or `start_single_piper_h_cpp.sh`).

For the left side of a Nero single arm:

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh
```

The left-side `left_arm` and `left_uma` lines must be enabled in `can_config.sh`.

If you built only the Python bridge, replace `_cpp.sh` with `_python.sh` (dual Piper X currently has only a cpp script).

Keep the start terminal open. Press `Ctrl+C` to stop.

### Handle controls

The **teleoperation start pose** is the handle pose used to establish the mapping each time teleoperation is enabled. It is not the arm's configured home target. On upright setups, hold the handle level and point it toward the intended forward direction; for side-mounted Nero, follow the mounting instructions for the handle mounting pose. Long-pressing the inner key while teleoperation is off moves the arm toward the profile's `arm_home_state`.

| Control | Trigger | Condition | Action / feedback |
| --- | --- | --- | --- |
| Inner key: left handle K2 / right handle K1 | Double-click | Valid handle pose and arm feedback | Toggles teleoperation; one short vibration when enabling, two when disabling,three when disabling with fault |
| Inner key: left handle K2 / right handle K1 | Long-press | Teleoperation is off | Moves the arm toward `arm_home_state`; clear its path first |
| Outer key: left handle K1 / right handle K2 | Double-click | Recording control is running; actual capture needs a connected web collector | Toggles the shared recording request |
| Trigger | Press / release | A compatible gripper is configured | Controls the configured gripper |

Keep the handle base still during teleoperation. Never reset the IMU while teleoperation is active. Start with small motions and keep the workspace clear; Piper single-arm demo speed may be high by default.

### Configuration and help

For profile settings and third-party arm integration, see the [arm adaptation guide](arm_adaptance_guide.md). For common issues, see the [FAQ at the end of this document](#faq).
<a id="faq"></a>

## 常见问题 FAQ

<a id="faq-conda"></a>

### 找不到 Conda

启动脚本提示：

```text
找不到 Conda: /home/xxx/miniconda3
```

说明 Conda 不在默认的 `~/miniconda3`。在启动命令前加上实际路径，例如：

```bash
CONDA_BASE="$HOME/anaconda3" bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh
```

`CONDA_BASE` 要填**包含 `etc/profile.d/conda.sh` 的目录**。想长期生效，可以把下面这行加到 `~/.bashrc`：

```bash
export CONDA_BASE="$HOME/anaconda3"
```

然后执行 `source ~/.bashrc`。

如果 Conda 环境名称不是 `uma`，再加一个变量：

```bash
CONDA_BASE="$HOME/anaconda3" CONDA_ENV="你的环境名" bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh
```

<a id="faq-workspace"></a>

### 找不到工作区环境

说明 `~/uma/install/setup.bash` 不存在，通常是构建没有成功。先重新运行：

```bash
cd ~/uma
bash src/UMA_Control/build.sh
```

### 提示“检测到已运行的 AGX 机械臂驱动，拒绝重复启动”

说明已经有一个启动会话在运行。**不要开第二个终端继续启动。**

- 回到原来的启动终端，按 `Ctrl+C` 停止。
- 如果找不到原来的终端，先重启电脑；仍无法启动时，请联系技术支持清理残留的 `agx_arm_ctrl` 进程。
- 不要把 `_cpp.sh` 和 `_python.sh` 同时运行，也不要在启动脚本之后再手动 `ros2 launch`。

<a id="faq-can"></a>

### CAN 没有数据

按顺序检查：

1. `can_config.sh` 里填的 `bus-info` 是否和当前 USB 口一致。
2. 重新运行 `find_all_can_port.sh`，确认每个适配器的 `bus-info`。
3. 重新运行 `can_config.sh`。
4. 运行 `ip -details link show type can`，确认接口状态是 `UP`、`bitrate 1000000`。
5. 如果完全看不到 `can` 接口，先检查 USB-CAN 是否插好，并用 `lsusb` 确认系统识别到了设备。
6. 确认没有另一个启动脚本正在占用同一个 CAN 口。

<a id="faq-inner-key"></a>

### 双击内侧键没反应

按顺序检查：

1. 启动终端是否还在运行。
2. 手柄数据是否有频率：`ros2 topic hz /right_handle_pose`（左侧用 `left`）。
3. 正装时，手柄是否已经放平，并且前端朝向机械臂正前方；侧装时，手柄是否处于对应安装方式要求的遥操起始姿态。
4. 左侧是否使用了 `left_arm` / `left_uma`，并且 `can_config.sh` 启用了左侧两行。
5. 机械臂是否上电，关节反馈是否正常：
   ```bash
   ros2 topic echo /feedback/joint_states_right --once
   ```
   （运行前先按上面的方法 source ROS 和工作区；左侧把 `right` 换成 `left`。）

<a id="faq-no-motion"></a>

### 遥操已开启，但机械臂不动

检查：

- 机械臂是否已使能，现场安全回路是否处于正常状态。
- `/control/move_js_right` 是否有目标：
  ```bash
  ros2 topic echo /control/move_js_right --once
  ```
- 机械臂是否在安全空间限制内。
- 不要重复启动程序，重复启动会清掉正在运行的节点。

### 方向不对（上下或左右反了）

先确认三件事：

1. `side` 选的是左臂还是右臂。
2. profile 里的 `installation_pos` 是否和实际安装一致（正装是 `horizontal`）。
3. 启动命令和 CAN 接口是否对应（左臂是否用了 `left_arm` / `left_uma`）。

确认无误后仍需要调整方向，参考 [机械臂适配指南](arm_adaptance_guide.md) 里的 `translation_axis_sign` / `rotation_axis_sign`，不要直接改代码。

### 构建失败

先看终端最后几行和日志：

```bash
ls -t ~/uma/log/build_*.log | head -1
```

最常见的原因：

- ROS 2 没有安装，或版本和 Ubuntu 不匹配。
- Conda 路径找不到。
- 网络连不上 GitHub，`pyAgxArm` 或依赖安装失败。
- 从 Ubuntu 22.04 升级到 24.04 后，旧的 `uma` 环境还是 Python 3.10。此时用新的环境名完整构建：
  ```bash
  CONDA_ENV=uma_jazzy bash ~/uma/src/UMA_Control/build.sh
  ```
  之后启动时也要带上 `CONDA_ENV=uma_jazzy`。

---


### Quick troubleshooting (English)

- **Conda not found**: set `CONDA_BASE` to the directory containing `etc/profile.d/conda.sh`, for example `CONDA_BASE="$HOME/anaconda3" bash ...`.
- **Workspace environment not found**: rebuild from `~/uma` with `bash src/UMA_Control/build.sh`.
- **A driver is already running**: stop the original session with `Ctrl+C`; do not start another launch session.
- **No CAN data**: check `bus-info`, rerun `can_config.sh`, and verify the interfaces with `ip -details link show type can`.
- **Inner key does nothing**: check that the start terminal is still running, the correct handle pose topic has data, the handle matches the mounting setup, and the selected CAN ports are correct.
