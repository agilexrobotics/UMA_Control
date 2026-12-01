# UMA_Control

UMA_Control 是 AgileX 机械臂的遥操作控制套件：用 UMA 示教手柄，通过 CAN 控制 Piper / Piper X / Piper L / Piper H / Nero 系列机械臂。

- 支持系统：Ubuntu 22.04（ROS 2 Humble）或 Ubuntu 24.04（ROS 2 Jazzy）
- 适用对象：第一次拿到设备、希望照着命令直接跑起来的客户
- 使用方式：**一个终端、一条启动命令**。启动脚本已经包含机械臂驱动、手柄桥接、IK、RViz（部分型号）和采集控制，**不要重复启动**。
- 建议使用原生 Ubuntu。Windows、macOS 和虚拟机需要额外处理 USB-CAN 和 ROS 环境，不在本 README 的支持范围内。

> ⚠️ **先记住这一条**
>
> 每次只运行一条启动命令。不要同时运行两个启动脚本（例如 `_cpp.sh` 和 `_python.sh`），也不要在启动脚本之后再手动 `ros2 launch`。重复启动会占用同一个 CAN 口，导致程序互相干扰、遥操没有反应。

> 下面的命令都假设代码放在 `~/uma`。如果你放在其他目录，把命令里的 `~/uma` 换成实际路径。

**使用流程：** 接线 → 配 CAN → 运行一条启动命令 → 手柄摆好零位 → 双击内侧键 → 操作

---

## 目录

- [一、第一次使用（只做一次）](#一第一次使用只做一次)
- [二、每次开机使用（3 步）](#二每次开机使用3-步)
- [三、手柄操作](#三手柄操作)
- [四、常见问题](#四常见问题)
- [五、进阶配置（技术人员）](#五进阶配置技术人员)
- [English Quick Start](#english-quick-start)

---

## 一、第一次使用（只做一次）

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

> 如果你的 Conda 安装在 `~/anaconda3` 或其他目录，启动时需要用 `CONDA_BASE` 指定路径，见[常见问题](#找不到-conda)。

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

---

## 二、每次开机使用（3 步）

```text
1. 接线：机械臂、手柄、USB-CAN 都插好，机械臂上电。
2. 配 CAN：运行 can_config.sh。
3. 启动：从下面的表里选一条命令，只运行这一条。
```

### 1. 配 CAN

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/can_config.sh
```

### 2. 启动（按你的机械臂型号选一条）

启动脚本会自动激活 `uma` Conda 环境、加载 ROS 和工作区，**不需要你再手动 `source` 或 `conda activate`**。

| 你的设备 | 只运行这一条命令 |
| --- | --- |
| Piper 单臂（右侧） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh` |
| Piper X 单臂（右侧） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_x_cpp.sh` |
| Piper L 单臂（右侧） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_l_cpp.sh` |
| Piper H 单臂（右侧） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_h_cpp.sh` |
| Piper X 双臂 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_x_cpp.sh` |
| Piper L 双臂 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_l_cpp.sh` |
| Piper H 双臂 | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_h_cpp.sh` |
| Nero 单臂（正装，右侧） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh` |
| Nero 双臂（侧装） | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_nero_cpp.sh` |

> 如果你在构建时只安装了 Python 桥接，把命令里的 `_cpp.sh` 换成 `_python.sh`（Piper X 双臂目前只有 `_cpp.sh`，需要安装 C++ 桥接）。**不要两个都运行。**

**单臂默认启动右侧，双臂默认启动两侧。** 单臂需要左侧时：

Piper / Piper X / Piper L / Piper H 单臂：

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh \
  arm_port:=left_arm port_name:=left_uma
```

把 `start_single_piper_cpp.sh` 换成你对应的型号脚本即可。

Nero 单臂：

```bash
SIDE=left bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh
```

> 左侧使用时，`can_config.sh` 里必须启用 `left_arm` 和 `left_uma` 两行。

**启动后终端不要关。** 需要停止时，先在终端里按 `Ctrl+C`，等程序完全退出后再关闭机械臂电源。启动运行期间不要拔插 USB-CAN。需要重启程序时，也是先 `Ctrl+C` 等它退出，再运行同一条启动命令；不要直接开第二个终端启动。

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

如果没有数据，先不要操作机械臂，按[常见问题](#can-没有数据)检查 CAN。

### 启动前检查清单

- [ ] 构建时看到了 `构建与校验通过。`
- [ ] `can_config.sh` 已运行，`ip -details link show type can` 能看到接口且是 `UP` / `1000000`。
- [ ] 只运行了**一条**启动命令，没有同时开多个终端启动。
- [ ] 手柄已摆好零位，机械臂周围没有障碍物。

---

## 三、手柄操作

**第一次操作前，确认机械臂周围无人、无障碍，手放在急停按钮上；并确认 profile 的安全空间已按现场标定（见[安全空间编辑器](#安全空间编辑器)）。**

操作顺序：

1. **把手柄放到规定的零位。**
   - 正装（Piper 全系、Nero 单臂）：手柄放平，前端朝向机械臂正前方。
   - 侧装（Nero 双臂）：按设备说明的零位放置手柄。
2. **双击内侧键**：开启遥操。
3. 移动手柄，机械臂跟随；扣动扳机控制夹爪（如果配置了夹爪）。
4. **再双击内侧键**：关闭遥操。
5. **长按内侧键**（遥操关闭时）：机械臂回零。
6. **双击外侧键**：开始/停止采集（需要 Web 采集端接入）。

按键位置：

| 手柄 | 内侧键（遥操 / 回零） | 外侧键（采集） |
| --- | --- | --- |
| 左手柄 | K2 | K1 |
| 右手柄 | K1 | K2 |

注意事项：

- 开启遥操前，确认机械臂已上电，启动终端没有报错。
- 第一次操作时，先小幅移动，确认方向正确后再正常操作。
- Piper 单臂示例驱动的默认速度较高，第一次操作请格外小心，手放在急停上。
- 正装时手柄接近竖直会被拒绝开启，放平后重试。
- **每次开启遥操前都要重新摆好零位**，方向在开启瞬间确定。
- 开启遥操后，手柄底座不要移动，软件不会补偿底座移动。
- 不要在手柄开启时重置 IMU。
- 需要改变操作方向时，先关闭遥操，重新摆放手柄，再开启。
- 回零会立即发送运动命令，长按前一定清空机械臂周围。
- 外侧键只有**双击**有效；单击、长按、松开都不会改变采集状态。

---

## 四、常见问题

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

### CAN 没有数据

按顺序检查：

1. `can_config.sh` 里填的 `bus-info` 是否和当前 USB 口一致。
2. 重新运行 `find_all_can_port.sh`，确认每个适配器的 `bus-info`。
3. 重新运行 `can_config.sh`。
4. 运行 `ip -details link show type can`，确认接口状态是 `UP`、`bitrate 1000000`。
5. 如果完全看不到 `can` 接口，先检查 USB-CAN 是否插好，并用 `lsusb` 确认系统识别到了设备。
6. 确认没有另一个启动脚本正在占用同一个 CAN 口。

### 双击内侧键没反应

按顺序检查：

1. 启动终端是否还在运行。
2. 手柄数据是否有频率：`ros2 topic hz /right_handle_pose`（左侧用 `left`）。
3. 正装时，手柄是否已经放平，并且前端朝向机械臂正前方；侧装时，手柄是否在规定的零位。
4. 左侧是否使用了 `left_arm` / `left_uma`，并且 `can_config.sh` 启用了左侧两行。
5. 机械臂是否上电，关节反馈是否正常：
   ```bash
   ros2 topic echo /feedback/joint_states_right --once
   ```
   （运行前先按上面的方法 source ROS 和工作区；左侧把 `right` 换成 `left`。）

### 遥操已开启，但机械臂不动

检查：

- 急停按钮是否松开。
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

## 五、进阶配置（技术人员）

普通客户到这里就可以正常使用了。以下内容供集成、调试和技术支持人员查阅。

### 启动脚本一览

| 脚本 | 用途 |
| --- | --- |
| `start_single_piper_cpp.sh` / `_python.sh` | Piper 单臂，正装 |
| `start_single_piper_x_cpp.sh` / `_python.sh` | Piper X 单臂，正装 |
| `start_single_piper_l_cpp.sh` / `_python.sh` | Piper L 单臂，正装 |
| `start_single_piper_h_cpp.sh` / `_python.sh` | Piper H 单臂，正装 |
| `start_dual_piper_x_cpp.sh` | Piper X 双臂，正装（目前只有 cpp 脚本） |
| `start_dual_piper_l_cpp.sh` / `_python.sh` | Piper L 双臂，正装 |
| `start_dual_piper_h_cpp.sh` / `_python.sh` | Piper H 双臂，正装 |
| `start_single_nero_cpp.sh` / `_python.sh` | Nero 单臂，正装 |
| `start_dual_nero_cpp.sh` / `_python.sh` | Nero 双臂，侧装 |

> 正装 Nero 双臂目前没有单独的启动脚本。技术人员可使用 `ros2 launch uma_bringup demo_nero_horizontal.launch.py side:=both`（不要和启动脚本同时运行）；普通客户请联系技术支持。

### C++ 和 Python 后端怎么选

两种后端都是通过 Python 做逆运动学（IK），都需要 `uma` Conda 环境。

- **推荐 C++**：启动更快，依赖更少。
- 构建时选了 C++，就用 `_cpp.sh`。
- 构建时选了 Python，就用 `_python.sh`。
- 构建时选了“两种都安装”，两条都能用，但**每次只能选一条**。

### 启动参数

启动脚本后面的 `key:=value` 会原样传给 `ros2 launch`。常用参数：

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `side` | `right` | 单臂左/右路由（不是安装方向） |
| `arm_port` | `right_arm` | 单臂机械臂 CAN 接口 |
| `port_name` | `right_uma` | 单臂手柄 CAN 接口 |
| `profile_path` | 对应型号的示例 profile | 自定义 URDF / IK / 安全配置 |
| `start_arm` | `true` | 是否启动仓库自带的示例机械臂驱动 |
| `start_rviz` | `true` | 是否启动 RViz（仅 Piper 单臂） |
| `backend` | `cpp` | 手柄桥接后端（一般不用手动改，用 `_cpp.sh` / `_python.sh` 选择即可） |

> 表中的 `side`、`arm_port`、`port_name`、`start_rviz` 主要针对单臂脚本；双臂脚本使用 `left_*` / `right_*` 成对参数。

示例：使用自定义 profile：

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh \
  profile_path:=/absolute/path/my_profile.yaml
```

示例：无图形界面启动：

```bash
bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh start_rviz:=false
```

> `side` 只决定 ROS 话题走左还是右，**不代表机械臂是正装还是侧装**。安装方向由 profile 里的 `installation_pos` 决定。

### Profile 和安装方向

示例 profile 位于 `uma_bringup/config/`：

| Profile | 用途 |
| --- | --- |
| `nero_profile.yaml` | Nero 侧装双臂 |
| `nero_herizontal.yaml` | Nero 正装单臂/双臂 |
| `piper_profile.yaml` | Piper 正装单臂 |
| `piper_x_profile.yaml` | Piper X 正装单臂/双臂 |
| `piper_l_profile.yaml` | Piper L 正装单臂/双臂 |
| `piper_h_profile.yaml` | Piper H 正装单臂/双臂 |

- 正装（Piper/Nero 竖直安装）在 profile 里使用 `installation_pos: horizontal`。
- 侧装使用 `installation_pos: left` 或 `right`。
- `firmware_version` 必须和机械臂实际固件一致，否则 CAN 解析会失败。
- 安全空间 Box、虚拟墙和保护点需要在 `safety` 区块配置，并按实际安装标定。

完整字段和示例见 [机械臂适配指南](arm_adaptance_guide.md)。

### 安全空间编辑器

离线编辑工作空间和虚拟墙，不需要连接机械臂或 CAN。建议先停止正在运行的遥操启动脚本，保存后再重新启动：

```bash
source /opt/ros/humble/setup.bash    # Ubuntu 22.04
# source /opt/ros/jazzy/setup.bash   # Ubuntu 24.04
source ~/uma/install/setup.bash

ros2 launch arm_safety_monitor safety_monitor.launch.py
```

> 如果提示缺少 Python 模块，先按启动脚本的方式激活 `uma` Conda 环境，再重新运行上面的命令。

需要单独编辑左侧或右侧：

```bash
ros2 launch arm_safety_monitor safety_monitor.launch.py \
  profile_name:=nero_profile.yaml side:=left
```

在 RViz 里拖动关节、创建 Box 或 Plane，选择 **Save profile**，然后重启启动脚本生效。

### 话题接口

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/left_handle_pose`, `/right_handle_pose` | `geometry_msgs/msg/PoseStamped` | 手柄末端位姿 |
| `/feedback/joint_states_{left,right}` | `sensor_msgs/msg/JointState` | 机械臂实时反馈 |
| `/control/joint_states_{left,right}_raw` | `sensor_msgs/msg/JointState` | IK 原始目标 |
| `/control/move_js_{left,right}` | `sensor_msgs/msg/JointState` | 转发给驱动的目标 |
| `/left_teleop_enable`, `/right_teleop_enable` | `std_msgs/msg/Bool` | 遥操开关状态 |

接入第三方机械臂时，请参考 [机械臂适配指南](arm_adaptance_guide.md)，或联系技术支持。

### 手动 `ros2 launch` 调试

**普通客户不要使用。** 启动脚本已经包含全部节点；在启动脚本之后再手动 `ros2 launch` 会重复启动，导致 CAN 被占用、程序互相干扰。

开发和调试需要手动启动时，请直接查看 `uma_bringup/launch/` 下的 launch 文件，并确保同一时间只运行一个启动会话。

---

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

| Device | Run only this command |
| --- | --- |
| Piper single arm (right) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_cpp.sh` |
| Piper X single arm (right) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_x_cpp.sh` |
| Piper L single arm (right) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_l_cpp.sh` |
| Piper H single arm (right) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_piper_h_cpp.sh` |
| Piper X dual arm | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_x_cpp.sh` |
| Piper L dual arm | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_l_cpp.sh` |
| Piper H dual arm | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_piper_h_cpp.sh` |
| Nero single arm (upright, right) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_single_nero_cpp.sh` |
| Nero dual arm (side-mounted) | `bash ~/uma/src/UMA_Control/uma_bringup/scripts/start_dual_nero_cpp.sh` |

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

1. Place the handle in its prescribed zero pose. For upright installations (`installation_pos: horizontal`), hold it level and point it forward toward the arm. For side-mounted Nero, follow the zero pose in the mounting instructions.
2. Double-click the inner key to enable teleoperation (left handle K2, right handle K1).
3. Move the handle; the arm follows. Use the trigger for the gripper if configured.
4. Double-click the inner key again to disable teleoperation.
5. Long-press the inner key while teleoperation is off to home the arm. Clear the workspace first.
6. Double-click the outer key to toggle recording (requires the web collector).

Keep the handle base still during teleoperation. Never reset the IMU while teleoperation is active.

Piper single-arm demos use the driver's default speed, which can be high. Start with small motions and keep the emergency stop within reach. Make sure the profile's safety workspace is calibrated for the actual installation before enabling motion.

### Troubleshooting

- **`找不到 Conda`**: set `CONDA_BASE` to the directory containing `etc/profile.d/conda.sh`, for example `CONDA_BASE="$HOME/anaconda3" bash ...`.
- **`找不到工作区环境`**: the workspace was not built successfully. Re-run `bash src/UMA_Control/build.sh` from `~/uma`.
- **`检测到已运行的 AGX 机械臂驱动，拒绝重复启动`**: another start session is already running. Press `Ctrl+C` in the old terminal, or power-cycle the arm. Do not start a second session.
- **No CAN data**: re-run `find_all_can_port.sh`, update `bus-info` values in `can_config.sh`, re-run `can_config.sh`, and check `ip -details link show type can`.
- **Inner key does nothing**: check that the start terminal is still running, that `/right_handle_pose` has data, that the handle is in its zero pose, and that the correct left/right CAN ports are used.

For profiles, topics and third-party arm integration, see [arm_adaptance_guide.md](arm_adaptance_guide.md).