# GMR · I3 与 Unitree G1 动作重映射

使用 Xsens BVH 离线导出机器人轨迹，或用 Xsens MVN 和 PICO 全身数据实时重映射。以下命令在 GMR 项目根目录运行。

```bash
uv sync --frozen
```

## 离线重映射

输入为 Xsens MVN 导出的 3DS Max BVH。默认目标是 I3。可用仓库自带的 BVH 验证导出。

```bash
uv run scripts/xsens_bvh_to_robot.py \
  --bvh_file assets/xsens_bvh_test/251021_04_boxing_120Hz_cm_3DsMax.bvh \
  --no-viewer \
  --save_path retargeting_data/i3/example.pkl
```

- 将 `--bvh_file` 换成自己的 BVH 路径。用 `--robot unitree_g1` 输出 G1 轨迹。
- 帧号从 0 开始。若第 0 帧到第 1 帧有明显跳变，使用 `--start 1`。可用 `--end` 指定结束帧，该帧不参与解算。
- 默认 `--scale 0.01` 将厘米转换为米。省略 `--no-viewer` 可边解算边预览。
- PKL 保存帧率、浮动基座位置、`wxyz` 四元数和关节角。I3 有 25 个关节角，G1 有 29 个。

回放已保存的 I3 轨迹。

```bash
uv run scripts/vis_robot_motion.py \
  --robot i3 \
  --robot_motion_path retargeting_data/i3/example.pkl
```

## Xsens 实时重映射

1. 在 GMR 电脑启动 I3 接收器。终端显示 `Waiting for Xsens MXTP02` 时，接收器已开始监听。

   ```bash
   uv run scripts/xsens_live_streaming.py --robot i3 --port 9763 --fps 60
   ```

2. 在动捕电脑的 Xsens MVN 打开 **Options → Network Streamer**，新增并启用一个发送目的地。两台电脑之间需要能通过局域网或 VPN 到达。

   | MVN 选项 | 设置 |
   | --- | --- |
   | Host | GMR 电脑可达的 IPv4 地址 |
   | Port | `9763` |
   | Protocol | UDP |
   | Stream Rate | 60 Hz |
   | 数据类型 | Position + Orientation (Quaternion)，Z-up |

3. 启动动捕或播放 MVN 录制文件。看到 `Receiving Xsens poses from ...` 后，I3 会在 MuJoCo 中更新姿态。

使用 `--robot unitree_g1` 切换到 G1。使用 `--no-viewer` 可在无图形界面的环境运行。添加 `--save_dir retargeting_data/i3/live` 后，按 Ctrl+C 退出会保存 `xsens_live.pkl`。

## PICO 实时重映射

PICO 头显通过 XRoboToolkit PC Service 发送 24 个全身关节的姿态。GMR 实时解算 I3 的 25 个关节角，并在 MuJoCo 中预览。以下步骤适用于已用 PICO 4 Ultra 验证的局域网连接，需要两只手柄和两个绑在脚踝上的 PICO 体感追踪器。

### 在 Linux 上用 Docker 启动

首次运行时，在 x86‑64 Linux 宿主机上构建并启动容器。容器运行 Ubuntu 22.04、PC Service 1.0.0 和 Python SDK 1.1.0。

```bash
mkdir -p build/pico
curl -fL -o build/pico/pc-service.deb \
  https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
cp scripts/pico_live_streaming.py docker/pico/start-pico.sh build/pico/
docker build -f docker/pico/Dockerfile -t gmr-pico-service:1.0.0 build/pico
docker run -d --init --network host --name gmr-pico-service gmr-pico-service:1.0.0
```

容器使用宿主机网络。头显连接宿主机的 TCP `63901`，容器将全身姿态转发到 `127.0.0.1:9764`。在宿主机另开一个终端启动 GMR 和 MuJoCo 窗口。

```bash
uv run scripts/pico_live_streaming.py --listen 127.0.0.1 --port 9764 --robot i3
```

容器停止后，可用 `docker start gmr-pico-service` 再启动。用 `docker logs -f gmr-pico-service` 查看设备连接和 `Forwarded ... PICO poses` 帧数。

### 头显配对与连接

1. 在头显的 **控制中心 → Wi-Fi** 连入和电脑相同的局域网。打开 **应用库 → 体感追踪器**，分别配对两个脚踝追踪器。点 **立即校准**，按提示站直、手柄自然垂下，再低头让头显识别两个追踪器。 [PICO 体感追踪器](https://www.picoxr.com/cn/products/pico-motion-tracker)
2. 在头显浏览器下载并打开 XRoboToolkit APK 完成安装，再从应用库的 **未知来源** 打开。安装时若被系统拦截，按屏幕提示开启允许安装的选项。 [XRoboToolkit 1.1.1 APK](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/download/v1.1.1/XRoboToolkit-PICO-1.1.1.apk)
3. 在电脑运行 `ip -br -4 address`，找到连接头显所在局域网的 IPv4。在头显 XRoboToolkit 的 **PC Service → Enter** 填入这个 IPv4，等待 **Status** 显示 **WORKING**。如果用 USB，开启头显 USB 调试并授权，在电脑运行 `adb devices` 和 `adb reverse tcp:63901 tcp:63901`，然后在 **PC Service** 填 `127.0.0.1`。 [XRoboToolkit 设置图](https://nvlabs.github.io/GR00T-WholeBodyControl/getting_started/vr_teleop_setup.html#connect-xrobotoolkit) · [USB 转发步骤](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python/issues/28)
4. 在 **Tracking** 开启 **Head** 和 **Controller**，把 **PICO Motion Tracker** 设为 **Full body**。双脚踩地站直，再打开 **Data & Control → Send**。GMR 用第一帧对齐机器人足底与地面。看到 `Receiving PICO Full body poses for i3` 后，`MuJoCo : i3` 窗口会跟随动作。

如果 **WORKING** 已显示但帧数没增长，检查两个追踪器是否都已连接并校准，以及 **Full body** 和 **Send** 是否已开启。重新校准追踪器后，可以重启 GMR 接收器，站直后再发送，以更新地面和朝向基准。

### PC Service 与 GMR 在同一台兼容电脑

也可在支持官方安装包的 Ubuntu 22.04 或 24.04 上直接运行 PC Service，再启动 SDK 接收模式。 [PC Service 下载](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases) · [Python SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind)

```bash
/opt/apps/roboticsservice/runService.sh
```

```bash
uv run --with xrobotoolkit-sdk==1.1.0 scripts/pico_live_streaming.py --robot i3
```

### PC Service 与 GMR 分开运行

在装有 PC Service 的电脑上接入头显，在 GMR 电脑上启动 UDP 接收。两台电脑之间需要可达。

```bash
uv run scripts/pico_live_streaming.py --listen --port 9764
```

在 PC Service 电脑运行转发。这一端只需要 Python 和 XRoboToolkit SDK，可单独复制 `scripts/pico_live_streaming.py`。将 `GMR_IP` 换成 GMR 电脑可达的 IPv4。

```bash
uv run --no-project --with xrobotoolkit-sdk==1.1.0 pico_live_streaming.py \
  --forward GMR_IP --port 9764
```

PICO 接收默认使用 I3，`--robot unitree_g1` 可切换到 G1。使用 `--no-viewer` 可只解算。添加 `--save_dir retargeting_data/i3/pico` 后，按 Ctrl+C 会保存对齐地面的 `pico_live.pkl`，可用前面的 PKL 回放命令播放。

## 来源与许可

项目基于 [上游 GMR](https://github.com/YanjieZe/GMR) 和 [Unitree ROS 的 G1 模型](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)。许可见 [LICENSE](LICENSE) 和 [G1 模型许可](assets/unitree_g1/LICENSE)。实时连接设置见 [Xsens Network Streamer 说明](https://base.xsens.com/article?article=Network-Streamer-in-MVN-1611927767465&lang=zh_CN)。
