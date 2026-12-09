# GMR · I3 与 Unitree G1 动作重映射

使用 Xsens BVH 离线导出机器人轨迹，或通过 Xsens MVN 的 UDP 数据流实时重映射。以下命令在 GMR 项目根目录运行。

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

## 实时重映射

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

## 来源与许可

项目基于 [上游 GMR](https://github.com/YanjieZe/GMR) 和 [Unitree ROS 的 G1 模型](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)。许可见 [LICENSE](LICENSE) 和 [G1 模型许可](assets/unitree_g1/LICENSE)。实时连接设置见 [Xsens Network Streamer 说明](https://base.xsens.com/article?article=Network-Streamer-in-MVN-1611927767465&lang=zh_CN)。
