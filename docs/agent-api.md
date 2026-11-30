# 把 AprilCube 接到设备侧 Agent

公开包调用边界是**已采到的 RGB、曝光时间和实测关节反馈**。调用下表的工具不需要 ROS2、RealSense、网络或运动权限。应用 Agent 在自己的代码里调用本机驱动，完成设备识别、时钟对齐、路径规划、人工审批、到位／停稳判定和拍摄；这些事实不能由语言模型补造。

| Python：从 `aprilcube_calibration.api` 导入 | 返回值与作用 |
| --- | --- |
| `describe_urdf(urdf, {"left": link, "right": link})` | `world_link`、两个安装 link 和 Base→Mount 的关节列表。只检查拓扑，不估计两臂基座相对位姿。CLI：`bindings`。 |
| `Kinematics(urdf, robot_arms)` | 校验编码器顺序和安装链；`world_from_mount(role, fk.positions(q))` 可供预览或离线核对。不是运动指令。 |
| `pair_encoders(exposure_s, brackets, joint_names, max_skew_s=…)` | 从每臂真实的前后观测按名称插值，输出配对证据。缺轴、时刻不包围曝光或角度跳变会拒绝；先在驱动侧确认已解包连续角，不把插值当停稳证明。 |
| `Cube().detect(image_bgr, camera)` | 检测记录和可视化 BGR，包含已识别面、PnP RMS 和失败原因；可在摆位后先用一帧试拍。CLI：`detect`。 |
| `CaptureWriter(…).record_pair(arm, wrist=…, fixed=…)` | 按计划顺序采一对，检查相机序列号、曝光和双臂配对，保存 RGB、叠图和数值记录。ROI、分辨率和畸变设置必须与内参一致。 |
| `writer.finish()` | 所有计划采样对都落盘后签出本批完成记录；图像检测失败的样本也保留，由后续质量检查判断。 |
| `check_capture(run, purpose="fit" / "verify")` | 检查已封存的批次、退帧、姿态数、覆盖和可用性。`ready` 只表示有足够数据，不能批准运动或部署。CLI：`check`。 |
| `solve(run, output)`、`verify(run, solution, output, limits)` | 求三路候选外参；在第二摆位独立验收冻结结果。CLI：`solve`、`verify`。 |
| `run_pipeline(config, output)` | 从两个已封存的批次一键运行 `check → solve → verify`；写 `pipeline.json` 和每阶段产物，失败停在原阶段。CLI：`pipeline`。 |

## 最小设备适配

1. 从本机配置找当前 URDF、两腕安装 link、三台相机序列号和实用分辨率下的 `K`／`distortion`。先用 `bindings` 检查树，和实际驱动关节名核对；如果驱动名不同，在设备适配器中明确映射到 URDF 名。没有 IR 相机或没有可信 RGB←IR 变换，就省略 `color_from_left_ir`，不会生成该角色的 IR 外参。
2. 用本机驱动读取 `requested_at_s`、**设备曝光时间** `timestamp_s` 和 `received_at_s`，统一到已核对的时钟域。为每次曝光保留两臂各自的前后源反馈；不要把到达时间或命令关节值作为源测量。编码器输入按**名称**，不是依赖驱动数组顺序。
3. 自己的适配脚本负责停稳再采。每个停稳姿态给本包运动腕帧和固定帧，两帧的曝光和编码器配对各自独立。每批事先列出采样臂顺序；剩余计划不能通过 `finish()` 跳过。

```python
from aprilcube_calibration.api import CaptureWriter, EncoderSample, Exposure, describe_urdf

# robot_urdf、mount_links、camera_profiles、geometry、limits 来自现场核对。
robot_arms = describe_urdf(robot_urdf, mount_links)["robot_arms"]
writer = CaptureWriter(
    "fit-a", urdf=robot_urdf, robot_arms=robot_arms, cameras=camera_profiles,
    embodiment=kinematics_revision, cube_bounds=geometry,
    planned_arms=approved_capture_plan_arms,
    max_skew_s=limits["max_skew_s"], max_frame_age_s=limits["max_frame_age_s"],
    pose_separation_rad=limits["pose_separation_rad"],
)

# 对腕和固定相机各造一次 Exposure。下面的 *_by_arm 是设备端查到的原始观测。
brackets = {
    arm: (EncoderSample(*before_by_arm[arm]), EncoderSample(*after_by_arm[arm]))
    for arm in ("left", "right")
}
# EncoderSample(timestamp_s, {URDF_joint_name: measured_position_rad})
exposure = Exposure(serial, image_bgr, requested_at_s, exposure_s, received_at_s, brackets)
# 为本姿态的两次曝光构造 wrist_exposure 和 fixed_exposure 后：
# writer.record_pair(moving_arm, wrist=wrist_exposure, fixed=fixed_exposure)
# 计划中的所有采样对写完后调用 writer.finish()。
```

`capture.v2` 仍是同一份契约，已有设备采集器也可直接写它，不强制通过 `CaptureWriter`。使用 writer 的失败样本保留 raw RGB；机时预算允许时先做可见性试拍，再决定采样方案。不要在原始批次中删除失败样本或改名补齐。

## 一键离线 SOP

把 [session.json 样例](../examples/session.json) 放在 `fit-a/` 和 `verify-b/` 的共同父目录，填入事先约定的三个**数值**限值，目录可用相对该文件的路径。样例的 `null` 有意不能运行，以免伪造实机门限。

```bash
aprilcube-calibration pipeline --config session.json --output result
# 或在仓库目录用一键脚本安装到本地 venv 并执行：
./scripts/run_pipeline.sh pipeline --config session.json --output result
```

`pipeline.json` 汇总阶段、定位错误和文件名；`fit-check.json`、`verify-check.json`、`extrinsics.json`、`verification.json` 按成功完成的阶段出现。状态 `cross_view_passed_requires_physical_check` 仍需操作者做实体核验。失败时保留已产生的证据，CLI 返回非零；不要复用输出目录或放宽阈值来覆盖失败。
