# AprilCube 三相机外参标定 SOP

**复制下面整个代码块，粘贴给能访问你本机终端的 Agent。不用先下载仓库，也不用先填设备信息。**

```text
请在这台机器上帮我完成 AprilCube 标定：左腕、右腕和第三台固定相机的外参。请实际执行能在本机完成的步骤，不要只给我命令清单。

1. 自己取代码并自检。用 git clone https://github.com/yechya/aprilcube-calibration.git 在独立目录拉取公开仓库；已有检出时，先核对远端、提交号和改动，不覆盖用户文件。记录使用的提交号，读 docs/agent-api.md（Python 接入）和 docs/capture-format.md（数据格式）。进入检出目录，用 ./scripts/run_pipeline.sh demo --output demo-output 跑合成自检，输出须是新目录。自检只用本地虚拟环境，不改生产环境；合成通过不代表真机标定完成。

2. 先查，再问。只读查看当前项目的 README、已有配置、采集脚本和用户允许使用的项目记忆或历史记录。找双臂 URDF 和安装 link、两臂基座相对位姿的依据和当前关节零点、三台相机的角色和序列号、RGB 内参、畸变和分辨率、曝光与实测编码器的时钟域、现有采集批次。用 bindings 或 describe_urdf 核对关节链。旧记录只是线索：核对它与当前设备和配置一致，不能凭型号或旧值补齐真值。未经许可不打开或探测设备，不把本机数据或配置上传。

3. 自己能查清的不要问我。只把影响下一步的未知项集中问一次：这是已有数据复算、现场新采，还是先做离线接入？缺什么设备/配置入口、谁能核对实物？本次允许只读采集、由你手动摆位后采集，还是可在你审批后自动摆位？实际任务的 mm / ° / px 限值和实体复核方法是什么？跳过已有证据或我已回答的项；提问时列出你找到的候选、来源和具体缺口。能做的离线步骤先做；遇到无法核实的真值或权限，不猜、不跳过。

4. 按现状开始。已有符合 aprilcube.capture.v2 的拟合批次 A 和独立验收批次 B，先核对批次来源，再直接做第 5 步，无需重新采集。需要新采时，只用本机已有驱动接相机和编码器，把曝光与真实前后反馈交给 CaptureWriter；不另写求解器、不手拼中间 JSON。获只读许可后先试拍，核对这颗 88 mm 方块的标签和可见面。真机运动前给操作者看 A/B 摆位、实测包围盒、采样姿态和避碰预览、停稳与时钟配对依据，以及预定验收限值。未批准则不使能或发运动命令。每批方块保持静止，B 换到与 A 不重叠的摆位；每个姿态到位停稳后采运动腕与固定相机，两个曝光分别配对双臂反馈。检测失败也留档，不改写或删除原始样本。

5. 交付结果。两批封存后，把路径和已确认的限值写入 session.json（参考 examples/session.json），运行 ./scripts/run_pipeline.sh pipeline --config session.json --output result（输出须是新目录）。B 只验收、不回灌拟合。报告提交号、三路外参的父坐标系、误差与限值、原始证据路径和尚未验证的事项。失败保留报告，不放宽门槛。跨视角通过后还须独立实体复核；只有实测达标且获得部署批准，才把候选外参写到可回退的新本体版本。缺现场条件就交付已完成的离线结果和下一步，不宣称真机完成。
```

用一颗 88 mm AprilCube 求解左腕、右腕和固定相机的外参。Python 工具可以接收设备采集、配对反馈、离线检测 RGB、求解外参，并在**另一个方块摆位**上验收冻结结果。无需 ROS2、GPU 或机器人即可跑通合成示例。支持 Nero 七轴、UR 六轴，以及具有相同相机拓扑的固定基座双臂；求解器不按品牌分支。

> 公开版不连接相机、不控制机器人。真机采集由操作者使用本机已确认安全的采集工具完成，并导出[采集格式](docs/capture-format.md)。本项目未用公开流程完成真机端到端验收。

## 手动运行

一键离线自检（在检出的仓库运行）：

```bash
./scripts/run_pipeline.sh demo --output demo-output
```

采集完成后，将两批目录和明确验收限值写入 [会话配置](examples/session.json)，一条命令运行标准离线流程：

```bash
./scripts/run_pipeline.sh pipeline --config session.json --output result
```

## 三条命令跑通

需要 Python 3.12。进入检出的仓库目录：

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install .
.venv/bin/aprilcube-calibration demo --output demo-output
```

`demo` 生成两个摆位的合成样本、已知真值、`extrinsics.json` 和 `verification.json`。退出码 `0` 且报告状态为 `cross_view_passed_requires_physical_check`，表示离线链路和跨视角验收跑通。示例的阈值、轨迹及尺寸不用于真实机器人。`demo-output` 必须是新目录。

换成六轴的 UR 风格合成示例（不同的 URDF 根节点、腕部安装 link、关节名和编码器顺序）：

```bash
.venv/bin/aprilcube-calibration demo --fixture six-axis --output demo-six-axis
```

## 机器人怎么接

用一个 URDF 描述两只臂，把它们的基座以**实测或已核对的固定变换**接到同一根坐标系。配置左右腕相机各自刚性连接的 `mount_link` 和每臂编码器记录的 `joint_names` 顺序：例如 Nero 可选夹爪基座，UR 可选 `tool0` 或与相机刚连的法兰 link。关节数和名字由映射决定，两个采集批次必须使用同一份 URDF 和映射。固定相机永远解到 URDF 根系，不需要旧外参。

适用范围是共享一个固定基座参考系、两条独立旋转关节链、两台随腕运动的相机和一台固定相机。移动底盘、外部运动轴、随动第三视角或未确定的双臂基座相对位姿不在当前范围。真实 UR 和 Nero 各用自己的采集驱动；公开包只消费数据，不发机器人命令。

## 真机标定步骤

1. **准备方块和本体。** 随包模型对应边长 **88 mm**、标签黑框边长 **24 mm**、六面各九个标签（ID 0–53）的方块，使用 **ArUco `DICT_4X4_100`**，不是 `tag36h11`。对照[角点模型](src/aprilcube_calibration/aprilcube_88mm.json)核对实物尺寸、标签位置和朝向。`kinematics.urdf` 必须对应机器当前已核对的关节零点；本流程不求零点、不改工具长度、不标内参。提前确定三路 RGB 的设备标识、内参和畸变系数，以及实际任务允许的误差和测量不确定度。
2. **摆位 A：采拟合数据。** 把方块固定在不晃动的桌面或座上，在机器人世界系量出包含方块和座的保守包围盒。空夹爪，用当地已批准的机器人控制流程安全摆位；每个姿态确认到位、停稳后，记录运动腕与固定相机两张 RGB，以及每个曝光时刻前后、同一时钟域的双臂编码器反馈。每臂建议采 12 个分散的姿态；应绕不同轴改变朝向，避免只绕单轴或只做平移。能看到两个相邻面更好，三台相机无需看到同一面。用下述 `detect` 检查标签和角点，将产物配入采集批次。不要把渲染关节角、命令角或采图后的最新反馈当成曝光时的实测反馈。
3. **离线求解。** `solve` 用已知 FK 和三路共同的三维角点联合求解。需要每臂至少 8 个有效且不同的姿态（训练至少 6 个），固定与两腕均须有留出画面。默认示例每第 4 组留出，配对固定帧同组留出。先看三路训练／留出误差、拒绝帧及退化诊断；低训练重投影误差不等于低空间误差。
4. **摆位 B：独立验收。** 换一个位置，尽量同时改变朝向；两次实测包围盒须不重叠。用相同本体、相机和内参另采一批，左右腕各至少有两组有效且不同的腕—固定配对。用 `verify` 复查，不把这批角点回灌求解。报告列出各对观测还原的方块中心差（mm）、转角差（°）、双向重投影 RMS（px）和固定相机跨帧稳定性。失败不发布。
5. **独立实体复核，再部署。** 在机器人世界系独立量出刚性基准件上可辨认的点，用冻结外参将三路各自解出的方块角点变换到世界系，再与实测坐标对比；记录测量方法及不确定度。若下游用红外或深度，另外验 RGB→IR→世界的链路。只有达到预先约定的物理阈值、经操作者批准后，才把外参写入新版本的机器人配置；保留旧配置用于回退。求解器不会修改真机或现役参数。

```bash
.venv/bin/aprilcube-calibration detect --image frame.png --camera camera.json --output detected-frame
.venv/bin/aprilcube-calibration solve --run fit-a --output extrinsics.json
.venv/bin/aprilcube-calibration verify --run verify-b --solution extrinsics.json \
  --output verification.json --max-translation-mm "$MAX_MM" \
  --max-rotation-deg "$MAX_DEG" --max-reprojection-px "$MAX_PX"
```

`MAX_MM`、`MAX_DEG`、`MAX_PX` 由使用方在采集前确定。检测器的 3 px 界限只用于单帧 PnP 筛图，不是外参验收限值。输出 `mount_from_color` 按相机角色索引，父坐标系见 `kinematics.mount_frames`。矩阵把 RGB optical 坐标变换到父坐标系，平移单位米。

### 方块为什么有用

求解器把每个标签四角映射到一个共同的三维方块坐标系。同帧看到相邻面时，角点不共面，可更好地区分倾角与沿视线的距离变化。不同相机可以看不同面，仍可通过同一几何模型对齐。单面帧目前不强制拒绝；没有多面相对单面的真机绝对精度对照。几何模型基于 [AprilCube](https://github.com/younghyopark/aprilcube) v0.3.1 的角点输出；本仓库不包含其源码。

## 复跑测试

```bash
.venv/bin/python -B tests/test_pipeline.py
.venv/bin/python -B tests/test_agent_api.py
```

测试用六轴与七轴两种合成已知变换，检查三路外参、留出、独立验收，并验证批次重复、漏样、URDF 被改、配对时戳不合格时会拒绝。许可证：[MIT](LICENSE)。
