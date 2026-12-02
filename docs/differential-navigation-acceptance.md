# 差分定位延时与精度验收

同一条完整航线可以分别评估 `dgnss_imu`、`dgnss_imu_5g` 和 `dgnss_imu_5g_lidar_camera`。每种模式单独启动并保存一份证据文件。位置对比使用独立的 `ground_truth/local_odometry` 与估计器输出，两条轨迹直接在会话 `map_enu` 比较。

## 拿到测试分支

定位开发起点是 GitHub 的 `master` 提交 `dc6fab26`。在仿真机确认当前可运行版本的代码已提交后，可以从本机完整分支建立联调分支。以下以本机分支 `localization_camara_lidar` 为例。

```powershell
git fetch origin
git switch -c test/differential-navigation localization_camara_lidar
git merge origin/feat/differential-navigation
.\scripts\build.ps1
.\scripts\test_localization.ps1
```

| 任务 | 启动模式 | 输入与检查项 |
|---|---|---|
| 2 | `dgnss_imu` | 会话原点基准站与机载端同历元、同卫星的双站伪距，联合估计 ENU 位置和接收机钟差，再用位置及协方差更新 IMU 滤波器 |
| 3 | `dgnss_imu_5g` | 在任务 2 上逐站融合原有 5G-A 测距，可加 `-LandingPlaneZEnuM` 测试降落对地高度 |
| 1 | `dgnss_imu_5g_lidar_camera` | 在任务 3 上增加点云帧间配准和单目前向图像的帧间平移方向。两路独立做质量检查 |

单站原始伪距标准差为 1 m。实时仿真根据定位模式设置双站差分后的伪距噪声标准差。任务 2（仅差分 GNSS + IMU）取 0.65 m，任务 3 和任务 1 均取 0.50 m。可在 [source_parameters.yaml](../src/evtol_simulation/config/source_parameters.yaml) 的 `gnss_raw.differential_noise_scale_by_mode` 调整各模式相对于单站伪距标准差的倍数。两端分别生成独立白噪声和钟差，共用每颗卫星的缓变误差。原始配对观测的 `residual_sigma_m` 保存本次使用的差分伪距标准差，解算器据此计算位置协方差。原始观测和差分解分别发布到 `gnss/differential_observations` 和 `gnss/differential_fix`。

五源模式的 `localization.exteroceptive.lidar_sigma_scale` 和 `camera_sigma_scale` 默认均为 1。增大某一路的值即可降低该路观测权重。

联合定位和五源模式默认使用 `moderate` 5G-A 配置。强信号视距链路的基础测距白噪声标准差为 0.15 m，额外独立白噪声 `localization.fiveg_added_sigma_m` 为 0.48 m，合成标准差约 0.503 m，与这两组的差分伪距 0.50 m 接近。弱信号链路按信号强度使用更大的标准差，非视距偏置和失链按原场景生成。滤波器读取每条观测的 `range_sigma_m`。旧录包保留采集时的测距和标准差。若使用之前保存的实验配置，检查其中是否显式保留了旧值 1.2 m。

## 用同一录包对照三种模式

同包回放使用录制时生成的伪距和差分解。例如，用 0.50 m 的五源包回放三种模式时，三组的 GNSS 输入都为 0.50 m，适合单独评估加入 5G-A 或视觉、点云的收益。要比较各组的默认噪声配置，请用同一航线分别以 `dgnss_imu` 和 `dgnss_imu_5g` 启动采集，记录两组的实际噪声设置。

先在差分五源模式下录一趟完整起降，使用项目原有的 AirSim 启动流程和同一份场景配置。另开终端运行 `.\scripts\record.ps1 -Output bags\landing01`，或在控制台导入 `config/collection.differential.json`。检查录包中实际有差分解、IMU、5G-A、前向 RGB 及 CameraInfo、原始点云、导航点云、静态 TF、原点、飞行状态和同步真值。

每次选定一个模式，在第一个终端启动回放用的估计器。第二个终端可先启动下节的精度记录器，第三个终端播放同一个包。每轮重新启动估计器和记录器，并保存独立的结果文件。

```powershell
$mode = 'dgnss_imu_5g'
.\scripts\start_experiment.ps1 -LocalizationMode $mode -ReplayOnly
```

```powershell
.\scripts\replay_localization.ps1 -Bag bags\landing01 -Mode dgnss_imu_5g -UseRecordedClock
```

任务 3 再跑一轮，在启动估计器时加 `-LandingPlaneZEnuM` 和着陆坪在本次会话中实测的 ENU 高程。坪面水平坐标默认取任务最后一个航点，前提是该航点高程与坪面相差不超过 0.15 m。若航点设在坪面上方，可在实验配置的 `localization.landing_height.pad_xy_enu_m` 中显式填写实测坪中心的 `[E, N]`（米）。任务 1 也可使用同一设置。

导航雷达把下视回波转换到机体坐标系。滤波器用近期差分 GNSS 独立估计机体位置，检查回波是否落在已知平整着陆坪附近且高程相符。`localization/status` 中的 `landing_height_candidate` 给出候选距离和关联结果，`counts` 中的 `landing_height/accepted` 才表示实际完成测高更新。任务 1 同时查看 `lidar/accepted` 和 `camera/accepted`，任务 2、3 查看 `fix/accepted` 和相应的 `radio/accepted`。比较精度时保留各路接受次数及拒绝原因。

独立坪面校验使用最近最多 8 s 的差分解预测高度。快速从进近切入下降时，短下降窗内可能没有通过校验的雷达观测。合成遮挡测试中，0.8 m 高的平台被拒绝，0.2 m 高的平台仍可被误认成坪面。任务 3 的对地测高建议在同一录包中先做开、关对照，记录下降窗内的接受次数和竖直误差。要在线对照时，使用已知无遮挡的平整着陆坪，保留仿真原有状态源，将测高定位输出单独记录。检查着陆区是否存在障碍仍需独立的避障数据。

## 部署和实时记录

定位功能测试可先使用原有 IMU 插件。测量从 IMU 采样开始的端到端延时时，在匹配的 Windows UE/AirSim 工程中加入原生采样计时，再编译 UE 插件。先用 `-ImuOnly` 检查 IMU 源文件。若本机已有自定义 IMU 改动，按 Git 差异合入计时代码。若本机使用本仓库的原版 IMU 实现，可在关闭 UE 后用 `-ImuOnly -Apply` 更新该文件。详情见 [UE 传感器部署](../ue_support/README.md)。

```powershell
$AirSimPluginDirectory = Read-Host '匹配 UE 工程的 AirSim 插件路径'
.\scripts\ue_sensor_support.ps1 -PluginDirectory $AirSimPluginDirectory -ImuOnly
.\scripts\ue_sensor_support.ps1 -PluginDirectory $AirSimPluginDirectory -ImuOnly -Apply
.\scripts\build_ue.ps1
.\scripts\build.ps1
```

保持 ROS 2、UE 和验收进程在同一台主机。将下面的模式名和 `run` 值填为本次飞行的值。每次启动换一个唯一值，同一次飞行的两个终端用同一个值。先启动验收终端，覆盖起飞前到确认触地之后的参考数据。按任务时长相应加长 `--seconds`。

```powershell
. .\scripts\activate.ps1
$mode = 'dgnss_imu_5g_lidar_camera'
$run = 'landing-001'
ros2 run evtol_localization accuracy --mode $mode --seconds 180 --flight-window `
    --latency-run $run --evidence-output "reports/$run-evidence.json" `
    --output "reports/$run-preview.json"
```

在另一个终端启动新会话，使用已知起降航线的完整实验配置。以下实时延时示例沿用默认关闭的着陆平面辅助，实际状态适配器接收五源定位结果。对地测高的开、关对照使用上一节的录包回放。

```powershell
$mode = 'dgnss_imu_5g_lidar_camera'
$env:EVTOL_LOCALIZATION_ACCEPTANCE_RUN = 'landing-001'
.\scripts\start_experiment.ps1 -NewSession -Execute -LocalizationMode $mode -UseFusedState -ImuBufferMs 0
```

0 ms 是要在目标机复测的 IMU 历史环设定。此前默认缓冲约 100 ms。分别观察采样覆盖、定位连续性和延时，记录最终实际使用的参数。可用同一份 bag 复核不同模式的精度，实时延时应逐模式重新采集。

## 前两组的播发至解算延时

`dgnss_imu` 和 `dgnss_imu_5g` 默认使用 `--latency-metric publish_to_solution`。对每条融合里程计，使用估计器记录的 `imu_stamp_ns` 匹配实际采用的 IMU 样本。在同机单调钟上，用融合里程计发布调用返回的时刻减去该 IMU 发布调用返回的时刻。计时包括 ROS 传输与融合解算，采集桥排队发生在此窗口之前。

离线复算时，将下例中的 `--latency-endpoint state_receive` 换为 `--latency-metric publish_to_solution`。原端到端验收仍可显式指定相应终点。结果 JSON 中的 `start_stage` 和 `endpoint` 标识实际起止事件。

## 确认终端下降区间并评分

从已对齐的任务阶段记录、飞行剖面及触地证据确定本次完整终端下降的起点和触地时刻，均使用原始 ROS 历元的整数纳秒。证据文件包含真值轨迹及网关阶段。网关进入 `landing` 时可能已经完成航路下降，可用网关确认触地的 `landed` 时刻作结束标记，并独立确认完整下降起点。外部控制飞行可提供独立确认的起飞、触地和下降边界，使用 `--flight-start-ns` 与 `--flight-end-ns` 替代 `--flight-window`。

```powershell
$run = 'landing-001'
$mode = 'dgnss_imu_5g_lidar_camera'
[long]$descentStart = Read-Host '完整终端下降起点，ROS 历元纳秒'
$groundZ = Read-Host '已测降落面高程，map_enu 米'
ros2 run evtol_localization accuracy --mode $mode --evidence-input "reports/$run-evidence.json" `
    --flight-window --descent-start-ns $descentStart --ground-z-m $groundZ `
    --latency-endpoint state_receive --latency-events "reports/$run-latency.ndjson" `
    --output "reports/$run-acceptance.json" --require-pass
```

上述命令以真实状态适配器收到融合里程计为 30 ms 的终点。若触地时刻来自独立记录，可再给 `--descent-end-ns`。无已测降落面时可省略 `--ground-z-m`，仍可按已确认的下降窗计算同一 ENU 竖直坐标系中的高度差。真值 AGL 单独用真值 ENU 高度减已测降落面 ENU 高度得到。

- **全程位置**按共同真值历元计算三维 `2σ = 2 × sqrt(Var(E) + Var(N) + Var(U))`，阈值严格小于 1 m。报告三个轴的有符号均值、样本标准差、2σ、RMSE、绝对误差 P95，以及三维范数的 RMSE 和 P95。
- **终端下降**使用独立确认的完整下降窗，统计 Up 有符号误差，阈值为严格小于 0.5 m 的 2σ，同时查看有符号均值和绝对误差 P95，以辨别系统偏差。各输出保留样本数和覆盖率。
- **时间连续性**只有参考数据包完备覆盖区间首尾、窗口内无超过设定间隔的真值或估计缺口、每个真值历元都有可接受的估计配对时，才参与通过判定。差分组默认允许的参考和估计最大间隔均为 0.15 s。超大间隙不插值。
- **端到端延时**用 UE IMU 样本产生时的 QPC 到所选终点的同机单调钟时间差。每个输出按估计器实际使用的 IMU 历元合并，仿真时间用于历元匹配。报告计数、覆盖率、P50/P95/P99、最大值及达到或超过 30 ms 的次数。完整窗口的每条匹配输出都需严格小于 30 ms。
- `state_publish` 测到融合适配器发布控制状态，需要 `-UseFusedState`。`state_receive` 测到融合适配器实际收到里程计。`downstream_receive` 测到独立验收进程收到估计器发布的里程计。`estimator_publish` 测到估计器的本地发布调用返回。
- 带 QPC 的 Windows 原生 IMU 环提供源采样时间。兼容老插件和 RPC 的记录可统计桥接首次读取至终点时差。缺少原生源采样时间的输出列为源时间覆盖不足。仿真钟仍可用于状态历元年龄诊断。相同运行 ID 的原实时证据可离线复算，bag 回放显示的是回放运行本身的时间行为。
- `within_limit` 给出已有样本的数值比较，`eligible` 给出完整性检查结论。`acceptance_passed` 需要三个条件同时通过。`--require-pass` 使条件未达到时返回退出码 2，JSON 仍会保存。完成测量前先保留结果、证据和对应的配置文件。
