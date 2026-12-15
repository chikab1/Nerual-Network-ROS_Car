# Nerual-Network-ROS_Car

## 室外八字形 A/B 并存版（feat/ros-ab-launch）

实车使用 `ros_ab/`（ROS 包名 `blf_three_layer_1027`）。`ros_pi/` 是历史验证代码，不再用覆盖脚本切换。树莓派源包在 `~/ros_ws/src/blf_three_layer_1027_single/`，旧版 `control_app.py`、`blf_three_layer_1027.launch`、`tracking_panel.launch` 保留。新版本共享节点名和服务，同一时间只运行一个版本。

每个终端先执行 `source /opt/ros/noetic/setup.bash` 和 `source ~/ros_ws/devel/setup.bash`，确保 ROS_MASTER_URI 一致。先核对 `timedatectl status`、磁盘和主从机时钟。建议在树莓派本机运行控制和录包，面板在有显示环境且装有本分支 ROS 包的机器启动。旧版地面站插件不会自动获得新界面。

```bash
# 终端 1，二选一，默认启用硬件输出；勿同时运行旧入口
roslaunch blf_three_layer_1027 blf_whitebox.launch
# 或
roslaunch blf_three_layer_1027 blf_dual_nn.launch
```

```bash
# 终端 2
roslaunch blf_three_layer_1027 tracking_panel.launch
```

```bash
# 终端 3，控制器上线后、设原点前启动
rosrun blf_three_layer_1027 record_field.py
```

1. 面板顶部应显示绿色 A v2.0.2 或蓝色 B v2.3。Legacy / untagged 表示旧节点。首次更新如仍是旧面板，关闭 RQT 后用 `rqt --force-discover -s blf_three_layer_1027/BLFTracking`。确认输出状态、连接、定位、校零、无故障。
2. 两组统一 Mode 0 Proposed、Figure-8、0.20 m/s、a=3.5 m、b=1.5 m，Apply Parameters 后检查回读。等待录包器显示 Recording，再 Set Ghost Origin，按相同起步条件摆放，Start Tracking。`PREHEAT` 为 0.5 秒十帧，`STARTUP_HOLD` 是原缓启动等待，`TRACKING` 为实际跟踪。原 Reset Fault 会请求重新标定并可能驱动车辆，不是普通重连按钮。
3. 跑完目标圈数后按 STOP，确认车辆停稳，再 Ctrl+C 结束录包并等 `.bag` 关闭，最后退出当前控制 launch。换版后重新录新包、重新设置原点。新入口有进程锁和 ROS 同名检查；旧入口本身无锁，勿反向并开。断网时不能依靠远端 STOP。面板超时会清除身份，恢复状态后重新读参数。

### 录包与追踪

`record_field.py` 检查锁存的 `controller_mode` 与最新 `status` 的进程 ID 一致后调用 rosbag，前缀 `~/rosbags/blf_A_随机码` 或 `blf_B_随机码`，256 MiB 缓冲、1 MiB chunk、最小余量 1 GiB。显式订阅 24 个话题，包括全部控制发布、动态参数、ghost 和 rosout。用 `rosbag info <文件.bag>` 检查完整性，未触发的 fault_event 可能没有消息。手工替代命令（节点稳定后先开始录包再发车）：

```bash
mkdir -p ~/rosbags
rosbag record --buffsize=256 --chunksize=1024 --min-space=1G --tcpnodelay -o ~/rosbags/blf_manual -e '^/blf_three_layer_1027/.*$' '^/ghost/.*$' '^/rosout(_agg)?$'
```

论文用 `/blf_three_layer_1027/control_trace`，按 `instance_id, run_generation, sequence` 分段，检查 MCU tick 和缺帧，不按文件名猜测。`variant,version,phase,preheat_count,ghost_elapsed_s,fifo_length,sample_valid` 为帧级字段；截取单圈以幽灵时钟及参考轨迹闭合为准，保留预热后的缓启动。只在 `sample_valid` 为真时分析该帧控制量，故障后 debug 可能为之前一帧。B 的 `debug.rbf_load,rbf_load_dot,rbf_weights_before,rbf_weights_after,rbf_step_clipped,l3_model,v_nl` 分别记录载荷和导数、更新前后权重、截断、实际反解路径、RF/RB/LF/LB 四轮压降 V。Mode 4 旁路；白盒无网络字段。回报 PWM 和拟发 PWM 需结合 `serial_write_trace`、`pwm_ack` 复盘。`status/debug` 为低频显示，不代替逐帧 trace。

### 构建与复核

新工作空间只放一份 `ros_ab` 包，运行 `catkin_make --pkg blf_three_layer_1027 -j2`，重新 source。部署在 devel 的脚本由 catkin 生成，模型相对 `dual_nn.py` 加载。`setup.py` 注册同一个 Python 包，CMake 安装模型目录，`plugin.xml` 注册 `field_panel.TrackingPanel`。本次未改动原控制器、cfg、原 launch 或模型。Git 仓库根目录执行：

```bash
python3 -B ros_ab/test/parity.py A
python3 -B ros_ab/test/parity.py B
python3 -B ros_ab/test/parity.py A --core
python3 -B ros_ab/test/parity.py B --core
QT_QPA_PLATFORM=offscreen python3 -B ros_ab/test/field_checks.py
```

2026-12-15：本地与 Pi 各版本分别对各自固定标签，四工况 8000 帧原调试字段、辅助状态和 PWM 逐帧一致；A 57/57，B 65/65。Pi 离屏观测 4/4，四个 launch 通过 `--files`、`--nodes`，无真实硬件运行。SHA-256：

```text
whitebox.py 82c4a3ade548c9d21a2d78a089ceb5fb1b61ad93bcbd48fad33ab6665746a514
dual_nn.py  9db77128871f68b18ffeb9f6918c01add2b6fc68ad2e094dd67a4d5c6cd5a3fd
control_app.py (legacy) 0551565461a3a34e5d074768b952e0dae1311066b581d6bdfc76cc683fadaee7
KVL_seed42.npz 664b202f2b5e2fa29b99d8a0e93b5217f0d7bf756ec71b148a33dc00324e9fb0
norm_clean12.json 195a2e4d760d088e5a4dbcd3796199e062977c2d3454e9c246390ce445ba6262
```

## v2.3 双层神经控制，2026-12-15

与 main 的 `v2.0.2-whitebox-hold05s` 独立。两版均冻结幽灵车时钟至 START 后 10 个有效帧且 MCU 时间达到 500 ms，之后保留原缓启动。A 用 v2.0.1 的纯白盒，B 用 v2.2 的 L2 在线 RBF 和 seed 42 的 KVL 电气反解。两版控制器 SHA-256：

```text
A 62880dd7a7940ebbf63e8acf2e3c134d0964f0efd7b65f36da452a583d8b7b5a
B ba2db25b22fae7f14d6fd28d1ba237b764563cc0de72b8cd2d23cac97c385110
```

`ros_pi/models` 保留带哈希校验的权重和标准化器。每窗为 k−7 到 k 的 8 行，每行按 RF/RB/LF/LB 的去偏电流 A、四轮线速 m/s、回报侧电压 R/L、回报侧占空比 R/L、电池 V 排列。反解用一步目标，输出未经饱和的侧电压。每窗 h/c 初始化为零，成功帧才入队；模式 4 旁路，短窗回退台架白盒。`debug.l3_model` 标记实际路径。`gradient3` 使用当前 B/Ts，KVL 为 [1.485742,1.675222]。两版均保留既有保护和串口逻辑。

### 验证

在 `ros_pi` 目录运行 `python3 -B check_core.py`、`python3 -B verify_whitebox.py`、`python3 -B verify_serial_tx.py`、`python3 -B bench_engine.py`。B 的 `python3 -B compare_electrical.py` 仅离线清零压降头以得到匹配骨架；追加开发数据目录参数则仅回放 11.30 和 12.1。旧版扫参脚本若传空历史会走短窗白盒，不能当作 KVL 闭环成绩。

双端 A 57/57、B 65/65，单步各 18/18、串口各 7/7。ROS Noetic 测试目录导入通过。A 与旧版共享同一遥测时间轴、旧版延后 10 帧 START，2000 帧 PWM、参考和有效控制目标逐位一致。

|100 s 工况|A 位置 RMSE mm|匹配骨架 mm|B mm|A 板端中位/P95 ms|B 板端中位/P95 ms|
|---|---:|---:|---:|---|---|
|标称|37.18|18.44|18.66|12.05/12.22|14.46/14.64|
|重载|76.06|44.63|41.04|12.07/12.19|14.46/14.88|
|低附着|44.73|19.47|17.11|12.08/12.78|14.45/14.60|
|阶跃|45.39|24.02|23.20|12.07/12.17|14.45/14.59|
|落后 0.30 m|43.34|28.16|28.05|本机|本机|
|非线性|66.35|36.27|33.37|本机|本机|

各工况 2000 帧，无锁停。板端计时覆盖 `ingest` 到输出提交，不含串口和 ROS 调度。偏置峰值 A/B 为 0.598/0.564 A，最大 |z3| 0.310/0.287 A，接近 0.35 A 边界。非线性对象在独立四轮拟合模型上加入不对称死区、双 tanh 压降及 0.35 Ω 电源下垂，是压力测试，未标定为实车真值。

|回放日|窗数|四轮下一步电流 RMSE mA，A/匹配/B|侧均反解回代 RMSE V，A/匹配/B|
|---|---:|---|---|
|11.30|3966|24.84/22.42/19.75|0.284/0.241/0.215|
|12.1|11256|24.05/21.32/19.47|0.259/0.211/0.200|

实测记录做开环回放，正向采用下一帧回报电压，回代以实测下一侧电流为目标，非实车闭环排名。匹配列与 B 共用 L2 RBF 和电气 B/Ke，标称工况网络未胜出；A 对 B 的改善包含 L2 与电气骨架差异。

### 历史覆盖方案（并存版不使用）

树莓派本次测试目录 `~/l3_ab_20261215.FTTWAZ`、`~/l3_b_20261215.S2msfA`。停止控制进程后运行 `python3 -B ~/l3_b_20261215.S2msfA/switch_staged.py A --apply` 或将 A 改为 B。省略 `--apply` 只校验。安装先备份正式控制器为只读文件，模型随 B 安装，最后原子替换主文件，不启动节点；重新启动进程才生效。正式目录本次仍是 v2.2。录包前核对 NTP 和 `/dev/ttySerial`，本次设备路径缺失且时钟未同步。

## v2.2 加权辅助系统（2026-12-15）

`feat/l2-rbf-exact-lyapunov` 使用物理矩阵 `G = A H⁻¹ P`。标识 `l2_rbf_exact_g`，debug 中记录 `auxiliary_weight2`。取 `V_eta2 = λ₂ ||η₂||² / 2`，解析导数和 RK4 使用 `Gᵀq₂/λ₂`，L3 交叉项使用完整 `Gᵀq₂`。见[数学审查](docs/l2_rbf_stability_audit.md)。未加权版 `c776a08` 的[起步失效与消融](docs/l2_exact_diagnostics.md)仅供历史比较。软件验收未运行电机，不能代替实车结果或离散稳定性证明。

定稿 `λ₂=10, k₂=14, β₂=0.05, γ=(1,1.5), leak=0.25, k₃=15`。固定 20 Hz、轮距 0.2669 m、轮速与电流误差边界 0.60 m/s、0.35 A，单轮保护 0.65 A。四工况 87/160 合格，追加原核心测试的模式 0、3 纵向落后 0.30 m 静止起步后 48 组合格。先列 Pareto 候选，再按平均 RMSE、末 20 s 误差、PWM 差分 RMS、恢复时间归一化加权（50/20/10/20%，范围包含 v2.1）。[原始前五](docs/l2_weighted_top5.csv)均未通过追加测试。[复筛排名](docs/l2_weighted_screen.csv)第 5 组在前五中平均 RMSE 最低、偏置起步单轮峰值最低（0.6064 A，前三为 0.6446 A），因此采用该组。详见[全量数据](docs/l2_weighted_results.json)。

|工况|v2.0 RMSE m|v2.1 RMSE m|v2.2 RMSE m|v2.2 最大绝对 z3 A|v2.2 超调 %|树莓派 step 中位/P95 ms|
|---|---:|---:|---:|---:|---:|---:|
|A 标称|0.04120|0.02717|0.02455|0.05693|2.55|11.05/11.18|
|B 重载、死区|0.09252|0.05548|0.05241|0.16592|4.11|11.03/11.57|
|C 低附着、死区|0.05347|0.03296|0.02777|0.08003|1.84|11.02/11.13|
|D 阶跃|0.04563|0.03077|0.03011|0.10155|13.43|11.01/11.11|

[三版本完整指标](docs/l2_weighted_comparison.csv)来自两个历史标签及当前参数。相对 v2.1，平均 RMSE 从 0.03660 降至 0.03371 m，末段均值从 0.03684 降至 0.03101 m，PWM 差分 RMS 从 0.9206 降至 0.8929，撤扰后与 A 位置差持续 ≤1 cm 的时间由 3.85 s 降为 0.15 s。B 的参考导数峰值从 1.667 增至 2.354 A/s，D 的位置峰值从 0.04359 增至 0.04541 m。两端单步 18/18、四工况 8000/8000、串口模拟 7/7、核心 58/58，ROS Noetic 正式路径导入通过。计时不含串口和 ROS 调度。

在仓库根目录复现（Python 3、NumPy、两个历史 Git 标签；不初始化 ROS 或串口）：

```bash
python -B ros_pi/diagnose_l2_exact.py
python -B ros_pi/sweep_l2_exact.py --verify
python -B ros_pi/verify_whitebox.py
python -B ros_pi/verify_serial_tx.py
python -B ros_pi/sweep_l2_weighted.py --workers 12
python -B ros_pi/screen_l2_offsets.py
```

## 以下仅适用于历史标签 v2.1-l2-online-rbf

以下参数、测试结果和部署步骤对应历史版本。请勿从实验分支执行下方发布命令。

四轮差速研究平台的 ROS Noetic 控制器。`feat/l2-online-rbf` 对应 `v2.1-l2-online-rbf`，`main` 保留 `v2.0-pure-whitebox`。部署依赖已有的 `blf_three_layer_1027` ROS 包及其生成的 `TrackingConfig`。不包含预训练权重、固件或原始 rosbag。

## 控制链路

`ros_pi/control_app.py` 在 20 Hz 反馈周期内解析遥测、校零并生成轨迹参考。第一级由位姿误差生成车体虚拟速度；第二级按牛顿欧拉方程计算左右侧目标电流；第三级反解电枢电压并量化为 PWM。四电机顺序 RF、RB、LF、LB，侧电流取同侧两电机的平均值。速度使用轮缘线速度，单位 m/s。

模式 0–3 在白盒 L2 力与力矩上加九节点高斯残差 `W.T @ phi([v,ω])`，并在参考导数中传递 `W_dot.T @ phi + W.T @ phi_dot`。梯度 `A.T @ q2`，泄漏投影律 `Proj(-phi (gamma * q_body)^T - leak W)`。每次启动从零开始，无离线训练。`control_trace.debug.l2_dynamics_mode` 为 `l2_online_rbf`，模式 4 仅运行 `kanayama_pi`。串口保留最新值单槽、AA57 写完后 10 ms 最小间隔、50 ms 保活、AA58/AA59 抢占、逐轮过流和超时保护。

γ=(0.8,1.2)，泄漏 0.20，内球半径 (4.0,0.35)，投影层厚 0.01，宽度 (0.20,0.25)。连续自适应项能抵消匹配的权重误差项；基线交叉项工程缩放、辅助系统平滑残差与采样误差使全闭环严格负定性仍未得到证明。见[审查报告](docs/l2_rbf_stability_audit.md)。

## 标称参数

| 层 | 参数 | 数值与来源 |
|---|---|---|
| 运动学 | 等效轮距 | 0.2669 m；不用于力矩换算 |
| L2 | M、Iz、物理半轮距、半轴距 | 2.45 kg、0.0160 kg·m²、0.095 m、0.050 m，沿用车体标称量 |
| L2 | μr、μl、Cv、Cw | 0.05、0.30、0、0，标称阻力模型 |
| L2 | εv、εω、阻力反馈、辅助增益 | 0.05 m/s、0.20 rad/s、0、[3.5, 3.5] |
| L2 | KF | 2 × 标称效率 0.70 × 19.5 = 27.30 N/A |
| L3 | R、Ke、a | 9.0 Ω、19.5 V/(m/s)、0.30，四轮统一标称值 |
| L3 | b、c、g、e | (1−a)/R = 0.07777777777777778、−bKe = −1.5166666666666666、0、0 |

电气模型为 `i[k+1] = a i[k] + b u[k] + c s[k]`。本版按 2026-12-15 悬空台架实验选定标称值，未用地面数据拟合这两层。实验没有堵转测阻；含滑行的动态合并回归在固定 a=0.30 时得到 57.34 Ω 和 11.78 V/(m/s)，对时序敏感，未用于部署。9 Ω 和 19.5 是工程取值，不能据此声称完成了独立电阻测量。见 [台架摘要](docs/bench_calib_summary.json)。

## 离线验证

仓库根目录，Python 3 + NumPy，保持断言启用。以下命令不初始化节点或打开串口。

```bash
python -B ros_pi/verify_whitebox.py
python -B ros_pi/verify_serial_tx.py
python -B ros_pi/sweep_l2_rbf.py --verify
# 重新扫描并刷新结果文件
python -B ros_pi/sweep_l2_rbf.py --workers 12
```

单步覆盖六种状态与 11.5/12.0/12.6 V。每工况 100 s、12 V、八字形半轴 3.5/1.5 m、0.20 m/s，冻结四轮拟合电流与 B5 机械模型，机械积分步长 1 ms。白盒对照为在线增益归零。表中为软件仿真，不代表实车验收。

| 工况 | 白盒 RMSE m | RBF RMSE m | 超调 % | 峰值 PWM | 峰值单轮 A | 最大绝对 z3 A |
|---|---:|---:|---:|---:|---:|---:|
| A 标称 | 0.04120 | 0.02717 | 3.73 | 131 | 0.1491 | 0.0880 |
| B 阻力 1.5 倍、质量加 0.5 kg、死区 | 0.09252 | 0.05548 | 5.99 | 155 | 0.2422 | 0.1636 |
| C 阻力 0.6 倍、死区 | 0.05347 | 0.03296 | 1.64 | 129 | 0.1170 | 0.0917 |
| D 35–65 s 额外阻力 0.8 N、偏航 +0.06 N·m | 0.04563 | 0.03077 | 13.43 | 131 | 0.2021 | 0.1148 |

死区按 RF/RB/LF/LB 扣除 0.25/0.80/0.25/0.55 V，过零截断。阶跃撤除后到与 A 轨迹位置差持续 ≤1 cm，恢复时间由 6.75 s 降至 3.85 s。48 组中 5 组达标，3 组非支配。见 [Top 5](docs/l2_rbf_top5.csv) 和[全部结果](docs/l2_rbf_sweep_results.json)。

## 同步与部署

目标主文件：`ubuntu@10.2.126.63:/home/ubuntu/ros_ws/src/blf_three_layer_1027_single/src/blf_three_layer_1027/control_app.py`。以下在 Git Bash 中从仓库根目录执行；远端需已有 ROS 环境，保持控制节点停止。先上传到独立目录，复测通过才替换。

```bash
set -e
host=ubuntu@10.2.126.63
stage=$(ssh "$host" 'mktemp -d /home/ubuntu/l2_rbf.XXXXXXXX')
scp -r ros_pi "$host:$stage/"
sha256sum ros_pi/control_app.py
ssh "$host" bash -s -- "$stage" <<'REMOTE'
set -e
source /opt/ros/noetic/setup.bash
source /home/ubuntu/ros_ws/devel/setup.bash
pkg=/home/ubuntu/ros_ws/src/blf_three_layer_1027_single
dst=$pkg/src/blf_three_layer_1027/control_app.py
cd "$1/ros_pi"
python3 -B verify_whitebox.py
python3 -B verify_serial_tx.py
python3 -B sweep_l2_rbf.py --verify
mkdir -p "$1/src/blf_three_layer_1027"
cp control_app.py "$1/src/blf_three_layer_1027/"
python3 -B -c 'import sys,runpy,blf_three_layer_1027 as p; p.__path__.insert(0,"."); sys.path.insert(0,"tests"); runpy.run_path("tests/test_core.py",run_name="__main__")'
if fuser /dev/ttySerial; then exit 1; fi
backup=$dst.bak_before_l2_rbf_$(date +%Y%m%d_%H%M%S)
test ! -e "$backup"
install -m 0444 "$dst" "$backup"
cp -a "$pkg/tests" "$1/tests_before"
install -m 0664 tests/*.py "$pkg/tests/"
install -m 0664 control_app.py "$dst.new"
mv -T "$dst.new" "$dst"
cmp control_app.py "$dst"
sha256sum "$backup" "$dst"
cd "$pkg"
python3 -B -c 'from blf_three_layer_1027 import control_app as m; print(m.__file__); assert m.ROS_AVAILABLE and m.DYNAMICS_LABEL=="l2_online_rbf"'
REMOTE
```

## 版本记录

| 日期 | Tag | control_app.py SHA-256 | 验证 |
|---|---|---|---|
| 2026-12-15 | `v1.2-before-pure-whitebox` | `ecce35c4bea71ca03f7cb8a22ce6991c1817693f216ac632510d69a6006c88de` | 线上备份基线；本地串口 7/7 |
| 2026-12-15 | `v2.0-pure-whitebox` | `5cab850d4a32e3566ad5d5374d1a6cf690ee1e38c68e5e6a6d57132888691ae0` | 本地和树莓派：18/18，闭环 2000/2000，串口 7/7，ROS 包单测 52/52；正式路径导入通过 |
| 2026-12-15 | `v2.1-l2-online-rbf` | `66195f6a981bc4dac9682e35dfc134886a6c7aedf7b53a232f8a53f0059ee5af` | 两端 18/18、8000/8000、串口 7/7、核心 56/56；ROS 正式路径导入通过 |
| 2026-12-15 | `v2.2-l2-rbf-exact-lyapunov` | `0551565461a3a34e5d074768b952e0dae1311066b581d6bdfc76cc683fadaee7` | 两端 18/18、8000/8000、串口 7/7、核心 58/58；ROS 正式路径导入通过 |

先本地回归，再在树莓派候选目录复测。部署后核对哈希和 ROS 导入，更新本表。检查 `git diff --cached` 后提交当前分支；发布时推送对应标签。回退时取对应标签的主文件和配套测试，按原版本验证流程恢复。
