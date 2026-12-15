# Nerual-Network-ROS_Car

> **当前分支 `feat/l2-rbf-exact-lyapunov` 仅供离线诊断，未通过验收，禁止部署。** 2026-12-15：控制器标识 `l2_rbf_exact_g`。用 `G = A H⁻¹ P` 反解轮侧反馈和层间交叉项，L3 和辅助系统共用 `Gᵀq₂`。540 组中 0 组合格，四工况均在起步时失败。保持树莓派 v2.1。见[数学审查](docs/l2_rbf_stability_audit.md)、[三版本对照及故障分析](docs/l2_exact_diagnostics.md)、[扫描明细](docs/l2_exact_grid.csv)。

在仓库根目录复现（Python 3、NumPy、两个历史 Git 标签；不初始化 ROS 或串口）：

```bash
python -B ros_pi/diagnose_l2_exact.py
python -B ros_pi/sweep_l2_exact.py --verify  # 默认诊断点失败，预期退出码 1
python -B ros_pi/sweep_l2_exact.py --workers 12  # 重新生成扫描 CSV 和基线 JSON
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

先本地回归，再在树莓派候选目录复测。部署后核对哈希和 ROS 导入，更新本表。检查 `git diff --cached` 后执行 `git commit` 和 `git push origin feat/l2-online-rbf`；发布时推送对应标签。回退时取对应标签的主文件和配套测试，按原版本验证流程恢复。
