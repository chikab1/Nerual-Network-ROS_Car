# Nerual-Network-ROS_Car

四轮差速研究平台的 ROS Noetic 控制器。此仓库跟踪树莓派控制主文件、离线回归及台架摘要；部署依赖已有的 `blf_three_layer_1027` ROS 包及其生成的 `TrackingConfig`。不包含固件、神经网络、原始 rosbag 或台架逐帧数据。

## 控制链路

`ros_pi/control_app.py` 在 20 Hz 反馈周期内解析遥测、校零并生成轨迹参考。第一级由位姿误差生成车体虚拟速度；第二级按牛顿欧拉方程计算左右侧目标电流；第三级反解电枢电压并量化为 PWM。四电机顺序 RF、RB、LF、LB，侧电流取同侧两电机的平均值。速度使用轮缘线速度，单位 m/s。

五种实验控制器仍由 `controller_mode` 选择，Kanayama + PI 自身不经过二、三层。三级控制器固定使用白盒模型，取消动力学命令行和 ROS 参数切换。`control_trace.debug.l2_dynamics_mode` 固定为 `pure_whitebox`。串口保留最新值单槽、AA57 写完后 10 ms 最小间隔、50 ms 保活、AA58/AA59 抢占、逐轮过流和超时保护。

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

仓库根目录，Python 3 + NumPy，保持断言启用。两项脚本均不初始化节点或打开串口。

```bash
python -B ros_pi/verify_whitebox.py
python -B ros_pi/verify_serial_tx.py
```

单步覆盖静止、直行、左右转、双侧偏慢和偏快，电压 11.5/12.0/12.6 V。闭环使用冻结的原四轮拟合电流模型和原 B5 机械模型，机械积分步长 1 ms，默认八字形 3.5 × 1.5 m 半轴、0.20 m/s、12 V。100 s 内位置 RMSE 0.04120 m、峰值 0.05420 m，峰值 PWM 130、单轮电流 0.14237 A、参考电流变化率 1.02508 A/s。结果为离线仿真，未验证真实负载。`ros_pi/tests/` 为已有 ROS 包的测试目录增量，旧地面对象仅在测试中使用。

## 同步与部署

目标主文件：`ubuntu@10.2.126.63:/home/ubuntu/ros_ws/src/blf_three_layer_1027_single/src/blf_three_layer_1027/control_app.py`。以下在 Git Bash 中从仓库根目录执行；远端需已有 ROS 环境，保持控制节点停止。先上传到独立目录，复测通过才替换。

```bash
set -e
host=ubuntu@10.2.126.63
stage=$(ssh "$host" 'mktemp -d /home/ubuntu/whitebox.XXXXXXXX')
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
mkdir -p "$1/src/blf_three_layer_1027"
cp control_app.py "$1/src/blf_three_layer_1027/"
python3 -B -c 'import sys,runpy,blf_three_layer_1027 as p; p.__path__.insert(0,"."); sys.path.insert(0,"tests"); runpy.run_path("tests/test_core.py",run_name="__main__")'
if fuser /dev/ttySerial; then exit 1; fi
backup=$dst.bak_before_pure_whitebox_$(date +%Y%m%d_%H%M%S)
test ! -e "$backup"
install -m 0444 "$dst" "$backup"
cp -a "$pkg/tests" "$1/tests_before"
install -m 0664 tests/*.py "$pkg/tests/"
install -m 0664 control_app.py "$dst.new"
mv -T "$dst.new" "$dst"
cmp control_app.py "$dst"
sha256sum "$backup" "$dst"
cd "$pkg"
python3 -B -c 'from blf_three_layer_1027 import control_app as m; print(m.__file__); assert m.ROS_AVAILABLE and m.DYNAMICS_LABEL=="pure_whitebox"'
REMOTE
```

## 版本记录

| 日期 | Tag | control_app.py SHA-256 | 验证 |
|---|---|---|---|
| 2026-12-15 | `v1.2-before-pure-whitebox` | `ecce35c4bea71ca03f7cb8a22ce6991c1817693f216ac632510d69a6006c88de` | 线上备份基线；本地串口 7/7 |
| 2026-12-15 | `v2.0-pure-whitebox` | `5cab850d4a32e3566ad5d5374d1a6cf690ee1e38c68e5e6a6d57132888691ae0` | 本地和树莓派：18/18，闭环 2000/2000，串口 7/7，ROS 包单测 52/52；正式路径导入通过 |

每次改动聚焦一个问题，先运行本地回归，再在树莓派候选目录复测。部署后核对哈希和 ROS 导入，更新本表与对应的测试数据。检查 `git diff --cached` 后执行 `git commit` 和 `git push origin main`；发布时新增标签并推送对应标签。常规开发不重写已发布历史。需要回退时取对应标签的主文件和配套测试，按原版本验证流程恢复。
