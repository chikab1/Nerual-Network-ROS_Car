#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三级 BLF + 光滑饱和 + 辅助系统：单文件 ROS 控制程序。

阅读顺序（Ctrl+F 搜索下列类名或函数名）：
  A. 参数区：悬空台架标称电气参数。
  B. GhostReference：生成幽灵车位姿及速度参考。
  C. CurrentZeroEstimator：停车时估计零偏，运动时冻结。
  D. Telemetry / FrameParser：解析 STM32 的 196 字节遥测帧。
  E. ThreeStageController：三级公式，重点看 outer() 和 step()。
  F. ControlEngine：启动、停止、校零、反馈检查与故障锁存。
  G. RosControllerNode：串口接收、控制计算、PWM 发送三个线程。
  H. TrackingPanel：RQT 参数、幽灵起点和启停按钮。

每个反馈周期的数据流：
  STM32 字节流 -> 帧解析 -> 电流校零 -> 位姿误差
  -> 第一级 [alpha_v, alpha_w] -> 右/左轮速参考
  -> 第二级 右/左电流参考 -> 第三级 电压 -> PWM -> STM32。

公式定位：
  outer()：论文位置势函数、车体系误差、第一级 tanh。
  step()：当前实测反馈、直接参考、第二/三级 BLF、解析参考导数与 PWM 换算。
  auxiliary_update()：论文分段辅助系统与 RK4 离散化。

约定：侧向量均按 [右, 左] 排列，四电机按 [RF, RB, LF, LB] 排列；
轮速为 m/s，角度为 rad，电流为 A，电压为 V，PWM 范围 [-255, 255]。
第二级使用标称牛顿欧拉，第三级使用四轮对称的电枢模型。
硬件输出由启动流程控制；参数页的 Stop 模式会立即清零输出。
"""

import binascii
from blf_three_layer_1027 import field_meta

FIELD = dict(variant='B', version='v2.3-l2-rbf-l3-kvl')
ACTIVE_VERSION = "B | v2.3_dual_nn (L2-RBF+L3-KVL)"
import hashlib
import io
from pathlib import Path as FilePath
import json
import math
import struct
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace

import numpy as np

def json_default(value):
    """Convert NumPy data to native JSON values."""
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError("unsupported JSON type: " + type(value).__name__)


def json_text(value):
    """Serialize diagnostics without allowing non-finite values."""
    return json.dumps(value, allow_nan=False, default=json_default)


def diagnostic_json(value):
    """诊断数据中的非有限数值用 null 表示，避免中断发布线程。"""
    def clean(item):
        if isinstance(item, np.ndarray):
            return clean(item.tolist())
        if isinstance(item, np.generic):
            return clean(item.item())
        if isinstance(item, dict):
            return {str(key): clean(val) for key, val in item.items()}
        if isinstance(item, (list, tuple)):
            return [clean(val) for val in item]
        if isinstance(item, float) and not math.isfinite(item):
            return None
        return item
    return json_text(clean(value))


ROS_AVAILABLE = False
ROS_IMPORT_ERROR = None
try:
    import rospy
    import serial
    from dynamic_reconfigure.server import Server
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Path
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import Trigger, TriggerResponse
    from blf_three_layer_1027.cfg import TrackingConfig

    ROS_AVAILABLE = True
except ImportError as exc:
    ROS_IMPORT_ERROR = exc
    rospy = None
    serial = None

QT_AVAILABLE = False
try:
    from dynamic_reconfigure.client import Client
    from python_qt_binding.QtCore import QObject, Signal, QTimer
    from python_qt_binding.QtGui import QKeySequence
    from python_qt_binding.QtWidgets import (
        QWidget,
        QVBoxLayout,
        QGridLayout,
        QFormLayout,
        QLabel,
        QPushButton,
        QDoubleSpinBox,
        QComboBox,
        QCheckBox,
    )
    from rqt_gui_py.plugin import Plugin

    QT_AVAILABLE = ROS_AVAILABLE
except ImportError:
    QT_AVAILABLE = False


# ================================================================
# A. 19 包循迹工作区 OLS 参数与硬件验证门控
# ================================================================
CONTROLLER_MODES = (
    ("proposed", "Proposed (BLF+FlatTop+Aux)"),
    ("blf_tanh_aux", "BLF + Tanh + Aux"),
    ("blf_no_aux", "BLF + FlatTop (No Aux)"),
    ("no_blf_backstepping", "No-BLF Backstepping"),
    ("kanayama_pi", "Kanayama + Wheel PI"),
)


def controller_mode_tags(config):
    mode = int(config.controller_mode)
    return dict(controller_mode_id=mode, controller_mode=CONTROLLER_MODES[mode][0],
                controller_mode_label=CONTROLLER_MODES[mode][1],
                blf_enabled=mode in (0, 1, 2), auxiliary_enabled=mode in (0, 1, 3))


def controller_mode_snapshot(config, stamp_ros_s):
    mode = int(config.controller_mode)
    saturation = "tanh" if mode == 1 else (
        "flattop" if mode in (0, 2, 3) else config.saturation_mode)
    return dict(controller_mode_tags(config), saturation_mode=saturation,
                saturation_gamma=config.saturation_gamma,
                kanayama_pi_params=dict(kx_kan=config.kx_kan, ky_kan=config.ky_kan,
                                        ktheta_kan=config.ktheta_kan,
                                        Kp_w=config.kp_w, Ki_w=config.ki_w),
                stamp_ros_s=stamp_ros_s)


# 2026-12-15 悬空台架选定标称值：R_nom = 9.0 Ω，Ke_nom = 19.5 V/(m/s)。
# a = 0.30，b = (1-a)/R_nom，c = -b*Ke_nom；四轮均无符号项和偏置。
CURRENT_COEFFICIENTS = [
    [0.30, 0.07777777777777778, -1.5166666666666666, 0.0, 0.0]
    for _ in range(4)
]
MEASURED_FILTER_ALPHA = 0.1


# ================================================================
# B. 幽灵车轨迹与角度工具
# ================================================================
def wrap(angle):
    """将角度归一化到 [-pi, pi)，避免跨越正负 pi 时误差跳变。"""
    return (angle + math.pi) % (2 * math.pi) - math.pi


PATH_MODES = ("stop", "line", "circle", "figure8")
_ARC_NODES, _ARC_WEIGHTS = np.polynomial.legendre.leggauss(12)


class GhostReference:
    """保存固定起点，生成恒弧长速度的直线、圆或平滑 8 字形参考。"""

    def __init__(
        self, origin, mode="circle", speed=0.20, radius=2.5,
        figure8_a=3.5, figure8_b=1.5, startup_accel_mps2=None,
    ):
        """校验路径与曲率门控，保存起点；圆轨迹固定顺时针。"""
        self.origin = np.asarray(origin, dtype=float).copy()
        if self.origin.shape != (3,) or not np.isfinite(self.origin).all():
            raise ValueError("invalid ghost origin")
        if mode not in PATH_MODES or not 0 <= speed <= 0.4:
            raise ValueError("invalid mode/speed")
        if not 1.5 <= radius <= 10.0:
            raise ValueError("invalid radius")
        self.mode = mode
        self.speed = float(speed)
        if mode == "figure8" and startup_accel_mps2 is None:
            startup_accel_mps2 = 0.40
        self.ramp_s = (1.875 * self.speed / startup_accel_mps2
                       if startup_accel_mps2 is not None else 0.0)
        self.radius = float(radius)
        self.direction = -1.0
        if not 1.5 <= figure8_a <= 6.0 or not 0.6 <= figure8_b <= 3.0:
            raise ValueError("Figure-8 requires a=1.5-6 m and b=0.6-3 m.")
        self.figure8_a, self.figure8_b = float(figure8_a), float(figure8_b)
        if mode == "figure8":
            self._figure8_heading = math.atan2(2.0 * self.figure8_b, self.figure8_a)
            # kappa^2 = 4*a^2*b^2*u*(3-2*u)^2 / h(u)^3, u=sin(p)^2.
            # Check every stationary point, not just a sampled curvature grid.
            poly = np.polynomial.Polynomial
            a, b = self.figure8_a, self.figure8_b
            h = poly([a*a + 4*b*b, -a*a - 16*b*b, 16*b*b])
            n = poly([0.0, 9.0, -12.0, 4.0])
            roots = (n.deriv()*h - 3.0*n*h.deriv()).roots()
            candidates = [0.0, 1.0] + [float(r.real) for r in roots
                if abs(r.imag) < 1.0e-9 and 0.0 < r.real < 1.0]
            self.figure8_max_curvature = math.sqrt(max(
                max(0.0, 4*a*a*b*b*float(n(u))/float(h(u))**3)
                for u in candidates))
            self.figure8_min_radius = 1.0 / self.figure8_max_curvature
            if self.figure8_min_radius < 0.70:
                raise ValueError("Figure-8 minimum radius must be >= 0.70 m.")
            if self.figure8_max_curvature * self.speed > 0.30:
                raise ValueError("Figure-8 peak angular speed must be <= 0.30 rad/s.")
            # Small integration panels keep 12-point quadrature accurate even
            # near the narrowest admissible bends; built only when configured.
            self._figure8_phases = np.linspace(0.0, 2.0*math.pi, 129)
            self._figure8_lengths = np.r_[0.0, np.cumsum([
                self._figure8_integral(lo, hi) for lo, hi in
                zip(self._figure8_phases[:-1], self._figure8_phases[1:])])]
            self.figure8_length = float(self._figure8_lengths[-1])

    def _figure8_metric(self, phase):
        return np.hypot(self.figure8_a * np.cos(phase),
                        2.0 * self.figure8_b * np.cos(2.0*phase))

    def _figure8_integral(self, lo, hi):
        half = 0.5 * (hi - lo)
        phase = lo + half * (1.0 + _ARC_NODES)
        return half * float(_ARC_WEIGHTS @ self._figure8_metric(phase))

    def _figure8_arc(self, phase):
        """Arc length from p=0, including complete periods (read-only)."""
        turns, local = divmod(float(phase), 2.0*math.pi)
        index = min(int(np.searchsorted(self._figure8_phases, local, side="right"))-1, 127)
        return (turns*self.figure8_length + self._figure8_lengths[index]
                + self._figure8_integral(self._figure8_phases[index], local))

    def _figure8_phase(self, distance):
        """Invert one period with bracketed Newton; absolute residual < 1e-12 m."""
        target = float(distance) % self.figure8_length
        index = min(int(np.searchsorted(self._figure8_lengths, target, side="right"))-1, 127)
        lo, hi = self._figure8_phases[index:index+2]
        base = self._figure8_lengths[index]
        phase = lo + (hi-lo)*(target-base)/(self._figure8_lengths[index+1]-base)
        for _ in range(12):
            error = base + self._figure8_integral(self._figure8_phases[index], phase) - target
            if abs(error) < 1.0e-12:
                return float(phase)
            if error > 0.0:
                hi = phase
            else:
                lo = phase
            proposed = phase - error/float(self._figure8_metric(phase))
            phase = proposed if lo < proposed < hi else 0.5*(lo+hi)
        raise ValueError("figure8_arc_inversion_did_not_converge")

    def _sample_figure8(self, distance):
        p = self._figure8_phase(distance)
        a, b = self.figure8_a, self.figure8_b
        x, y = a*math.sin(p), b*math.sin(2.0*p)
        vx, vy = a*math.cos(p), 2.0*b*math.cos(2.0*p)
        ax, ay = -x, -4.0*y
        jx, jy = -vx, -4.0*vy
        sx, sy = x, 16.0*y
        h = vx*vx + vy*vy
        q = vx*ax + vy*ay
        qp = ax*ax + ay*ay + vx*jx + vy*jy
        n = vx*ay - vy*ax
        np_ = vx*jy - vy*jx
        npp = ax*jy - ay*jx + vx*sy - vy*sx
        g = math.sqrt(h)
        curvature = n / g**3
        kp = np_ / g**3 - 3.0*n*q / g**5
        kpp = (npp / g**3 - (6.0*np_*q + 3.0*n*qp) / g**5
               + 15.0*n*q*q / g**7)
        curvature_s = kp / g
        curvature_ss = kpp / h - kp*q / h**2
        c, s = math.cos(self._figure8_heading), math.sin(self._figure8_heading)
        return (c*x+s*y, -s*x+c*y, math.atan2(vy, vx)-self._figure8_heading,
                curvature, curvature_s, curvature_ss)

    def _motion(self, t):
        if t >= self.ramp_s:
            return self.speed * (t - 0.5 * self.ramp_s), self.speed, (0.0, 0.0)
        # Quintic speed: acceleration and its derivative vanish at both ends.
        u = t / self.ramp_s
        v = self.speed * u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
        a = self.speed / self.ramp_s * 30.0 * u**2 * (1.0 - u)**2
        j = self.speed / self.ramp_s**2 * 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)
        distance = self.speed * self.ramp_s * u**4 * (2.5 - 3.0 * u + u**2)
        return distance, v, (a, j)

    def sample(self, elapsed_s):
        return self.sample_with_angular_derivatives(elapsed_s)[0]

    def sample_with_angular_derivatives(self, elapsed_s):
        reference, _, angular = self.sample_with_derivatives(elapsed_s)
        return reference, angular

    def sample_with_derivatives(self, elapsed_s):
        """根据经过时间计算幽灵车参考位姿及其线速度、角速度。"""
        t = max(float(elapsed_s), 0.0)
        if self.mode == "stop":
            return np.array(
                [self.origin[0], self.origin[1], self.origin[2], 0.0, 0.0]
            ), (0.0, 0.0), (0.0, 0.0)
        distance, speed, linear_derivatives = self._motion(t)
        curvature_s = curvature_ss = 0.0
        if self.mode == "line":
            local_x, local_y, angle, curvature = distance, 0.0, 0.0, 0.0
        elif self.mode == "figure8":
            local_x, local_y, angle, curvature, curvature_s, curvature_ss = self._sample_figure8(distance)
        else:
            curvature = self.direction / self.radius
            angle = curvature * distance
            local_x = math.sin(angle) / curvature
            local_y = (1.0 - math.cos(angle)) / curvature
        a, j = linear_derivatives
        omega = curvature * speed
        angular_derivatives = (curvature_s * speed**2 + curvature * a,
                               curvature_ss * speed**3 + 3.0 * curvature_s * speed * a + curvature * j)
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return np.array(
            [
                self.origin[0] + c * local_x - s * local_y,
                self.origin[1] + s * local_x + c * local_y,
                wrap(self.origin[2] + angle),
                speed,
                omega,
            ]
        ), linear_derivatives, angular_derivatives


# ================================================================
# C. 电流零偏估计
# ================================================================
class CurrentZeroEstimator:
    """保持 STM32 已有电流滤波，只在连续稳定的零 PWM 停车段估计零偏。"""

    def __init__(self, dwell_s=3.0, window_s=1.0, noise_span_a=0.010):
        """设置停车等待时间、历史窗口及可接受噪声，并清零四路偏置。"""
        self.dwell_s = float(dwell_s)
        self.window_s = float(window_s)
        self.noise_span_a = float(noise_span_a)
        self.offset = np.zeros(4)
        self.valid = False
        self.samples = deque()
        self.stationary_since = None
        self.previous_time = None
        self.calibration_updates = 0

    def reset(self):
        """将估计器或控制器内部状态恢复到安全初始状态。"""
        self.__init__(self.dwell_s, self.window_s, self.noise_span_a)

    def update(
        self, time_s, current_a, wheel_mps, applied_pwm, gyro_radps, allow_learning=True
    ):
        """按静止判据更新偏置，返回四路去偏电流和校零有效标志。"""
        raw = np.asarray(current_a, dtype=float)
        wheel = np.asarray(wheel_mps, dtype=float)
        pwm = np.asarray(applied_pwm, dtype=float)
        if raw.shape != (4,) or not np.isfinite(raw).all():
            raise ValueError("invalid four-channel current")

        dt = 0.0 if self.previous_time is None else time_s - self.previous_time
        continuous = self.previous_time is None or 0.0 < dt <= 0.15
        self.previous_time = time_s
        stationary = (
            allow_learning
            and continuous
            and np.isfinite(wheel).all()
            and np.isfinite(pwm).all()
            and np.isfinite(gyro_radps)
            and np.max(np.abs(pwm)) < 0.5
            and np.max(np.abs(wheel)) <= 0.005
            and abs(gyro_radps) <= 0.04
        )
        if not stationary:
            self.stationary_since = None
            self.samples.clear()
            return raw - self.offset, self.valid

        if self.stationary_since is None:
            self.stationary_since = time_s
        self.samples.append((time_s, raw.copy()))
        while self.samples and time_s - self.samples[0][0] > self.window_s:
            self.samples.popleft()

        if time_s - self.stationary_since < self.dwell_s or len(self.samples) < 15:
            return raw - self.offset, self.valid

        values = np.asarray([sample[1] for sample in self.samples])
        span = np.quantile(values, 0.95, axis=0) - np.quantile(values, 0.05, axis=0)
        if np.max(span) <= self.noise_span_a:
            candidate = np.median(values, axis=0)
            if not self.valid:
                self.offset = candidate
                self.valid = True
            else:
                # Two-second convergence, capped at 2 mA/s during the stop.
                change = (1.0 - np.exp(-max(dt, 0.0) / 2.0)) * (candidate - self.offset)
                self.offset += np.clip(change, -0.002 * dt, 0.002 * dt)
            self.calibration_updates += 1
        return raw - self.offset, self.valid


class CausalYawFilter:
    """单级低通诊断；当前实测反馈版不将其输出送入控制器。

    B1 策略：每个控制帧按 F4 时钟递推，包括输入保持的帧。
    公式 alpha=dt/(tau+dt)，y=y_prev+alpha*(raw-bias-y_prev)。
    bias 默认为零，只允许填入经核实的静止零偏，运行中不自适应学习。
    tau=0 可关闭滤波；重启、丢帧或长间断后使用当前输入重新初始化。
    """

    def __init__(self, tau_s=0.05, bias_rad_s=0.0):
        """校验参数并建立独立滤波状态。"""
        self.tau_s = float(tau_s)
        self.bias_rad_s = float(bias_rad_s)
        if not math.isfinite(self.tau_s) or not 0.0 <= self.tau_s <= 0.2:
            raise ValueError("yaw_filter_tau_s must be finite and in [0, 0.2]")
        if not math.isfinite(self.bias_rad_s) or abs(self.bias_rad_s) > 0.1:
            raise ValueError("yaw_gyro_bias_rad_s must be finite and in [-0.1, 0.1]")
        self.value = None
        self.tick_ms = None
        self.sequence = None
        self.diagnostic = {}

    def update(self, raw_rad_s, tick_ms, sequence):
        """只使用当前/历史数据，重复序号不递推；按模 2^32 处理毫秒回绕。"""
        raw = float(raw_rad_s)
        if not math.isfinite(raw):
            raise ValueError("nonfinite gyro input")
        tick_ms, sequence = int(tick_ms), int(sequence)
        if self.sequence == sequence:
            return self.value
        dt = None if self.tick_ms is None else ((tick_ms - self.tick_ms) & 0xffffffff) / 1000.0
        continuous = (self.sequence is not None and
                      ((sequence - self.sequence) & 0xffffffff) == 1 and
                      dt is not None and 0.0 < dt < 0.2)
        sample = raw - self.bias_rad_s
        if not continuous or self.tau_s == 0.0:
            self.value = sample
        else:
            alpha = dt / (self.tau_s + dt)
            self.value += alpha * (sample - self.value)
        self.tick_ms, self.sequence = tick_ms, sequence
        self.diagnostic = dict(
            sequence=sequence, mcu_tick_ms=tick_ms,
            raw_rad_s=raw, bias_rad_s=self.bias_rad_s,
            predictor_input_rad_s=float(self.value),
            tau_s=self.tau_s, dt_s=dt, reset=not continuous,
            strategy="B1_control_period", raw_preserved=True,
            used_by_controller=False,
        )
        return self.value


class HeadingBiasKalmanFilter:
    """严格因果 2 状态 [delta_theta, delta_theta_dot] 航向偏差与漂移率卡尔曼滤波器。

    融合航向 theta_fused = wrap(theta_imu + delta_theta_out)，其中状态 x[1] 吸收
    静态陀螺零偏漂移与慢变标度误差；量测采用 W=10 帧 (0.5 s) 滑窗中点补偿 RTK 弦向角，
    经严格门控、弯道自适应降权与输出斜率限幅 (<= 4.0 deg/s 且单步 <= 0.20 deg) 后输出。
    """

    def __init__(
        self,
        window_frames=10,
        sigma_a=0.001,
        max_bias_rate_dps=4.0,
        max_step_deg=0.20,
        max_drift_rad_s=0.02,
        min_speed_mps=0.10,
        min_chord_m=0.08,
        max_window_dyaw_deg=25.0,
        max_innovation_deg=20.0,
        base_meas_std_deg=4.0,
        turn_meas_std_deg=15.0,
        turn_omega_ref_rad_s=0.25,
        p0_bias_deg=10.0,
        p0_drift_dps=0.20,
    ):
        self.window_frames = int(window_frames)
        self.sigma_a = float(sigma_a)
        self.max_bias_rate_rad_s = math.radians(float(max_bias_rate_dps))
        self.max_step_rad = math.radians(float(max_step_deg))
        self.max_drift_rad_s = float(max_drift_rad_s)
        self.min_speed_mps = float(min_speed_mps)
        self.min_chord_m = float(min_chord_m)
        self.max_window_dyaw_rad = math.radians(float(max_window_dyaw_deg))
        self.max_innovation_rad = math.radians(float(max_innovation_deg))
        self.base_meas_var = math.radians(float(base_meas_std_deg)) ** 2
        self.turn_meas_std_rad = math.radians(float(turn_meas_std_deg))
        self.turn_omega_ref_rad_s = float(turn_omega_ref_rad_s)
        self.p0_bias_var = math.radians(float(p0_bias_deg)) ** 2
        self.p0_drift_var = math.radians(float(p0_drift_dps)) ** 2
        if self.window_frames < 2 or self.window_frames % 2 != 0:
            raise ValueError("window_frames must be an even integer >= 2")
        if not math.isfinite(self.sigma_a) or self.sigma_a < 0.0:
            raise ValueError("sigma_a must be finite and non-negative")
        self.reset()

    def reset(self):
        """清空滤波器状态与历史滑窗。"""
        self.x = np.zeros(2, dtype=float)
        self.P = np.array(
            [[self.p0_bias_var, 0.0], [0.0, self.p0_drift_var]], dtype=float
        )
        self.output_bias_rad = 0.0
        self.history = deque(maxlen=self.window_frames + 1)
        self.last_tick_ms = None
        self.last_sequence = None
        self.updates = 0
        self.last_step_deg = 0.0
        self.last_raw_yaw_rad = None
        self.last_fused_yaw_rad = None

    def update(
        self,
        x_rtk,
        y_rtk,
        raw_yaw_rad,
        forward_speed_mps,
        yaw_rate_rad_s,
        rtk_quality,
        tick_ms,
        sequence,
    ):
        """严格因果单步递推并返回融合后航向 theta_fused (rad)。"""
        x_rtk = float(x_rtk)
        y_rtk = float(y_rtk)
        raw_yaw = float(raw_yaw_rad)
        v_fwd = float(forward_speed_mps)
        yaw_rate = float(yaw_rate_rad_s)
        if not (
            math.isfinite(x_rtk)
            and math.isfinite(y_rtk)
            and math.isfinite(raw_yaw)
            and math.isfinite(v_fwd)
            and math.isfinite(yaw_rate)
        ):
            raise ValueError("nonfinite heading KF input")

        tick_ms, sequence = int(tick_ms), int(sequence)
        rtk_q = 0 if rtk_quality is None else int(rtk_quality)
        if self.last_sequence == sequence:
            return wrap(raw_yaw + self.output_bias_rad)

        prev_out = self.output_bias_rad
        dt = (
            None
            if self.last_tick_ms is None
            else ((tick_ms - self.last_tick_ms) & 0xffffffff) / 1000.0
        )
        continuous = (
            self.last_sequence is not None
            and ((sequence - self.last_sequence) & 0xffffffff) == 1
            and dt is not None
            and 0.0 < dt < 0.2
        )
        if not continuous:
            if self.last_sequence is not None:
                self.reset()
                prev_out = 0.0
            dt_eff = 0.05
            x0, x1 = float(self.x[0]), float(self.x[1])
            p00, p01, p11 = (
                float(self.P[0, 0]),
                float(self.P[0, 1]),
                float(self.P[1, 1]),
            )
        else:
            dt_eff = dt
            x0, x1 = float(self.x[0]), float(self.x[1])
            p00, p01, p11 = (
                float(self.P[0, 0]),
                float(self.P[0, 1]),
                float(self.P[1, 1]),
            )
            # Constant-velocity predict: F = [[1, dt], [0, 1]], Q = sigma_a^2 [[dt^3/3, dt^2/2], [dt^2/2, dt]]
            sa2 = self.sigma_a * self.sigma_a
            dt2 = dt_eff * dt_eff
            x0 = wrap(x0 + dt_eff * x1)
            x1 = max(-self.max_drift_rad_s, min(self.max_drift_rad_s, x1))
            p00_n = p00 + 2.0 * dt_eff * p01 + dt2 * p11 + sa2 * (dt2 * dt_eff / 3.0)
            p01_n = p01 + dt_eff * p11 + sa2 * (dt2 * 0.5)
            p11_n = p11 + sa2 * dt_eff
            p00, p01, p11 = p00_n, p01_n, p11_n

        self.last_tick_ms = tick_ms
        self.last_sequence = sequence
        self.history.append((x_rtk, y_rtk, raw_yaw, rtk_q, v_fwd, tick_ms))

        if len(self.history) == self.window_frames + 1:
            oldest = self.history[0]
            newest = self.history[-1]
            mid = self.history[self.window_frames // 2]
            dt_win = ((newest[5] - oldest[5]) & 0xffffffff) / 1000.0
            rtk_ok = all(item[3] == 4 for item in self.history)
            if rtk_ok and 0.25 <= dt_win <= 0.80:
                v_sum = 0.0
                v_min = float("inf")
                for item in self.history:
                    vi = item[4]
                    v_sum += vi
                    if vi < v_min:
                        v_min = vi
                v_mean = v_sum / len(self.history)
                dx = newest[0] - oldest[0]
                dy = newest[1] - oldest[1]
                chord = math.hypot(dx, dy)
                d_yaw = wrap(newest[2] - oldest[2])
                if (
                    v_mean >= self.min_speed_mps
                    and v_min >= 0.0
                    and chord >= self.min_chord_m
                    and abs(d_yaw) <= self.max_window_dyaw_rad
                ):
                    psi_rtk = math.atan2(dy, dx)
                    innovation = wrap(psi_rtk - mid[2] - x0)
                    if abs(innovation) <= self.max_innovation_rad:
                        omega_abs = max(abs(yaw_rate), abs(d_yaw / dt_win))
                        turn_std = (
                            self.turn_meas_std_rad
                            * omega_abs
                            / self.turn_omega_ref_rad_s
                        )
                        r_var = self.base_meas_var + turn_std * turn_std
                        S = p00 + r_var
                        k0 = p00 / S
                        k1 = p01 / S
                        x0 = wrap(x0 + k0 * innovation)
                        x1 = max(
                            -self.max_drift_rad_s,
                            min(self.max_drift_rad_s, x1 + k1 * innovation),
                        )
                        # Joseph form: P = (I - K H) P (I - K H)^T + K K^T R, H = [1, 0]
                        a = 1.0 - k0
                        p00_u = a * a * p00 + k0 * k0 * r_var
                        p01_u = a * (p01 - k1 * p00) + k0 * k1 * r_var
                        p11_u = (
                            k1 * k1 * p00
                            - 2.0 * k1 * p01
                            + p11
                            + k1 * k1 * r_var
                        )
                        p00, p01, p11 = p00_u, p01_u, p11_u
                        self.updates += 1

        self.x[0] = x0
        self.x[1] = x1
        self.P[0, 0] = p00
        self.P[0, 1] = p01
        self.P[1, 0] = p01
        self.P[1, 1] = p11

        max_step = min(self.max_bias_rate_rad_s * dt_eff, self.max_step_rad)
        delta_bias = wrap(x0 - prev_out)
        step_rad = max(-max_step, min(max_step, delta_bias))
        self.output_bias_rad = wrap(prev_out + step_rad)
        self.last_step_deg = math.degrees(abs(step_rad))
        fused_yaw = wrap(raw_yaw + self.output_bias_rad)
        self.last_raw_yaw_rad = raw_yaw
        self.last_fused_yaw_rad = fused_yaw
        return fused_yaw


# ================================================================
# D. STM32 串口协议与遥测解析
# ================================================================
FRAME_FORMAT = "<2B29f19I2B"
FRAME_SIZE = struct.calcsize(FRAME_FORMAT)
TIMING_FORMAT = "<2sBB16I4hH2s"
TIMING_SIZE = struct.calcsize(TIMING_FORMAT)
TIMING_NAMES = (
    "telemetry_sequence", "f4_snapshot_tick_ms", "encoder_received_sequence",
    "encoder_f1_sample_tick_ms", "encoder_window_ms", "encoder_f4_receive_tick_ms",
    "encoder_processed_sequence", "encoder_processed_f1_tick_ms",
    "pwm_f4_sent_sequence", "pwm_f4_sent_tick_ms", "pwm_ack_sequence",
    "pwm_ack_f1_apply_tick_ms", "pwm_ack_f4_receive_tick_ms", "pwm_ack_count",
    "pwm_ack_timeout_count", "flags",
)
IMU_DIAGNOSTICS_SIZE = 84
IMU_DIAGNOSTICS_NAMES = (
    "telemetry_sequence", "f4_snapshot_tick_ms", "gyro_sequence",
    "last_gyro_rx_tick_ms", "gyro_age_ms", "period_last_ms", "period_min_ms",
    "period_max_ms", "checksum_errors", "uart_errors", "same_value_frames",
    "angle_sequence", "last_angle_rx_tick_ms", "angle_age_ms", "gyro_valid",
    "receive_events",
)
MOTORS = ("rf", "rb", "lf", "lb")
# 浮点区索引（与 Core/Inc/raspy.h 对照）：
#  0:3 加速度(g)，3:6 陀螺仪(度/s)，6:10 原始 IMU 四元数；
#  10 real_yaw(度)，11:15 四轮速度(m/s)，15:19 四路滤波电流(mA)；
#  19 电池电压(V)，20:23 GPS 局部 x/y/高度(m)，23:27 四路 PWM；
#  27:29 F4 历史名义共模/差模 PWM（本控制器不作为反馈使用）。
# 整数区 c[0] 帧序号，c[1] MCU 毫秒时钟，c[2:11] GPS 诊断，
# c[11:19] 编码器诊断；c[18] 为最新编码器数据年龄(ms)。
# 全部字段经 ~telemetry_wire 发布；未使用的姿态/加速度/诊断量不送入控制公式。


@dataclass(frozen=True)
class Telemetry:
    """保存一帧原始字段，通过只读属性做协议索引和单位转换。"""

    floats: tuple
    counters: tuple
    received_s: float

    @property
    def pose(self):
        """返回 STM32 局部坐标系位姿 [x, y, yaw]，角度单位为弧度。"""
        # f[10] 是 F4 标定的 real_yaw（度）；f[20:22] 是局部 x、y（米）。
        return np.array(
            [self.floats[20], self.floats[21], math.radians(self.floats[10])]
        )

    @property
    def wheel(self):
        """返回四个编码器换算后的轮速反馈，单位为 m/s。"""
        # f[11:15] 已由 STM32 换算为 m/s，顺序为 RF、RB、LF、LB。
        return np.array(self.floats[11:15])

    @property
    def current(self):
        """返回四路电流反馈，协议中的 mA 数值转换为 A。"""
        # f[15:19] 是 STM32 上传的滤波电流（mA），除以 1000 后参与控制。
        return np.array(self.floats[15:19]) / 1000.0

    @property
    def battery(self):
        """返回本帧电池电压，单位为 V。"""
        # f[19] 是电池电压（V），用于电压/PWM 比例换算。
        return self.floats[19]

    @property
    def pwm(self):
        """返回 STM32 回报的四路实际 PWM 命令。"""
        # f[23:27] 是 MCU 回报的四路已应用 PWM，不使用主机期望值代替。
        return np.array(self.floats[23:27])

    @property
    def yaw_rate(self):
        """返回按车体坐标方向约定修正后的 IMU z 轴角速度，单位为 rad/s。"""
        # f[5] 是 gyro_z（度/s）；按既有安装轴向约定取负，转换为 rad/s。
        return -math.radians(self.floats[5])

    @property
    def sequence(self):
        """返回 STM32 遥测帧序号，用于检查丢帧和乱序。"""
        return self.counters[0]

    @property
    def tick_ms(self):
        """返回 STM32 单调时钟计数，单位为毫秒。"""
        return self.counters[1]

    @property
    def encoder_age_ms(self):
        """返回编码器数据在 STM32 侧的年龄，单位为毫秒。"""
        return self.counters[18]


class FrameParser:
    """有界串口增量解析器；遇到噪声或坏帧后重新同步。

    当前 STM32 协议没有 CRC。帧头、帧尾和范围检查不能发现所有数值合理的
    比特错误，这是现有串口协议的限制。
    """

    def __init__(self):
        """初始化字节缓存及坏帧计数；允许串口分批到达。"""
        self.buffer = bytearray()
        self.rejected = 0
        self.timing_rejected = 0
        self.timing_frames = []
        self.health_frames = []
        self.ack_frames = []
        self.link_rejected = 0
        self.imu_rejected = 0
        self.imu_frames = []
        self.calibration_frames = []
        self.calibration_rejected = 0

    def feed(self, data, now=None):
        """把新字节追加到缓存并尽可能解析出所有完整遥测帧。"""
        self.buffer.extend(data)
        frames = []
        self.timing_frames = []
        self.health_frames = []
        self.ack_frames = []
        self.imu_frames = []
        self.calibration_frames = []
        now = time.monotonic() if now is None else now
        while len(self.buffer) >= 2:
            offset = self.buffer.find(b"\xaa")
            if offset < 0:
                self.buffer[:] = self.buffer[-1:]
                break
            if offset:
                del self.buffer[:offset]
            if len(self.buffer) < 2:
                break
            if self.buffer[1] == 0x5E:
                if len(self.buffer) < 64:
                    break
                decoded = self.decode_calibration(bytes(self.buffer[:64]), now)
                if decoded is None:
                    self.calibration_rejected += 1
                    del self.buffer[0]
                else:
                    self.calibration_frames.append(decoded)
                    del self.buffer[:64]
                continue
            if self.buffer[1] == 0x5D:
                if len(self.buffer) < IMU_DIAGNOSTICS_SIZE:
                    break
                packet = bytes(self.buffer[:IMU_DIAGNOSTICS_SIZE])
                decoded = self.decode_imu(packet, now)
                if decoded is None:
                    self.imu_rejected += 1
                    del self.buffer[0]
                else:
                    self.imu_frames.append(decoded)
                    del self.buffer[:IMU_DIAGNOSTICS_SIZE]
                continue
            if self.buffer[1] in (0x5B, 0x5C):
                kind = self.buffer[1]
                size = 96 if kind == 0x5B else 180
                if len(self.buffer) < size:
                    break
                packet = bytes(self.buffer[:size])
                decoded = self.decode_link(packet, now)
                if decoded is None:
                    self.link_rejected += 1
                    del self.buffer[0]
                else:
                    (self.health_frames if kind == 0x5B else self.ack_frames).append(decoded)
                    del self.buffer[:size]
                continue
            if self.buffer[1] == 0x56:
                if len(self.buffer) < TIMING_SIZE:
                    break
                timing = self.decode_timing(bytes(self.buffer[:TIMING_SIZE]), now)
                if timing is None:
                    self.timing_rejected += 1
                    del self.buffer[0]
                else:
                    self.timing_frames.append(timing)
                    del self.buffer[:TIMING_SIZE]
                continue
            if self.buffer[1] != 0x55:
                del self.buffer[0]
                continue
            if len(self.buffer) < FRAME_SIZE:
                break
            candidate = bytes(self.buffer[:FRAME_SIZE])
            frame = self.decode(candidate, now)
            if frame is None:
                self.rejected += 1
                del self.buffer[0]
                continue
            del self.buffer[:FRAME_SIZE]
            frames.append(frame)
        return frames

    @staticmethod
    def decode_calibration(data, now):
        if (len(data) != 64 or data[:4] != b"\xaa\x5e\x01\x40" or
                data[-2:] != b"\x5a\xae" or
                struct.unpack_from("<H", data, 60)[0] != binascii.crc_hqx(data[:60], 0xffff)):
            return None
        names = ("f4_tick_ms", "request_id", "state", "fault_reason", "result",
                 "generation", "rtk_quality", "gps_age_ms", "imu_fresh", "flags")
        result = dict(zip(names, struct.unpack_from("<10I", data, 4)))
        values = struct.unpack_from("<4f", data, 44)
        if (result["state"] > 7 or result["result"] > 4 or result["fault_reason"] > 7 or
                result["imu_fresh"] > 1 or result["flags"] > 3 or
                not all(math.isfinite(v) for v in values)):
            return None
        result.update(zip(("yaw_offset_deg", "start_enu_x_m", "start_enu_y_m", "frame_heading_rad"), values))
        result["restart_pending"] = bool(result["flags"] & 1)
        result["stationary"] = bool(result["flags"] & 2)
        result["state_name"] = CALIBRATION_STATES[result["state"]]
        result["received_monotonic_s"] = float(now)
        return result

    @staticmethod
    def decode_imu(data, now):
        """校验新增 AA5D 诊断帧；接收时刻与年龄仅使用 F4 同一时钟。"""
        if (len(data) != IMU_DIAGNOSTICS_SIZE or data[:2] != b"\xaa\x5d" or
                data[2] != 1 or data[3] != IMU_DIAGNOSTICS_SIZE or
                data[-2:] != b"\x5a\xad" or
                struct.unpack_from("<H", data, len(data) - 4)[0] !=
                binascii.crc_hqx(data[:-4], 0xffff)):
            return None
        result = dict(zip(IMU_DIAGNOSTICS_NAMES, struct.unpack_from("<16I", data, 4)))
        gyro = list(struct.unpack_from("<3f", data, 68))
        if not all(math.isfinite(value) and abs(value) <= 2000.1 for value in gyro):
            return None
        if result["gyro_valid"] not in (0, 1):
            return None
        if result["gyro_valid"] and result["gyro_age_ms"] != (
                result["f4_snapshot_tick_ms"] - result["last_gyro_rx_tick_ms"]) & 0xffffffff:
            return None
        result["gyro_dps"] = gyro
        result["raw_yaw_rate_rad_s"] = -math.radians(gyro[2])
        result["received_monotonic_s"] = float(now)
        result["timestamp_meaning"] = "F4_valid_frame_receive_not_sensor_sample"
        return result

    @staticmethod
    def decode_link(data, now):
        """Decode versioned link health / every-ACK batches with CRC and bounds checks."""
        if len(data) not in (96, 180):
            return None
        kind = data[1]
        if (data[:1] != b"\xaa" or kind not in (0x5B, 0x5C) or
                data[2] != 1 or data[3] != len(data) or
                len(data) != (96 if kind == 0x5B else 180) or
                data[-2:] != bytes((0x5A, kind + 0x50)) or
                struct.unpack_from("<H", data, len(data) - 4)[0] !=
                binascii.crc_hqx(data[:-4], 0xFFFF)):
            return None
        if kind == 0x5B:
            names = (
                "telemetry_sequence", "encoder_received_count", "encoder_processed_count",
                "encoder_received_gaps", "encoder_received_duplicates", "encoder_source_resets",
                "encoder_queue_dropped", "encoder_bad_frames", "encoder_queue_high_water",
                "encoder_process_max_wait_ms", "telemetry_sent_count", "telemetry_tx_errors",
                "pwm_enqueued_count", "pwm_sent_count", "pwm_cancelled_count",
                "pwm_queue_overflow", "pwm_max_wait_ms", "pwm_queue_high_water",
                "f1_uart_errors", "pwm_ack_count", "pwm_ack_timeout_count",
                "encoder_sample_sequence",
            )
            result = dict(zip(names, struct.unpack_from("<22I", data, 4)))
        else:
            sequence, count, overflow = struct.unpack_from("<3I", data, 4)
            if count > 8:
                return None
            events = []
            for i in range(count):
                fields = struct.unpack_from("<III4h", data, 16 + 20 * i)
                events.append(dict(sequence=fields[0], f1_applied_tick_ms=fields[1],
                                   f4_received_tick_ms=fields[2], pwm=list(fields[3:])))
            result = dict(telemetry_sequence=sequence, overflow_count=overflow, events=events)
        result["received_monotonic_s"] = float(now)
        return result

    @staticmethod
    def decode_timing(data, now):
        """Validate diagnostic CRC and keep F1 and F4 clock domains separate."""
        if len(data) != TIMING_SIZE:
            return None
        unpacked = struct.unpack(TIMING_FORMAT, data)
        if (unpacked[0] != b"\xaa\x56" or unpacked[1] != 1 or
                unpacked[2] != TIMING_SIZE or unpacked[-1] != b"\x5a\xa6" or
                unpacked[-2] != binascii.crc_hqx(data[:-4], 0xffff)):
            return None
        result = dict(zip(TIMING_NAMES, unpacked[3:19]))
        result["pwm_ack_values"] = list(unpacked[19:23])
        result["received_monotonic_s"] = float(now)
        result["pwm_ack_valid"] = bool(result["flags"] & 1)
        result["encoder_f1_metadata_valid"] = bool(result["flags"] & 2)
        result["pwm_ack_matches_last_sent"] = (
            result["pwm_ack_valid"] and
            result["pwm_ack_sequence"] == result["pwm_f4_sent_sequence"]
        )
        result["encoder_f4_receive_age_ms"] = (
            (result["f4_snapshot_tick_ms"] - result["encoder_f4_receive_tick_ms"]) & 0xffffffff
            if result["encoder_received_sequence"] else None
        )
        result["pwm_ack_f4_receive_age_ms"] = (
            (result["f4_snapshot_tick_ms"] - result["pwm_ack_f4_receive_tick_ms"]) & 0xffffffff
            if result["pwm_ack_valid"] else None
        )
        return result

    @staticmethod
    def decode(data, now):
        """校验单个固定长度帧的头尾、数值范围并构造 Telemetry。"""
        # 帧结构：AA55 + 29 个 float32 + 19 个 uint32 + 5AA5，共 196 字节。
        # unpack 后 [2:31] 为浮点区，[31:50] 为序号、时钟及诊断计数。
        if (
            len(data) != FRAME_SIZE
            or data[:2] != b"\xaa\x55"
            or data[-2:] != b"\x5a\xa5"
        ):
            return None
        values = struct.unpack(FRAME_FORMAT, data)
        f = values[2:31]
        if not all(math.isfinite(value) for value in f):
            return None
        if max(abs(value) for value in f[23:27]) > 255.01:
            return None
        if max(abs(value) for value in f[11:15]) > 5.0:
            return None
        if max(abs(value) for value in f[15:19]) > 5000.0 or not 0 <= f[19] <= 40:
            return None
        return Telemetry(tuple(f), tuple(values[31:50]), float(now))


def pack_pwm(pwm, stop=False):
    """将四路有符号 PWM 限幅并编码成 STM32 下行协议帧。"""
    values = np.asarray(pwm, dtype=float)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError("PWM must contain four finite RF/RB/LF/LB values")
    bounded = np.zeros(4) if stop else np.clip(np.rint(values), -255, 255)
    return (
        (b"\xaa\x58" if stop else b"\xaa\x57") + struct.pack("<4f", *bounded) + b"\r\n"
    )


# ================================================================
# E. 三层 BLF / 可切换饱和 / 辅助系统控制器
# ================================================================
class ControlFault(RuntimeError):
    """控制计算无法继续时抛出，由状态机捕获并将命令归零。"""

    pass


DYNAMICS_LABEL = "l2_rbf_exact_g"


class LoadRBF:
    """Estimate additional resisting force and moment, in N and N m."""
    centers = np.array([(v, w) for v in (-.25, 0., .25) for w in (-.30, 0., .30)])
    gamma = np.array([1., 1.5])
    leak = .25
    radius = np.array([4., .35])
    widths = np.array([.20, .25])
    eps = .01

    def __init__(self):
        self.weights = np.zeros((9, 2))

    def project(self, y):
        w = self.weights
        norms = np.linalg.norm(w, axis=0)
        for j in range(2):
            if norms[j] <= self.radius[j]:
                continue
            u = w[:, j] / norms[j]
            t = min(1., (norms[j] - self.radius[j]) / self.eps)
            radial = float(u @ y[:, j])
            # C1 upper envelope of positive part near the tangent plane.
            tol = 1e-9
            outward = ((radial + tol)**2 / (4*tol) if abs(radial) < tol
                       else max(0., radial))
            y[:, j] -= t*t*(3.-2.*t)*outward*u
        return y

    def evaluate(self, body, rate, q_body, dt):
        delta = (body - self.centers) / self.widths
        phi = np.exp(-.5 * np.sum(delta*delta, axis=1))
        phi_dot = -phi * (delta @ (rate / self.widths))
        w = self.weights
        dw = self.project(-phi[:, None] * (self.gamma * q_body) - self.leak*w)
        load = w.T @ phi
        load_dot = dw.T @ phi + w.T @ phi_dot
        candidate = w + dt*dw
        scale = np.maximum(1., np.linalg.norm(candidate, axis=0) / (self.radius + self.eps))
        candidate /= scale
        if not (np.isfinite(candidate).all() and np.isfinite(load_dot).all() and np.isfinite(load).all()):
            raise ControlFault('rbf_nonfinite')
        return load, load_dot, candidate, bool(np.any(scale > 1.))


class NewtonNominal:
    # 同侧双电机：KF = 2 × 0.70 × 19.5 N/A；物理半轮距仅用于力矩换算。
    M, IZ, B_PHYS, A_PHYS, KF = 2.45, 0.0160, 0.095, 0.050, 27.30
    MG = M * 9.81
    MU_R, MU_L, CV, CW = 0.05, 0.30, 0.0, 0.0
    EPS_V, EPS_W = 0.05, 0.20
    inertia = np.array([M, IZ])
    coulomb = np.array([MU_R * MG, MU_L * MG * A_PHYS])
    viscous = np.array([CV, CW])
    eps = np.array([EPS_V, EPS_W])
    scale = 2.0 * KF * np.array([1.0, B_PHYS])
    P = KF * np.array([[1., 1.], [B_PHYS, -B_PHYS]])

    @classmethod
    def drag(cls, body):
        return cls.coulomb * np.tanh(body / cls.eps) + cls.viscous * body

    @classmethod
    def slope(cls, body):
        return cls.viscous + cls.coulomb / cls.eps * (1.0 - np.tanh(body / cls.eps)**2)

    @classmethod
    def rates(cls, body, currents, dt):
        right, left = currents.reshape(2, 2).mean(axis=1)
        drive = cls.KF * np.array([right + left, cls.B_PHYS * (right - left)])
        rate = (drive - cls.drag(body)) / cls.inertia
        # 电流保持、阻力局部线性化。用单个采样期平均加速度，避免过零时放大噪声。
        decay = cls.slope(body) / cls.inertia
        x = dt * decay
        # where 掩码使除法本身跳过零分母，避免 np.where 两个分支均求值。
        factor = 1.0 - 0.5 * x
        np.divide(-np.expm1(-x), x, out=factor, where=np.abs(x) >= 1e-6)
        avg = rate * factor
        return avg, -decay * avg


@dataclass
class ControllerConfig:
    """集中设置控制参数；边界约束的是误差，不等同于实际状态上限。"""

    dt_s: float = 0.05  # 控制周期 Ts，与 STM32 50 ms 遥测对应。
    track_m: float = 0.2669  # 差速映射使用的有效全轮距 b，单位 m。
    # 下面四项约束跟踪误差；初始化和运行中均需位于 BLF 域内。
    position_bound_m: float = 0.60
    heading_bound_rad: float = 0.80
    wheel_error_bound_mps: float = 0.60
    current_error_bound_a: float = 0.35
    startup_accel_mps2: float = 0.40
    current_reference_limit_a: float = 0.30  # 每侧均值电流参考的光滑饱和上界。
    pwm_limit: float = 255.0
    delay_frames: int = 0  # 兼容旧配置字段；当前实测反馈版只允许零预测步数。
    wheel_gain: float = 14.0
    wheel_blf_gain: float = 0.05
    current_gain: float = 15.0
    current_blf_gain: float = 0.002
    predict_full_cascade: bool = False  # 兼容旧配置字段；本版本禁止状态预测。
    heading_gain: float = 1.0  # 兼容旧参数；论文外环使用 ktheta。
    outer_kx: float = 0.55
    outer_ky: float = 1.20
    outer_ktheta: float = 0.80
    auxiliary_kind: int = 2  # 0=连续分段分支，1=旧论文分段分支，2=全域光滑分支。
    controller_mode: int = 0
    saturation_mode: str = "flattop"
    saturation_gamma: float = 8.0  # beta = gamma / bound for each channel.
    auxiliary_damping1: float = 6.0
    auxiliary_sigma_v: float = 0.05
    auxiliary_sigma_w: float = 0.07
    auxiliary_damping2: float = 16.0
    auxiliary_weight2: float = 10.0
    auxiliary_sigma2: float = 0.10
    auxiliary_damping3: float = 24.0
    auxiliary_sigma3: float = 1.0
    kx_kan: float = 1.5
    ky_kan: float = 6.0
    ktheta_kan: float = 1.0
    kp_w: float = 180.0
    ki_w: float = 250.0
    enable_yaw_kf: bool = True


def require_barrier(value, label):
    """确认 BLF 分母为有限正数，否则锁存控制故障。"""
    if not np.isfinite(value).all() or np.any(np.asarray(value) <= 0):
        raise ControlFault(label + "_BLF_boundary")
    return value


def _auxiliary_rate_value(state, gradient, nominal, output, sigma, damping, kind):
    """单个辅助状态的论文/原始分段微分方程。"""
    delta = nominal + state - output
    if int(kind) == 2:
        return -damping * state - gradient + (state * gradient * delta) / (
            state * state + sigma * sigma
        )
    if abs(state) >= sigma:
        return -damping * state - gradient + gradient * delta / state
    if int(kind) == 1:
        # 论文在 eta≈0 的分支直接使用 delta，避免 1/eta 奇异项。
        return -damping * state - gradient + delta
    return -damping * state - gradient + state * gradient * delta / (sigma * sigma)


def auxiliary_update(eta, gradient, nominal, output, sigma, damping, dt, kind=2):
    """用 RK4 更新辅助状态；kind=2 使用全域光滑形式。"""

    def rate(state):
        """计算辅助状态微分方程在当前状态下的变化率。"""
        return np.array([
            _auxiliary_rate_value(state[j], gradient[j], nominal[j], output[j], sigma[j], damping, kind)
            for j in range(2)
        ], dtype=float)

    result = eta.copy()
    step = dt / 10.0
    for _ in range(10):
        a = rate(result)
        b = rate(result + step * a / 2)
        c = rate(result + step * b / 2)
        d = rate(result + step * c)
        result += step * (a + 2 * b + 2 * c + d) / 6
    if not np.isfinite(result).all() or np.max(np.abs(result)) > 100:
        raise ControlFault("auxiliary_state_diverged")
    return result


# 解析链式导数：每个标量保存 [值, 一阶导数, 二阶导数]。
# 这些小运算只在 20 Hz 控制线程中执行，不引入 numba 或外部依赖。
def _j(v, d=0.0, dd=0.0):
    return np.array([float(v), float(d), float(dd)], dtype=float)


def _jmul(a, b):
    return np.array([
        a[0] * b[0],
        a[1] * b[0] + a[0] * b[1],
        a[2] * b[0] + 2.0 * a[1] * b[1] + a[0] * b[2],
    ], dtype=float)


def _jinv(a):
    return np.array([
        1.0 / a[0],
        -a[1] / (a[0] * a[0]),
        2.0 * a[1] * a[1] / (a[0] ** 3) - a[2] / (a[0] * a[0]),
    ], dtype=float)


def _jdiv(a, b):
    return _jmul(a, _jinv(b))


def _jsin(a):
    return np.array([
        np.sin(a[0]),
        np.cos(a[0]) * a[1],
        np.cos(a[0]) * a[2] - np.sin(a[0]) * a[1] * a[1],
    ], dtype=float)


def _jcos(a):
    return np.array([
        np.cos(a[0]),
        -np.sin(a[0]) * a[1],
        -np.sin(a[0]) * a[2] - np.cos(a[0]) * a[1] * a[1],
    ], dtype=float)


def _jtanh(a):
    value = np.tanh(a[0])
    slope = 1.0 - value * value
    return np.array([
        value,
        slope * a[1],
        slope * a[2] - 2.0 * value * slope * a[1] * a[1],
    ], dtype=float)


def _log2cosh(z):
    absolute = np.abs(z)
    return absolute + np.log1p(np.exp(-2.0 * absolute))


def _sat_map(w, bound, mode, gamma):
    if mode == "tanh":
        return bound * np.tanh(w / bound)
    if mode != "flattop":
        raise ValueError("saturation_mode must be 'tanh' or 'flattop'")
    beta = gamma / bound
    value = (_log2cosh(beta * (w + bound)) -
             _log2cosh(beta * (w - bound))) / (2.0 * beta)
    return np.clip(value, -bound, bound)


def _sat_slope(w, bound, mode, gamma):
    if mode == "tanh":
        value = np.tanh(w / bound)
        return 1.0 - value * value
    beta = gamma / bound
    return 0.5 * (np.tanh(beta * (w + bound)) -
                  np.tanh(beta * (w - bound)))


def _jsat(a, bound, mode, gamma):
    if mode == "tanh":
        return bound * _jtanh(a / bound)
    if mode != "flattop":
        raise ValueError("saturation_mode must be 'tanh' or 'flattop'")
    beta = gamma / bound
    plus = np.tanh(beta * (a[0] + bound))
    minus = np.tanh(beta * (a[0] - bound))
    slope = 0.5 * (plus - minus)
    curvature = 0.5 * beta * (minus * minus - plus * plus)
    return np.array([
        _sat_map(a[0], bound, mode, gamma),
        slope * a[1],
        slope * a[2] + curvature * a[1] * a[1],
    ], dtype=float)


def _jsinc(a):
    if abs(a[0]) < 1.0e-3:
        a2 = _jmul(a, a)
        return _j(1.0) - a2 / 6.0 + _jmul(a2, _jmul(a2, _j(1.0))) / 120.0
    return _jdiv(_jsin(a), a)


def _auxiliary_rate_jet(state, gradient, nominal, output, sigma, damping, kind):
    """辅助微分方程的一阶导数，用于解析 virtual-reference 导数。"""
    delta = nominal + state - output
    if int(kind) == 2:
        denom = _jmul(state, state) + _j(sigma * sigma)
        return -damping * state - gradient + _jdiv(
            _jmul(_jmul(state, gradient), delta), denom
        )
    if abs(state[0]) >= sigma:
        return -damping * state - gradient + _jdiv(_jmul(gradient, delta), state)
    if int(kind) == 1:
        return -damping * state - gradient + delta
    return -damping * state - gradient + _jmul(
        _jmul(state, gradient), delta
    ) / (sigma * sigma)


class KVL42:
    """Clean12 seed 42, RF/RB/LF/LB. No recurrent state across windows."""
    WEIGHTS = '664b202f2b5e2fa29b99d8a0e93b5217f0d7bf756ec71b148a33dc00324e9fb0'
    NORMALIZER = '195a2e4d760d088e5a4dbcd3796199e062977c2d3454e9c246390ce445ba6262'

    def __init__(self, root=FilePath(__file__).resolve().parent / 'models'):
        def checked(name, digest):
            raw = (root / name).read_bytes()
            if hashlib.sha256(raw).hexdigest() != digest:
                raise ValueError('KVL SHA-256 mismatch: ' + name)
            return raw
        norm = json.loads(checked('norm_clean12.json', self.NORMALIZER))
        with np.load(io.BytesIO(checked('KVL_seed42.npz', self.WEIGHTS)), allow_pickle=False) as data:
            self.w = dict(data)
        for name, key in [('mean','mu'), ('std','sd')]:
            if not np.array_equal(self.w[key], np.asarray(norm[name], np.float32)):
                raise ValueError('KVL normalization mismatch')
        self.b = self.w['b0'][::2].astype(float)
        self.ke = self.w['ke'][::2].astype(float)

    @staticmethod
    def row(current, wheel, reported_pwm, battery):
        duty = np.asarray(reported_pwm).reshape(2, 2).mean(axis=1) / 255.
        raw = np.r_[current, wheel, duty*battery, duty, battery].astype(np.float32)
        if raw.shape != (13,) or not np.isfinite(raw).all():
            raise ControlFault('invalid_kvl_sample')
        return raw

    def drop(self, window):
        if window.shape != (8,13) or not np.isfinite(window).all():
            raise ControlFault('invalid_kvl_history')
        w = self.w
        x = (window - w['mu']) / w['sd']
        h = np.zeros(33, np.float32)
        cell = h.copy()
        for row in x:
            z = (row @ w['wi'].T + h @ w['wh'].T + w['bias']).reshape(4,33)
            gates = 1 / (1 + np.exp(-np.clip(z, -80, 80)))
            cell = gates[1]*cell + gates[0]*np.tanh(z[2])
            h = gates[3]*np.tanh(cell)
        return 1.5*np.tanh((h @ w['head'].T + w['hb'])/1.5)

    def inverse(self, window, target):
        i, speed = window[-1,:8].reshape(2,2,2).mean(axis=2)
        drop = self.drop(window)
        voltage = (target - .3*i)/self.b + self.ke*speed + drop.reshape(2,2).mean(axis=1)
        self.last_drop = drop.tolist()
        if not np.isfinite(voltage).all():
            raise ControlFault('invalid_kvl_voltage')
        return voltage


class ThreeStageController:
    """只负责数值计算；串口、ROS 和按钮动作由下方运行区负责。"""

    def __init__(self, config=None):
        """检查模型尺寸与输入增益，建立车体/轮速映射并初始化辅助状态。"""
        self.config = config or ControllerConfig()
        if int(self.config.controller_mode) not in range(len(CONTROLLER_MODES)):
            raise ValueError("invalid controller_mode")
        if (self.config.saturation_mode not in ("tanh", "flattop") or
                not np.isfinite(self.config.saturation_gamma) or
                self.config.saturation_gamma <= 0.0):
            raise ValueError("invalid saturation mode or gamma")
        if self.config.delay_frames != 0 or self.config.predict_full_cascade:
            raise ValueError("state prediction is disabled; use delay_frames=0 and predict_full_cascade=False")
        self.ci = np.asarray(CURRENT_COEFFICIENTS, dtype=float)
        if self.ci.shape != (4, 5):
            raise ValueError("wrong current model dimensions")
        if not np.isfinite(self.ci).all():
            raise ValueError("nonfinite model coefficients")
        if np.min(self.ci[:, 1]) <= 0:
            raise ValueError("nonpositive input gain")
        self.T = np.array(
            [[0.5, 0.5], [1 / self.config.track_m, -1 / self.config.track_m]]
        )
        self.A = np.array([[1, self.config.track_m / 2], [1, -self.config.track_m / 2]])
        self.G = self.A @ np.diag(1. / NewtonNominal.inertia) @ NewtonNominal.P
        self.G_inv = np.linalg.inv(self.G)
        if not np.isfinite(self.config.auxiliary_weight2) or self.config.auxiliary_weight2 <= 0:
            raise ValueError('auxiliary_weight2 must be finite and positive')
        self.attempt = {}
        self.rbf = LoadRBF()
        self.kvl = None if self.config.controller_mode == 4 else KVL42()
        self.fifo = deque(maxlen=8)
        self.reset(np.zeros(2), np.zeros(2))

    def reset(self, wheel, current):
        self.fifo.clear()
        self._reset_dynamics(wheel, current)

    def _reset_dynamics(self, wheel, current):
        """将估计器或控制器内部状态恢复到安全初始状态。"""
        self.eta1 = np.zeros(2)
        self.eta2 = np.zeros(2)
        self.eta3 = np.zeros(2)
        self.pi_integral = np.zeros(2)
        self.rbf.weights.fill(0.)
        self.wheel_reference = np.asarray(wheel, dtype=float).copy()
        self.current_reference = np.asarray(current, dtype=float).copy()
        # 只保存上一个成功计算的直接参考，用于导数；不作为本帧跟踪目标。
        self.reference_derivative_valid = False

    def _saturation_mode(self):
        if self.config.controller_mode == 1:
            return "tanh"
        if self.config.controller_mode in (0, 2, 3):
            return "flattop"
        return self.config.saturation_mode

    def outer(self, pose, reference):
        """第一级：论文位置势函数与可切换饱和生成有界车体虚拟速度。"""
        # 第一步：将局部坐标系的位置误差旋转到当前车体系。
        # [ex, ey]^T = R(theta)^T ([xd, yd]^T - [x, y]^T).
        dx, dy = reference[:2] - pose[:2]
        c, s = np.cos(pose[2]), np.sin(pose[2])
        ex, ey = c * dx + s * dy, -s * dx + c * dy
        heading = wrap(reference[2] - pose[2])
        self.attempt.update(
            position_error=[float(ex), float(ey), float(heading)],
            position_barrier=float(self.config.position_bound_m**2 - ex**2 - ey**2),
            heading_barrier=None,
            heading_constraint_enabled=False,
        )
        if self.config.controller_mode == 4:
            cfg = self.config
            nominal = np.array([
                reference[3] * np.cos(heading) + cfg.kx_kan * ex,
                reference[4] + cfg.ky_kan * reference[3] * ey
                + cfg.ktheta_kan * np.sin(heading),
            ])
            bounded = np.clip(nominal, [-0.40, -0.35], [0.40, 0.35])
            return nominal, bounded, np.zeros(2), np.array([ex, ey, heading]), np.array([
                cfg.position_bound_m**2 - ex**2 - ey**2, 1.0,
            ])
        # 论文只对平面位置误差使用 BLF；航向采用 sin(theta/2) 的平滑势函数。
        position_barrier = self.config.position_bound_m**2 - ex**2 - ey**2
        bp = (self.config.position_bound_m**2 if self.config.controller_mode == 3
              else require_barrier(position_barrier, "position"))
        kx, ky, ktheta = self.config.outer_kx, self.config.outer_ky, self.config.outer_ktheta
        if not (kx > 0.5 and ky > 0.0 and ktheta > ky / 2.0):
            raise ControlFault("invalid_paper_outer_gains")
        # 论文外环：v*=vd cos(theta)+kx ex/rho；
        # omega*=wd+2 ky vd ey cos(theta/2)/rho+ktheta sin(theta/2)。
        nominal = np.array(
            [
                reference[3] * np.cos(heading) + kx * ex / bp,
                reference[4]
                + 2.0 * ky * reference[3] * ey * np.cos(heading / 2.0) / bp
                + ktheta * np.sin(heading / 2.0),
            ]
        )
        bounds = np.array([0.40, 0.35])
        # 第四步：限制虚拟速度，eta1 补偿饱和差异。
        bounded = _sat_map(nominal + self.eta1, bounds,
                           self._saturation_mode(), self.config.saturation_gamma)
        # q1 是论文外环梯度，用于下一级反步交叉项。
        gradient = np.array([-ex / bp, -np.sin(heading / 2.0) / ky])
        return (
            nominal,
            bounded,
            gradient,
            np.array([ex, ey, heading]),
            # 第二项仅为兼容旧诊断数组；论文外环没有 heading BLF。
            np.array([position_barrier, 1.0]),
        )

    def _kanayama_pi_step(self, pose, wheel, motor_current, reference, battery):
        cfg = self.config
        nominal, body_ref, _, error, b1 = self.outer(pose, reference)
        wheel_ref = self.A @ body_ref
        wheel_error = wheel_ref - wheel
        proposed_integral = np.clip(self.pi_integral + cfg.ki_w * cfg.dt_s * wheel_error,
                                    -180.0, 180.0)
        unsaturated = cfg.kp_w * wheel_error + proposed_integral
        pwm = np.clip(np.rint(unsaturated), -cfg.pwm_limit, cfg.pwm_limit)
        # Conditional integration prevents windup while the PWM output is clipped.
        windup = (unsaturated > cfg.pwm_limit) & (wheel_error > 0) | (
            (unsaturated < -cfg.pwm_limit) & (wheel_error < 0))
        self.pi_integral = np.where(windup, self.pi_integral, proposed_integral)
        self.wheel_reference = wheel_ref.copy()
        self.current_reference = np.zeros(2)
        debug = dict(error=error.tolist(), wheel=wheel.tolist(),
                     wheel_reference=wheel_ref.tolist(), wheel_error=(-wheel_error).tolist(),
                     current=motor_current.tolist(), pwm=pwm.tolist(),
                     pi_integral=self.pi_integral.tolist(), body_reference=body_ref.tolist(),
                     nu1=nominal.tolist(), barriers=np.r_[b1,
                     cfg.wheel_error_bound_mps**2 - wheel_error**2,
                     cfg.current_error_bound_a**2 - np.array([
                         motor_current[:2].mean(), motor_current[2:].mean()])**2].tolist())
        self.attempt.update(stage="kanayama_pi", position_error=error.tolist(),
                            wheel_reference=wheel_ref.tolist(), pwm=pwm.tolist())
        return pwm, debug

    def _wheel_rates(self, wheel, motor_current):
        rate, accel = NewtonNominal.rates(self.T @ wheel, np.asarray(motor_current), self.config.dt_s)
        return self.A @ rate, self.A @ accel

    def _outer_jets(self, pose, wheel, motor_current, reference, angular_derivatives=(0.0, 0.0),
                    linear_derivatives=(0.0, 0.0)):
        """返回 alpha1、q1 及其导数，供第二级解析反步导数使用。"""
        cfg = self.config
        wheel_dot, wheel_accel = self._wheel_rates(wheel, motor_current)
        v = float(np.mean(wheel))
        w = float((wheel[0] - wheel[1]) / cfg.track_m)
        vd = float(np.mean(wheel_dot))
        wd = float((wheel_dot[0] - wheel_dot[1]) / cfg.track_m)
        pose_x = _j(pose[0], v * np.cos(pose[2]), vd * np.cos(pose[2]) - v * np.sin(pose[2]) * w)
        pose_y = _j(pose[1], v * np.sin(pose[2]), vd * np.sin(pose[2]) + v * np.cos(pose[2]) * w)
        pose_yaw = _j(pose[2], w, wd)
        v_ref = _j(reference[3], *linear_derivatives)
        rc, rs = np.cos(reference[2]), np.sin(reference[2])
        ref_x = _j(reference[0], reference[3] * rc,
                   v_ref[1] * rc - reference[3] * rs * reference[4])
        ref_y = _j(reference[1], reference[3] * rs,
                   v_ref[1] * rs + reference[3] * rc * reference[4])
        ref_yaw = _j(reference[2], reference[4], angular_derivatives[0])
        dx = ref_x - pose_x
        dy = ref_y - pose_y
        c = _jcos(pose_yaw)
        s = _jsin(pose_yaw)
        ex = _jmul(c, dx) + _jmul(s, dy)
        ey = -_jmul(s, dx) + _jmul(c, dy)
        heading = ref_yaw - pose_yaw
        heading[0] = wrap(float(heading[0]))
        rho = (_j(cfg.position_bound_m ** 2) if cfg.controller_mode == 3 else
               _j(cfg.position_bound_m ** 2) - _jmul(ex, ex) - _jmul(ey, ey))
        kx, ky, ktheta = cfg.outer_kx, cfg.outer_ky, cfg.outer_ktheta
        nominal_v = _jmul(v_ref, _jcos(heading)) + kx * _jdiv(ex, rho)
        nominal_w = (
            _j(reference[4], *angular_derivatives)
            + 2.0 * ky * _jdiv(
                _jmul(_jmul(v_ref, ey), _jcos(heading / 2.0)), rho
            )
            + ktheta * _jsin(heading / 2.0)
        )
        q = np.stack((_jdiv(-ex, rho), -_jsin(heading / 2.0) / ky))
        nominal = (nominal_v, nominal_w)
        bounds = np.array([0.40, 0.35], dtype=float)
        alpha = np.empty((2, 3), dtype=float)
        q_rate = np.empty(2, dtype=float)
        for j in range(2):
            output_value = _sat_map(nominal[j][0] + self.eta1[j], bounds[j],
                                     self._saturation_mode(), cfg.saturation_gamma)
            eta_dot = 0.0 if cfg.controller_mode == 2 else _auxiliary_rate_value(
                self.eta1[j], q[j, 0], nominal[j][0], output_value,
                (cfg.auxiliary_sigma_v, cfg.auxiliary_sigma_w)[j],
                cfg.auxiliary_damping1, cfg.auxiliary_kind,
            )
            eta_jet = _j(self.eta1[j], eta_dot, 0.0)
            output_jet = _jsat(nominal[j] + eta_jet, bounds[j],
                                self._saturation_mode(), cfg.saturation_gamma)
            eta_ddot = 0.0 if cfg.controller_mode == 2 else _auxiliary_rate_jet(
                eta_jet, q[j], nominal[j], output_jet,
                (cfg.auxiliary_sigma_v, cfg.auxiliary_sigma_w)[j],
                cfg.auxiliary_damping1, cfg.auxiliary_kind,
            )[1]
            alpha[j] = _jsat(
                nominal[j] + _j(self.eta1[j], eta_dot, eta_ddot), bounds[j],
                self._saturation_mode(), cfg.saturation_gamma,
            )
            q_rate[j] = q[j, 1]
        return alpha, q, q_rate, wheel_dot, wheel_accel

    def _newton_reference(self, model, wheel, jet, z2, b2, q2, h):
        cfg = self.config
        body, rate = self.T @ wheel, self.T @ self._analytic_wheel_dot
        _, ref_rate, ref_accel = jet.T
        z_dot = self._analytic_wheel_dot - self.A @ ref_rate
        b_dot = np.zeros(2) if cfg.controller_mode == 3 else -2.0 * z2 * z_dot
        q_dot = (z_dot - q2 * b_dot) / b2
        h_dot = self.T.T @ self._analytic_q1_rate
        feedback = cfg.wheel_gain * z2 + cfg.wheel_blf_gain * q2
        feedback_dot = cfg.wheel_gain * z_dot + cfg.wheel_blf_gain * q_dot
        drag = model.drag(body)
        drag_dot = model.slope(body) * rate
        load, load_dot, next_w, clipped = self.rbf.evaluate(body, rate, self.A.T @ q2, cfg.dt_s)
        ff = model.inertia * ref_rate + drag + load
        ff_dot = model.inertia * ref_accel + drag_dot + load_dot
        def split(load):
            common, diff = load / model.scale
            return np.array([common + diff, common - diff])
        # 轮侧分母必须在 G 的逆映射之前作用，非等误差时二者不可交换。
        nu = split(ff) - self.G_inv @ (feedback + b2 * h)
        nu_dot = split(ff_dot) - self.G_inv @ (feedback_dot + b_dot * h + b2 * h_dot)
        return nu, nu_dot, load, load_dot, next_w, clipped

    def _saturated_current_rate(self, nu2, nu2_dot, alpha2, gradient2):
        cfg = self.config
        eta2_dot = np.zeros(2) if cfg.controller_mode == 2 else np.array([
            _auxiliary_rate_value(
                self.eta2[j], gradient2[j] / cfg.auxiliary_weight2, nu2[j], alpha2[j],
                cfg.auxiliary_sigma2, cfg.auxiliary_damping2, cfg.auxiliary_kind,
            ) for j in range(2)
        ])
        limit = cfg.current_reference_limit_a
        return _sat_slope(nu2 + self.eta2, limit, self._saturation_mode(),
                          cfg.saturation_gamma) * (nu2_dot + eta2_dot)

    def current_next(self, current, wheel, pwm, battery):
        """按标称电枢模型预测四轮电流，仅用于离线计算。"""
        a, b, c = self.ci[0, :3]
        voltage = battery * np.asarray(pwm) / 255.0
        return a * np.asarray(current) + np.repeat(b * voltage + c * np.asarray(wheel), 2)

    def invert_current_step(self, current, wheel, target, history=()):
        if len(history) == 8:
            return self.kvl.inverse(np.asarray(history, dtype=np.float32), target)
        # Incomplete window only: retain the symmetric bench inverse.
        a, b, c = self.ci[0, :3]
        measured = np.asarray(current).reshape(2, 2).mean(axis=1)
        return (target - a * measured - c * wheel) / b

    def step(
        self,
        pose,
        wheel,
        motor_current,
        reference,
        history,
        battery,
        future_reference=None,
        yaw_rate=None,
        angular_derivatives=(0.0, 0.0),
        linear_derivatives=(0.0, 0.0),
    ):
        """history ends with the current measured frame, never the pending command."""
        cfg, dt = self.config, self.config.dt_s
        self.attempt = {"stage": "input"}
        values = np.r_[pose, wheel, motor_current, reference, battery, angular_derivatives, linear_derivatives]
        if not np.isfinite(values).all() or not 8.0 <= battery <= 16.8:
            raise ControlFault("invalid_feedback_or_battery")
        if cfg.controller_mode == 4:
            return self._kanayama_pi_step(pose, wheel, motor_current, reference, battery)
        physical_pose = pose.copy()
        input_wheel_before = np.asarray(wheel, dtype=float).copy()
        input_current_before = np.asarray(motor_current, dtype=float).copy()
        # 保存本次计算的真实输入和“更新前”内部状态。它们只用于审计，
        # 不参与控制计算，保证后续可以从原始 bag 精确重放本帧。
        reference_before_prediction = np.asarray(reference, dtype=float).copy()
        eta1_before = self.eta1.copy()
        eta2_before = self.eta2.copy()
        eta3_before = self.eta3.copy()
        wheel_reference_before = self.wheel_reference.copy()
        current_reference_before = self.current_reference.copy()
        # 三层均使用本帧实测值和本时刻参考；不推进状态或幽灵车时间。
        i_side = np.array([motor_current[:2].mean(), motor_current[2:].mean()])
        nu1, alpha1, q1, error, b1 = self.outer(pose, reference)

        # 第一级输出：将车体虚拟速度 [alpha_v, alpha_w] 转为 [右轮速, 左轮速]。
        raw_wheel_reference = self.A @ alpha1
        # [v_R,d, v_L,d]^T = [[1, b/2], [1, -b/2]] [v_d, omega_d]^T.
        # 正角速度对应右侧增速、左侧减速，单位统一为 m/s。
        wheel_reference = raw_wheel_reference
        # 参考导数按当前实测状态和标称牛顿欧拉模型解析计算；不使用预测状态，
        # 也不使用相邻帧差分，因此不会把串口/控制周期抖动误当作参考变化。
        alpha1_jet, _, q1_rate, self._analytic_wheel_dot, _physical_wheel_accel = self._outer_jets(
            pose, wheel, motor_current, reference, angular_derivatives, linear_derivatives
        )
        if not np.allclose(alpha1_jet[:, 0], alpha1, rtol=2.0e-10, atol=2.0e-12):
            raise ControlFault("outer_analytic_chain_mismatch")
        self._analytic_q1_rate = q1_rate
        wheel_rate = self.A @ alpha1_jet[:, 1]
        z2 = wheel - wheel_reference
        self.attempt.update(stage="wheel", state_prediction_enabled=False,
            feedback_source="measured", prediction_horizon_s=0.0, predicted_pose=pose.copy(),
            predicted_wheel=wheel.copy(), predicted_current=motor_current.copy(),
            future_reference=reference.copy(), reference_mode="direct",
            reference_filter_enabled=False, reference_rate_limit_enabled=False,
            reference_derivative_valid=True,
            wheel_reference=wheel_reference.copy(), wheel_reference_rate_mps2=wheel_rate.copy(),
            wheel_error=z2.copy(), wheel_barrier=cfg.wheel_error_bound_mps**2 - z2**2)
        # 第二级：z2 = 实测侧轮速 - 本帧第一级直接轮速参考。
        b2 = (np.full(2, cfg.wheel_error_bound_mps**2) if cfg.controller_mode == 3 else
              require_barrier(cfg.wheel_error_bound_mps**2 - z2**2, "wheel"))
        q2 = z2 / b2
        h = self.T.T @ q1
        model = NewtonNominal
        # Only the eta2 vector field is weighted. L3 cancels the full physical gradient.
        gradient2 = self.G.T @ q2
        nu2, nu2_dot, load, load_dot, next_w, clipped = self._newton_reference(
            model, wheel, alpha1_jet, z2, b2, q2, h)
        current_reference = _sat_map(nu2 + self.eta2, cfg.current_reference_limit_a,
                                     self._saturation_mode(), cfg.saturation_gamma)
        current_rate = self._saturated_current_rate(nu2, nu2_dot, current_reference, gradient2)
        alpha2 = current_reference
        z3 = i_side - current_reference
        self.attempt.update(stage="current", current_reference=current_reference.copy(),
            current_reference_rate_a_s=current_rate.copy(),
            current_error=z3.copy(), current_barrier=cfg.current_error_bound_a**2 - z3**2)
        # 第三级：z3 = 同侧平均去偏电流 - 本帧第二级直接电流参考。
        # 在当前时刻计算电流反馈和反步交叉项，再反解电压并转成 PWM。
        b3 = (np.full(2, cfg.current_error_bound_a**2) if cfg.controller_mode == 3 else
              require_barrier(cfg.current_error_bound_a**2 - z3**2, "current"))

        desired_current_rate = (
            # 当前电流的目标导数 = 参考导数-k3*z3
            # -kb3_gain*z3/B3-B3*(G.T@q2)，最后一项抵消第二级交叉项。
            current_rate
            - cfg.current_gain * z3
            - cfg.current_blf_gain * z3 / b3
            - b3 * gradient2
        )
        # 保留离散电流模型反解电压：这是控制目标换算，不是用预测值代替反馈。
        current_step_target = i_side + dt * desired_current_rate
        self.kvl.last_drop = None
        nu3 = self.invert_current_step(motor_current, wheel, current_step_target, history)
        alpha3 = _sat_map(nu3 + self.eta3, battery,
                           self._saturation_mode(), cfg.saturation_gamma)
        # 电压换算：PWM = round(255*u/Vbattery)，硬限幅为 [-255, 255]。
        pwm = np.clip(
            np.rint(255 * alpha3 / battery), -cfg.pwm_limit, cfg.pwm_limit
        )
        voltage = battery * pwm / 255.0
        input_gain = self.kvl.b if len(history) == 8 else self.ci[::2, 1]
        gradient3 = input_gain / dt * z3 / b3

        # 最后更新三组辅助状态，所有层检查通过后才提交本周期状态。
        # delta=nu+eta-output；output 使用本帧直接参考或实际命令电压，
        # 因而补偿包含饱和和 PWM 量化差值。离散化和模型误差仍存在，
        # 不能把连续时间抵消关系直接解释为此离散实现已获稳定性证明。
        update_aux = (lambda *args: np.zeros(2)) if cfg.controller_mode == 2 else auxiliary_update
        new_eta1 = update_aux(
            self.eta1,
            q1,
            nu1,
            self.T @ wheel_reference,
            np.array([cfg.auxiliary_sigma_v, cfg.auxiliary_sigma_w]),
            cfg.auxiliary_damping1,
            dt,
            cfg.auxiliary_kind,
        )
        new_eta2 = update_aux(
            self.eta2,
            gradient2 / cfg.auxiliary_weight2,
            nu2,
            current_reference,
            np.array([cfg.auxiliary_sigma2, cfg.auxiliary_sigma2]),
            cfg.auxiliary_damping2,
            dt,
            cfg.auxiliary_kind,
        )
        new_eta3 = update_aux(
            self.eta3, gradient3, nu3, voltage,
            np.array([cfg.auxiliary_sigma3, cfg.auxiliary_sigma3]),
            cfg.auxiliary_damping3, dt, cfg.auxiliary_kind
        )
        debug = {
            'l2_dynamics_mode': DYNAMICS_LABEL,
            'auxiliary_weight2': cfg.auxiliary_weight2,
            'rbf_load': load.tolist(), 'rbf_load_dot': load_dot.tolist(),
            'rbf_weights_before': self.rbf.weights.tolist(), 'rbf_step_clipped': clipped,
            'rbf_weights_after': next_w.tolist(), 'v_nl': self.kvl.last_drop,
            "saturation_mode": self._saturation_mode(),
            "saturation_gamma": cfg.saturation_gamma,
            "state_prediction_enabled": False,
            "prediction_horizon_s": 0.0,
            "feedback_source": "measured",
            "reference_mode": "direct",
            "reference_filter_enabled": False,
            "reference_rate_limit_enabled": False,
            "reference_derivative_method": "analytic_chain_current_measured_state",
            "reference_derivative_valid": self.reference_derivative_valid,
            # 保留旧诊断字段供现有绘图读取；predicted_* 在本版本是实测值别名。
            "legacy_prediction_fields_are_measured_aliases": True,
            "pose": physical_pose.tolist(),
            "input_wheel": input_wheel_before.tolist(),
            "input_current": input_current_before.tolist(),
            "input_battery_v": float(battery),
            "input_yaw_rate_rad_s": None if yaw_rate is None else float(yaw_rate),
            "reference_before_prediction": reference_before_prediction.tolist(),
            "predicted_pose": pose.tolist(),
            "reference": reference.tolist(),
            "error": error.tolist(),
            "wheel": wheel.tolist(),
            "wheel_reference": wheel_reference.tolist(),
            "wheel_reference_rate_mps2": wheel_rate.tolist(),
            "wheel_reference_before": wheel_reference_before.tolist(),
            "wheel_reference_raw": raw_wheel_reference.tolist(),
            "body_reference": alpha1.tolist(),
            "current": motor_current.tolist(),
            "current_reference": current_reference.tolist(),
            "current_reference_rate_a_s": current_rate.tolist(),
            "current_reference_before": current_reference_before.tolist(),
            "current_reference_raw": alpha2.tolist(),
            "barriers": np.r_[b1, cfg.wheel_error_bound_mps**2 - z2**2,
                               cfg.current_error_bound_a**2 - z3**2].tolist(),
            "eta1_before": eta1_before.tolist(),
            "eta2_before": eta2_before.tolist(),
            "eta3_before": eta3_before.tolist(),
            "eta1": new_eta1.tolist(),
            "eta2": new_eta2.tolist(),
            "eta3": new_eta3.tolist(),
            "nu1": nu1.tolist(),
            "nu2": nu2.tolist(),
            "nu3": nu3.tolist(),
            "nominal_voltage_estimate": voltage.tolist(),
            "l3_model": "kvl42" if len(history) == 8 else "short_window_whitebox",
            "l3_gain": (input_gain/dt).tolist(),
            "voltage_before_quantization": alpha3.tolist(),
            "wheel_error": z2.tolist(),
            "current_error": z3.tolist(),
            "pwm": pwm.tolist(),
            "reference_linear_derivatives": list(linear_derivatives),
            "reference_angular_derivatives": list(angular_derivatives),
            # 兼容旧诊断字段；参考直接传递，不再存在滤波残差。
            "filter_residual_outer": 0.0,
            "filter_residual_wheel": 0.0,
            "current_target_rate_a_s": desired_current_rate.tolist(),
            "current_step_target_a": current_step_target.tolist(),
            "prediction_current": i_side.tolist(),
            "prediction_history": [],
        }
        self.rbf.weights = next_w
        self.eta1, self.eta2, self.eta3 = new_eta1, new_eta2, new_eta3
        self.wheel_reference = wheel_reference.copy()
        self.current_reference = current_reference.copy()
        self.reference_derivative_valid = True
        return pwm, debug


CALIBRATION_STATES = ("wait_rtk", "check_position", "ready", "prepare", "drive", "settle", "ok", "fault")


def pack_recalibration(request_id):
    """独立的 CRC16 请求，不复用四路 PWM 数据，重复 token 不重复标定。"""
    if not 0 < int(request_id) <= 0xffffffff:
        raise ValueError("calibration request ID must be nonzero uint32")
    data = struct.pack("<2sBBIII", b"\xaa\x59", 1, 1, int(request_id), 0, 0)
    return data + struct.pack("<H", binascii.crc_hqx(data, 0xffff)) + b"\r\n"


class RecalibrationSession:
    """一次人工请求；停车后发送、同 token 重试、确认换代、超时或 Stop 中止。"""

    def __init__(self, now, generation, request_id=None):
        self.request_id = int(request_id or (time.monotonic_ns() & 0xffffffff) or 1)
        self.generation = int(generation)
        self.started_s = float(now)
        self.last_rx_s = float(now)
        self.last_sent_s = None
        self.phase = "waiting_stopped"
        self.stop_writes = 0
        self.stationary_status = False
        self.error = ""

    @property
    def active(self):
        return self.phase in ("waiting_stopped", "awaiting_ack", "calibrating")

    def cancel(self, reason):
        if self.active:
            self.phase, self.error = "failed", str(reason)

    def receive(self, status, now):
        if not self.active:
            return False
        self.last_rx_s = float(now)
        self.stationary_status = bool(status.get("stationary", False))
        if status["request_id"] != self.request_id or self.phase == "waiting_stopped":
            return False
        if status["result"] != 1:
            self.cancel("GPS_YAW_request_rejected_result_" + str(status["result"]))
        elif status["state"] == 7:
            self.cancel("GPS_YAW_calibration_fault_" + str(status["fault_reason"]))
        elif status["state"] == 6:
            if status["generation"] == ((self.generation + 1) & 0xffffffff):
                self.phase = "complete"
                return True
            # ACTIVE without a new generation cannot acknowledge completion.
        else:
            self.phase = "calibrating"
        return False

    def command_kind(self, frame, now):
        if not self.active:
            return "stop"
        if now - self.last_rx_s > 0.6:
            self.cancel("GPS_YAW_status_timeout")
        elif now - self.started_s > 180.0:
            self.cancel("GPS_YAW_calibration_timeout")
        elif self.phase == "waiting_stopped":
            if now - self.started_s > 8.0:
                self.cancel("GPS_YAW_wait_stationary_timeout")
            elif (self.stop_writes >= 2 and now - self.started_s >= 0.15 and
                  self.stationary_status):
                return "gps_yaw_restart"
            return "stop"
        elif self.phase == "awaiting_ack":
            if now - self.last_sent_s > 2.0:
                self.cancel("GPS_YAW_request_ack_timeout")
            elif now - self.last_attempt_s >= 0.25:
                return "gps_yaw_restart"
        return "calibration_zero" if self.active else "stop"

    def sent(self, kind, now):
        if kind == "stop" and self.phase == "waiting_stopped":
            self.stop_writes += 1
        if kind == "gps_yaw_restart" and self.active:
            if self.last_sent_s is None:
                self.last_sent_s = float(now)
            self.last_attempt_s = float(now)
            self.phase = "awaiting_ack"


# ================================================================
# F. 控制状态机、启动条件与故障保护
# ================================================================
STARTUP_POSITION_TOLERANCE_M = 0.02
PREHEAT_FRAMES = 10
PREHEAT_MS = 500
STARTUP_HEADING_TOLERANCE_RAD = 0.035
STARTUP_RELEASE_SPEED_MPS = 0.005
STARTUP_RELEASE_YAW_RATE_RADPS = 0.01


class ControlEngine:
    """将新反馈驱动的控制更新与启动条件、故障锁存组合在一起。"""

    def __init__(self, controller):
        """创建校零器、PWM 历史和默认轨迹，保持 DISARMED 零输出。"""
        self.controller = controller
        self.yaw_filter = CausalYawFilter()
        self.yaw_kf = HeadingBiasKalmanFilter()
        self.fused_yaw_rad = None
        self.latest_rtk_quality = 0
        self.zero = CurrentZeroEstimator()
        self.state, self.fault = "DISARMED", ""
        self.origin, self.latest, self.reference = None, None, None
        self.corrected, self.pwm = np.zeros(4), np.zeros(2)
        self.debug = {}
        self.start_tick, self.last_output_s = None, None
        self.preheat_count = 0
        self.motion_tick = None
        self.startup_hold = False
        self.history = deque(maxlen=1)  # 仅保留最新回报供诊断，不参与反馈计算。
        self.total_frames = self.sequence_gaps = self.skipped_host_frames = 0
        self.compute_ms = self.tx_ms = self.rx_interval_ms = 0.0
        self.settings = dict(mode="circle", speed=0.20, radius=2.5,
                              figure8_a=3.5, figure8_b=1.5)
        self.fault_events = deque(maxlen=128)
        self.fault_event_drops = 0
        self.diagnostic_frame = None
        self.recalibration = None
        self.pose_not_before_tick = None

        self.run_generation = 0
        self.pending_command = None
        self.last_pwm_sequence = None
        self.pwm_slot_coalesced_count = 0
        self.stop_pending = False
        self.tx_event = None

    def _advance_run(self, brake=True):
        # Called under the node state lock. A rapid restart cannot erase a brake.
        self.run_generation += 1
        self.controller.fifo.clear()
        self.preheat_count = 0
        self.motion_tick = None
        self.pending_command = None
        self.last_pwm_sequence = None
        self.stop_pending |= brake
        if self.tx_event is not None:
            self.tx_event.set()

    def offer_pwm(self, generation, frame, computed_s):
        if self.state != "RUNNING" or generation != self.run_generation:
            return False
        seq = frame.sequence
        if self.last_pwm_sequence is not None:
            delta = (seq - self.last_pwm_sequence) & 0xffffffff
            if not 0 < delta < 0x80000000:
                return False
        if self.pending_command is not None:
            self.pwm_slot_coalesced_count += 1
        self.last_pwm_sequence = seq
        self.pending_command = (generation, seq, frame.received_s, computed_s,
                                self.pwm.copy(), frame)
        return True

    @property
    def controller_mode(self):
        return self.controller.config.controller_mode

    def reset_yaw_kf(self):
        """重置航向偏差/漂移率卡尔曼滤波器状态。"""
        self.yaw_kf.reset()
        self.fused_yaw_rad = None

    def current_pose(self, frame=None):
        """返回控制与定原点使用的位姿：开启 KF 时为融合航向，否则为原始 frame.pose。"""
        target = self.latest if frame is None else frame
        if target is None:
            return None
        pose = target.pose.copy()
        if self.controller.config.enable_yaw_kf and self.fused_yaw_rad is not None:
            pose[2] = float(self.fused_yaw_rad)
        return pose

    def yaw_kf_tags(self):
        """返回供 ~control_trace、~status、~debug 记录的航向卡尔曼滤波诊断字段。"""
        raw_yaw = None if self.latest is None else float(self.latest.pose[2])
        if not self.controller.config.enable_yaw_kf:
            return {
                "raw_yaw_rad": raw_yaw,
                "fused_yaw_rad": raw_yaw,
                "yaw_kf_bias_deg": 0.0,
                "yaw_kf_drift_dps": 0.0,
                "yaw_kf_updates": 0,
            }
        fused_yaw = raw_yaw if self.fused_yaw_rad is None else float(self.fused_yaw_rad)
        return {
            "raw_yaw_rad": raw_yaw,
            "fused_yaw_rad": fused_yaw,
            "yaw_kf_bias_deg": float(math.degrees(self.yaw_kf.output_bias_rad)),
            "yaw_kf_drift_dps": float(math.degrees(float(self.yaw_kf.x[1]))),
            "yaw_kf_updates": int(self.yaw_kf.updates),
        }

    def fail(self, reason):
        """锁存故障并立即把期望 PWM 置零。"""
        new_fault = self.state != "FAULT"
        self._advance_run()
        previous_pwm = self.pwm.tolist()
        self.state, self.fault = "FAULT", str(reason)
        self.pwm = np.zeros(2)
        if new_fault:
            try:
                frame = self.diagnostic_frame or self.latest
                event = {
                **FIELD, "instance_id": field_meta.INSTANCE,
                "reason": str(reason), "monotonic_s": time.monotonic(),
                "sequence": None if frame is None else frame.sequence,
                "mcu_tick_ms": None if frame is None else frame.tick_ms,
                "pose": None if frame is None else frame.pose.tolist(),
                "wheel": None if frame is None else frame.wheel.tolist(),
                "current": None if frame is None else frame.current.tolist(),
                "corrected_current": self.corrected.tolist(),
                "reported_pwm": None if frame is None else frame.pwm.tolist(),
                "battery": None if frame is None else frame.battery,
                "previous_pwm": previous_pwm,
                "attempt": dict(self.controller.attempt),
                "settings": dict(self.settings),
                "config": asdict(self.controller.config),
                **controller_mode_tags(self.controller.config),
                **self.yaw_kf_tags(),
                }
                if len(self.fault_events) == self.fault_events.maxlen:
                    self.fault_event_drops += 1
                self.fault_events.append(event)
            except Exception:
                # 诊断出错不能阻止停车；丢失计数随状态话题上报。
                self.fault_event_drops += 1
        if self.recalibration is not None:
            self.recalibration.cancel(reason)
        self.debug = dict(self.debug)
        self.debug.update(
            control_state="FAULT",
            fault=self.fault,
            pwm=self.pwm.tolist(),
            other_debug_values_are_previous=True,
            **controller_mode_tags(self.controller.config),
            **self.yaw_kf_tags(),
        )

    def stop(self):
        """停止跟踪并清零命令，同时保留幽灵车起点与航向滤波状态。"""
        self.pwm = np.zeros(2)
        self.startup_hold = False
        if self.recalibration is not None and self.recalibration.active:
            self.fail("GPS_YAW_calibration_cancelled_by_stop")
        else:
            self._advance_run()
        if self.state != "FAULT":
            self.state = "DISARMED"
        # Retain the ghost pose after stopping or physically moving the vehicle.

    def reset_fault(self):
        """清除故障锁存，但保持 DISARMED，需重新满足启动条件。"""
        self._advance_run()
        self.state, self.fault = "DISARMED", ""
        self.pwm = np.zeros(2)
        self.startup_hold = False
        # 每次人工复位都重新校零并重置航向滤波器；沿用估计器的参数，禁止旧基线直接放行 START。
        self.zero = CurrentZeroEstimator(
            self.zero.dwell_s, self.zero.window_s, self.zero.noise_span_a
        )
        self.reset_yaw_kf()
        self.corrected = (
            np.zeros(4) if self.latest is None else self.latest.current.copy()
        )
        self.history.clear()

    def begin_recalibration(self, now, generation):
        self.reset_fault()  # Advances run_generation and requests the initial brake.
        self.origin = self.reference = self.start_tick = None
        self.debug = {}
        self.last_output_s = None
        self.state = "RECALIBRATING"
        self.recalibration = RecalibrationSession(now, generation)

    def finish_recalibration(self, status):
        # Completion changes the pose frame: discard all old control inputs.
        self._advance_run()
        self.latest = self.diagnostic_frame = None
        self.pose_not_before_tick = status["f4_tick_ms"]
        self.history.clear()
        self.zero = CurrentZeroEstimator(self.zero.dwell_s, self.zero.window_s, self.zero.noise_span_a)
        self.corrected = np.zeros(4)
        self.yaw_filter = CausalYawFilter(self.yaw_filter.tau_s, self.yaw_filter.bias_rad_s)
        self.reset_yaw_kf()
        self.state, self.fault = "DISARMED", ""

    def fresh(self, now):
        """判断最新 MCU 位姿遥测是否仍在允许的时效范围内。"""
        return self.latest is not None and -1e-6 <= now - self.latest.received_s <= 0.12

    def capture_origin(self, now):
        """仅在遥测新鲜且车辆静止时记录幽灵车起点（使用当前融合位姿）。"""
        if self.recalibration is not None and self.recalibration.active:
            return False, "Wait for gps_yaw_calibration_ok."
        if self.state == "RUNNING":
            return False, "Stop before setting the ghost origin."
        if not self.fresh(now):
            return False, "No fresh MCU pose."
        if (
            np.max(np.abs(self.latest.wheel)) > 0.005
            or abs(self.latest.yaw_rate) > 0.04
        ):
            return False, "Wait until the vehicle is stationary."
        self.origin = self.current_pose()
        return True, "Ghost origin captured; START will keep this pose."

    def configure(self, settings):
        settings = {**self.settings, **settings}
        """仅在停止状态下验证并更新轨迹参数。"""
        try:
            GhostReference(np.zeros(3), **settings)
        except (ValueError, TypeError) as exc:
            return False, str(exc)
        # Stop is an emergency action and remains valid while RUNNING.
        # Other reference changes must be rejected before touching the
        # active settings, otherwise the UI reports rejection while the
        # controller silently starts using the new speed/radius.
        if self.state == "RUNNING" and settings["mode"] != "stop":
            return False, "Stop before changing reference parameters."
        self.settings = dict(settings)
        if self.settings["mode"] == "stop":
            if self.recalibration is None or not self.recalibration.active:
                self.stop()
            return True, "Emergency stop applied."
        return True, "Reference parameters updated."

    def set_controller_mode(self, mode):
        if self.state == "RUNNING":
            return False, "Stop before changing controller mode."
        if int(mode) not in range(len(CONTROLLER_MODES)):
            return False, "Invalid controller mode."
        if int(mode) != 4 and self.controller.kvl is None:
            self.controller.kvl = KVL42()
        self.controller.config = replace(self.controller.config, controller_mode=int(mode))
        self.controller.reset(np.zeros(2), np.zeros(2))
        return True, "Controller mode updated."

    def start(self, now):
        """检查门控、校零、数据和静止条件后启动跟踪状态机。"""
        if self.recalibration is not None and self.recalibration.active:
            return False, "GPS/YAW calibration is in progress."
        if self.state == "FAULT":
            return False, "Reset the fault before START: " + self.fault
        if self.state == "RUNNING":
            return False, "Already running."
        if self.settings["mode"] == "stop":
            return False, "Path mode is Stop; select Line, Circle or Figure-8 first."
        if self.origin is None:
            return False, "Set the ghost origin first."
        if not self.fresh(now) or not self.zero.valid:
            return False, "Need fresh telemetry and a stable stopped-current baseline."
        if np.max(np.abs(self.latest.pwm)) >= 0.5:
            return False, "Applied PWM must be zero before START."
        if np.max(np.abs(self.latest.wheel)) > 0.01 or abs(self.latest.yaw_rate) > 0.04:
            return False, "START requires the vehicle at rest."
        reference = GhostReference(self.origin, **self.settings,
                                   startup_accel_mps2=self.controller.config.startup_accel_mps2)
        pose = self.current_pose()
        try:
            self.controller.outer(pose, reference.sample(0))
        except ControlFault as exc:
            return False, "Initial pose is outside the BLF domain: " + str(exc)
        wheels = self.latest.wheel
        self.controller.reset(
            np.array([wheels[:2].mean(), wheels[2:].mean()]),
            np.array([self.corrected[:2].mean(), self.corrected[2:].mean()]),
        )
        self.reference = reference
        initial_reference = reference.sample(0.0)
        position_error = np.linalg.norm(pose[:2] - initial_reference[:2])
        heading_error = abs(wrap(initial_reference[2] - pose[2]))
        self.startup_hold = bool(
            position_error <= STARTUP_POSITION_TOLERANCE_M
            and heading_error <= STARTUP_HEADING_TOLERANCE_RAD
        )
        self.start_tick = self.latest.tick_ms
        self._advance_run(brake=False)
        self.last_output_s = now
        self.pwm = np.zeros(2)
        self.state = "RUNNING"
        return True, "Started at the stored ghost origin."

    def ghost_elapsed(self, tick_ms):
        if self.motion_tick is None:
            return 0.0
        return ((tick_ms - self.motion_tick) & 0xFFFFFFFF) / 1000.0

    def ingest(self, frame, now, rtk_quality=None):
        """消费一帧 MCU 数据，更新校零、航向滤波、历史、故障和三级控制输出。"""
        self.diagnostic_frame = frame
        # 每帧顺序：检查序号/时钟 -> 静止校零 -> 航向卡尔曼滤波 -> 电流/时效检查
        # -> 三级控制计算 -> 更新 MCU 已应用 PWM 历史。
        if self.recalibration is not None and self.recalibration.active:
            self.latest = frame
            self.corrected = frame.current.copy()
            return  # no current-zero learning and no control in the manoeuvre
        if self.pose_not_before_tick is not None:
            delta = (frame.tick_ms - self.pose_not_before_tick) & 0xffffffff
            if delta >= 0x80000000 or delta == 0:
                return  # queued pose from the old frame, even if received late
            self.pose_not_before_tick = None
        previous = self.latest
        if previous is not None:
            seq_delta = (frame.sequence - previous.sequence) & 0xFFFFFFFF
            tick_delta = (frame.tick_ms - previous.tick_ms) & 0xFFFFFFFF
            if seq_delta == 0:
                return
            if seq_delta >= 0x80000000 or tick_delta >= 0x80000000:
                self.fail("MCU_reset_or_out_of_order")
                self.origin = None
                self.zero.reset()
                self.reset_yaw_kf()
                self.history.clear()
            elif seq_delta != 1 or not 25 <= tick_delta <= 75:
                self.sequence_gaps += max(seq_delta - 1, 0)
                self.reset_yaw_kf()
                if self.state == "RUNNING":
                    self.fail("MCU_frame_gap_or_period_changed")
            encoder_delta = (frame.counters[14] - previous.counters[14]) & 0xFFFFFFFF
            if encoder_delta != 1 and self.state == "RUNNING":
                self.fail("encoder_sample_gap_or_repeat")
            self.rx_interval_ms = 1000 * (frame.received_s - previous.received_s)
        self.latest = frame
        # 保留角速度滤波诊断；滤波输出不参与状态外推或三级控制。
        self.yaw_filter.update(frame.yaw_rate, frame.tick_ms, frame.sequence)
        if self.controller.config.enable_yaw_kf:
            effective_rtk = (
                self.latest_rtk_quality if rtk_quality is None else int(rtk_quality)
            )
            forward_speed = float(np.mean(frame.wheel))
            self.fused_yaw_rad = self.yaw_kf.update(
                frame.pose[0],
                frame.pose[1],
                frame.pose[2],
                forward_speed,
                frame.yaw_rate,
                effective_rtk,
                frame.tick_ms,
                frame.sequence,
            )
        else:
            self.fused_yaw_rad = float(frame.pose[2])
        self.total_frames += 1
        self.corrected, _ = self.zero.update(
            frame.tick_ms / 1000,
            frame.current,
            frame.wheel,
            frame.pwm,
            frame.yaw_rate,
            allow_learning=self.state != "RUNNING",
        )
        if (
            np.max(np.abs(frame.current)) > 0.65
            or np.max(np.abs(self.corrected)) > 0.65
        ):
            self.fail("individual_filtered_current_over_0.65A_provisional_limit")
        if frame.encoder_age_ms > 150 and self.state == "RUNNING":
            self.fail("encoder_stale")
        if not 8 <= frame.battery <= 16.8 and self.state == "RUNNING":
            self.fail("battery_outside_model_range")
        if not self.fresh(now) and self.state == "RUNNING":
            self.fail("telemetry_stale")
        if self.state == "RUNNING":
            try:
                if np.max(np.abs(frame.pwm[[0, 2]] - frame.pwm[[1, 3]])) > 1:
                    raise ControlFault("same_side_applied_PWM_mismatch")
                wheels = frame.wheel
                row = None if self.controller.config.controller_mode == 4 else KVL42.row(
                    self.corrected, wheels, frame.pwm, frame.battery)
                fifo = self.controller.fifo
                side_wheel = np.array([wheels[:2].mean(), wheels[2:].mean()])
                measured_speed = float(side_wheel.mean())
                target_speed = self.reference.speed
                preheating = self.motion_tick is None
                elapsed = self.ghost_elapsed(frame.tick_ms)
                reference, linear_derivatives, angular_derivatives = self.reference.sample_with_derivatives(elapsed)
                control_pose = self.current_pose(frame)
                self.controller.outer(control_pose, reference)
                if preheating or (self.startup_hold and not self._reference_requests_motion(reference)):
                    if preheating:
                        self.preheat_count += 1
                        age = (frame.tick_ms - self.start_tick) & 0xFFFFFFFF
                        if self.preheat_count >= PREHEAT_FRAMES and age >= PREHEAT_MS:
                            self.motion_tick = frame.tick_ms
                    else:
                        self.controller._reset_dynamics(side_wheel, self.corrected.reshape(2, 2).mean(axis=1))
                    self.pwm = np.zeros(2)
                    self.debug = {
                        "control_mode": "PREHEAT" if preheating else "STARTUP_HOLD",
                        "reason": "start_delay" if preheating else "waiting_for_trajectory_motion",
                        "preheat_count": self.preheat_count,
                        "nominal_voltage_estimate": [0., 0.],
                        "nu3": [0., 0.],
                        "reference": reference.tolist(),
                        "pwm": self.pwm.tolist(),
                        "reference_ramp_active": elapsed < self.reference.ramp_s,
                        "startup_measured_speed_mps": measured_speed,
                        "startup_target_speed_mps": target_speed,
                        **self.yaw_kf_tags(),
                    }
                    self.last_output_s = now
                    if row is not None:
                        fifo.append(row)
                    self.history.append(
                        (
                            np.array([frame.pwm[:2].mean(), frame.pwm[2:].mean()]),
                            frame.battery,
                        )
                    )
                    return

                self.startup_hold = False
                self.pwm, self.debug = self.controller.step(
                    control_pose,
                    side_wheel,
                    self.corrected,
                    reference,
                    [] if row is None else list(fifo)[-7:] + [row],
                    frame.battery,
                    yaw_rate=frame.yaw_rate,
                    angular_derivatives=angular_derivatives,
                    linear_derivatives=linear_derivatives,
                )
                self.debug.update(controller_mode_tags(self.controller.config))
                self.debug.update(self.yaw_kf_tags())
                self.debug["reference_ramp_active"] = elapsed < self.reference.ramp_s
                self.debug["startup_measured_speed_mps"] = measured_speed
                self.debug["startup_target_speed_mps"] = target_speed
                if row is not None:
                    fifo.append(row)
                self.last_output_s = now
            except (ControlFault, ValueError, FloatingPointError) as exc:
                self.fail(str(exc))
        self.history.append(
            (np.array([frame.pwm[:2].mean(), frame.pwm[2:].mean()]), frame.battery)
        )

    @staticmethod
    def _reference_requests_motion(reference):
        """判断参考轨迹是否已经要求车辆离开静止起点。"""
        return (
            abs(reference[3]) >= STARTUP_RELEASE_SPEED_MPS
            or abs(reference[4]) >= STARTUP_RELEASE_YAW_RATE_RADPS
        )

    def watchdog(self, now):
        """反馈超时或输出周期异常时锁定故障并停止输出。"""
        if self.state == "RUNNING" and (
            not self.fresh(now)
            or self.last_output_s is None
            or now - self.last_output_s > 0.12
        ):
            self.fail("host_feedback_or_control_timeout")

    def status(self, now):
        """生成供 RQT 读取的控制状态、链路和误差诊断字典。"""
        return {
            **field_meta.snapshot(self, FIELD),
            "state": self.state,
            "state_prediction_enabled": False,
            "feedback_source": "measured",
            "prediction_horizon_s": 0.0,
            "reference_mode": "direct",
            "reference_filter_enabled": False,
            "reference_rate_limit_enabled": False,
            "enable_yaw_kf": bool(self.controller.config.enable_yaw_kf),
            **self.yaw_kf_tags(),
            "fault": self.fault,
            "recalibration_phase": None if self.recalibration is None else self.recalibration.phase,
            "recalibration_request_id": None if self.recalibration is None else self.recalibration.request_id,
            "startup_hold": self.startup_hold or (self.state == "RUNNING" and self.motion_tick is None),
            "startup_accel_mps2": self.controller.config.startup_accel_mps2,
            "saturation_mode": self.controller._saturation_mode(),
            "saturation_gamma": self.controller.config.saturation_gamma,
            **controller_mode_tags(self.controller.config),
            "current_zero_valid": self.zero.valid,
            "current_offset_a": self.zero.offset.tolist(),
            "current_raw_a": (
                None if self.latest is None else self.latest.current.tolist()
            ),
            "current_corrected_a": self.corrected.tolist(),
            "ghost_origin": None if self.origin is None else self.origin.tolist(),
            "sequence": None if self.latest is None else self.latest.sequence,
            "telemetry_age_ms": (
                None if self.latest is None else 1000 * (now - self.latest.received_s)
            ),
            "encoder_age_ms": (
                None if self.latest is None else self.latest.encoder_age_ms
            ),
            "rx_interval_ms": self.rx_interval_ms,
            "compute_ms": self.compute_ms,
            "tx_ms": self.tx_ms,
            "total_frames": self.total_frames,
            "sequence_gaps": self.sequence_gaps,
            "skipped_host_frames": self.skipped_host_frames,
            "pwm_right_left": self.pwm.tolist(),
            "reference_settings": self.settings,
        }


# ================================================================
# G. ROS 节点、收发线程与遥测发布
# ================================================================
CONTROL_PERIOD_S = 0.05
MIN_AA57_INTERVAL_S = 0.010
GHOST_PATH_MAX_POSES = 200
GHOST_PATH_PUBLISH_DIVIDER = 10  # 10 Hz publish timer -> <= 1 Hz /ghost/path
REAL_PATH_MAX_POSES = 320
REAL_PATH_PUBLISH_DIVIDER = 10  # 10 Hz publish timer -> <= 1 Hz ~real_path
REAL_PATH_MIN_DIST_M = 0.065
VIS_FRAME_ID = "map"
SERIAL_RETRY_S = 0.5
SERIAL_READ_TIMEOUT_S = 0.02
SERIAL_WRITE_TIMEOUT_S = 0.02
MAX_READ_BYTES = 4096


class RosControllerNode:
    """独占 STM32 串口；接收、计算、发送分别运行，服务供 RQT 调用。"""

    def __init__(self):
        """建立线程锁、串口参数、控制引擎、ROS 接口和三个工作线程。"""
        self.lock = threading.RLock()
        self.port_lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.done = threading.Event()
        self.new_frame = threading.Event()
        self.new_command = threading.Event()
        self.pending_frames = deque()
        self.last_aa57_write_s = None
        self.pwm_port = None
        self.telemetry_backlog_warnings = 0
        self.encoder_duplicate_warnings = 0
        self.link_health = {}
        self.calibration_status = {}
        self.calibration_log_key = None

        self.port = None
        self.serial_write_count = 0
        self.serial_write_errors = 0
        self.serial_write_consecutive_errors = 0
        self.serial_write_max_ms = 0.0
        self.serial_write_last_error = ""
        self.port_name = rospy.get_param("~port", "/dev/ttySerial")
        self.baud = int(rospy.get_param("~baud", 460800))
        raw_hardware_output = rospy.get_param("~hardware_output", False)
        if isinstance(raw_hardware_output, str):
            self.hardware_output = raw_hardware_output.strip().lower() in (
                "1", "true", "yes", "on"
            )
        else:
            self.hardware_output = bool(raw_hardware_output)
        self.parser = FrameParser()
        self.latest_frame = None
        self.processed_sequence = None
        self.ghost_path = Path()
        self.ghost_path.header.frame_id = VIS_FRAME_ID
        self.ghost_last_sequence = None
        self.ghost_path_publish_counter = 0
        self.ghost_path_dirty = False
        self.real_path = Path()
        self.real_path.header.frame_id = VIS_FRAME_ID
        self.real_last_sequence = None
        self.real_path_publish_counter = 0
        self.real_path_dirty = False

        initial_auxiliary_kind = int(rospy.get_param("~auxiliary_kind", 2))
        initial_controller_mode = int(rospy.get_param("~controller_mode", 0))
        initial_saturation_mode = str(rospy.get_param("~saturation_mode", "flattop"))
        initial_saturation_gamma = float(rospy.get_param("~saturation_gamma", 8.0))
        raw_enable_yaw_kf = rospy.get_param("~enable_yaw_kf", True)
        if isinstance(raw_enable_yaw_kf, str):
            initial_enable_yaw_kf = raw_enable_yaw_kf.strip().lower() in (
                "1", "true", "yes", "on"
            )
        else:
            initial_enable_yaw_kf = bool(raw_enable_yaw_kf)
        self.engine = ControlEngine(ThreeStageController(
            ControllerConfig(auxiliary_kind=initial_auxiliary_kind,
                             controller_mode=initial_controller_mode,
                             saturation_mode=initial_saturation_mode,
                             saturation_gamma=initial_saturation_gamma,
                             enable_yaw_kf=initial_enable_yaw_kf),
        ))
        self.engine.tx_event = self.new_command
        self.engine.yaw_filter = CausalYawFilter(
            rospy.get_param("~yaw_filter_tau_s", 0.05),
            rospy.get_param("~yaw_gyro_bias_rad_s", 0.0),
        )
        self.imu_diagnostics_by_sequence = {}
        self.zero_log_valid = False
        rospy.loginfo("feedback_mode=measured: prediction/filtering=off; ghost_startup_accel=%.3f m/s^2",
                      self.engine.controller.config.startup_accel_mps2)
        rospy.loginfo("wait_current_zero: keep the vehicle stationary with PWM at zero")

        self._create_publishers()
        self._create_services()
        self.reconfigure = Server(TrackingConfig, self.configure)
        self.reconfigure.update_configuration(dict(
            active_version=ACTIVE_VERSION,
            auxiliary_kind=initial_auxiliary_kind,
            controller_mode=initial_controller_mode,
            saturation_mode=initial_saturation_mode,
            saturation_gamma=initial_saturation_gamma,
        ))
        self._publish_controller_mode()
        self.threads = [
            threading.Thread(target=self.reader, name="stm32-rx", daemon=True),
            threading.Thread(target=self.control, name="tracking-control", daemon=True),
            threading.Thread(target=self.transmitter, name="stm32-tx", daemon=True),
        ]
        for worker in self.threads:
            worker.start()

        self.timer = rospy.Timer(rospy.Duration(0.1), self.publish)
        rospy.logwarn(
            "BLF ready: port=%s baud=%d hardware_output=%s",
            self.port_name,
            self.baud,
            self.hardware_output,
        )

    def _create_publishers(self):
        """创建状态、位姿、电机、PWM 和原始遥测 ROS 发布器。"""
        self.calibration_pub = rospy.Publisher("~calibration", String, queue_size=20, latch=True)
        self.controller_mode_pub = rospy.Publisher("~controller_mode", String, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher("~status", String, queue_size=1)
        self.debug_pub = rospy.Publisher("~debug", String, queue_size=1)
        self.trace_pub = rospy.Publisher("~control_trace", String, queue_size=100)
        self.fault_pub = rospy.Publisher("~fault_event", String, queue_size=128)
        self.serial_write_pub = rospy.Publisher("~serial_write_trace", String, queue_size=100)
        self.timing_pub = rospy.Publisher("~timing", String, queue_size=100)
        self.imu_feedback_pub = rospy.Publisher("~imu_feedback", String, queue_size=100)
        self.yaw_feedback_pub = rospy.Publisher("~yaw_feedback", String, queue_size=100)
        self.link_health_pub = rospy.Publisher("~link_health", String, queue_size=100)
        self.pwm_ack_pub = rospy.Publisher("~pwm_ack", String, queue_size=256)
        self.motor_pub = rospy.Publisher("~motors", JointState, queue_size=1)
        self.pwm_pub = rospy.Publisher("~pwm", JointState, queue_size=1)
        self.raw_current_pub = rospy.Publisher(
            "~motors_raw_current", JointState, queue_size=1
        )
        self.pose_pub = rospy.Publisher("~pose", PoseStamped, queue_size=1)
        self.real_path_pub = rospy.Publisher("~real_path", Path, queue_size=1, latch=True)
        self.ghost_pose_pub = rospy.Publisher("/ghost/pose", PoseStamped, queue_size=1)
        self.ghost_twist_pub = rospy.Publisher("/ghost/twist", TwistStamped, queue_size=1)
        self.ghost_path_pub = rospy.Publisher("/ghost/path", Path, queue_size=1, latch=True)
        self.wire_pub = rospy.Publisher(
            "~telemetry_wire", Float64MultiArray, queue_size=4
        )

    def _create_services(self):
        """注册幽灵起点、启动、停止和故障复位服务。"""
        self.services = [
            rospy.Service("~set_ghost_origin", Trigger, self.capture_origin),
            rospy.Service("~start", Trigger, self.start),
            rospy.Service("~stop", Trigger, self.stop),
            rospy.Service("~reset_fault", Trigger, self.reset_fault),
        ]

    def configure(self, config, _level):
        """停车状态更新轨迹和控制器参数，并处理一次性动作。"""
        settings = {
            "mode": PATH_MODES[int(config["path_mode"])],
            "speed": config["speed"],
            "radius": config["radius"],
            "figure8_a": config["figure8_a"],
            "figure8_b": config["figure8_b"],
        }
        actions = (
            "apply_parameters",
            "set_ghost_origin",
            "start_tracking",
            "stop_tracking",
            "reset_fault",
        )
        with self.lock:
            config["active_version"] = ACTIVE_VERSION
            stop_requested = bool(config.get("stop_tracking", False))
            if stop_requested or (settings["mode"] == "stop" and
                    self.engine.settings["mode"] != "stop" and not config.get("reset_fault", False)):
                self.engine.stop()
                rospy.logwarn("Dynamic Reconfigure action: emergency stop")
                if stop_requested:
                    self.new_command.set()
                    self._restore_config(config)
                    return config
            if config.get("reset_fault", False):
                result = self._reset_fault_locked()
                (rospy.loginfo if result[0] else rospy.logwarn)("Reset fault: %s", result[1])
            mode = str(config["saturation_mode"])
            gamma = float(config["saturation_gamma"])
            auxiliary_kind = int(config["auxiliary_kind"])
            controller_mode = int(config["controller_mode"])
            if (mode not in ("tanh", "flattop") or
                    not np.isfinite(gamma) or gamma <= 0.0 or
                    auxiliary_kind not in (0, 1, 2) or
                    controller_mode not in range(len(CONTROLLER_MODES))):
                self._restore_config(config)
                rospy.logwarn("Invalid saturation or auxiliary configuration")
                return config
            if (self.engine.state == "RUNNING" and
                    controller_mode != self.engine.controller.config.controller_mode):
                accepted, message = False, "Stop before changing controller mode."
            else:
                accepted, message = self.engine.configure(settings)
            if self.engine.state != "RUNNING":
                self.new_command.set()
            if not accepted:
                self._restore_config(config)
                rospy.logwarn(message)
            else:
                previous_controller_mode = self.engine.controller.config.controller_mode
                if controller_mode != previous_controller_mode:
                    accepted, message = self.engine.set_controller_mode(controller_mode)
                mode = "tanh" if controller_mode == 1 else (
                    "flattop" if controller_mode in (0, 2, 3) else mode)
                config["saturation_mode"] = mode
                self.engine.controller.config = replace(
                    self.engine.controller.config,
                    auxiliary_kind=auxiliary_kind,
                    saturation_mode=mode,
                    saturation_gamma=gamma,
                )
                if controller_mode != previous_controller_mode:
                    self._publish_controller_mode()
                if config.get("apply_parameters", False):
                    rospy.loginfo("Dynamic Reconfigure action: parameters applied")
                if config.get("set_ghost_origin", False):
                    result = self.engine.capture_origin(time.monotonic())
                    rospy.loginfo("Set ghost origin: %s", result[1])
                if config.get("start_tracking", False):
                    result = self.engine.start(time.monotonic())
                    if result[0]:
                        self._reset_ghost_path()
                        rospy.loginfo("Start tracking: %s", result[1])
                    else:
                        rospy.logwarn("Start tracking rejected: %s", result[1])
            config["active_version"] = ACTIVE_VERSION
            for action in actions:
                if action in config:
                    config[action] = False
        return config

    def _publish_controller_mode(self):
        snapshot = controller_mode_snapshot(self.engine.controller.config,
                                            rospy.Time.now().to_sec())
        snapshot.update(FIELD, instance_id=field_meta.INSTANCE, weights_sha256=KVL42.WEIGHTS,
                        normalizer_sha256=KVL42.NORMALIZER)
        self.controller_mode_pub.publish(String(data=diagnostic_json(snapshot)))

    def _restore_config(self, config):
        """当运行状态拒绝参数修改时把界面恢复为已生效配置。"""
        settings = self.engine.settings
        config.update(
            active_version=ACTIVE_VERSION,
            path_mode=PATH_MODES.index(settings["mode"]),
            speed=settings["speed"],
            radius=settings["radius"],
            figure8_a=settings["figure8_a"],
            figure8_b=settings["figure8_b"],
            auxiliary_kind=self.engine.controller.config.auxiliary_kind,
            controller_mode=self.engine.controller.config.controller_mode,
            saturation_mode=self.engine.controller.config.saturation_mode,
            saturation_gamma=self.engine.controller.config.saturation_gamma,
        )
        for action in (
            "apply_parameters",
            "set_ghost_origin",
            "start_tracking",
            "stop_tracking",
            "reset_fault",
        ):
            if action in config:
                config[action] = False

    def capture_origin(self, _request):
        """仅在遥测新鲜且车辆静止时记录幽灵车起点。"""
        with self.lock:
            result = self.engine.capture_origin(time.monotonic())
        return TriggerResponse(*result)

    def start(self, _request):
        """检查门控、校零、数据和静止条件后启动跟踪状态机。"""
        with self.lock:
            result = self.engine.start(time.monotonic())
            if result[0]:
                self._reset_ghost_path()
        return TriggerResponse(*result)

    def _reset_ghost_path(self):
        """清空上一次实验的参考与实车轨迹，下一次 Start 从幽灵起点重新记录。"""
        self.ghost_path = Path()
        self.ghost_path.header.frame_id = VIS_FRAME_ID
        self.ghost_last_sequence = None
        self.ghost_path_publish_counter = 0
        self.ghost_path_dirty = True
        self.real_path = Path()
        self.real_path.header.frame_id = VIS_FRAME_ID
        self.real_last_sequence = None
        self.real_path_publish_counter = 0
        self.real_path_dirty = True

    def _snapshot_ghost_path_locked(self):
        """在持锁状态下创建 /ghost/path 浅拷贝，避免锁外发布发生竞争。"""
        snapshot = Path()
        snapshot.header = self.ghost_path.header
        snapshot.poses = list(self.ghost_path.poses)
        return snapshot

    def _snapshot_real_path_locked(self):
        """在持锁状态下创建 ~real_path 浅拷贝，避免锁外发布发生竞争。"""
        snapshot = Path()
        snapshot.header = self.real_path.header
        snapshot.poses = list(self.real_path.poses)
        return snapshot

    def _prepare_real_path_publish_locked(self, stamp, frame_sequence, real_pose):
        """按最小空间步长抽样并维护最多 320 点的 ~real_path，按 1 Hz 限频发布。"""
        if not hasattr(self, "real_path"):
            self.real_path = Path()
            self.real_path.header.frame_id = VIS_FRAME_ID
            self.real_last_sequence = None
            self.real_path_publish_counter = 0
            self.real_path_dirty = False
        is_running = self.engine.state == "RUNNING"
        if is_running and real_pose is not None:
            if self.real_last_sequence != frame_sequence:
                append_pose = not self.real_path.poses
                if not append_pose:
                    prev_p = self.real_path.poses[-1].pose.position
                    cur_p = real_pose.pose.position
                    append_pose = math.hypot(cur_p.x - prev_p.x, cur_p.y - prev_p.y) >= REAL_PATH_MIN_DIST_M
                if append_pose:
                    self.real_path.header.stamp = stamp
                    pose_point = PoseStamped()
                    pose_point.header = real_pose.header
                    pose_point.pose = real_pose.pose
                    self.real_path.poses.append(pose_point)
                    if len(self.real_path.poses) > REAL_PATH_MAX_POSES:
                        del self.real_path.poses[: len(self.real_path.poses) - REAL_PATH_MAX_POSES]
                self.real_last_sequence = frame_sequence
        self.real_path.header.stamp = stamp
        if not is_running and self.real_path_dirty:
            self.real_path_dirty = False
            self.real_path_publish_counter = 1
            return self._snapshot_real_path_locked()
        if real_pose is None:
            return None
        publish_now = (self.real_path_publish_counter % REAL_PATH_PUBLISH_DIVIDER) == 0
        self.real_path_publish_counter += 1
        if not publish_now:
            return None
        self.real_path_dirty = False
        return self._snapshot_real_path_locked()

    def _prepare_ghost_path_publish_locked(self, stamp, frame_sequence, ghost_pose):
        """维护最多 200 点的 /ghost/path 滑窗，并按 1 Hz 限频（非 RUNNING 清空立即发一次）。"""
        is_running = self.engine.state == "RUNNING"
        if is_running and ghost_pose is not None:
            if self.ghost_last_sequence != frame_sequence:
                self.ghost_path.header.stamp = stamp
                pose_point = PoseStamped()
                pose_point.header = ghost_pose.header
                pose_point.pose = ghost_pose.pose
                self.ghost_path.poses.append(pose_point)
                self.ghost_last_sequence = frame_sequence
                if len(self.ghost_path.poses) > GHOST_PATH_MAX_POSES:
                    del self.ghost_path.poses[
                        : len(self.ghost_path.poses) - GHOST_PATH_MAX_POSES
                    ]
        self.ghost_path.header.stamp = stamp
        if not is_running and self.ghost_path_dirty:
            self.ghost_path_dirty = False
            self.ghost_path_publish_counter = 1
            return self._snapshot_ghost_path_locked()
        if ghost_pose is None:
            return None
        publish_now = (
            self.ghost_path_publish_counter % GHOST_PATH_PUBLISH_DIVIDER
        ) == 0
        self.ghost_path_publish_counter += 1
        if not publish_now:
            return None
        self.ghost_path_dirty = False
        return self._snapshot_ghost_path_locked()

    def stop(self, _request):
        """停止跟踪并清零命令，同时保留幽灵车起点。"""
        with self.lock:
            self.engine.stop()
        # Wait for any already-authorized serial write before returning STOP.
        with self.write_lock:
            pass
        return TriggerResponse(True, "Stopped; ghost origin retained.")

    def _reset_fault_locked(self):
        now = time.monotonic()
        if self.engine.recalibration is not None and self.engine.recalibration.active:
            return False, "GPS/YAW calibration is already in progress."
        if not self.hardware_output:
            return False, "GPS/YAW calibration drives the chassis; hardware_output must be true."
        if self._current_port() is None:
            return False, "No connected F4 serial port; recalibration was not started."
        if not self.calibration_status or not 0 <= now - self.calibration_status["received_monotonic_s"] <= 0.6:
            return False, "No fresh F4 calibration status; check connection and matching firmware."
        if self.calibration_status["state"] not in (6, 7):
            return False, "Wait for F4 to report calibration complete or stopped FAULT."
        self.engine.begin_recalibration(now, self.calibration_status["generation"])
        self.pending_frames.clear()
        self.zero_log_valid = False
        self._reset_ghost_path()
        self.ghost_path_dirty = False
        self.ghost_path_publish_counter = 1
        self.ghost_path_pub.publish(self._snapshot_ghost_path_locked())
        self.real_path_dirty = False
        self.real_path_publish_counter = 1
        if getattr(self, "real_path_pub", None) is not None:
            self.real_path_pub.publish(self._snapshot_real_path_locked())
        self.new_command.set()
        rospy.logwarn("wait_gps_yaw_calibration: stopping first, then automatic straight calibration (~1 m); START blocked")
        return True, "GPS/YAW recalibration requested; chassis will drive straight. Wait for gps_yaw_calibration_ok, then current_zero_ok; set a NEW ghost origin."

    def reset_fault(self, _request):
        with self.lock:
            result = self._reset_fault_locked()
        return TriggerResponse(*result)

    def _receive_calibration(self, status):
        now = time.monotonic()
        with self.lock:
            previous = self.calibration_status
            if previous:
                delta = (status["f4_tick_ms"] - previous["f4_tick_ms"]) & 0xffffffff
                if delta >= 0x80000000:
                    self.engine.fail("MCU_reset_or_calibration_status_out_of_order")
                    self.engine.origin = self.engine.reference = None
                    if hasattr(self.engine, "reset_yaw_kf"):
                        self.engine.reset_yaw_kf()
            self.calibration_status = status
            session = self.engine.recalibration
            if session is not None and session.active:
                complete = session.receive(status, now)
                if complete:
                    self.engine.finish_recalibration(status)
                    self.pending_frames.clear()
                    rospy.loginfo("gps_yaw_calibration_ok: generation=%s yaw_offset_deg=%.4f; old ghost origin cleared", status["generation"], status["yaw_offset_deg"])
                    rospy.loginfo("wait_current_zero: keep stationary with PWM zero; wait for current_zero_ok, then set NEW ghost origin")
                elif not session.active:
                    self.engine.fail(session.error)
                    rospy.logerr("gps_yaw_calibration_failed: %s", session.error)
            elif self.engine.state == "RUNNING" and status["state"] != 6:
                self.engine.fail("F4_calibration_not_active")
            key = (status["request_id"], status["state"], status["result"])
            if key != self.calibration_log_key:
                rospy.loginfo("gps_yaw_calibration_%s: request=%s result=%s fault=%s", status["state_name"], status["request_id"], status["result"], status["fault_reason"])
                self.calibration_log_key = key
            if session is not None or self.engine.state != "RUNNING":
                self.new_command.set()
        status["stamp_ros_s"] = rospy.Time.now().to_sec()
        self.calibration_pub.publish(String(data=diagnostic_json(status)))

    def _current_port(self):
        """线程安全地读取当前串口对象。"""
        with self.port_lock:
            return self.port

    def _connect_serial(self):
        """打开串口并初始化增量帧解析器。"""
        try:
            candidate = serial.Serial(
                port=self.port_name,
                baudrate=self.baud,
                timeout=SERIAL_READ_TIMEOUT_S,
                write_timeout=SERIAL_WRITE_TIMEOUT_S,
                exclusive=True,
            )
        except (serial.SerialException, OSError) as exc:
            rospy.logwarn_throttle(
                5.0, "Cannot open serial port %s: %s", self.port_name, exc
            )
            return False

        with self.port_lock:
            if self.port is None:
                self.port = candidate
                self.parser = FrameParser()
                accepted = True
            else:
                accepted = False
        if accepted:
            rospy.loginfo("STM32 serial connected: %s @ %d", self.port_name, self.baud)
        else:
            candidate.close()
        return accepted

    def _disconnect_serial(self, expected_port, reason):
        """关闭失效串口，并在跟踪中断时锁定故障。"""
        with self.port_lock:
            if self.port is not expected_port:
                return
            self.port = None
        try:
            expected_port.close()
        except (serial.SerialException, OSError):
            pass
        with self.lock:
            if self.engine.state in ("RUNNING", "RECALIBRATING"):
                self.engine.fail("serial_disconnected: " + str(reason))
                self.new_command.set()
        rospy.logerr_throttle(2.0, "STM32 serial disconnected: %s", reason)

    def reader(self):
        """接收线程：重连、接收和解析串口帧，不等待 PWM 发送完成。"""
        retry_at = 0.0
        while not self.done.is_set() and not rospy.is_shutdown():
            port = self._current_port()
            if port is None:
                now = time.monotonic()
                if now >= retry_at:
                    self._connect_serial()
                    retry_at = now + SERIAL_RETRY_S
                self.done.wait(0.02)
                continue

            try:
                waiting = port.in_waiting
                chunk = port.read(min(max(waiting, 1), MAX_READ_BYTES))
                frames = self.parser.feed(chunk)
                self._publish_wire_frames(frames)
                for calibration in self.parser.calibration_frames:
                    self._receive_calibration(calibration)
                for imu in self.parser.imu_frames:
                    imu["stamp_ros_s"] = rospy.Time.now().to_sec()
                    imu["imu_crc_rejected"] = self.parser.imu_rejected
                    with self.lock:
                        self.imu_diagnostics_by_sequence[imu["telemetry_sequence"]] = imu
                        while len(self.imu_diagnostics_by_sequence) > 64:
                            del self.imu_diagnostics_by_sequence[next(iter(self.imu_diagnostics_by_sequence))]
                    self.imu_feedback_pub.publish(String(data=diagnostic_json(imu)))
                for timing in self.parser.timing_frames:
                    timing["stamp_ros_s"] = rospy.Time.now().to_sec()
                    timing["timing_crc_rejected"] = self.parser.timing_rejected
                    self.timing_pub.publish(String(data=diagnostic_json(timing)))
                for health in self.parser.health_frames:
                    health["stamp_ros_s"] = rospy.Time.now().to_sec()
                    health["link_crc_rejected"] = self.parser.link_rejected
                    self._receive_link_health(health)
                    self.link_health_pub.publish(String(data=diagnostic_json(health)))
                for batch in self.parser.ack_frames:
                    for ack in batch["events"]:
                        ack.update(telemetry_sequence=batch["telemetry_sequence"],
                                   overflow_count=batch["overflow_count"],
                                   stamp_ros_s=rospy.Time.now().to_sec())
                        self.pwm_ack_pub.publish(String(data=diagnostic_json(ack)))
                if frames:
                    self._accept_latest_frame(frames)
            except (serial.SerialException, OSError) as exc:
                self._disconnect_serial(port, exc)
                retry_at = time.monotonic() + SERIAL_RETRY_S

    def _receive_link_health(self, health):
        warn = False
        with self.lock:
            before = self.link_health
            if self.engine.state == "RUNNING" and before:
                fault_counts = ("encoder_received_gaps", "encoder_source_resets",
                                "encoder_queue_dropped", "encoder_bad_frames",
                                "telemetry_tx_errors", "pwm_queue_overflow",
                                "f1_uart_errors", "pwm_ack_timeout_count")
                if any(health[key] != before[key] for key in fault_counts):
                    self.engine.fail("link_error_counter_changed")
                if health["encoder_received_duplicates"] != before["encoder_received_duplicates"]:
                    self.encoder_duplicate_warnings += 1
                    warn = True
            self.link_health = health
        if warn:
            rospy.logwarn_throttle(2.0, "encoder_received_duplicates changed: %s",
                                   health["encoder_received_duplicates"])

    def _publish_wire_frames(self, frames):
        """发布已解析的原始线协议数据，供记录和诊断使用。"""
        for frame in frames:
            payload = list(frame.floats) + list(frame.counters)
            self.wire_pub.publish(Float64MultiArray(data=payload))

    def _accept_latest_frame(self, frames):
        """Queue every decoded frame. Overload faults explicitly; never silently replace one."""
        with self.lock:
            self.pending_frames.extend(frames)
            depth = len(self.pending_frames)
            running = self.engine.state == "RUNNING"
            warn = running and 2 <= depth <= 3
            if warn:
                self.telemetry_backlog_warnings += 1
            if running and 3 < depth <= 8:
                self.engine.fail("host_telemetry_backlog")
            if depth > 8:
                self.engine.skipped_host_frames += len(self.pending_frames) - 1
                self.engine.fail("host_telemetry_queue_overflow")
                self.pending_frames.clear()
                self.pending_frames.append(frames[-1])
                self.new_command.set()
            self.latest_frame = frames[-1]
        self.new_frame.set()
        if warn:
            rospy.logwarn_throttle(2.0, "host_telemetry_backlog: %d frames", depth)

    def control(self):
        """计算线程：每个新 MCU 帧计算一次，跳过重复序号。"""
        while not self.done.is_set() and not rospy.is_shutdown():
            self.new_frame.wait(CONTROL_PERIOD_S)
            self.new_frame.clear()
            control_error = None
            zero_log_event = None
            with self.lock:
                if not self.pending_frames:
                    continue
                frame = self.pending_frames.popleft()
                if self.pending_frames:
                    self.new_frame.set()
                started = time.monotonic()
                if started - frame.received_s > 0.100:
                    self.engine.fail("host_control_frame_stale")
                if hasattr(self.engine, "latest_rtk_quality"):
                    cal = self.calibration_status
                    if (
                        cal
                        and 0.0 <= started - cal.get("received_monotonic_s", -1.0) <= 0.6
                    ):
                        self.engine.latest_rtk_quality = int(cal.get("rtk_quality", 0))
                    else:
                        self.engine.latest_rtk_quality = 0
                self.engine.controller.attempt = {"stage": "before_ingest"}
                generation = self.engine.run_generation
                try:
                    self.engine.ingest(frame, started)
                except (ValueError, FloatingPointError, RuntimeError) as exc:
                    self.engine.fail("control_exception: " + str(exc))
                    control_error = exc
                zero_valid = bool(self.engine.zero.valid)
                if zero_valid != self.zero_log_valid:
                    zero_log_event = (zero_valid, self.engine.zero.offset.copy())
                    self.zero_log_valid = zero_valid
                self.processed_sequence = frame.sequence
                if self.engine.latest is frame:
                    self._offer_pwm_locked(generation, frame, time.monotonic())
                self.new_command.set()
                self.engine.compute_ms = 1000.0 * (time.monotonic() - started)
                yaw_kf_diag = (
                    self.engine.yaw_kf_tags()
                    if hasattr(self.engine, "yaw_kf_tags")
                    else {
                        "raw_yaw_rad": float(frame.pose[2]),
                        "fused_yaw_rad": float(frame.pose[2]),
                        "yaw_kf_bias_deg": 0.0,
                        "yaw_kf_drift_dps": 0.0,
                        "yaw_kf_updates": 0,
                    }
                )
                field = field_meta.snapshot(self.engine, FIELD)
                trace_state = (
                    self.engine.state, self.engine.fault,
                    self.engine.yaw_filter.diagnostic,
                    self.imu_diagnostics_by_sequence.get(frame.sequence),
                    self.engine.corrected.copy(), self.engine.zero.offset.copy(),
                    self.link_health, self.engine.pwm.copy(), self.engine.debug,
                    self.engine.controller.attempt, self.engine.settings,
                    self.engine.controller.config, self.engine.compute_ms,
                    self.engine.skipped_host_frames,
                    yaw_kf_diag,
                )
            (state, fault, yaw_diagnostic, imu_diagnostic, corrected, offset,
             link_health, command_pwm, debug, attempt, settings, config,
             compute_ms, skipped_host_frames, yaw_kf_diag) = trace_state
            trace = {
                **field, 'hardware_output': getattr(self, 'hardware_output', None),
                "schema": 1, "stamp_ros_s": rospy.Time.now().to_sec(),
                "sequence": frame.sequence, "mcu_tick_ms": frame.tick_ms,
                "received_monotonic_s": frame.received_s,
                "control_monotonic_s": started,
                "state": state, "fault": fault,
                "pose": frame.pose.tolist(), "yaw_rate_rad_s": frame.yaw_rate,
                **yaw_kf_diag,
                "yaw_feedback": dict(yaw_diagnostic),
                "imu_diagnostics": imu_diagnostic,
                "wheel_mps": frame.wheel.tolist(), "current_a": frame.current.tolist(),
                "corrected_current_a": corrected.tolist(),
                "current_offset_a": offset.tolist(),
                "reported_pwm": frame.pwm.tolist(), "battery_v": frame.battery,
                "encoder_age_ms": frame.encoder_age_ms,
                "link_health": dict(link_health),
                "command_pwm": command_pwm.tolist(),
                "debug": dict(debug, l2_dynamics_mode=("kanayama_pi" if config.controller_mode == 4
                                                       else DYNAMICS_LABEL)),
                "attempt": dict(attempt),
                "settings": dict(settings),
                "config": asdict(config),
                **controller_mode_tags(config),
                "compute_ms": compute_ms,
                "skipped_host_frames": skipped_host_frames,
            }
            if control_error is not None:
                rospy.logerr_throttle(1.0, "Control failed: %s", control_error)
            if zero_log_event is not None:
                if zero_log_event[0]:
                    rospy.loginfo("current_zero_ok: calibration complete; offset_A=%s; ready for manual START", zero_log_event[1].tolist())
                else:
                    rospy.logwarn("wait_current_zero: calibration reset; keep the vehicle stationary")
            try:
                self.trace_pub.publish(String(data=diagnostic_json(trace)))
                yaw_feedback = dict(trace["yaw_feedback"])
                yaw_feedback["stamp_ros_s"] = trace["stamp_ros_s"]
                self.yaw_feedback_pub.publish(String(data=diagnostic_json(yaw_feedback)))
            except (TypeError, ValueError, OverflowError) as exc:
                rospy.logerr_throttle(2.0, "BLF trace serialization failed: %s", exc)

    def _offer_pwm_locked(self, generation, frame, computed_s):
        if self.engine.offer_pwm(generation, frame, computed_s):
            self.pwm_port = self._current_port()
            return True
        return False

    def _write_locked(self, port, command):
        """Caller owns write_lock; never hold the state lock across port.write."""
        if self._current_port() is not port:
            return False
        if not port.is_open:
            raise serial.SerialException("port closed before write")
        written = port.write(command)
        if written != len(command):
            raise serial.SerialException(
                "short write: {}/{} bytes".format(written, len(command))
            )
        return True

    def _tx_kind_locked(self, now):
        engine = self.engine
        engine.watchdog(now)
        if engine.stop_pending:
            return "stop"
        session = engine.recalibration
        if session is not None and session.active:
            kind = session.command_kind(engine.latest, now)
            if not session.active:
                engine.fail(session.error)
                rospy.logerr("gps_yaw_calibration_failed: %s", session.error)
                return "stop"
            return kind
        if engine.state != "RUNNING":
            return "stop"
        if engine.last_pwm_sequence is not None and self.pwm_port is not self._current_port():
            engine.fail("serial_disconnected: port changed before PWM write")
            return "stop"
        slot = engine.pending_command
        if slot is not None:
            generation, seq, rx_s, computed_s, _, frame = slot
            if generation != engine.run_generation or seq != engine.last_pwm_sequence:
                engine.pending_command = None
                return "stop"
            if now > computed_s + CONTROL_PERIOD_S:
                engine.fail("host_PWM_queue_stale")
                return "stop"
            if frame is not engine.latest or not -1e-6 <= now - rx_s <= 0.12:
                engine.fail("host_feedback_or_control_timeout")
                return "stop"
        return "pwm"

    def transmitter(self):
        """One writer: select the latest slot only after obtaining the write lock."""
        deadline = time.monotonic()
        throttle_ms = 0.0
        while not self.done.is_set() and not rospy.is_shutdown():
            port = self._current_port()
            attempted = write_ok = False
            write_error = ""
            cycle_started = time.monotonic()
            wake_at = None
            throttled = False
            try:
                with self.write_lock:
                    with self.lock:
                        if self.done.is_set() or rospy.is_shutdown():
                            return
                        engine = self.engine
                        now = time.monotonic()
                        kind = self._tx_kind_locked(now)
                        session = engine.recalibration
                        slot = engine.pending_command if kind == "pwm" else None
                        aa57 = kind in ("pwm", "calibration_zero")
                        last = self.last_aa57_write_s
                        if port is not self._current_port():
                            continue
                        if not self.hardware_output or port is None:
                            wake_at = now + CONTROL_PERIOD_S
                        elif (not engine.stop_pending and kind != "gps_yaw_restart"
                              and slot is None and now < deadline):
                            wake_at = deadline
                        elif aa57 and last is not None and now < last + MIN_AA57_INTERVAL_S:
                            wake_at = last + MIN_AA57_INTERVAL_S
                            throttled = True
                        if wake_at is None:
                            generation = engine.run_generation
                            frame = engine.latest
                            pwm = np.zeros(2)
                            if slot is not None:
                                _, _, _, _, pwm, frame = slot
                            elif kind == "pwm":
                                pwm = engine.pwm.copy()
                            command = (pack_recalibration(session.request_id) if kind == "gps_yaw_restart"
                                       else pack_pwm(np.repeat(pwm, 2), stop=kind == "stop"))
                            state, corrected = engine.state, engine.corrected.copy()
                            skipped, gaps = engine.skipped_host_frames, engine.sequence_gaps
                            coalesced = engine.pwm_slot_coalesced_count
                            if self.done.is_set() or rospy.is_shutdown():
                                return
                            # Packing or scheduler preemption can carry a slot past its deadline.
                            started = time.monotonic()
                            if (generation != engine.run_generation or self._tx_kind_locked(started) != kind
                                    or (kind == "pwm" and slot is not engine.pending_command)):
                                continue
                            if slot is not None:
                                engine.pending_command = None
                            attempted = True
                        self.new_command.clear()
                    if attempted:
                        write_ok = self._write_locked(port, command)
                        write_finished = time.monotonic()
                        if write_ok:
                            if aa57:
                                self.last_aa57_write_s = write_finished
                            with self.lock:
                                if generation == engine.run_generation:
                                    if kind == "stop":
                                        engine.stop_pending = False
                                    if session is not None and engine.recalibration is session and session.active:
                                        session.sent(kind, write_finished)
                        else:
                            write_error = "port_changed_or_closed_before_write"
            except (serial.SerialException, OSError) as exc:
                write_finished = time.monotonic()
                write_error = type(exc).__name__ + ": " + str(exc)
                if port is not None:
                    self._disconnect_serial(port, exc)

            if wake_at is not None:
                # Neither lock is held. State transitions and replacements wake this wait.
                before = time.monotonic()
                self.new_command.wait(max(0.0, wake_at - before))
                if throttled:
                    throttle_ms += 1000.0 * (time.monotonic() - before)
                continue

            if attempted:
                context = {
                    "state": state, "run_generation": generation,
                    "command_kind": kind,
                    "calibration_request_id": None if session is None else session.request_id,
                    "sequence": None if frame is None else frame.sequence,
                    "mcu_tick_ms": None if frame is None else frame.tick_ms,
                    "telemetry_age_ms": None if frame is None else 1000 * (started - frame.received_s),
                    "encoder_age_ms": None if frame is None else frame.encoder_age_ms,
                    "current_a": None if frame is None else frame.current.tolist(),
                    "corrected_current_a": corrected.tolist(),
                    "reported_pwm": None if frame is None else frame.pwm.tolist(),
                    "skipped_host_frames": skipped, "sequence_gaps": gaps,
                    "pwm_slot_coalesced_count": coalesced,
                    "telemetry_backlog_warnings": self.telemetry_backlog_warnings,
                    "encoder_duplicate_warnings": self.encoder_duplicate_warnings,
                    "aa57_interval_ms": None if not aa57 or last is None else 1000 * (started - last),
                    "throttle_wait_ms": throttle_ms,
                }
                throttle_ms = 0.0
                elapsed_ms = 1000.0 * (write_finished - started)
                self.engine.tx_ms = elapsed_ms
                self.serial_write_count += 1
                self.serial_write_max_ms = max(self.serial_write_max_ms, elapsed_ms)
                if write_ok:
                    self.serial_write_consecutive_errors = 0
                else:
                    self.serial_write_errors += 1
                    self.serial_write_consecutive_errors += 1
                    self.serial_write_last_error = write_error
                try:
                    context.update(
                        schema=1, stamp_ros_s=rospy.Time.now().to_sec(),
                        cycle_monotonic_s=cycle_started, write_monotonic_s=started,
                        schedule_lateness_ms=max(0.0, 1000.0 * (cycle_started - deadline)),
                        duration_ms=elapsed_ms, timeout_ms=1000.0 * SERIAL_WRITE_TIMEOUT_S,
                        success=write_ok, error=write_error, requested_pwm=pwm.tolist(),
                        total_writes=self.serial_write_count, total_errors=self.serial_write_errors,
                        consecutive_errors=self.serial_write_consecutive_errors,
                    )
                    self.serial_write_pub.publish(String(data=diagnostic_json(context)))
                except Exception as exc:
                    rospy.logerr_throttle(2.0, "Serial diagnostic publish failed: %s", exc)

            deadline = write_finished + CONTROL_PERIOD_S

    def publish(self, _event):
        """定期发布状态、调试量、轮速、电流、PWM 和位姿。"""
        with self.lock:
            status = self.engine.status(time.monotonic())
            status["gps_yaw_calibration"] = dict(self.calibration_status)
            status["hardware_output"] = self.hardware_output
            status["serial_connected"] = self._current_port() is not None
            status["parser_rejected"] = self.parser.rejected
            status["fault_event_drops"] = self.engine.fault_event_drops
            status["serial_write_count"] = self.serial_write_count
            status["serial_write_errors"] = self.serial_write_errors
            status["serial_write_consecutive_errors"] = self.serial_write_consecutive_errors
            status["serial_write_max_ms"] = self.serial_write_max_ms
            status["serial_write_last_error"] = self.serial_write_last_error
            fault_events = list(self.engine.fault_events)
            self.engine.fault_events.clear()
            debug = dict(self.engine.debug, **field_meta.snapshot(self.engine, FIELD))
            debug.update(controller_mode_tags(self.engine.controller.config))
            if hasattr(self.engine, "yaw_kf_tags"):
                debug.update(self.engine.yaw_kf_tags())
            frame = self.engine.latest
            corrected_current = self.engine.corrected.copy()
            desired_pwm = self.engine.pwm.copy()
            reference = None
            if self.engine.reference is not None and self.engine.start_tick is not None and frame is not None:
                elapsed = self.engine.ghost_elapsed(frame.tick_ms)
                reference = self.engine.reference.sample(elapsed)

        for event in fault_events:
            event["publish_stamp_ros_s"] = rospy.Time.now().to_sec()
            try:
                self.fault_pub.publish(String(data=diagnostic_json(event)))
            except (TypeError, ValueError, OverflowError) as exc:
                rospy.logerr_throttle(2.0, "BLF fault serialization failed: %s", exc)

        try:
            self.status_pub.publish(String(data=json_text(status)))
        except (TypeError, ValueError, FloatingPointError) as exc:
            rospy.logerr_throttle(2.0, "BLF status JSON publish failed: %s", exc)
        try:
            self.debug_pub.publish(String(data=json_text(debug)))
        except (TypeError, ValueError, FloatingPointError) as exc:
            rospy.logerr_throttle(2.0, "BLF debug JSON publish failed: %s", exc)
        if frame is None:
            with self.lock:
                clear_path = (
                    self._prepare_ghost_path_publish_locked(
                        rospy.Time.now(), None, None
                    )
                    if self.engine.state != "RUNNING" and self.ghost_path_dirty
                    else None
                )
                clear_real_path = (
                    self._prepare_real_path_publish_locked(
                        rospy.Time.now(), None, None
                    )
                    if self.engine.state != "RUNNING" and getattr(self, "real_path_dirty", False)
                    else None
                )
            if clear_path is not None:
                self.ghost_path_pub.publish(clear_path)
            if clear_real_path is not None and getattr(self, "real_path_pub", None) is not None:
                self.real_path_pub.publish(clear_real_path)
            return

        stamp = rospy.Time.now()
        measured = JointState()
        measured.header.stamp = stamp
        measured.name = list(MOTORS)
        measured.velocity = frame.wheel.tolist()
        measured.effort = corrected_current.tolist()
        self.motor_pub.publish(measured)

        command = JointState()
        command.header.stamp = stamp
        command.name = list(MOTORS)
        command.velocity = np.repeat(desired_pwm, 2).tolist()
        command.position = frame.pwm.tolist()
        command.effort = corrected_current.tolist()
        self.pwm_pub.publish(command)

        raw = JointState()
        raw.header.stamp = stamp
        raw.name = list(MOTORS)
        raw.effort = frame.current.tolist()
        self.raw_current_pub.publish(raw)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = VIS_FRAME_ID
        pose.pose.position.x = float(frame.pose[0])
        pose.pose.position.y = float(frame.pose[1])
        pose.pose.orientation.z = float(np.sin(frame.pose[2] / 2.0))
        pose.pose.orientation.w = float(np.cos(frame.pose[2] / 2.0))
        self.pose_pub.publish(pose)

        ghost_pose = None
        if reference is not None:
            ghost_pose = PoseStamped()
            ghost_pose.header.stamp = stamp
            ghost_pose.header.frame_id = VIS_FRAME_ID
            ghost_pose.pose.position.x = float(reference[0])
            ghost_pose.pose.position.y = float(reference[1])
            ghost_pose.pose.orientation.z = float(np.sin(reference[2] / 2.0))
            ghost_pose.pose.orientation.w = float(np.cos(reference[2] / 2.0))
            self.ghost_pose_pub.publish(ghost_pose)

            ghost_twist = TwistStamped()
            ghost_twist.header.stamp = stamp
            ghost_twist.header.frame_id = VIS_FRAME_ID
            ghost_twist.twist.linear.x = float(reference[3])
            ghost_twist.twist.angular.z = float(reference[4])
            self.ghost_twist_pub.publish(ghost_twist)

        with self.lock:
            path_message = self._prepare_ghost_path_publish_locked(
                stamp, frame.sequence, ghost_pose
            )
            real_path_message = self._prepare_real_path_publish_locked(
                stamp, frame.sequence, pose
            )
        if path_message is not None:
            self.ghost_path_pub.publish(path_message)
        if real_path_message is not None and getattr(self, "real_path_pub", None) is not None:
            self.real_path_pub.publish(real_path_message)

    def shutdown(self):
        """关闭 ROS 时发送停止帧、退出线程并释放串口。"""
        self.done.set()
        self.new_command.set()
        self.new_frame.set()
        self.timer.shutdown()
        with self.lock:
            self.engine.stop()

        port = self._current_port()
        if self.hardware_output and port is not None:
            try:
                stop = pack_pwm(np.zeros(4), stop=True)
                with self.write_lock:
                    self._write_locked(port, stop)
                    self._write_locked(port, stop)
            except (serial.SerialException, OSError):
                pass

        for worker in self.threads:
            worker.join(timeout=0.3)
        with self.port_lock:
            port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except (serial.SerialException, OSError):
                pass


# ================================================================
# H. RQT 面板：通过服务和动态参数控制，不阻塞 GUI 线程
# ================================================================
if QT_AVAILABLE:

    class PanelSignals(QObject):
        status = Signal(str)
        result = Signal(str)
        connected = Signal(object)

    class TrackingPanel(Plugin):
        """同一文件内的 RQT 插件，只调用 ROS 接口，不直接操作串口。"""

        def __init__(self, context):
            """建立轨迹参数控件、五个操作按钮、状态订阅和界面定时器。"""
            super(TrackingPanel, self).__init__(context)
            self.setObjectName("BLFTrackingPanel")
            self.closed = threading.Event()
            self.signals = PanelSignals()
            self.client = None
            self.last_status_s = 0.0
            self.namespace = "/blf_three_layer_1027"
            self.widget = QWidget()
            self.widget.setWindowTitle("BLF Tracking Control")
            self.widget.setMinimumWidth(520)
            layout = QVBoxLayout(self.widget)
            self.status = QLabel("Waiting for controller...")
            self.status.setWordWrap(True)
            self.status.setMinimumHeight(100)
            layout.addWidget(self.status)
            form = QFormLayout()
            self.controller_mode = QComboBox()
            self.controller_mode.addItems([label for _, label in CONTROLLER_MODES])
            self.mode = QComboBox()
            self.mode.addItems(["Stop", "Line", "Circle", "Figure-8"])
            self.mode.setCurrentIndex(2)
            self.speed = self.spin(0.01, 0.40, 0.20, 0.02, " m/s")
            self.radius = self.spin(1.5, 10.0, 2.5, 0.10, " m")
            self.figure8_a = self.spin(1.5, 6.0, 3.5, 0.10, " m")
            self.figure8_b = self.spin(0.6, 3.0, 1.5, 0.10, " m")
            for label, field in [
                ("Controller", self.controller_mode),
                ("Path", self.mode),
                ("Speed", self.speed),
                ("Radius", self.radius),
                ("Figure-8 a", self.figure8_a),
                ("Figure-8 b", self.figure8_b),
            ]:
                field.setMinimumHeight(40)
                form.addRow(label, field)
            layout.addLayout(form)
            self.mode.currentIndexChanged.connect(self.update_path_fields)
            self.update_path_fields(self.mode.currentIndex())
            self.controls = []
            grid = QGridLayout()
            operations = [
                ("Apply Parameters", self.apply_settings, ""),
                ("Set Ghost Origin", lambda: self.call("set_ghost_origin"), ""),
                ("Start Tracking", lambda: self.call("start"), "background:#c8e6c9;"),
                (
                    "STOP [Space]",
                    lambda: self.call("stop"),
                    "background:#ef9a9a;font-weight:bold;",
                ),
                ("Reset Fault", lambda: self.call("reset_fault"), ""),
            ]
            for index, (title, callback, style) in enumerate(operations):
                button = QPushButton(title)
                button.setMinimumHeight(64)
                button.setStyleSheet(style + "font-size:16px;")
                button.clicked.connect(lambda _checked=False, action=callback: action())
                if index == 3:
                    button.setShortcut(QKeySequence("Space"))
                grid.addWidget(button, index // 2, index % 2)
                if index != 3:
                    self.controls.append(button)
            layout.addLayout(grid)
            self.result = QLabel("Stop the vehicle, set the ghost origin, move the vehicle back, then start tracking.")
            self.result.setWordWrap(True)
            layout.addWidget(self.result)
            self.signals.status.connect(self.show_status)
            self.signals.result.connect(self.result.setText)
            self.signals.connected.connect(self.set_client)
            self.subscriber = rospy.Subscriber(
                self.namespace + "/status",
                String,
                lambda message: self.signals.status.emit(message.data),
                queue_size=1,
            )
            self.background(self.connect_parameters)
            self.health_timer = QTimer(self.widget)
            self.health_timer.timeout.connect(self.check_connection)
            self.health_timer.start(500)
            context.add_widget(self.widget)

        @staticmethod
        def spin(low, high, value, step, suffix):
            """创建带范围、步长和单位后缀的数值输入框。"""
            widget = QDoubleSpinBox()
            widget.setRange(low, high)
            widget.setDecimals(2)
            widget.setValue(value)
            widget.setSingleStep(step)
            widget.setSuffix(suffix)
            return widget

        def background(self, callback):
            """把阻塞操作放到工作线程运行，并把异常显示到界面。"""

            def execute():
                """在后台线程执行可能等待 ROS 服务的操作，避免卡住界面。"""
                try:
                    callback()
                except Exception as exc:
                    if not self.closed.is_set():
                        self.signals.result.emit(str(exc))

            threading.Thread(target=execute, daemon=True).start()

        def connect_parameters(self):
            """连接动态参数服务并获取当前有效配置。"""
            client = Client(self.namespace, timeout=3.0)
            config = client.get_configuration(timeout=1.0)
            if not self.closed.is_set():
                self.signals.connected.emit((client, config))

        def update_path_fields(self, mode):
            self.radius.setEnabled(mode == PATH_MODES.index("circle"))
            self.figure8_a.setEnabled(mode == PATH_MODES.index("figure8"))
            self.figure8_b.setEnabled(mode == PATH_MODES.index("figure8"))

        def set_client(self, client_and_config):
            """保存参数客户端并用服务端配置更新界面控件。"""
            self.client, config = client_and_config
            if config:
                self.controller_mode.setCurrentIndex(config["controller_mode"])
                self.mode.setCurrentIndex(config["path_mode"])
                self.speed.setValue(config["speed"])
                self.radius.setValue(config["radius"])
                self.figure8_a.setValue(config["figure8_a"])
                self.figure8_b.setValue(config["figure8_b"])

        def apply_settings(self):
            """提交速度、半径、路径类型和方向等用户设置。"""
            if self.client is None:
                self.background(self.connect_parameters)
                self.result.setText("Reconnecting to the parameter service...")
                return
            settings = dict(
                controller_mode=self.controller_mode.currentIndex(),
                path_mode=self.mode.currentIndex(),
                speed=self.speed.value(),
                radius=self.radius.value(),
                figure8_a=self.figure8_a.value(),
                figure8_b=self.figure8_b.value(),
            )

            def update():
                """向动态参数服务提交设置，并检查服务端是否接受。"""
                actual = self.client.update_configuration(settings)
                self.signals.connected.emit((self.client, actual))
                accepted = all(actual[key] == value for key, value in settings.items())
                self.signals.result.emit(
                    "Parameters applied." if accepted else "Parameters rejected: stop first and check path size."
                )

            self.background(update)

        def call(self, operation):
            """异步调用启动、停止、设原点或故障复位服务。"""

            def invoke():
                """调用指定的控制服务并把结果返回到 RQT 界面。"""
                endpoint = self.namespace + "/" + operation
                rospy.wait_for_service(endpoint, timeout=2.0)
                response = rospy.ServiceProxy(endpoint, Trigger)()
                self.signals.result.emit(
                    ("OK: " if response.success else "Rejected: ") + response.message
                )

            self.background(invoke)

        def show_status(self, raw):
            """把控制节点状态 JSON 转换为可读的界面状态。"""
            try:
                data = json.loads(raw)
                self.last_status_s = time.monotonic()
                enabled = "Motor output enabled"
                serial_state = (
                    "Serial connected" if data.get("serial_connected") else "Serial disconnected"
                )
                motion_state = "STARTUP HOLD" if data.get("startup_hold") else data["state"]
                self.status.setText(
                    "Controller: {}\nState: {}  |  {}\nLink: {}\nFault: {}\nCurrent zero: {}  |  Telemetry age: {} ms\nGhost origin: {}".format(
                        data["controller_mode_label"],
                        motion_state,
                        enabled,
                        serial_state,
                        data["fault"] or "无",
                        "valid" if data["current_zero_valid"] else "waiting for stopped calibration",
                        (
                            "--"
                            if data["telemetry_age_ms"] is None
                            else round(data["telemetry_age_ms"], 1)
                        ),
                        data["ghost_origin"],
                    )
                )
                running = data["state"] == "RUNNING"
                self.controller_mode.setEnabled(not running)
                for control in self.controls:
                    control.setEnabled(not running)
            except (KeyError, ValueError, TypeError):
                self.status.setText("Invalid controller status message")

        def check_connection(self):
            """检测状态话题是否超时，并在失联时禁用操作按钮。"""
            if time.monotonic() - self.last_status_s > 1.0:
                self.status.setText("Controller status timed out; check the connection.")
                self.controller_mode.setEnabled(False)
                for control in self.controls:
                    control.setEnabled(False)

        def shutdown_plugin(self):
            """关闭面板订阅、定时器和后台任务标记。"""
            self.closed.set()
            self.health_timer.stop()
            self.subscriber.unregister()
            if self.client is not None:
                self.client.close()

else:

    class TrackingPanel:
        """Placeholder used by non-ROS unit tests without Qt installed."""

        def __init__(self, *_args, **_kwargs):
            """初始化本对象的参数、状态和运行资源。"""
            raise RuntimeError("RQT dependencies are unavailable")


def main():
    """Start the ROS controller node after confirming ROS dependencies exist."""
    if not ROS_AVAILABLE:
        raise RuntimeError("ROS imports failed: {}".format(ROS_IMPORT_ERROR))
    rospy.init_node("blf_three_layer_1027")
    node = RosControllerNode()
    rospy.on_shutdown(node.shutdown)
    rospy.spin()


if __name__ == "__main__":
    main()
