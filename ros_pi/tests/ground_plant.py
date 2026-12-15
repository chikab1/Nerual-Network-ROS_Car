"""Frozen pre-migration fit for legacy offline comparisons only."""
import numpy as np

CURRENT_COEFFICIENTS = [
    [
        0.3,
        0.0784284173029266,
        -1.5949605486096976,
        0.0,
        -0.0015365850837352644,
    ],
    [
        0.3,
        0.07014553079678232,
        -1.433736262854871,
        0.0,
        0.0019995121339532406,
    ],
    [
        0.3,
        0.09019362154401678,
        -1.8265543920690404,
        0.0,
        -0.0005109081391071912,
    ],
    [
        0.3,
        0.07732897763918722,
        -1.5440194003866232,
        0.0,
        0.00755131570375167,
    ],
]

WHEEL_COEFFICIENTS = [
    [
        0.990832931603673,
        0.17706652164068598,
        -0.008981332584282659,
        0.14426836361963968,
        -0.0009113077613361609,
    ],
    [
        0.9942772923022248,
        0.17481846112634092,
        -0.009875523747456177,
        0.13823132521934425,
        -0.0004849035326061138,
    ],
]


class GroundPlant:
    def __init__(self, ci=CURRENT_COEFFICIENTS, cw=WHEEL_COEFFICIENTS):
        self.ci, self.cw = np.asarray(ci), np.asarray(cw)

    def wheel_next(self, wheel, motor_current):
        """用地面离散拟合模型预测左右侧轮速的一步变化。"""
        # 经验模型：w[k+1] = cw @ [w, 同侧平均电流, tanh(w/0.02), 对侧-w, 1]。
        # 这里只是一帧（50 ms）预测，不把拟合系数当作连续电机物理参数。
        out = np.empty(2)
        for side in range(2):
            out[side] = self.cw[side] @ [
                wheel[side],
                motor_current[2 * side : 2 * side + 2].mean(),
                np.tanh(wheel[side] / 0.020),
                wheel[1 - side] - wheel[side],
                1.0,
            ]
        return out

    def current_next(self, current, wheel, pwm, battery):
        """用地面离散拟合模型预测四个电机电流的一步变化。"""
        # 四电机分别预测：i[k+1] = a*i + b*u + c*w + g*sign(PWM) + e。
        # 其中 u = Vbattery*PWM/255；电流模型包含采集链路的滤波动态。
        out = np.empty(4)
        for motor in range(4):
            side = motor // 2
            out[motor] = self.ci[motor] @ [
                current[motor],
                battery * pwm[side] / 255,
                wheel[side],
                np.sign(pwm[side]),
                1.0,
            ]
        return out
