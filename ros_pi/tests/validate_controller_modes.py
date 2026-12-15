"""Offline-only nominal ground-model comparison; no ROS or serial I/O."""

import json
import math
from pathlib import Path
import sys

import numpy as np
from ground_plant import GroundPlant

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from blf_three_layer_1027.control_app import (
    CONTROLLER_MODES,
    ControllerConfig, ControlFault, GhostReference, ThreeStageController, wrap,
)


def simulate(mode_id, path, offset=0.0, duration_s=10.0, config=None, controller=None):
    cfg = config or ControllerConfig(controller_mode=mode_id)
    ctl = controller if controller is not None else ThreeStageController(cfg)
    plant = GroundPlant()
    ghost = GhostReference(np.zeros(3), mode=path, speed=0.2, radius=2.5,
                           startup_accel_mps2=cfg.startup_accel_mps2)
    pose = np.array([-offset, 0.0, 0.0])
    wheel = np.zeros(2)
    current = np.zeros(4)
    errors = []
    pwm_peak = current_peak = wheel_peak = 0.0
    fault = ""
    for k in range(int(duration_s / cfg.dt_s)):
        reference, linear_derivatives, angular_derivatives = ghost.sample_with_derivatives(
            k * cfg.dt_s)
        if k * cfg.dt_s < 0.05 and offset == 0.0:
            pwm = np.zeros(2)
            ctl.reset(wheel, np.array([current[:2].mean(), current[2:].mean()]))
        else:
            try:
                pwm, _ = ctl.step(pose.copy(), wheel.copy(), current.copy(), reference,
                                  [], 12.0, angular_derivatives=angular_derivatives,
                                  linear_derivatives=linear_derivatives)
            except (ControlFault, ValueError, FloatingPointError) as exc:
                fault = str(exc)
                break
        errors.append(float(np.linalg.norm(reference[:2] - pose[:2])))
        pwm_peak = max(pwm_peak, float(np.max(np.abs(pwm))))
        current_peak = max(current_peak, float(np.max(np.abs(current))))
        wheel_peak = max(wheel_peak, float(np.max(np.abs(wheel))))
        if current_peak > 0.65:
            fault = "individual_current_over_0.65A"
            break
        next_current = plant.current_next(current, wheel, pwm, 12.0)
        next_wheel = plant.wheel_next(wheel, current)
        speed = float(wheel.mean())
        yaw_rate = float((wheel[0] - wheel[1]) / cfg.track_m)
        pose[0] += cfg.dt_s * speed * math.cos(pose[2])
        pose[1] += cfg.dt_s * speed * math.sin(pose[2])
        pose[2] = wrap(pose[2] + cfg.dt_s * yaw_rate)
        current, wheel = next_current, next_wheel
        if not np.isfinite(np.r_[pose, current, wheel]).all():
            fault = "nonfinite_plant"
            break
    return dict(controller_mode=CONTROLLER_MODES[mode_id][0], path=path,
                offset_m=offset, frames=len(errors), fault=fault,
                max_position_error_m=max(errors, default=0.0),
                final_position_error_m=errors[-1] if errors else None,
                max_pwm=pwm_peak, max_abs_current_a=current_peak,
                max_abs_wheel_mps=wheel_peak)


if __name__ == "__main__":
    for mode_id in range(5):
        for path, offset in (("line", 0.0), ("circle", 0.0),
                             ("figure8", 0.0), ("line", 0.30)):
            print(json.dumps(simulate(mode_id, path, offset), sort_keys=True))
