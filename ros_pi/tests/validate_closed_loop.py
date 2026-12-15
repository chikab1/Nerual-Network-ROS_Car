"""Exercise the actual deployment controller against nominal and held-out plants.

Synthetic closed loops are separate from measured-command replay. No measured
future pose/current is injected into the synthetic vehicle. Counterfactual
current-filter changes are sensitivities, never claimed as new measurements.
"""

from collections import deque
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from ground_plant import CURRENT_COEFFICIENTS, WHEEL_COEFFICIENTS, GroundPlant

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from blf_three_layer_1027.control_app import (
    ControlFault,
    GhostReference, ThreeStageController, wrap,
)

OUT = ROOT / "data_audit_20261027" / "controller_validation_20261029"


def simulate(name, plant_ci=None, plant_cw=None, radius=2.5, offset=0.0,
             noise_a=0.0, actual_delay=3, yaw_gain=1.0, duration=90.0, filter_alpha=.1,
             config_changes=None, save=True):
    ci = CURRENT_COEFFICIENTS if plant_ci is None else plant_ci
    cw = WHEEL_COEFFICIENTS if plant_cw is None else plant_cw
    controller = ThreeStageController()
    for key, value in (config_changes or {}).items():
        setattr(controller.config, key, value)
    plant = GroundPlant(ci, cw)
    reference = GhostReference([0, 0, 0], radius=radius)
    state_i, state_w, pose = np.zeros(4), np.zeros(2), np.array([-offset, 0.0, 0.0])
    history = deque([(np.zeros(2), 12.13)] * max(actual_delay, 3, 1), maxlen=max(actual_delay, 3, 1))
    records, failure = [], ""
    rng = np.random.RandomState(17)
    for k in range(int(duration / .05) + 1):
        ref = reference.sample(k * .05)
        measured_current = state_i + rng.normal(0, noise_a, 4)
        try:
            pwm, debug = controller.step(pose, state_w, measured_current, ref,
                list(history)[-3:], 12.13,
                future_reference=reference.sample(k * .05 + .15),
                yaw_rate=yaw_gain * (state_w[0] - state_w[1]) / .2669)
        except ControlFault as exc:
            failure = str(exc)
            break
        records.append(dict(t=k * .05, x=pose[0], y=pose[1], xd=ref[0], yd=ref[1],
            heading=pose[2], heading_d=ref[2], pwmR=pwm[0], pwmL=pwm[1],
            wheelR=state_w[0], wheelL=state_w[1], currentR=state_i[:2].mean(),
            currentL=state_i[2:].mean(), Bmin=min(debug["barriers"]),
            filter_residual_outer=debug["filter_residual_outer"],
            filter_residual_wheel=debug["filter_residual_wheel"]))
        if k == int(duration / .05):
            break
        command = pwm if actual_delay == 0 else history[-actual_delay][0]
        next_i = plant.current_next(state_i, state_w, command, 12.13)
        if filter_alpha != .1:
            # Conditional piecewise-constant-envelope approximation only.
            # The latent current envelope is not independently measured.
            rho_old, rho_new = .9**5, (1 - filter_alpha)**5
            envelope = (next_i - rho_old * state_i) / (1 - rho_old)
            next_i = rho_new * state_i + (1 - rho_new) * envelope
        next_w = plant.wheel_next(state_w, state_i)
        speed = .5 * (state_w.mean() + next_w.mean())
        omega = yaw_gain * ((state_w[0] - state_w[1]) + (next_w[0] - next_w[1])) / (2 * .2669)
        angle = pose[2] + .025 * omega
        pose += .05 * np.array([speed * np.cos(angle), speed * np.sin(angle), omega])
        pose[2] = wrap(pose[2])
        state_i, state_w = next_i, next_w
        history.append((pwm.copy(), 12.13))
        if not np.isfinite(np.r_[pose, state_i, state_w]).all():
            failure = "plant_nonfinite"
            break
    data = pd.DataFrame(records)
    if save:
        data.to_csv(OUT / (name + ".csv"), index=False)
    result = dict(name=name, completed=not failure, failure=failure, radius_m=radius,
                  initial_lag_m=offset, noise_a=noise_a, plant_delay=actual_delay,
                  yaw_gain=yaw_gain, filter_alpha_sensitivity=filter_alpha)
    if len(data):
        error = np.hypot(data.x - data.xd, data.y - data.yd)
        result.update(end_s=float(data.t.iloc[-1]), max_position_error_m=float(error.max()),
                      rms_position_error_m=float(np.sqrt(np.mean(error**2))),
                      final_position_error_m=float(error.iloc[-1]),
                      pwm_peak=float(np.max(np.abs(data[["pwmR", "pwmL"]].to_numpy()))),
                      pwm_step_rms=float(np.sqrt(np.mean(np.diff(data[["pwmR", "pwmL"]].to_numpy(), axis=0) ** 2))) if len(data) > 1 else 0.0,
                      pwm_step_peak=float(np.max(np.abs(np.diff(data[["pwmR", "pwmL"]].to_numpy(), axis=0)))) if len(data) > 1 else 0.0,
                      opposite_wheel_PWM_fraction=float(np.mean(data.pwmR * data.pwmL < 0)),
                      min_B=float(data.Bmin.min()))
    return result, data


def main():
    OUT.mkdir(exist_ok=True)
    cases = [("nominal_circle_R2p5", {}), ("nominal_circle_R2", {"radius": 2}),
             ("initial_lag_0p2m", {"offset": .2}),
             ("current_noise_10mA", {"noise_a": .01}),
             ("delay_q2", {"actual_delay": 2}), ("delay_q4", {"actual_delay": 4}),
             ("yaw_gain_m20pct", {"yaw_gain": .8}),
             ("yaw_gain_p20pct", {"yaw_gain": 1.2}),
             ("counterfactual_filter_alpha_0p3", {"filter_alpha": .3})]
    held = json.loads((ROOT / "data_audit_20261027/repair_validation_1027/validation.json").read_text())
    for row in held:
        if row["model"] == "causal_zero_dissipative_friction":
            cases.append(("cross_" + row["bag"], dict(plant_ci=row["current_coefficients"],
                                                    plant_cw=row["wheel_coefficients"])))
    results = []
    for name, arguments in cases:
        result, data = simulate(name, **arguments)
        results.append(result)
        print(json.dumps(result), flush=True)
        if name == "nominal_circle_R2p5" and len(data):
            fig, axes = plt.subplots(2, 2, figsize=(11, 8))
            axes[0, 0].plot(data.xd, data.yd, "--", label="Ghost")
            axes[0, 0].plot(data.x, data.y, label="Synthetic plant")
            axes[0, 0].axis("equal")
            axes[0, 0].legend()
            axes[0, 0].set_title("Synthetic closed loop (not a real-car result)")
            for axis, columns, title in [(axes[0, 1], ["pwmR", "pwmL"], "Applied PWM"),
                                         (axes[1, 0], ["wheelR", "wheelL"], "Wheel speed m/s"),
                                         (axes[1, 1], ["currentR", "currentL"], "Filtered current A")]:
                for column in columns:
                    axis.plot(data.t, data[column], label=column)
                axis.set_title(title)
                axis.legend()
            fig.tight_layout()
            fig.savefig(OUT / "nominal_candidate.png", dpi=140)
            plt.close(fig)
    (OUT / "summary.json").write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
