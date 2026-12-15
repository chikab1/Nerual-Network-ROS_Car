#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Hardware-free RViz mock preview for Ghost vs Real Figure-8 trajectories.

Strictly never imports serial drivers, hardware controllers, or motor commands.
"""

import math
import time
import numpy as np


FIG8_A = 3.5
FIG8_B = 1.5
SPEED_MPS = 0.20
RAMP_S = 0.9375  # 1.875 * 0.20 / 0.40, matching GhostReference quintic ramp
FRAME_ID = "map"
REAL_MAX_POSES = 320
REAL_MIN_DIST_M = 0.065


def _build_figure8_table():
    heading0 = math.atan2(2.0 * FIG8_B, FIG8_A)
    phases = np.linspace(0.0, 2.0 * math.pi, 1025)
    metric = np.hypot(FIG8_A * np.cos(phases), 2.0 * FIG8_B * np.cos(2.0 * phases))
    ds = np.diff(phases) * 0.5 * (metric[:-1] + metric[1:])
    lengths = np.r_[0.0, np.cumsum(ds)]
    return heading0, phases, lengths, float(lengths[-1])


_HEADING0, _PHASES, _LENGTHS, _LAP_LEN = _build_figure8_table()


def sample_figure8(elapsed_s):
    """Return (x, y, yaw) on the standard 3.5 m x 1.5 m figure-8 at 0.20 m/s."""
    t = max(float(elapsed_s), 0.0)
    if t < RAMP_S:
        u = t / RAMP_S
        dist = SPEED_MPS * RAMP_S * (u ** 4) * (2.5 - 3.0 * u + u ** 2)
    else:
        dist = SPEED_MPS * (t - 0.5 * RAMP_S)
    s_mod = dist % _LAP_LEN
    p = float(np.interp(s_mod, _LENGTHS, _PHASES))
    x0 = FIG8_A * math.sin(p)
    y0 = FIG8_B * math.sin(2.0 * p)
    vx = FIG8_A * math.cos(p)
    vy = 2.0 * FIG8_B * math.cos(2.0 * p)
    c, s = math.cos(_HEADING0), math.sin(_HEADING0)
    x = c * x0 + s * y0
    y = -s * x0 + c * y0
    yaw = math.atan2(vy, vx) - _HEADING0
    return x, y, yaw, dist


def real_offset_pose(t, x, y, yaw):
    """Apply smooth 3-6 cm tracking offset + 2-4 deg heading ripple for visual contrast."""
    lat_err = 0.045 * math.sin(0.55 * t) + 0.015 * math.cos(1.3 * t)
    lon_err = -0.025 + 0.015 * math.sin(0.35 * t)
    yaw_err = math.radians(3.0 * math.sin(0.55 * t + 0.4))
    rx = x + lon_err * math.cos(yaw) - lat_err * math.sin(yaw)
    ry = y + lon_err * math.sin(yaw) + lat_err * math.cos(yaw)
    return rx, ry, yaw + yaw_err


def _make_pose_stamped(PoseStamped, stamp, x, y, yaw):
    msg = PoseStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = FRAME_ID
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.z = math.sin(0.5 * yaw)
    msg.pose.orientation.w = math.cos(0.5 * yaw)
    return msg


def main():
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    print("==========================================", flush=True)
    print("   MOCK PREVIEW ONLY - NO HARDWARE        ", flush=True)
    print("==========================================", flush=True)
    rospy.init_node("blf_rviz_mock_preview", anonymous=False)
    rospy.logwarn("MOCK PREVIEW ONLY - NO HARDWARE")

    ghost_pose_pub = rospy.Publisher("/ghost/pose", PoseStamped, queue_size=1)
    ghost_path_pub = rospy.Publisher("/ghost/path", Path, queue_size=1, latch=True)
    real_pose_pub = rospy.Publisher("/blf_three_layer_1027/pose", PoseStamped, queue_size=1)
    real_path_pub = rospy.Publisher("/blf_three_layer_1027/real_path", Path, queue_size=1, latch=True)

    # Prebuild complete single-lap reference loop for /ghost/path
    c, s = math.cos(_HEADING0), math.sin(_HEADING0)
    grid_p = np.linspace(0.0, 2.0 * math.pi, 241)
    gx_arr = FIG8_A * np.sin(grid_p)
    gy_arr = FIG8_B * np.sin(2.0 * grid_p)
    gvx = FIG8_A * np.cos(grid_p)
    gvy = 2.0 * FIG8_B * np.cos(2.0 * grid_p)
    full_ghost_pts = [
        (float(c * x + s * y), float(-s * x + c * y), float(math.atan2(vy, vx) - _HEADING0))
        for x, y, vx, vy in zip(gx_arr, gy_arr, gvx, gvy)
    ]

    rate = rospy.Rate(10.0)
    t0 = time.monotonic()
    real_poses = []
    prev_lap = -1
    tick = 0

    while not rospy.is_shutdown():
        elapsed = time.monotonic() - t0
        stamp = rospy.Time.now()
        gx, gy, gyaw, dist = sample_figure8(elapsed)
        lap = int(dist // _LAP_LEN)
        if lap != prev_lap:
            real_poses = []
            prev_lap = lap

        rx, ry, ryaw = real_offset_pose(elapsed, gx, gy, gyaw)
        ghost_pose_msg = _make_pose_stamped(PoseStamped, stamp, gx, gy, gyaw)
        real_pose_msg = _make_pose_stamped(PoseStamped, stamp, rx, ry, ryaw)
        ghost_pose_pub.publish(ghost_pose_msg)
        real_pose_pub.publish(real_pose_msg)

        if not real_poses:
            real_poses.append(_make_pose_stamped(PoseStamped, stamp, rx, ry, ryaw))
        else:
            prev = real_poses[-1].pose.position
            if math.hypot(rx - prev.x, ry - prev.y) >= REAL_MIN_DIST_M:
                real_poses.append(_make_pose_stamped(PoseStamped, stamp, rx, ry, ryaw))
                if len(real_poses) > REAL_MAX_POSES:
                    del real_poses[: len(real_poses) - REAL_MAX_POSES]

        if tick % 5 == 0:  # 2 Hz path updates
            g_path = Path()
            g_path.header.stamp = stamp
            g_path.header.frame_id = FRAME_ID
            g_path.poses = [_make_pose_stamped(PoseStamped, stamp, px, py, pyaw) for px, py, pyaw in full_ghost_pts]
            ghost_path_pub.publish(g_path)

            r_path = Path()
            r_path.header.stamp = stamp
            r_path.header.frame_id = FRAME_ID
            r_path.poses = list(real_poses)
            real_path_pub.publish(r_path)

        tick += 1
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()
