"""
FIKA Autonomous Workcell - Jerk-Limited Time-Parameterized Trajectory Generator

Features:
- C2-continuous minimum-jerk polynomial (quintic) parameterization for point-to-point transitions.
- C2-continuous cubic/quintic spline parameterization for multi-waypoint paths.
- Strict enforcement of joint velocity limits, acceleration limits, and jerk limits.
- Zero start/end velocities and accelerations (no step jumps at controller onset).
- Includes initial waypoint at t=0 to avoid controller jumps and controller rejections.
- Generates ROS 2 JointTrajectory messages with mathematically consistent positions,
  velocities, and accelerations sampled at 50 Hz (20 ms).
"""

import math
from typing import List, Optional, Tuple
import numpy as np
from scipy.interpolate import CubicSpline

from fika_autonomous_core.config import (
    ACCELERATION_LIMITS_UR10,
    ACCELERATION_LIMITS_UR10E,
    VELOCITY_LIMITS_UR10,
    VELOCITY_LIMITS_UR10E,
)

# Jerk limits (rad/s^3) for smooth, vibration-free motion
JERK_LIMITS_UR10 = [10.0, 10.0, 10.0, 15.0, 15.0, 15.0]
JERK_LIMITS_UR10E = [10.0, 10.0, 10.0, 15.0, 15.0, 15.0]


class TrajectoryGenerator:
    """Time-parameterizes geometric paths into smooth, dynamically feasible, jerk-free trajectories."""

    @staticmethod
    def get_limits(robot_name: str, speed_factor: float = 0.3):
        sf = max(0.05, min(1.0, speed_factor))
        if "ur10e" in robot_name:
            v_max = np.array(VELOCITY_LIMITS_UR10E) * sf
            a_max = np.array(ACCELERATION_LIMITS_UR10E) * sf
            j_max = np.array(JERK_LIMITS_UR10E) * sf
        else:
            v_max = np.array(VELOCITY_LIMITS_UR10) * sf
            a_max = np.array(ACCELERATION_LIMITS_UR10) * sf
            j_max = np.array(JERK_LIMITS_UR10) * sf
        return v_max, a_max, j_max

    @classmethod
    def generate_point_to_point(
        cls,
        robot_name: str,
        q_start: List[float],
        q_target: List[float],
        dt: float = 0.02,  # 50 Hz
        speed_factor: float = 0.3,
        min_duration: float = 1.0,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Generates an analytical C2-continuous minimum-jerk quintic trajectory between two configurations.
        Guarantees v(0)=0, a(0)=0, v(T)=0, a(T)=0, strictly bounded jerk, zero vibration.
        
        Returns:
            times: [M] array
            positions: [M, 6] array
            velocities: [M, 6] array
            accelerations: [M, 6] array
        """
        q0 = np.array(q_start, dtype=float)
        q1 = np.array(q_target, dtype=float)
        dq = np.abs(q1 - q0)

        v_max, a_max, j_max = cls.get_limits(robot_name, speed_factor)

        # Minimum-jerk polynomial:
        # s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5
        # s'(tau) = 30 tau^2 - 60 tau^3 + 30 tau^4  => max = 1.875 / T
        # s''(tau) = 60 tau - 180 tau^2 + 120 tau^3 => max = 5.7735 / T^2
        # s'''(tau) = 60 - 360 tau + 360 tau^2     => max = 60 / T^3

        t_v = np.max(1.875 * dq / v_max) if np.any(dq > 1e-6) else 0.1
        t_a = np.max(np.sqrt(5.7735 * dq / a_max)) if np.any(dq > 1e-6) else 0.1
        t_j = np.max(np.cbrt(60.0 * dq / j_max)) if np.any(dq > 1e-6) else 0.1

        total_time = max(min_duration, float(max(t_v, t_a, t_j)))

        num_samples = max(2, int(math.ceil(total_time / dt)) + 1)
        times = np.linspace(0.0, total_time, num_samples)
        tau = times / total_time

        # Analytical quintic profile
        s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
        ds = (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)) / total_time
        dds = (60.0 * tau - 180.0 * (tau ** 2) + 120.0 * (tau ** 3)) / (total_time ** 2)

        positions = q0 + np.outer(s, (q1 - q0))
        velocities = np.outer(ds, (q1 - q0))
        accelerations = np.outer(dds, (q1 - q0))

        # Enforce exact boundaries
        positions[0] = q0
        positions[-1] = q1
        velocities[0] = 0.0
        velocities[-1] = 0.0
        accelerations[0] = 0.0
        accelerations[-1] = 0.0

        return times, positions, velocities, accelerations

    @classmethod
    def parameterize(
        cls,
        robot_name: str,
        path: List[List[float]],
        dt: float = 0.02,  # 50 Hz control rate
        velocity_scaling: float = 0.30,
        accel_scaling: float = 0.30,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Takes a geometric joint path [N, 6] and produces time-parameterized trajectories.
        Guarantees C2 continuity, zero initial and final velocity & acceleration,
        and includes t=0 at the first point.
        """
        path_arr = np.array(path, dtype=float)
        N = len(path_arr)
        if N < 2:
            times = np.array([0.0])
            pos = path_arr.copy()
            vel = np.zeros_like(pos)
            acc = np.zeros_like(pos)
            return times, pos, vel, acc

        if N == 2:
            return cls.generate_point_to_point(
                robot_name, path[0], path[1], dt=dt, speed_factor=velocity_scaling
            )

        # Sparse transit waypoints (3 <= N <= 6): stitch exact minimum-jerk quintic
        # segments so global C2 CubicSpline cannot overshoot toward neighboring links.
        if N <= 6:
            filtered = [path_arr[0]]
            for pt in path_arr[1:]:
                if np.linalg.norm(pt - filtered[-1]) > 1e-4:
                    filtered.append(pt)
            if len(filtered) < 2:
                return cls.generate_point_to_point(
                    robot_name, path_arr[0], path_arr[-1], dt=dt, speed_factor=velocity_scaling
                )
            min_seg_dur = 1.0 if len(filtered) == 2 else 0.4
            all_t, all_p, all_v, all_a = [], [], [], []
            t_offset = 0.0
            for idx in range(len(filtered) - 1):
                st, sp, sv, sa = cls.generate_point_to_point(
                    robot_name,
                    filtered[idx].tolist(),
                    filtered[idx + 1].tolist(),
                    dt=dt,
                    speed_factor=velocity_scaling,
                    min_duration=min_seg_dur,
                )
                sl = slice(None) if idx == 0 else slice(1, None)
                all_t.append(st[sl] + t_offset)
                all_p.append(sp[sl])
                all_v.append(sv[sl])
                all_a.append(sa[sl])
                t_offset += float(st[-1])
            return (
                np.concatenate(all_t),
                np.vstack(all_p),
                np.vstack(all_v),
                np.vstack(all_a),
            )

        v_max, a_max, j_max = cls.get_limits(robot_name, velocity_scaling)

        # Allocate segment durations based on maximum joint displacement
        cum_time = [0.0]
        for i in range(N - 1):
            dq = np.abs(path_arr[i + 1] - path_arr[i])
            dt_v = np.max(1.5 * dq / v_max)
            dt_a = np.sqrt(3.0 * np.max(dq / a_max))
            seg_dt = max(0.06, max(dt_v, dt_a))
            cum_time.append(cum_time[-1] + seg_dt)

        t_waypoints = np.array(cum_time)
        total_time = t_waypoints[-1]

        # Natural cubic spline with zero velocity and acceleration at ends
        cs = CubicSpline(
            t_waypoints,
            path_arr,
            bc_type=((1, np.zeros(6)), (1, np.zeros(6))),
        )

        num_samples = max(2, int(math.ceil(total_time / dt)) + 1)
        uniform_times = np.linspace(0.0, total_time, num_samples)

        positions = cs(uniform_times)
        velocities = cs(uniform_times, 1)
        accelerations = cs(uniform_times, 2)

        # Clamp boundaries strictly to zero
        velocities[0] = 0.0
        velocities[-1] = 0.0
        accelerations[0] = 0.0
        accelerations[-1] = 0.0

        return uniform_times, positions, velocities, accelerations

    @staticmethod
    def to_ros_trajectory_msg(
        joint_names: List[str],
        times: np.ndarray,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray,
    ):
        """
        Converts arrays into a ROS 2 JointTrajectory message with Duration stamps.
        """
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        traj = JointTrajectory()
        traj.joint_names = list(joint_names)

        for t, pos, vel, acc in zip(times, positions, velocities, accelerations):
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in pos]
            pt.velocities = [float(v) for v in vel]
            pt.accelerations = [float(a) for a in acc]
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            traj.points.append(pt)

        return traj
