#!/usr/bin/env python3
"""
Energy and Actuator Effort Monitor for Fika Autonomous Workcell.
Supports both Simulation (PyBullet Inverse Dynamics) and Real Hardware (UR RTDE).

Metrics Calculated:
1. Cycle Time (order placement to coffee serving): T [s]
2. Actuator Effort (Torque-Squared Integral): J = ∫ ||τ(t)||^2 dt [N^2 m^2 s]
3. Mechanical Work / Energy: E_mech = ∫ Σ |τ_i(t) * qd_i(t)| dt [Joules, Wh]
4. Electrical Power Draw & Total Energy:
   - Simulation: Electro-mechanical motor loss model (motoring work + I^2*R + quiescent)
   - Real Robot: Integrated directly from UR RTDE 'robot_power_draw' [Watts]
"""

import time
import math
import numpy as np
from typing import Dict, Any, List, Optional
import pybullet as p


class EnergyEffortMonitor:
    def __init__(self, quiescent_power_w: float = 80.0):
        self.quiescent_power_w = quiescent_power_w
        self.active = False
        self.start_time: float = 0.0
        self.end_time: float = 0.0

        # Simulation dynamics tracking
        self.movable_joint_indices: List[int] = []
        self.ur10_dof_indices: List[int] = []
        self.ur10e_dof_indices: List[int] = []

        # Accumulators
        self.ur10e_work_j: float = 0.0
        self.ur10_work_j: float = 0.0
        self.ur10e_effort_nms: float = 0.0
        self.ur10_effort_nms: float = 0.0
        self.total_elec_energy_j: float = 0.0
        self.peak_power_w: float = 0.0
        self.samples_count: int = 0

        # Real hardware RTDE state
        self.hardware_mode: bool = False
        self.prev_step_time: float = 0.0

    def init_simulation_dynamics(self, robot_id: int, client_id: int):
        """Discovers movable DOF indices in PyBullet multi-body for inverse dynamics."""
        self.movable_joint_indices = []
        self.ur10_dof_indices = []
        self.ur10e_dof_indices = []

        num_joints = p.getNumJoints(robot_id, physicsClientId=client_id)
        dof_idx = 0
        for j in range(num_joints):
            info = p.getJointInfo(robot_id, j, physicsClientId=client_id)
            if info[2] != p.JOINT_FIXED:
                self.movable_joint_indices.append(j)
                j_name = info[1].decode("utf-8")
                if "ur10e_" in j_name and ("shoulder" in j_name or "elbow" in j_name or "wrist" in j_name):
                    self.ur10e_dof_indices.append(dof_idx)
                elif "ur10_" in j_name and ("shoulder" in j_name or "elbow" in j_name or "wrist" in j_name):
                    self.ur10_dof_indices.append(dof_idx)
                dof_idx += 1

    def start_cycle(self):
        """Starts energy and effort logging for a coffee order cycle."""
        self.active = True
        self.start_time = time.time()
        self.prev_step_time = self.start_time
        self.ur10e_work_j = 0.0
        self.ur10_work_j = 0.0
        self.ur10e_effort_nms = 0.0
        self.ur10_effort_nms = 0.0
        self.total_elec_energy_j = 0.0
        self.peak_power_w = 0.0
        self.samples_count = 0

    def step_simulation(
        self,
        robot_id: int,
        client_id: int,
        q_ur10: List[float],
        qd_ur10: List[float],
        q_ur10e: List[float],
        qd_ur10e: List[float],
        dt: float = 0.02,
    ):
        """
        Computes joint torques via PyBullet Inverse Dynamics and integrates energy.
        """
        if not self.active or len(self.movable_joint_indices) == 0:
            return

        # Build full multi-body state vector
        num_dof = len(self.movable_joint_indices)
        q_full = [0.0] * num_dof
        qd_full = [0.0] * num_dof
        qdd_full = [0.0] * num_dof

        # Map UR10 arm DOFs
        for idx, dof in enumerate(self.ur10_dof_indices):
            if idx < len(q_ur10):
                q_full[dof] = q_ur10[idx]
                qd_full[dof] = qd_ur10[idx] if qd_ur10 else 0.0

        # Map UR10e arm DOFs
        for idx, dof in enumerate(self.ur10e_dof_indices):
            if idx < len(q_ur10e):
                q_full[dof] = q_ur10e[idx]
                qd_full[dof] = qd_ur10e[idx] if qd_ur10e else 0.0

        try:
            torques = p.calculateInverseDynamics(
                robot_id, q_full, qd_full, qdd_full, physicsClientId=client_id
            )
        except Exception:
            return

        # UR10e Power & Effort
        tau_e = np.array([torques[d] for d in self.ur10e_dof_indices])
        qd_e = np.array([qd_full[d] for d in self.ur10e_dof_indices])
        p_mech_e = float(np.sum(np.abs(tau_e * qd_e)))
        effort_e = float(np.sum(tau_e ** 2))

        # UR10 Power & Effort
        tau_10 = np.array([torques[d] for d in self.ur10_dof_indices])
        qd_10 = np.array([qd_full[d] for d in self.ur10_dof_indices])
        p_mech_10 = float(np.sum(np.abs(tau_10 * qd_10)))
        effort_10 = float(np.sum(tau_10 ** 2))

        # Accumulate mechanical work (Joules)
        self.ur10e_work_j += p_mech_e * dt
        self.ur10_work_j += p_mech_10 * dt
        self.ur10e_effort_nms += effort_e * dt
        self.ur10_effort_nms += effort_10 * dt

        # Estimated electrical power model (quiescent + positive motoring + copper losses)
        # Copper loss approximation: I ~ tau / k_tau, R * I^2 ~ 0.04 * ||tau||^2
        copper_losses = 0.04 * (effort_e + effort_10)
        p_motoring = max(0.0, float(np.sum(tau_e * qd_e))) + max(0.0, float(np.sum(tau_10 * qd_10)))
        p_elec = self.quiescent_power_w + p_motoring + copper_losses

        self.total_elec_energy_j += p_elec * dt
        self.peak_power_w = max(self.peak_power_w, p_elec)
        self.samples_count += 1

    def step_real_hardware(
        self,
        power_w_a: float,
        power_w_b: float,
        torques_a: Optional[List[float]] = None,
        torques_b: Optional[List[float]] = None,
        dt: float = 0.02,
    ):
        """
        Integrates real electrical power directly read from UR RTDE 'robot_power_draw'.
        """
        if not self.active:
            return
        self.hardware_mode = True
        total_power = power_w_a + power_w_b
        self.total_elec_energy_j += total_power * dt
        self.peak_power_w = max(self.peak_power_w, total_power)

        if torques_a:
            self.ur10e_effort_nms += float(np.sum(np.array(torques_a) ** 2)) * dt
        if torques_b:
            self.ur10_effort_nms += float(np.sum(np.array(torques_b) ** 2)) * dt
        self.samples_count += 1

    def stop_cycle(self) -> Dict[str, Any]:
        """Finalizes cycle and returns consolidated energy & effort statistics."""
        self.active = False
        self.end_time = time.time()
        elapsed_sec = max(0.1, self.end_time - self.start_time)
        avg_power_w = self.total_elec_energy_j / elapsed_sec

        stats = {
            "elapsed_seconds": round(elapsed_sec, 2),
            "total_energy_joules": round(self.total_elec_energy_j, 1),
            "total_energy_wh": round(self.total_elec_energy_j / 3600.0, 3),
            "average_power_watts": round(avg_power_w, 1),
            "peak_power_watts": round(self.peak_power_w, 1),
            "robot_a_ur10e": {
                "mechanical_work_joules": round(self.ur10e_work_j, 1),
                "actuator_effort_nms": round(self.ur10e_effort_nms, 1),
            },
            "robot_b_ur10": {
                "mechanical_work_joules": round(self.ur10_work_j, 1),
                "actuator_effort_nms": round(self.ur10_effort_nms, 1),
            },
            "total_mechanical_work_joules": round(self.ur10e_work_j + self.ur10_work_j, 1),
            "mode": "Real RTDE Hardware" if self.hardware_mode else "PyBullet Dynamic Simulation",
        }
        return stats
