import numpy as np
import math
import os
import json
import csv
from pathlib import Path
from simulator_setup import setup_simulator
from plotting import plot_results

CONTROLLER_VARIANT = os.environ.get("RDC_CONTROLLER_VARIANT", "v9").strip().lower().replace("-", "_")
RISK_AWARE_VARIANTS = {"energy", "risk", "risk_aware", "risk_damping", "risk_aware_damping"}
POLICY_CONDITIONED_VARIANTS = {"policy", "policy_conditioned", "policy_supervisor", "policy_conditioned_supervisor"}
RISK_SCHEDULED_VARIANTS = RISK_AWARE_VARIANTS | POLICY_CONDITIONED_VARIANTS
VALID_CONTROLLER_VARIANTS = {"v8", "v9"} | RISK_SCHEDULED_VARIANTS
if CONTROLLER_VARIANT not in VALID_CONTROLLER_VARIANTS:
    raise ValueError(f"Unknown RDC_CONTROLLER_VARIANT: {CONTROLLER_VARIANT}")
RUN_LABEL = os.environ.get("RDC_RUN_LABEL", CONTROLLER_VARIANT)
BATCH_MODE = os.environ.get("RDC_BATCH", "0") == "1"
METRICS_FILE = os.environ.get("RDC_METRICS_FILE", f"control_metrics_{RUN_LABEL}.json")
RESIDUAL_FILE = os.environ.get("RDC_RESIDUAL_FILE", "")
DIAGNOSTICS_FILE = os.environ.get("RDC_DIAGNOSTICS_FILE", "")

# Load simulator setup
setup_data = setup_simulator()
sim = setup_data['sim']
plant = setup_data['plant']
plant_context = setup_data['plant_context']
j_motor1 = setup_data['j_motor1']
j_motor2 = setup_data['j_motor2']
j_spring1 = setup_data['j_spring1']
j_spring2 = setup_data['j_spring2']
j_wall = setup_data['j_wall']
L1 = setup_data['L1']
L2 = setup_data['L2']
phi1_init = setup_data['phi1_init']
phi2_init = setup_data['phi2_init']
k1 = setup_data['k1']
k2 = setup_data['k2']
wall_x = setup_data['wall_x']
wall_thickness = setup_data['wall_thickness']
wall_k = setup_data['wall_k']
wall_damping_extra = setup_data['wall_damping_extra']
wall_fric_normal = setup_data['wall_fric_normal']
wall_mu_static = setup_data['wall_mu_static']
wall_mu_coulomb = setup_data['wall_mu_coulomb']
wall_v_stiction = setup_data['wall_v_stiction']
TORQUE_LIMIT = setup_data['TORQUE_LIMIT']
USE_FALSE_TRAJ = setup_data['USE_FALSE_TRAJ']
PRINT_SUMMARY = setup_data['PRINT_SUMMARY']
PLANT_VARIANT = setup_data.get('plant_variant', 'revised')
MESHCAT_ENABLED = setup_data.get('meshcat_enabled', True)

jl1 = j_motor1
jl2 = j_motor2
jdel1 = j_spring1
jdel2 = j_spring2

q_err_integral = np.zeros(2)
CONTROL_DT = 0.001
CONTACT_LOSS_DEBOUNCE_STEPS = 20
risk_state = {
    "prev_contact_gap": None,
    "contact_osc_ema": 0.0,
    "saturation_ema": 0.0,
}


def policy_conditioned_supervisor(
    *,
    in_contact,
    residual_norm,
    energy_risk,
    contact_oscillation_risk,
    saturation_risk,
    dist_to_wall,
    p_des,
    ee_current,
    ee_vel,
    v_des,
):
    """Route high-level action intent into conservative low-level control knobs."""
    progress_error = max(0.0, float(ee_current[1] - p_des[1]))
    progress_stalled = in_contact and progress_error > 0.08 and abs(float(ee_vel[1])) < 0.025 and float(v_des[1]) < -0.015
    residual_risk = float(np.clip((residual_norm - 0.24) / 0.34, 0.0, 1.0))
    contact_loss_risk = float(np.clip((dist_to_wall - 0.010) / 0.026, 0.0, 1.0)) if in_contact else 0.0
    policy_risk = float(
        np.clip(
            0.35 * residual_risk
            + 0.22 * energy_risk
            + 0.18 * contact_oscillation_risk
            + 0.18 * saturation_risk
            + 0.07 * contact_loss_risk,
            0.0,
            1.0,
        )
    )

    route = "continue"
    if in_contact and residual_risk > 0.88 and (energy_risk > 0.70 or contact_oscillation_risk > 0.78):
        route = "hold_review"
    elif in_contact and contact_loss_risk > 0.65:
        route = "recontact"
    elif in_contact and (energy_risk > 0.38 or contact_oscillation_risk > 0.48 or saturation_risk > 0.72 or progress_stalled):
        route = "safe_damping"
    elif in_contact and (policy_risk > 0.32 or residual_risk > 0.55):
        route = "slow_down"

    route_settings = {
        "continue": {
            "speed_scale": 1.0,
            "damping_boost": 0.0,
            "force_relief": 0.0,
            "task_weight_scale": 1.0,
            "recontact_bias": 0.0,
        },
        "slow_down": {
            "speed_scale": 0.98,
            "damping_boost": 0.04,
            "force_relief": 0.0,
            "task_weight_scale": 1.0,
            "recontact_bias": 0.0,
        },
        "safe_damping": {
            "speed_scale": 0.93,
            "damping_boost": 0.12,
            "force_relief": 0.0,
            "task_weight_scale": 0.98,
            "recontact_bias": 0.0,
        },
        "recontact": {
            "speed_scale": 0.88,
            "damping_boost": 0.10,
            "force_relief": -0.04,
            "task_weight_scale": 1.0,
            "recontact_bias": 0.08,
        },
        "hold_review": {
            "speed_scale": 0.80,
            "damping_boost": 0.20,
            "force_relief": 0.0,
            "task_weight_scale": 0.94,
            "recontact_bias": 0.0,
        },
    }
    settings = route_settings[route].copy()
    settings.update(
        {
            "route": route,
            "policy_risk": policy_risk,
            "residual_risk": residual_risk,
            "contact_loss_risk": contact_loss_risk,
            "progress_stalled": float(progress_stalled),
        }
    )
    return settings


def forward_kinematics(q1=None, q2=None, L1=L1, L2=L2):
    # TODO: Implement forward kinematics
    if q1 is None or q2 is None:
        theta_now = np.array([jl1.get_angle(plant_context), jl2.get_angle(plant_context)])
        spring_delta_now = np.array([jdel1.get_angle(plant_context), jdel2.get_angle(plant_context)])
        q_now = theta_now + spring_delta_now
        q1, q2 = q_now[0], q_now[1]

    x = L1 * np.cos(q1) + L2 * np.cos(q1 + q2)
    z = -L1 * np.sin(q1) - L2 * np.sin(q1 + q2)
    return np.array([x, z], dtype=float)



def jacobian(q1, q2, L1=L1, L2=L2):
    J = np.zeros((2, 2), dtype=float)
    J[0, 0] = -L1 * np.sin(q1) - L2 * np.sin(q1 + q2)
    J[0, 1] = -L2 * np.sin(q1 + q2)
    J[1, 0] = -L1 * np.cos(q1) - L2 * np.cos(q1 + q2)
    J[1, 1] = -L2 * np.cos(q1 + q2)
    return J



def damped_pinv_2x2(J, damping=0.06):
    return J.T @ np.linalg.inv(J @ J.T + (damping ** 2) * np.eye(2))



def inverse_kinematics(x, z, L1=L1, L2=L2, q_seed=None):
    # TODO: Implement inverse kinematics
    if q_seed is None:
        q_seed = np.array([phi1_init, phi2_init], dtype=float)

    r2 = float(np.clip(x**2 + z**2, 1e-8, (L1 + L2) ** 2 - 1e-6))
    cos_q2 = np.clip((r2 - L1**2 - L2**2) / (2.0 * L1 * L2), -1.0, 1.0)
    sin_q2_mag = np.sqrt(max(0.0, 1.0 - cos_q2**2))

    candidates = []
    for sgn in (1.0, -1.0):
        q2 = np.arctan2(sgn * sin_q2_mag, cos_q2)
        q1 = np.arctan2(-z, x) - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))
        q_cand = np.array([q1, q2], dtype=float)
        score = 0.9 * np.linalg.norm(q_cand - q_seed)
        if CONTROLLER_VARIANT != "v8":
            # Revised controllers prefer a bent positive-q2 posture to reduce wall jamming.
            score += 1.1 / (abs(q2) + 0.08)
        if CONTROLLER_VARIANT != "v8" and q2 < 0.0:
            score += 3.0
        candidates.append((score, q_cand))

    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]



def trajectory_planner(t):
    # TODO: Implement trajectory planner
    wall_surface_guess = wall_x - wall_thickness / 2.0
    if CONTROLLER_VARIANT == "v8":
        x_contact = wall_surface_guess + 0.0015
        descent_end = 17.0
    else:
        x_contact = wall_surface_guess - 0.014
        descent_end = 26.0

    p0 = np.array([0.34202, 1.93969], dtype=float)
    p1 = np.array([x_contact, 1.52], dtype=float)
    p2 = np.array([x_contact, 0.42], dtype=float)

    def min_jerk(t_now, t0, tf, p_start, p_end):
        if t_now <= t0:
            return p_start, 0.0
        if t_now >= tf:
            return p_end, 0.0
        tau = (t_now - t0) / (tf - t0)
        tau3, tau4, tau5 = tau**3, tau**4, tau**5
        s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
        sd = (30.0 * tau**2 - 60.0 * tau3 + 30.0 * tau4) / (tf - t0)
        p = p_start + (p_end - p_start) * s
        v = (p_end - p_start) * sd
        return p, v

    if t < 3.3:
        x, vx = min_jerk(t, 0.0, 3.3, p0[0], p1[0])
        z, vz = min_jerk(t, 0.0, 3.3, p0[1], p1[1])
    elif t < 4.0:
        x, vx = p1[0], 0.0
        z, vz = p1[1], 0.0
    elif t < descent_end:
        x, vx = min_jerk(t, 4.0, descent_end, p1[0], p2[0])
        z, vz = min_jerk(t, 4.0, descent_end, p1[1], p2[1])
    else:
        x, vx = p2[0], 0.0
        z, vz = p2[1], 0.0

    return np.array([x, z], dtype=float), np.array([vx, vz], dtype=float)



def controller(t, q, qd, theta, thetadot, p_des, v_des, ee_current, wall_surface_x):
    # Joint/task-space impedance controller with optional energy-aware scheduling.
    # Variants:
    #   v8     : original fixed-saturation controller used for ablation.
    #   v9     : revised fixed-saturation controller from the current report.
    #   energy : v9 plus contact-state and elastic-energy gain scheduling.
    q1, q2 = q
    J = jacobian(q1, q2, L1, L2)
    ee_vel = J @ qd
    delta = q - theta
    deltad = qd - thetadot
    elastic_energy = 0.5 * (k1 * delta[0] ** 2 + k2 * delta[1] ** 2)
    energy_risk = float(np.clip((elastic_energy - 4.0) / 6.0, 0.0, 1.0))

    # Simple gravity compensation consistent with the provided lumped model.
    g_tau = np.zeros(2)
    g_tau[0] = -9.81 * (2.65 * np.cos(q1) + 0.75 * np.cos(q1 + q2))
    g_tau[1] = -9.81 * (0.75 * np.cos(q1 + q2))

    q_track = inverse_kinematics(p_des[0], p_des[1], L1, L2, q_seed=q)
    qd_track = damped_pinv_2x2(J, damping=0.06) @ v_des

    # Posture reference kept slightly away from the wall to avoid a singular, over-extended arm.
    p_posture = np.array([
        wall_surface_x - 0.12,
        min(p_des[1] + 0.16, 1.72),
    ], dtype=float)
    q_posture = inverse_kinematics(p_posture[0], p_posture[1], L1, L2, q_seed=q_track)

    dist_to_wall = wall_surface_x - ee_current[0]
    in_contact = dist_to_wall <= 0.012
    prev_contact_gap = risk_state.get("prev_contact_gap")
    if prev_contact_gap is None:
        contact_gap_rate = 0.0
    else:
        contact_gap_rate = (dist_to_wall - prev_contact_gap) / CONTROL_DT
    risk_state["prev_contact_gap"] = float(dist_to_wall)

    contact_osc_sample = float(np.clip(abs(contact_gap_rate) / 0.08, 0.0, 1.0)) if in_contact else 0.0
    if in_contact:
        risk_state["contact_osc_ema"] = 0.96 * risk_state["contact_osc_ema"] + 0.04 * contact_osc_sample
    else:
        risk_state["contact_osc_ema"] *= 0.98
    contact_oscillation_risk = float(risk_state["contact_osc_ema"])
    saturation_risk = float(risk_state.get("saturation_ema", 0.0))
    residual_norm = float(np.linalg.norm(ee_current - p_des))
    if CONTROLLER_VARIANT in RISK_SCHEDULED_VARIANTS:
        saturation_component = 0.45 * saturation_risk if in_contact else 0.0
        damping_risk = max(energy_risk, contact_oscillation_risk, saturation_component)
    else:
        damping_risk = 0.0
    policy_settings = {
        "route": "none",
        "policy_risk": 0.0,
        "residual_risk": 0.0,
        "contact_loss_risk": 0.0,
        "progress_stalled": 0.0,
        "speed_scale": 1.0,
        "damping_boost": 0.0,
        "force_relief": 0.0,
        "task_weight_scale": 1.0,
        "recontact_bias": 0.0,
    }
    if CONTROLLER_VARIANT in POLICY_CONDITIONED_VARIANTS:
        policy_in_contact = bool(t >= 4.0 and in_contact)
        policy_settings = policy_conditioned_supervisor(
            in_contact=policy_in_contact,
            residual_norm=residual_norm,
            energy_risk=energy_risk,
            contact_oscillation_risk=contact_oscillation_risk,
            saturation_risk=saturation_risk,
            dist_to_wall=dist_to_wall,
            p_des=p_des,
            ee_current=ee_current,
            ee_vel=ee_vel,
            v_des=v_des,
        )
        damping_risk = max(damping_risk, policy_settings["damping_boost"])

    Kp_joint = np.array([56.0, 96.0])
    Kd_joint = np.array([8.0, 12.0])
    tau_joint = Kp_joint * (q_posture - q) - Kd_joint * qd
    v_des_eff = v_des.copy()
    fz_min = -36.0
    fz_max = 14.0
    task_weight = 0.45
    contact_state = "free"
    speed_scale = 1.0

    if not in_contact:
        # Free-space Cartesian PD: strong enough in z, moderate in x.
        Fx = 22.0 * (p_des[0] - ee_current[0]) + 7.0 * (v_des[0] - ee_vel[0])
        Fz = 220.0 * (p_des[1] - ee_current[1]) + 22.0 * (v_des[1] - ee_vel[1])
        Fx = float(np.clip(Fx, -4.0, 3.2))
        Fz = float(np.clip(Fz, -22.0, 16.0))
    else:
        if CONTROLLER_VARIANT == "v8":
            x_ref = wall_surface_x + 0.0006
            Fx = 5.0 * (x_ref - ee_current[0]) + 2.2 * (0.0 - ee_vel[0])
            Fz = 150.0 * (p_des[1] - ee_current[1]) + 14.0 * (v_des[1] - ee_vel[1])
            Fx = float(np.clip(Fx, -0.8, 1.0))
            Fz = float(np.clip(Fz, -18.0, 12.0))
            fz_min, fz_max = -18.0, 12.0
            contact_state = "v8_fixed"
        else:
            stagnating = (
                ee_current[1] > p_des[1] + 0.08
                and abs(ee_vel[1]) < 0.025
                and v_des[1] < -0.015
            )
            stagnation_boost = 1.0 if stagnating else 0.0
            if CONTROLLER_VARIANT in RISK_SCHEDULED_VARIANTS:
                if CONTROLLER_VARIANT in POLICY_CONDITIONED_VARIANTS:
                    contact_state = "policy_" + policy_settings["route"]
                    speed_scale = float(np.clip(policy_settings["speed_scale"], 0.35, 1.0))
                else:
                    contact_state = "risk_damped" if damping_risk > 0.35 else "light_contact"
                    speed_scale = float(np.clip(1.0 - 0.35 * damping_risk, 0.65, 1.0))
                v_des_eff[1] *= speed_scale
                force_relief = policy_settings["force_relief"] if CONTROLLER_VARIANT in POLICY_CONDITIONED_VARIANTS else 0.0
                kx = 8.0 - 3.0 * damping_risk
                dx = 3.0 + 5.0 * damping_risk + 2.0 * policy_settings["damping_boost"]
                kz = 220.0 - 70.0 * damping_risk + 25.0 * stagnation_boost * (1.0 - damping_risk)
                dz = 24.0 + 12.0 * damping_risk + 8.0 * policy_settings["damping_boost"]
                fz_min = -36.0 - 4.0 * stagnation_boost * (1.0 - damping_risk) + 12.0 * damping_risk + 18.0 * force_relief
                fz_max = 14.0 - 3.0 * damping_risk
                task_weight = (0.45 - 0.18 * damping_risk) * policy_settings["task_weight_scale"]
            else:
                contact_state = "v9_fixed"
                kx, dx, kz, dz = 8.0, 3.0, 220.0, 24.0

            x_ref = wall_surface_x - 0.014 + policy_settings["recontact_bias"] * max(dist_to_wall, 0.0)
            Fx = kx * (x_ref - ee_current[0]) + dx * (0.0 - ee_vel[0])
            Fz = kz * (p_des[1] - ee_current[1]) + dz * (v_des_eff[1] - ee_vel[1])
            Fx = float(np.clip(Fx, -1.4 + 0.45 * damping_risk, 0.8))
            Fz = float(np.clip(Fz, fz_min, fz_max))

    tau_task = J.T @ np.array([Fx, Fz], dtype=float)

    # Smooth blending between posture control and task-space control.
    if t < 2.2:
        tau_base = 0.60 * tau_joint
    elif t < 3.8:
        alpha = (t - 2.2) / (3.8 - 2.2)
        tau_base = (1.0 - alpha) * (0.70 * tau_joint) + alpha * ((1.0 - task_weight) * tau_joint + task_weight * tau_task)
    else:
        tau_base = (1.0 - task_weight) * tau_joint + task_weight * tau_task

    # Mild q2 shaping prevents deep second-joint spring wind-up.
    q2_floor = 0.85 if in_contact else 0.78
    q2_target = max(q_posture[1], q2_floor)
    tau_base[1] += 8.0 * (q2_target - q2) - 1.8 * qd[1]

    if in_contact:
        tau_base[0] += 2.0 * (q_posture[0] - q1) - 0.6 * qd[0]

    # Extra motor-side damping for flexible-joint oscillation suppression.
    Kd_motor = np.array([7.0, 3.2])
    if CONTROLLER_VARIANT in RISK_SCHEDULED_VARIANTS:
        Kd_motor += np.array([2.0, 4.0]) * damping_risk

    if CONTROLLER_VARIANT == "v8":
        tau_limits = np.array([0.50 * TORQUE_LIMIT, 0.50 * TORQUE_LIMIT])
    else:
        tau_limits = np.array([0.75 * TORQUE_LIMIT, 0.50 * TORQUE_LIMIT])
    tau_raw = tau_base + g_tau - Kd_motor * thetadot
    pre_clip_saturation_level = float(np.max(np.abs(tau_raw) / np.maximum(tau_limits, 1e-9)))
    tau_cmd = np.clip(tau_raw, -tau_limits, tau_limits)

    info = {
        "contact_state": contact_state,
        "elastic_energy": float(elastic_energy),
        "energy_risk": float(energy_risk),
        "damping_risk": float(damping_risk),
        "contact_oscillation_risk": float(contact_oscillation_risk),
        "saturation_risk": float(saturation_risk),
        "speed_scale": float(speed_scale),
        "fz_min": float(fz_min),
        "task_weight": float(task_weight),
        "motor_damping_1": float(Kd_motor[0]),
        "motor_damping_2": float(Kd_motor[1]),
        "tau_limits": tau_limits.copy(),
        "pre_clip_saturation_level": pre_clip_saturation_level,
        "policy_route": policy_settings["route"],
        "policy_risk": float(policy_settings["policy_risk"]),
        "residual_risk": float(policy_settings["residual_risk"]),
        "contact_loss_risk": float(policy_settings["contact_loss_risk"]),
        "progress_stalled": float(policy_settings["progress_stalled"]),
    }

    return tau_cmd, q_track, qd_track, info


# ============================================
# SIMULATION LOOP WITH COMPLETE CONTROL
# ============================================

print("\n" + "=" * 60)
print("RUNNING SIMULATION")
print("=" * 60)

time_log = []
q_log = []
q_des_log = []
qd_log = []
qd_des_log = []
qdd_log = []
qdd_des_log = []
delta_log = []
delta_des_log = []
theta_log = []
theta_des_log = []
thetadot_log = []
thetadot_des_log = []
ee_log = []
ee_des_log = []
tau_log = []
tau_link_log = []
contact_log = []
elastic_energy_log = []
energy_risk_log = []
penetration_log = []
saturation_log = []
contact_bool_log = []
dist_to_wall_log = []
wall_surface_x_log = []
speed_scale_log = []
damping_risk_log = []
contact_oscillation_risk_log = []
saturation_risk_log = []
contact_state_log = []
fz_min_log = []
policy_route_log = []
policy_risk_log = []
residual_risk_log = []
contact_loss_risk_log = []
progress_stalled_log = []

sim.set_target_realtime_rate(0.0 if BATCH_MODE else 1.0)
dt_vis = 0.001
t = 0.0
T_final = 28.0

while t < T_final:

    #  ----Acquire Feedback, Please don't modify this section----
    theta = np.array([jl1.get_angle(plant_context), jl2.get_angle(plant_context)])
    thetadot = np.array([jl1.get_angular_rate(plant_context), jl2.get_angular_rate(plant_context)])

    spring_delta = np.array([jdel1.get_angle(plant_context), jdel2.get_angle(plant_context)])
    spring_deltad = np.array([jdel1.get_angular_rate(plant_context), jdel2.get_angular_rate(plant_context)])
    wall_pos = j_wall.get_translation(plant_context)
    wall_vel = j_wall.get_translation_rate(plant_context)

    wall_drive = -wall_k * wall_pos - wall_damping_extra * wall_vel
    normal_force = max(wall_fric_normal, wall_k * wall_pos)
    fric_static = wall_mu_static * normal_force
    fric_coulomb = wall_mu_coulomb * normal_force
    if abs(wall_vel) < wall_v_stiction and abs(wall_drive) < fric_static:
        wall_fric = -wall_drive
    else:
        wall_fric = -fric_coulomb * np.sign(wall_vel)

    wall_force = wall_drive + wall_fric

    # ---------------------------------------
    q = theta + spring_delta
    qd = thetadot + spring_deltad
    delta = spring_delta

    ee_current = forward_kinematics(q[0], q[1], L1, L2)
    p_des, v_des = trajectory_planner(t)
    wall_surface_x_nominal = (wall_x + wall_pos) - wall_thickness / 2.0
    tau, q_des, qd_des, controller_info = controller(t, q, qd, theta, thetadot, p_des, v_des, ee_current, wall_surface_x_nominal)

    tau_link = np.array([k1 * delta[0], k2 * delta[1]])
    tau_limits = controller_info["tau_limits"]
    saturation_level = float(controller_info.get("pre_clip_saturation_level", np.max(np.abs(tau) / np.maximum(tau_limits, 1e-9))))
    saturation_sample = float(np.clip((saturation_level - 0.80) / 0.40, 0.0, 1.0))
    penetration = float(max(0.0, ee_current[0] - wall_surface_x_nominal))
    qdd_des = np.zeros(2)
    delta_des = np.zeros(2)
    theta_des = q_des.copy()
    thetadot_des = qd_des.copy()

    # -----Please don't modify the wall_force in here ------
    u = np.array([float(tau[0]), float(tau[1]), float(wall_force)])
    plant.get_actuation_input_port().FixValue(plant_context, u)
    sim.AdvanceTo(t + dt_vis)
    t += dt_vis

    # -----Logging data, please don't modify this section ------
    q_wall_pos = j_wall.get_translation(plant_context)
    wall_surface_x_nominal = (wall_x + q_wall_pos) - wall_thickness / 2.0
    dist_to_wall = wall_surface_x_nominal - ee_current[0]
    contact_now = bool(t >= 4.0 and dist_to_wall <= 0.016)
    if CONTROLLER_VARIANT in RISK_SCHEDULED_VARIANTS:
        if contact_now:
            risk_state["saturation_ema"] = 0.97 * risk_state["saturation_ema"] + 0.03 * saturation_sample
        else:
            risk_state["saturation_ema"] *= 0.98

    if contact_now:
        contact_log.append(ee_current.copy())

    # ----Cancel the comment when you need to plot your data. -----
    time_log.append(t)
    q_log.append(q.copy())
    q_des_log.append(q_des.copy())
    qdd_actual = (qd - qd_log[-1]) / dt_vis if qd_log else np.zeros(2)
    qd_log.append(qd.copy())
    qd_des_log.append(qd_des.copy())
    qdd_log.append(qdd_actual)
    qdd_des_log.append(qdd_des.copy())
    delta_log.append(delta.copy())
    delta_des_log.append(delta_des.copy())
    theta_log.append(theta.copy())
    theta_des_log.append(theta_des.copy())
    thetadot_log.append(thetadot.copy())
    thetadot_des_log.append(thetadot_des.copy())
    ee_log.append(ee_current.copy())
    ee_des_log.append(p_des.copy())
    tau_log.append(tau.copy())
    tau_link_log.append(tau_link.copy())
    elastic_energy_log.append(controller_info["elastic_energy"])
    energy_risk_log.append(controller_info["energy_risk"])
    penetration_log.append(penetration)
    saturation_log.append(saturation_level)
    contact_bool_log.append(contact_now)
    dist_to_wall_log.append(float(dist_to_wall))
    wall_surface_x_log.append(float(wall_surface_x_nominal))
    speed_scale_log.append(controller_info["speed_scale"])
    damping_risk_log.append(controller_info["damping_risk"])
    contact_oscillation_risk_log.append(controller_info["contact_oscillation_risk"])
    saturation_risk_log.append(controller_info["saturation_risk"])
    contact_state_log.append(controller_info["contact_state"])
    fz_min_log.append(controller_info["fz_min"])
    policy_route_log.append(controller_info["policy_route"])
    policy_risk_log.append(controller_info["policy_risk"])
    residual_risk_log.append(controller_info["residual_risk"])
    contact_loss_risk_log.append(controller_info["contact_loss_risk"])
    progress_stalled_log.append(controller_info["progress_stalled"])

if q_log:
    q_final = q_log[-1]
    ee_final = forward_kinematics(q_final[0], q_final[1], L1, L2)
else:
    q_final = np.array([phi1_init, phi2_init], dtype=float)
    ee_final = forward_kinematics(q_final[0], q_final[1], L1, L2)

if ee_final is None:
    ee_final = np.array([0.0, 0.0])

if PRINT_SUMMARY and ee_des_log:
    print("\n" + "=" * 60)
    print("SIMULATION COMPLETE")
    print("=" * 60)
    print("Final joint angles  : phi1={:.4f} rad, phi2={:.4f} rad".format(q_final[0], q_final[1]))
    print("Final EE position   : x={:.4f} m, z={:.4f} m".format(ee_final[0], ee_final[1]))
    des_final = np.array(ee_des_log[-1])
    print("Target EE position  : x={:.4f} m, z={:.4f} m".format(des_final[0], des_final[1]))
    print("Position error      : {:.4f} m".format(np.linalg.norm(ee_final - des_final)))


def compute_metrics():
    contact_array = np.array(contact_log) if contact_log else np.empty((0, 2))
    tau_array = np.array(tau_log) if tau_log else np.empty((0, 2))
    delta_array = np.array(delta_log) if delta_log else np.empty((0, 2))
    time_array = np.array(time_log)
    ee_array = np.array(ee_log) if ee_log else np.empty((0, 2))
    ee_des_array = np.array(ee_des_log) if ee_des_log else np.empty((0, 2))
    penetration_array = np.array(penetration_log, dtype=float)
    saturation_array = np.array(saturation_log, dtype=float)
    energy_risk_array = np.array(energy_risk_log, dtype=float)
    contact_bool_array = np.array(contact_bool_log, dtype=bool)
    dist_to_wall_array = np.array(dist_to_wall_log, dtype=float)
    speed_scale_array = np.array(speed_scale_log, dtype=float)
    damping_risk_array = np.array(damping_risk_log, dtype=float)
    contact_oscillation_risk_array = np.array(contact_oscillation_risk_log, dtype=float)
    policy_risk_array = np.array(policy_risk_log, dtype=float)
    residual_risk_array = np.array(residual_risk_log, dtype=float)
    route_counts = {route: int(policy_route_log.count(route)) for route in sorted(set(policy_route_log))}

    if len(contact_array) > 0:
        contact_z = contact_array[:, 1]
        trace_length = float(np.max(contact_z) - np.min(contact_z))
        contact_start_z = float(contact_z[0])
        min_contact_z = float(np.min(contact_z))
        contact_duration = float(len(contact_array) * dt_vis)
    else:
        trace_length = 0.0
        contact_start_z = None
        min_contact_z = None
        contact_duration = 0.0

    if len(tau_array) > 1:
        torque_chatter_index = float(np.sqrt(np.mean(np.diff(tau_array, axis=0) ** 2)) / dt_vis)
    else:
        torque_chatter_index = 0.0

    if len(contact_bool_array) > 0 and np.any(contact_bool_array):
        contact_indices = np.flatnonzero(contact_bool_array)
        contact_established_step = int(contact_indices[0])
        contact_established_time_s = float(time_array[contact_established_step]) if len(time_array) else None
        post_contact = contact_bool_array[contact_established_step:]
        contact_loss_count_raw = int(np.sum(post_contact[:-1] & ~post_contact[1:])) if len(post_contact) > 1 else 0
        contact_loss_count = 0
        in_contact_episode = True
        noncontact_streak = 0
        for is_contact in post_contact[1:]:
            if in_contact_episode:
                if is_contact:
                    noncontact_streak = 0
                else:
                    noncontact_streak += 1
                    if noncontact_streak >= CONTACT_LOSS_DEBOUNCE_STEPS:
                        contact_loss_count += 1
                        in_contact_episode = False
                        noncontact_streak = 0
            elif is_contact:
                in_contact_episode = True
        penetration_eval = penetration_array[contact_bool_array] if len(penetration_array) == len(contact_bool_array) else penetration_array
        dist_eval = dist_to_wall_array[contact_bool_array] if len(dist_to_wall_array) == len(contact_bool_array) else dist_to_wall_array
    else:
        contact_established_step = None
        contact_established_time_s = None
        contact_loss_count = 0
        contact_loss_count_raw = 0
        penetration_eval = penetration_array
        dist_eval = dist_to_wall_array

    if len(ee_array) and len(ee_des_array):
        tracking_error_array = np.linalg.norm(ee_array - ee_des_array, axis=1)
        residual_delta = np.diff(tracking_error_array)
        growth_streak = 0
        residual_growth_events = 0
        for delta_val in residual_delta:
            if delta_val > 1e-5:
                growth_streak += 1
            else:
                if growth_streak >= 5:
                    residual_growth_events += 1
                growth_streak = 0
        if growth_streak >= 5:
            residual_growth_events += 1
    else:
        tracking_error_array = np.array([], dtype=float)
        residual_growth_events = 0

    if len(dist_eval) > 1:
        contact_oscillation_index = float(np.sqrt(np.mean(np.diff(dist_eval) ** 2)) / dt_vis)
    else:
        contact_oscillation_index = 0.0

    return {
        "run_label": RUN_LABEL,
        "controller_variant": CONTROLLER_VARIANT,
        "plant_variant": PLANT_VARIANT,
        "k1": float(k1),
        "k2": float(k2),
        "link2_collision_radius": float(setup_data.get("link2_collision_radius", 0.0)),
        "trace_length_m": trace_length,
        "contact_start_z_m": contact_start_z,
        "min_contact_z_m": min_contact_z,
        "contact_duration_s": contact_duration,
        "contact_established_time": contact_established_time_s,
        "contact_established_time_s": contact_established_time_s,
        "contact_established_step": contact_established_step,
        "contact_loss_count": contact_loss_count,
        "contact_loss_count_raw": contact_loss_count_raw,
        "wall_penetration_mean": float(np.mean(penetration_eval)) if len(penetration_eval) else 0.0,
        "wall_penetration_mean_m": float(np.mean(penetration_eval)) if len(penetration_eval) else 0.0,
        "wall_penetration_max": float(np.max(penetration_array)) if len(penetration_array) else 0.0,
        "wall_penetration_max_m": float(np.max(penetration_array)) if len(penetration_array) else 0.0,
        "max_penetration_m": float(np.max(penetration_array)) if len(penetration_array) else 0.0,
        "max_elastic_energy_j": float(np.max(elastic_energy_log)) if elastic_energy_log else 0.0,
        "mean_elastic_energy_j": float(np.mean(elastic_energy_log)) if elastic_energy_log else 0.0,
        "peak_abs_delta1_rad": float(np.max(np.abs(delta_array[:, 0]))) if len(delta_array) else 0.0,
        "peak_abs_delta2_rad": float(np.max(np.abs(delta_array[:, 1]))) if len(delta_array) else 0.0,
        "torque_saturation_rate": float(np.mean(saturation_array >= 1.0)) if len(saturation_array) else 0.0,
        "motor_saturation_ratio": float(np.mean(saturation_array >= 1.0)) if len(saturation_array) else 0.0,
        "max_saturation_level": float(np.max(saturation_array)) if len(saturation_array) else 0.0,
        "tracking_error_mean": float(np.mean(tracking_error_array)) if len(tracking_error_array) else 0.0,
        "tracking_error_mean_m": float(np.mean(tracking_error_array)) if len(tracking_error_array) else 0.0,
        "tracking_error_max_m": float(np.max(tracking_error_array)) if len(tracking_error_array) else 0.0,
        "energy_risk": float(np.max(energy_risk_array)) if len(energy_risk_array) else 0.0,
        "mean_energy_risk": float(np.mean(energy_risk_array)) if len(energy_risk_array) else 0.0,
        "mean_damping_risk": float(np.mean(damping_risk_array)) if len(damping_risk_array) else 0.0,
        "max_damping_risk": float(np.max(damping_risk_array)) if len(damping_risk_array) else 0.0,
        "mean_speed_scale": float(np.mean(speed_scale_array)) if len(speed_scale_array) else 1.0,
        "contact_oscillation_index": contact_oscillation_index,
        "max_contact_oscillation_risk": float(np.max(contact_oscillation_risk_array)) if len(contact_oscillation_risk_array) else 0.0,
        "residual_growth_event_count": residual_growth_events,
        "torque_chatter_index_nm_per_s": torque_chatter_index,
        "energy_guard_ratio": float(np.mean(energy_risk_array > 0.35)) if len(energy_risk_array) else 0.0,
        "mean_policy_risk": float(np.mean(policy_risk_array)) if len(policy_risk_array) else 0.0,
        "max_policy_risk": float(np.max(policy_risk_array)) if len(policy_risk_array) else 0.0,
        "mean_residual_risk": float(np.mean(residual_risk_array)) if len(residual_risk_array) else 0.0,
        "policy_route_counts": route_counts,
        "policy_intervention_ratio": float(np.mean([route not in {"none", "continue"} for route in policy_route_log])) if policy_route_log else 0.0,
        "final_x_m": float(ee_final[0]),
        "final_z_m": float(ee_final[1]),
        "final_error_m": float(np.linalg.norm(ee_final - np.array(ee_des_log[-1]))) if ee_des_log else None,
        "sim_time_s": float(time_array[-1]) if len(time_array) else 0.0,
    }


def write_trajectory_residual_csv(path):
    if not path or not time_log:
        return

    output_path = Path(path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "run_label",
        "controller_variant",
        "step",
        "time_s",
        "planned_tip_x_m",
        "planned_tip_z_m",
        "actual_tip_x_m",
        "actual_tip_z_m",
        "residual_x_m",
        "residual_z_m",
        "residual_norm_m",
        "residual_delta_m",
        "residual_consecutive_growth",
        "residual_warning",
    ]

    ee_array = np.array(ee_log, dtype=float)
    ee_des_array = np.array(ee_des_log, dtype=float)
    residual = ee_array - ee_des_array
    residual_norm = np.linalg.norm(residual, axis=1)

    growth_streak = 0
    with open(output_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for i, t_now in enumerate(time_log):
            residual_delta = float(residual_norm[i] - residual_norm[i - 1]) if i > 0 else 0.0
            if residual_delta > 1e-5:
                growth_streak += 1
            else:
                growth_streak = 0
            writer.writerow(
                {
                    "run_label": RUN_LABEL,
                    "controller_variant": CONTROLLER_VARIANT,
                    "step": i,
                    "time_s": float(t_now),
                    "planned_tip_x_m": float(ee_des_array[i, 0]),
                    "planned_tip_z_m": float(ee_des_array[i, 1]),
                    "actual_tip_x_m": float(ee_array[i, 0]),
                    "actual_tip_z_m": float(ee_array[i, 1]),
                    "residual_x_m": float(residual[i, 0]),
                    "residual_z_m": float(residual[i, 1]),
                    "residual_norm_m": float(residual_norm[i]),
                    "residual_delta_m": residual_delta,
                    "residual_consecutive_growth": growth_streak,
                    "residual_warning": int(growth_streak >= 5),
                }
            )


def write_contact_diagnostics_csv(path):
    if not path or not time_log:
        return

    output_path = Path(path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "run_label",
        "controller_variant",
        "step",
        "time_s",
        "contact",
        "dist_to_wall_m",
        "wall_surface_x_m",
        "wall_penetration_m",
        "saturation_level",
        "torque_saturated",
        "elastic_energy_j",
        "energy_risk",
        "damping_risk",
        "contact_oscillation_risk",
        "saturation_risk",
        "speed_scale",
        "contact_state",
        "fz_min",
        "policy_route",
        "policy_risk",
        "residual_risk",
        "contact_loss_risk",
        "progress_stalled",
    ]

    with open(output_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for i, t_now in enumerate(time_log):
            writer.writerow(
                {
                    "run_label": RUN_LABEL,
                    "controller_variant": CONTROLLER_VARIANT,
                    "step": i,
                    "time_s": float(t_now),
                    "contact": int(contact_bool_log[i]),
                    "dist_to_wall_m": float(dist_to_wall_log[i]),
                    "wall_surface_x_m": float(wall_surface_x_log[i]),
                    "wall_penetration_m": float(penetration_log[i]),
                    "saturation_level": float(saturation_log[i]),
                    "torque_saturated": int(saturation_log[i] >= 1.0),
                    "elastic_energy_j": float(elastic_energy_log[i]),
                    "energy_risk": float(energy_risk_log[i]),
                    "damping_risk": float(damping_risk_log[i]),
                    "contact_oscillation_risk": float(contact_oscillation_risk_log[i]),
                    "saturation_risk": float(saturation_risk_log[i]),
                    "speed_scale": float(speed_scale_log[i]),
                    "contact_state": contact_state_log[i],
                    "fz_min": float(fz_min_log[i]),
                    "policy_route": policy_route_log[i],
                    "policy_risk": float(policy_risk_log[i]),
                    "residual_risk": float(residual_risk_log[i]),
                    "contact_loss_risk": float(contact_loss_risk_log[i]),
                    "progress_stalled": int(progress_stalled_log[i] > 0.5),
                }
            )


metrics = compute_metrics()
Path(METRICS_FILE).parent.mkdir(parents=True, exist_ok=True)
with open(METRICS_FILE, "w", encoding="utf-8") as f:
    json.dump(metrics, f, indent=2)
if RESIDUAL_FILE:
    write_trajectory_residual_csv(RESIDUAL_FILE)
if DIAGNOSTICS_FILE:
    write_contact_diagnostics_csv(DIAGNOSTICS_FILE)

print("\n" + "=" * 60)
print("METRICS")
print("=" * 60)
print("Controller / plant : {} / {}".format(CONTROLLER_VARIANT, PLANT_VARIANT))
print("Trace length       : {:.3f} m".format(metrics["trace_length_m"]))
print("Minimum contact z  : {}".format("none" if metrics["min_contact_z_m"] is None else "{:.3f} m".format(metrics["min_contact_z_m"])))
print("Max elastic energy : {:.3f} J".format(metrics["max_elastic_energy_j"]))
print("Saturation ratio   : {:.1%}".format(metrics["motor_saturation_ratio"]))
print("Metrics saved to   : {}".format(os.path.abspath(METRICS_FILE)))
if RESIDUAL_FILE:
    print("Residual saved to  : {}".format(os.path.abspath(RESIDUAL_FILE)))
if DIAGNOSTICS_FILE:
    print("Diagnostics saved  : {}".format(os.path.abspath(DIAGNOSTICS_FILE)))

# ----Cancel the comment when you need to plot your data. -----
plot_results(
    time_log,
    q_log,
    q_des_log,
    qd_log,
    qd_des_log,
    qdd_log,
    qdd_des_log,
    delta_log,
    delta_des_log,
    theta_log,
    theta_des_log,
    thetadot_log,
    thetadot_des_log,
    ee_log,
    ee_des_log,
    tau_log,
    tau_link_log,
    contact_log,
    PRINT_SUMMARY,
)

if not BATCH_MODE and MESHCAT_ENABLED:
    print("\n" + "=" * 60)
    print("MeshCat visualization is running...")
    print("=" * 60)
    input("\nPress Enter to quit...")
elif BATCH_MODE:
    print("\nBatch mode finished; exiting without waiting for MeshCat.")
