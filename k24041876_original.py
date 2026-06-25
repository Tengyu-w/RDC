import numpy as np
import math
import os
from simulator_setup import setup_simulator
from plotting import plot_results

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

jl1 = j_motor1
jl2 = j_motor2
jdel1 = j_spring1
jdel2 = j_spring2

q_err_integral = np.zeros(2)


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
        # Prefer continuity and avoid configurations that push q2 too close to zero.
        score = 0.9 * np.linalg.norm(q_cand - q_seed) + 1.1 / (abs(q2) + 0.08)
        candidates.append((score, q_cand))

    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]



def trajectory_planner(t):
    # TODO: Implement trajectory planner
    # Cartesian, time-scaled reference using smooth min-jerk segments.
    wall_surface_guess = wall_x - wall_thickness / 2.0
    x_contact = wall_surface_guess + 0.0015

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
    elif t < 17.0:
        x, vx = min_jerk(t, 4.0, 17.0, p1[0], p2[0])
        z, vz = min_jerk(t, 4.0, 17.0, p1[1], p2[1])
    else:
        x, vx = p2[0], 0.0
        z, vz = p2[1], 0.0

    return np.array([x, z], dtype=float), np.array([vx, vz], dtype=float)



def controller(t, q, qd, theta, thetadot, p_des, v_des, ee_current, wall_surface_x):
    # TODO: Implement controller
    # Design idea:
    # 1) Cartesian tracking in free space via Jacobian-transpose spring-damper action.
    # 2) Softer contact impedance once the end-effector reaches the wall.
    # 3) Mild joint posture shaping to avoid poor configurations.
    # 4) Motor-side damping to calm the flexible-joint oscillations.
    q1, q2 = q
    J = jacobian(q1, q2, L1, L2)
    ee_vel = J @ qd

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

    Kp_joint = np.array([56.0, 96.0])
    Kd_joint = np.array([8.0, 12.0])
    tau_joint = Kp_joint * (q_posture - q) - Kd_joint * qd

    dist_to_wall = wall_surface_x - ee_current[0]
    in_contact = dist_to_wall <= 0.012

    if not in_contact:
        # Free-space Cartesian PD: strong enough in z, moderate in x.
        Fx = 22.0 * (p_des[0] - ee_current[0]) + 7.0 * (v_des[0] - ee_vel[0])
        Fz = 220.0 * (p_des[1] - ee_current[1]) + 22.0 * (v_des[1] - ee_vel[1])
        Fx = float(np.clip(Fx, -4.0, 3.2))
        Fz = float(np.clip(Fz, -22.0, 16.0))
    else:
        # Contact phase: lower normal stiffness and tangential damping to avoid aggressive wall loading.
        x_ref = wall_surface_x + 0.0006
        Fx = 5.0 * (x_ref - ee_current[0]) + 2.2 * (0.0 - ee_vel[0])
        Fz = 150.0 * (p_des[1] - ee_current[1]) + 14.0 * (v_des[1] - ee_vel[1])
        Fx = float(np.clip(Fx, -0.8, 1.0))
        Fz = float(np.clip(Fz, -18.0, 12.0))

    tau_task = J.T @ np.array([Fx, Fz], dtype=float)

    # Smooth blending between posture control and task-space control.
    if t < 2.2:
        tau_base = 0.60 * tau_joint
    elif t < 3.8:
        alpha = (t - 2.2) / (3.8 - 2.2)
        tau_base = (1.0 - alpha) * (0.70 * tau_joint) + alpha * (0.55 * tau_joint + 0.45 * tau_task)
    else:
        tau_base = 0.55 * tau_joint + 0.45 * tau_task

    # Mild q2 shaping prevents deep second-joint spring wind-up.
    q2_floor = 0.85 if in_contact else 0.78
    q2_target = max(q_posture[1], q2_floor)
    tau_base[1] += 8.0 * (q2_target - q2) - 1.8 * qd[1]

    if in_contact:
        tau_base[0] += 2.0 * (q_posture[0] - q1) - 0.6 * qd[0]

    # Extra motor-side damping for flexible-joint oscillation suppression.
    Kd_motor = np.array([7.0, 3.2])
    tau_cmd = tau_base + g_tau - Kd_motor * thetadot
    tau_cmd = np.clip(tau_cmd, -0.50 * TORQUE_LIMIT, 0.50 * TORQUE_LIMIT)

    return tau_cmd, q_track, qd_track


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

sim.set_target_realtime_rate(1.0)
dt_vis = 0.001
t = 0.0
T_final = 20.0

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
    tau, q_des, qd_des = controller(t, q, qd, theta, thetadot, p_des, v_des, ee_current, wall_surface_x_nominal)

    tau_link = np.array([k1 * delta[0], k2 * delta[1]])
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

    if dist_to_wall <= 0.016:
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

print("\n" + "=" * 60)
print("MeshCat visualization is running...")
print("=" * 60)
input("\nPress Enter to quit...")
