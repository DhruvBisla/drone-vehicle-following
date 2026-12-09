"""MPC formulation adapted from Yankang Liu's team notebook.

Source: DhruvBisla/drone-vehicle-following, yankang commit
 a9993ae88004c794e77ce2ea2a60341e9f5fad78, cells 4, 6 and 9.
Cost weights, model and constraints are preserved for an auditable baseline.
These soft constraints do not establish safety or recursive feasibility.
"""

import casadi as ca
import numpy as np

def world_to_camera(p_d, psi_d, p_c, cam_tilt):
    """Project world target p_c into the drone's optical camera frame (RDF)."""
    dp_w = p_c - p_d

    # 1. World (ENU) -> Drone Body (FLU) via R_z(psi)^T
    c_psi, s_psi = ca.cos(psi_d), ca.sin(psi_d)
    x_b =  c_psi * dp_w[0] + s_psi * dp_w[1]
    y_b = -s_psi * dp_w[0] + c_psi * dp_w[1]
    z_b =  dp_w[2]

    # 2. Drone Body (FLU) -> Downward-tilted frame via R_y(cam_tilt)^T
    c_th, s_th = ca.cos(cam_tilt), ca.sin(cam_tilt)
    x_bt = c_th * x_b - s_th * z_b
    y_bt = y_b
    z_bt = s_th * x_b + c_th * z_b

    # 3. Tilted Body (FLU) -> Optical Camera frame (X right, Y down, Z forward)
    X_c = -y_bt
    Y_c = -z_bt
    Z_c =  x_bt
    return X_c, Y_c, Z_c

def build_visual_mpc(
    N=20,
    dt=0.1,
    d_ref=8.0,
    d_min=4.0,
    fov_h_deg=70.0,
    fov_v_deg=45.0,
    cam_tilt_deg=25.0,
    fov_margin=0.85,
    fov_mode="pyramid",  # "pyramid" or "cone"
):
    opti = ca.Opti()

    # Camera & numerical constants
    cam_tilt = np.deg2rad(cam_tilt_deg)
    tan_h = fov_margin * np.tan(np.deg2rad(fov_h_deg) / 2.0)
    tan_v = fov_margin * np.tan(np.deg2rad(fov_v_deg) / 2.0)
    tan_cone = min(tan_h, tan_v)
    z_min = d_min * 0.8   # Minimum optical depth along lens axis
    delta = 0.2           # Smooth optical-depth denominator guard

    # Decision variables
    X = opti.variable(7, N + 1)     # [x, y, z, vx, vy, vz, psi]
    U = opti.variable(4, N)         # [ax, ay, az, w_psi]
    eps_dist = opti.variable(1, N)  # Soft collision-buffer slack (k = 1..N)
    eps_fov  = opti.variable(1, N)  # Soft FoV boundary slack    (k = 1..N)
    eps_z    = opti.variable(1, N)  # Soft positive-depth slack  (k = 1..N)

    # Parameters updated each timestep
    x0 = opti.parameter(7)
    car_pos = opti.parameter(3, N + 1)
    car_vel = opti.parameter(3, N + 1)
    car_yaw = opti.parameter(1, N + 1)

    # Weights
    w_dist, w_u, w_v, w_head = 1.5, 15.0, 15.0, 3.0
    w_vel, w_a, w_omega = 1.0, 0.4, 0.2
    alpha_N = 5.0
    rho_dist, rho_fov = 1e4, 5e3

    cost = 0
    opti.subject_to(X[:, 0] == x0)

    for k in range(N):
        p_d, v_d, psi_d = X[0:3, k], X[3:6, k], X[6, k]
        a_d, w_psi = U[0:3, k], U[3, k]

        # Discrete double-integrator + yaw dynamics
        opti.subject_to(X[0:3, k + 1] == p_d + v_d * dt + 0.5 * a_d * dt**2)
        opti.subject_to(X[3:6, k + 1] == v_d + a_d * dt)
        opti.subject_to(X[6, k + 1]   == psi_d + w_psi * dt)

        # Hard actuator & altitude bounds
        opti.subject_to(opti.bounded(-6.0, a_d, 6.0))
        opti.subject_to(opti.bounded(-2.0, w_psi, 2.0))
        opti.subject_to(X[2, k + 1] >= 2.0)

        # Control effort stage cost l_u(u_k)
        cost += w_a * ca.sumsqr(a_d) + w_omega * w_psi**2

        # State tracking stage cost l_x (and terminal cost V_f when k == N - 1)
        p_next, v_next, psi_next = X[0:3, k + 1], X[3:6, k + 1], X[6, k + 1]
        p_c, v_c, psi_c = car_pos[:, k + 1], car_vel[:, k + 1], car_yaw[0, k + 1]
        term_scale = alpha_N if k == N - 1 else 1.0

        # 1. Standoff distance tracking (J_dist)
        dp = p_next - p_c
        dist_sq = ca.dot(dp, dp)
        cost += term_scale * w_dist * (dist_sq - d_ref**2) ** 2

        # 2. Pinhole projection & image centering cost (J_img)
        X_c, Y_c, Z_c = world_to_camera(p_next, psi_next, p_c, cam_tilt)
        z_safe = 0.5 * (Z_c + ca.sqrt(Z_c**2 + delta**2))
        u_bar = X_c / z_safe
        v_bar = Y_c / z_safe
        cost += term_scale * (w_u * u_bar**2 + w_v * v_bar**2)

        # 3. Chase-cam heading alignment (J_head)
        cost += term_scale * w_head * (1.0 - ca.cos(psi_next - psi_c))

        # 4. Relative velocity matching (J_vel)
        cost += term_scale * w_vel * ca.sumsqr(v_next - v_c)

        # 5. Soft safety distance constraint
        opti.subject_to(eps_dist[0, k] >= 0)
        opti.subject_to(dist_sq >= d_min**2 - eps_dist[0, k])
        cost += rho_dist * (eps_dist[0, k] + eps_dist[0, k] ** 2)

        # 6. Soft positive optical depth & FoV constraints
        opti.subject_to(eps_z[0, k] >= 0)
        opti.subject_to(Z_c >= z_min - eps_z[0, k])

        opti.subject_to(eps_fov[0, k] >= 0)
        if fov_mode == "pyramid":
            opti.subject_to( X_c <= Z_c * tan_h + eps_fov[0, k])
            opti.subject_to(-X_c <= Z_c * tan_h + eps_fov[0, k])
            opti.subject_to( Y_c <= Z_c * tan_v + eps_fov[0, k])
            opti.subject_to(-Y_c <= Z_c * tan_v + eps_fov[0, k])
        elif fov_mode == "cone":
            opti.subject_to(X_c**2 + Y_c**2 <= (Z_c * tan_cone) ** 2 + eps_fov[0, k])
        else:
            raise ValueError("fov_mode must be 'pyramid' or 'cone'")

        cost += rho_fov * (
            eps_fov[0, k] + eps_fov[0, k] ** 2 + eps_z[0, k] + eps_z[0, k] ** 2
        )

    opti.minimize(cost)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 150})
    return opti, X, U, eps_dist, eps_fov, eps_z, x0, car_pos, car_vel, car_yaw

def generate_car_trajectory(total_steps, dt):
    """
    Generate ground-truth vehicle trajectory with:
      - Phase 1 (0-4s):   Straight acceleration (4 -> 10 m/s)
      - Phase 2 (4-9s):   Sharp 90-deg left turn at 10 m/s
      - Phase 3 (9-12.5s): Hard braking (10 -> 2 m/s)
      - Phase 4 (12.5-16s): Right arc + re-acceleration (2 -> 7 m/s)
      - Phase 5 (16s+):   Steady cruise
    """
    pos = np.zeros((3, total_steps))
    vel = np.zeros((3, total_steps))
    yaw = np.zeros((1, total_steps))

    x, y, z = 0.0, 0.0, 0.0
    speed = 4.0
    psi = 0.0

    for i in range(total_steps):
        t = i * dt
        if t < 4.0:
            accel, omega = 1.5, 0.0
        elif t < 9.0:
            accel, omega = 0.0, (np.pi / 2.0) / 5.0
        elif t < 12.5:
            accel, omega = -2.3, 0.0
        elif t < 16.0:
            accel, omega = 1.4, -0.35
        else:
            accel, omega = 0.0, 0.0

        vx = speed * np.cos(psi)
        vy = speed * np.sin(psi)

        pos[:, i] = [x, y, z]
        vel[:, i] = [vx, vy, 0.0]
        yaw[0, i] = psi

        x += vx * dt
        y += vy * dt
        speed = np.clip(speed + accel * dt, 0.5, 15.0)
        psi += omega * dt

    return pos, vel, yaw
