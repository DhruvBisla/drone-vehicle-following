"""Replay held controls at 2 ms and report actual state-bound margins separately."""
from pathlib import Path
import numpy as np
from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import DroneState


def margin_summary(values, times):
    values = np.asarray(values)
    bad = values < -1e-9
    return dict(minimum=float(values.min()), maximum_violation=float(max(0., -values.min())),
                violating_samples=int(bad.sum()), samples=len(values),
                violating_fraction=float(bad.mean()),
                first_violation_time_s=float(times[np.flatnonzero(bad)[0]]) if bad.any() else None)


def replay_margins(arrays, cfg, check, output=None, state13_samples=None):
    dt = .002
    ratio = round(cfg['dt']/dt)
    check.require(abs(ratio*dt-cfg['dt']) < 1e-12, 'Control dt must be a physics-grid multiple')
    x = np.array(cfg['initial_state'])
    plant = MuJoCoPlant(DroneState(x[:3], x[3:6], x[6]), dt,
                       camera_tilt_deg=cfg['mpc']['cam_tilt_deg'])
    steps = len(arrays['inputs'])
    t = np.arange(steps*ratio+1)*dt
    # Preserve the recorded car route. Interpolate only between its existing
    # control samples; regenerating team_route at 2 ms changes its Euler path.
    ct = np.arange(steps+1)*cfg['dt']
    car = np.column_stack([np.interp(t, ct, arrays['car'][:, i]) for i in range(7)])
    altitude, speed, tilt, depth, contacts, thrust, torque = [], [], [], [], [], [], []
    max_error = 0.
    for j in range(len(t)):
        state = plant.state(); d = plant.diagnostics()
        if state13_samples is not None:
            state13_samples.append(np.r_[state.position,state.velocity,state.yaw,
                np.array(d['euler_rpy_rad'])[:2],d['angular_velocity_body_rad_s'],d['yaw_reference_rad']])
        altitude.append(float(state.position[2])); speed.append(float(np.linalg.norm(state.velocity)))
        tilt.append(float(np.rad2deg(np.abs(d['euler_rpy_rad'][:2])).max()))
        depth.append(float(plant.camera_coordinates(car[j, :3]+[0, 0, cfg['framing_mpc']['target_height_m']])[1]))
        contacts.append(int(plant.data.ncon)); thrust.append(d['last_thrust_N']); torque.append(d['last_torque_body_Nm'])
        if j % ratio == 0:
            k = j//ratio
            actual = np.r_[state.position, state.velocity, state.yaw]
            check.close(actual, arrays['drone'][k], f'2ms replay state at control sample{k}', atol=1e-8)
            check.close(d['quaternion_wxyz'], arrays['quaternion_wxyz'][k], f'2ms replay quaternion{k}', atol=1e-8)
            max_error = max(max_error, float(np.abs(actual-arrays['drone'][k]).max()))
        if j < steps*ratio:
            u = arrays['inputs'][j//ratio]
            plant.step(u[:3], u[3])
    altitude, speed, tilt, depth, contacts, thrust, torque = map(np.asarray, (altitude, speed, tilt, depth, contacts, thrust, torque))
    check.require(np.isfinite(np.c_[altitude, speed, tilt, depth, thrust, torque]).all(), 'Finite physics-rate evidence')
    check.require(np.all((thrust >= -1e-12) & (thrust <= 25+1e-12)), 'Actual thrust hard limit')
    check.require(np.all(np.abs(torque) <= np.array([.8, .8, .3])+1e-12), 'Actual torque hard limit')
    samples = dict(sample_time_s=t, altitude_m=altitude, speed_mps=speed,
                   max_absolute_roll_pitch_deg=tilt, car_center_depth_m=depth,
                   contacts=contacts, thrust_N=thrust, torque_body_Nm=torque)
    if state13_samples is not None: samples['state13']=np.asarray(state13_samples)
    if output is not None:
        np.savez_compressed(output, **samples)
    return dict(physics_steps=steps*ratio, sample_interval_s=dt, max_control_sample_state_difference=max_error,
                actual_altitude_margin_m=margin_summary(altitude-2, t),
                actual_speed_margin_mps=margin_summary(cfg['tracking_mpc']['max_speed_mps']-speed, t),
                actual_roll_pitch_margin_deg=margin_summary(cfg['tracking_mpc']['max_tilt_deg']-tilt, t),
                actual_center_depth_margin_m=margin_summary(depth-cfg['framing_mpc']['min_center_depth_m'], t),
                contact_samples=int(np.count_nonzero(contacts)),
                maximum_applied_thrust_N=float(thrust.max()), maximum_absolute_applied_torque_Nm=np.abs(torque).max(axis=0).tolist(),
                scope='Actual state-bound diagnostics at2ms, separately from predicted-state constraints, soft-region metrics and actual hard actuator limits. Vehicle-center depth uses linear interpolation of the recorded100ms car positions. Sampling is not a continuous-time safety proof. Replay repeats held controls through unchanged MuJoCo, not the predictor.')
