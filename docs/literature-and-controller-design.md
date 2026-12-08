# Literature and controller design

Status: implementation notes, December 8, 2026. This document records the separate `camera_tracking` research candidate. The original team controller remains in [team_mpc.py](../src/drone_following/team_mpc.py). Numerical performance comparisons are still being finalized; no improvement, robustness, or real-time claim is made here.

The candidate combines a moving following-position reference, a reduced attitude-response model, and camera objectives evaluated with predicted roll, pitch, and yaw. Published work motivates these choices. The particular reference geometry, normalization scales, weights, soft constraints, and force-command interface below are our project design, not a reproduction of a published controller.

## 1. Research sources and what they support

Page numbers below count from the first page of the linked PDF. Journal page numbers are added when available. Bibliographic entries are in [references.bib](../paper/references.bib).

### Falanga et al., IROS 2018: perception objectives coupled to attitude

Davide Falanga, Philipp Foehn, Peng Lu, and Davide Scaramuzza, *PAMPC: Perception-Aware Model Predictive Control for Quadrotors*, IEEE/RSJ International Conference on Intelligent Robots and Systems, 2018, pp. 5200–5207. DOI: [10.1109/IROS.2018.8593739](https://doi.org/10.1109/IROS.2018.8593739). [Author PDF](https://rpg.ifi.uzh.ch/docs/IROS18_Falanga.pdf); [institutional publication record](https://research.polyu.edu.hk/en/publications/pampc-perception-aware-model-predictive-control-for-quadrotors/).

- PDF p. 4, Eq. (3): position, velocity, and quaternion dynamics driven by collective thrust and body rates. Eqs. (4)–(5): body/camera transforms and perspective projection. Eqs. (6)–(9): image motion.
- PDF p. 5, Eq. (10): quadratic tracking, input, and perception errors; the perception output contains image position and image velocity. Eqs. (11)–(13): input and speed bounds.
- **Used here:** image centering and image-motion penalties, with attitude entering the camera transform. The paper makes the physical conflict between acceleration-induced tilt and camera pointing explicit.
- **Boundary:** its detailed model, static-feature derivation, solver, and weights are not copied. We evaluate predicted moving-car points and use a simpler closed-loop tilt model.

### Jacquet and Franchi, RA-L 2021: visibility and actuation constraints

Martin Jacquet and Antonio Franchi, *Motor and Perception Constrained NMPC for Torque-Controlled Generic Aerial Vehicles*, IEEE Robotics and Automation Letters, vol. 6, no. 2, 2021, pp. 518–525. DOI: [10.1109/LRA.2020.3045654](https://doi.org/10.1109/LRA.2020.3045654). [Institution-hosted publisher PDF](https://ris.utwente.nl/ws/files/250005265/Jacquet_2020_Motor_and_perception_constrained_nm.pdf). The journal issue is 2021; online publication was December 2020.

- PDF p. 2 / journal p. 519, Eqs. (1)–(3): rigid-body and actuator dynamics.
- PDF p. 3 / journal p. 520, Eq. (5): horizontal and vertical perspective-FOV bounds. Its angles are **half angles**. Eqs. (6a)–(6b): motion references, optical-axis alignment, and its rate; Eq. (7) continues onto journal p. 521.
- **Used here:** explicit camera-coordinate FOV constraints and separate attention to actuator limitations. The introduction explains why downstream tracking dynamics can undermine a planner's constraints.
- **Boundary:** our MPC does not optimize motor torques, and our MuJoCo plant has ideal collective thrust and body torque inputs. Our constraints are therefore not equivalent to the paper's motor-level feasible set.

### Kamel et al., IFAC 2017: a reduced inner-loop response model

Mina Kamel, Michael Burri, and Roland Siegwart, *Linear vs Nonlinear MPC for Trajectory Tracking Applied to Rotary Wing Micro Aerial Vehicles*, IFAC-PapersOnLine, vol. 50, no. 1, 2017, pp. 3463–3469, 20th IFAC World Congress. DOI: [10.1016/j.ifacol.2017.08.849](https://doi.org/10.1016/j.ifacol.2017.08.849). [Author manuscript](https://arxiv.org/pdf/1611.09240); [publisher record](https://www.sciencedirect.com/science/article/pii/S2405896317313083).

- Manuscript p. 3, Eqs. (4a)–(4c): first-order roll/pitch response and ideal yaw-rate response. The accompanying text discusses identifying the closed-loop attitude response.
- Manuscript p. 4, Eqs. (13)–(15): a nine-state nonlinear tracking formulation and quadratic reference-error objective.
- **Used here:** modeling the inner attitude loop inside an outer MPC with a compact lag approximation.
- **Boundary:** the paper's state order and commanded inputs differ from ours. Its platform-specific gains and time constants are not used. Our unit-gain, equal-axis time constant comes from a local fit to our illustrative simulation. Our camera terms and command-slew penalty are additional project choices.

### Qin et al., IEEE/ASME T-Mech 2023: actual-camera visibility

Chao Qin, Qiuyu Yu, H. S. Helson Go, and Hugh H.-T. Liu, *Perception-Aware Image-Based Visual Servoing of Aggressive Quadrotor UAVs*, IEEE/ASME Transactions on Mechatronics, vol. 28, no. 4, 2023, pp. 2020–2028. DOI: [10.1109/TMECH.2023.3276211](https://doi.org/10.1109/TMECH.2023.3276211). [Publisher record](https://ieeexplore.ieee.org/document/10140151/); [author abstract and code links](https://chaoqinrobotics.github.io/publication/qin2023perception/).

**Access boundary: abstract and bibliographic metadata only.** The full paper was not inspected, so no method equation/page pointer or implementation equivalence is asserted. The abstract motivates accounting for underactuation and actual-camera visibility, and describes dynamic-object tracking among its tasks. This supports investigating the limitations of a level, yaw-only camera approximation. We do not implement its spherical-feature formulation or transfer its reported visibility results or guarantees to this project.

## 2. Implemented state, command, and attitude model

The implementation is [tracking_mpc.py](../src/drone_following/tracking_mpc.py); numerical choices are in [tracking_experiment.json](../configs/tracking_experiment.json). World axes are fixed with positive z upward; body axes are forward, left, up. SI units are used. The exact nine-state order is

$$
x=[p_x,p_y,p_z,v_x,v_y,v_z,\psi,\phi,\theta]^\top,
\qquad u=[a_x^{\rm cmd},a_y^{\rm cmd},a_z^{\rm cmd},r^{\rm cmd}]^\top.
$$

Thus **yaw precedes roll and pitch** in the stored state. The rotation from body to world is $R=R_z(\psi)R_y(\theta)R_x(\phi)$. Commands are desired net world acceleration and Euler yaw rate. They are not direct rotor commands.

Let $e_3=[0,0,1]^\top$, $g=9.81\ \mathrm{m/s^2}$, and $f=a^{\rm cmd}+ge_3$ be the desired mass-normalized force. Set $b_d=f/\|f\|$; the code adds a small numerical denominator guard. The desired angles preserve the specified Euler yaw while aligning body z with $f$ in the upright operating region:

$$
\phi_d=\arcsin(\sin\psi\,b_{d,x}-\cos\psi\,b_{d,y}),\qquad
\theta_d=\operatorname{atan2}(\cos\psi\,b_{d,x}+\sin\psi\,b_{d,y},b_{d,z}).
$$

The predictor approximates the closed-loop tilt response with

$$
\dot\phi=(\phi_d-\phi)/\tau,\qquad
\dot\theta=(\theta_d-\theta)/\tau,\qquad
\dot\psi=r^{\rm cmd}.
$$

The configured $\tau=0.182514\ \mathrm{s}$ is a **local simulated attitude-step fit**, not a hardware measurement or a literature constant. Both axes use unit steady-state gain and the same time constant. This approximate identification does not establish accuracy for large coupled maneuvers or torque saturation.

For a held input over $\Delta t=0.1\ \mathrm{s}$, desired tilt is evaluated at the interval's initial yaw. The first-order tilt update is exponential, with an intermediate value at $\Delta t/2$. At that midpoint, $b=R(\phi_{1/2},\theta_{1/2},\psi+\Delta t\,r^{\rm cmd}/2)e_3$ and

$$
a_{1/2}=(f^\top b)b-ge_3,
\quad p^+=p+\Delta t\,v+\tfrac12\Delta t^2a_{1/2},
\quad v^+=v+\Delta t\,a_{1/2}.
$$

The force magnitude applied along the actual body axis is the **projection** $f^\top b$. It is not simply $\|f\|$. The tilt exponential is exact for a frozen first-order target; the full discrete prediction is an approximation.

### Separate MuJoCo plant

[MuJoCoPlant](../src/drone_following/mujoco_plant.py) advances a free rigid body using `mj_step` at a default 0.002 s physics step. Its actual orientation determines both thrust direction and camera orientation. A torque PD loop with gyroscopic compensation and yaw-reference feedforward tracks the same force-aligned desired rotation. In the plant,

$$
F_d=m(a^{\rm cmd}+ge_3),\qquad
T=\operatorname{clip}(F_d^\top R e_3,0,T_{\max}),\qquad
F=T R e_3.
$$

Body torque commands are also clipped. Defaults are mass 1 kg, principal inertia $(0.02,0.02,0.04)\ \mathrm{kg\,m^2}$, maximum thrust 25 N, and axis torque limits $(0.8,0.8,0.3)\ \mathrm{N\,m}$. These are illustrative design values. The plant has second-order rotational dynamics and saturation; the MPC's first-order tilt and ideal yaw response do not reproduce them exactly. It has no rotor mixing, motor dynamics, drag, wind, or calibrated vehicle parameters. The car is visual geometry without car–drone collision forces.

## 3. Following reference and camera geometry

The car provides a predicted ground-plane reference point $p_{c,j}$ and heading $\psi_{c,j}$. The desired **slant distance** is $d=8\ \mathrm{m}$ and the rigid camera points $\alpha=25^\circ$ downward from body forward. For each horizon sample,

$$
p_j^{\rm ref}=p_{c,j}+
\begin{bmatrix}
-d\cos\alpha\cos\psi_{c,j}\\
-d\cos\alpha\sin\psi_{c,j}\\
d\sin\alpha
\end{bmatrix}.
$$

This gives a horizontal offset of about 7.250 m and height of 3.381 m above the car reference. At level attitude, pointing along the car heading centers that point. Actual acceleration-induced tilt creates a tradeoff between the position reference and image centering. Reference velocity is computed by finite differences of the **predicted offset positions**, including the motion of the offset during turns; it is not merely set equal to car velocity.

For $q=R^\top(p_c-p)$, camera optical coordinates (right, down, forward) are

$$
[X,Y,Z]^\top=[-q_y,-\sin\alpha\,q_x-\cos\alpha\,q_z,
\cos\alpha\,q_x-\sin\alpha\,q_z]^\top.
$$

Camera translation relative to the drone origin is zero. The horizontal/vertical **full** FOVs are $70^\circ/45^\circ$, so define $t_h=\tan35^\circ$ and $t_v=\tan22.5^\circ$. The optimization uses the finite smooth image surrogate

$$
\bar Z=\tfrac12\bigl(Z+\sqrt{Z^2+(0.2\ \mathrm{m})^2}\bigr)+0.1\ \mathrm{m},
\qquad s=\begin{bmatrix}X/(\bar Zt_h)\\Y/(\bar Zt_v)\end{bmatrix}.
$$

This guard prevents division by zero during optimization. It is not the physical pinhole projection, especially near or behind the camera. Visibility is separately constrained. Realized metrics use the true positive-depth projection $[X/Z,Y/Z]$; nonpositive-depth points are invisible. No objective term directly matches drone yaw to car heading: yaw is chosen through image objectives, effort, and slew. Car heading still determines the following-position reference.

## 4. Cost, normalization scales, and configured weights

The horizon is $N=20$ (2 s). Terms are evaluated on the next predicted sample, $j=k+1$, for commands $k=0,\ldots,N-1$. The following numbers are **frozen first-design project choices**, not values derived from the papers or evidence of optimal tuning.

| Term | Normalized quantity whose squared norm is penalized | Weight |
|---|---|---:|
| Position | $(p_j-p_j^{\rm ref})/([2,2,1]\ \mathrm{m})$, componentwise | 4.0 |
| Velocity | $(v_j-v_j^{\rm ref})/(3\ \mathrm{m/s})$ | 1.0 |
| Image center | $s_j$ from the guarded FOV-normalized projection | 4.0 |
| Image motion | $(s_j-s_{j-1})/\Delta t$, implicit rate scale $1\ \mathrm{s^{-1}}$ | 0.2 |
| Acceleration command | $a_k^{\rm cmd}/(3\ \mathrm{m/s^2})$ | 0.3 |
| Yaw-rate command | $r_k^{\rm cmd}/(1\ \mathrm{rad/s})$ | 0.2 |
| Command slew | $(u_k-u_{k-1})/[10\Delta t,10\Delta t,10\Delta t,3\Delta t]$ | 0.6 |
| Terminal multiplier | Multiplies only position, velocity, and image-center terms at $j=N$ | 3.0 |
| Soft-constraint slacks | $\mathbf{1}^\top\sigma_k+\|\sigma_k\|_2^2$ | 1000.0 |

The command-slew denominators correspond to acceleration-command rate $10\ \mathrm{m/s^3}$ and yaw-rate-command rate $3\ \mathrm{rad/s^2}$. They penalize changes of commands; they are not bounds on realized physical jerk. At $k=0$, the difference is anchored to the **last accepted command**, initialized to zero at controller creation. Subsequent differences use adjacent planned commands. A rejected solve does not update that command. The current runner immediately applies each accepted first command; a future adapter that changes outer commands would need to update the anchor consistently.

Normalization exposes the tradeoffs: position axes have explicit metre scales, effort has an acceleration scale, and image location is scaled by FOV. It does not make the chosen weights universally suitable. The image-motion weight also depends on the stated time units and sampling convention. There is no image-size, area, or car-heading penalty in this candidate.

## 5. Hard prediction constraints and soft visibility constraints

Hard constraints in the prediction problem include:

- Each acceleration command in $[-6,6]\ \mathrm{m/s^2}$ and yaw rate in $[-2,2]\ \mathrm{rad/s}$.
- Predicted altitude at least 2 m and speed at most 15 m/s.
- A desired-force tilt cone: $a_x^2+a_y^2\leq[(g+a_z)\tan35^\circ]^2$, plus $\|a^{\rm cmd}+ge_3\|_2\leq25\ \mathrm{m/s^2}$.
- Individual predicted roll and pitch in $[-35^\circ,35^\circ]$. These are operational model constraints, not a rotor-level actuator feasibility certificate.

For each sample, nonnegative dimensionless slacks $\sigma_d,\sigma_f,\sigma_z$ soften separation, FOV, and depth. With $d_{\min}=4\ \mathrm{m}$ and $d_{\rm ref}=8\ \mathrm{m}$, the implemented inequalities are

$$
\frac{\|p-p_c\|_2^2}{d_{\min}^2}\geq1-\sigma_d,
\qquad \frac{Z}{d_{\min}}\geq0.8-\sigma_z,
$$

$$
\frac{\pm X}{d_{\rm ref}t_h}\leq0.85\frac{Z}{d_{\rm ref}}+\sigma_f,
\qquad
\frac{\pm Y}{d_{\rm ref}t_v}\leq0.85\frac{Z}{d_{\rm ref}}+\sigma_f.
$$

The zero-slack depth threshold is 3.2 m. A single FOV slack is shared across four pyramid faces at that sample. Positive slacks permit physical separation or visibility violations despite a numerically accepted solution. Hard model constraints also need not hold on the separate plant under prediction error.

Only **one car reference point** enters these constraints and image costs. The experiment runner additionally measures FOV inclusion of all eight corners of an illustrative $4\times1.8\times1.5\ \mathrm{m}$ car box using realized attitude. That diagnostic does not enforce whole-car visibility, include occlusion, establish visual detectability, or regulate apparent image size.

## 6. Comparison and claim boundaries

`team_baseline` preserves the team's original model and weights. `camera_tracking_no_attitude` uses the candidate's same costs and constraints with exact double-integrator translation and a yaw-only camera; its predicted roll/pitch are zero and measured roll/pitch are ignored. `camera_tracking` uses the lag model above and initializes tilt from the plant's measured attitude. Comparing the last two is the intended model ablation; comparing against the team baseline also changes objective design.

The planned evaluation separates current-state CV, delayed-state CV, shared CTRV predictions, and perfect lookahead. Perfect lookahead is an oracle comparison, not a causal communication method. The analytic `smooth_lane_change` route is reserved as an additional held-out scenario; first-design weights are kept fixed. See [run_tracking_experiment.py](../scripts/run_tracking_experiment.py) for the current experiment and metric definitions.

Accepted solves must report solver success, finite values, and constraint residual within the configured numerical tolerance. Failed or invalid solves raise `SolveFailure`; debug iterates are not executed. Terminating a failed simulation is not a deployable emergency-flight controller.

This is a nominal nonlinear MPC study with ideal state information and an approximate plant model. There is no proof of recursive feasibility, stability, robustness to communication/model uncertainty, or guaranteed collision avoidance. A terminal weight multiplier alone does not supply such a proof. Those claims would require additional assumptions and analysis beyond this implementation. Final results must report failures, slack use, realized visibility, tracking error, and computation time with their scenario and model scope.
