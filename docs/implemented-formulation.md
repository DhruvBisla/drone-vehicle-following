# Implemented formulation for the final set-based study

This is the implementation-to-report reference for the **six set-objective runs and four prescribed-delay runs**, not the early seven-state proposal or the older fixed-shot experiments. The shared model is a 13-state inner-loop predictor; the three objectives are fixed reference, preferred region, and preferred region plus image area. The numerical parameters below are simulation design choices, not identified hardware properties.

Start here: [standalone instructions](run-set-based.md), [effective configuration](../configs/set_based_tracking.json), [core study](set-objective-study.md), and [delay study](set-delay-study.md). The standalone runner selects `region` or `region_area`; the matched fixed comparator is constructed by the core-study runner. Older model defaults remain in the repository for regression and are not the final experimental configuration.

## 1. State, input, and prediction dynamics

The **exact array order** is

\[
x=(p_W^\top,v_W^\top,\psi,\varphi,\vartheta,
\Omega_B^\top,\psi_r)^\top\in\mathbb R^{13},\qquad
u=(a_{\mathrm{cmd},W}^\top,\omega_{\mathrm{cmd}})^\top\in\mathbb R^4.
\]

Here \(\psi,\varphi,\vartheta\) are actual yaw, roll, and pitch, \(\Omega_B\) is body angular velocity, and \(\psi_r\) is the persistent yaw reference used by the attitude controller. In particular, \(\dot\psi_r=\omega_{\mathrm{cmd}}\); the actual yaw rate is obtained from body angular velocity and the Euler kinematics, rather than set equal to this command.

With \(R=R_z(\psi)R_y(\vartheta)R_x(\varphi)\), the predictor integrates

\[
\dot p_W=v_W,\quad
\dot v_W=(F/m)Re_3-ge_3,\quad
\dot R=R[\Omega_B]_\times,\quad
I\dot\Omega_B=\tau-\Omega_B\times I\Omega_B.
\]

The acceleration command defines \(f_d=m(a_{\mathrm{cmd},W}+ge_3)\). Desired roll and pitch are constructed from its direction and \(\psi_r\). Collective thrust is the clipped projection \(F=\operatorname{clip}(f_d^\top Re_3,0,F_{\max})\). A geometric PD attitude controller with yaw-rate feedforward and gyroscopic compensation supplies torque. These equations, including the reordered Euler kinematics, are implemented in [inner_loop_model.py](../src/drone_following/inner_loop_model.py). The MuJoCo adapter is [mujoco_plant.py](../src/drone_following/mujoco_plant.py).

The predictor uses RK4 with five 20 ms substeps per 100 ms stage, \(N=20\). The plant uses MuJoCo with a 2 ms physics step. Shared parameters are \(m=1\) kg, \(I=\operatorname{diag}(0.02,0.02,0.04)\) kg m², \(F_{\max}=25\) N, torque limits \((0.8,0.8,0.3)\) Nm, attitude gains \((2,2,1)\), and rate gains \((0.35,0.35,0.25)\).

The final **predictor** uses the bounded torque approximation

\[
\operatorname{sat}_\epsilon(t;L)=\tfrac12\left[
\sqrt{(t+L)^2+\epsilon^2}-\sqrt{(t-L)^2+\epsilon^2}\right],
\quad\epsilon=0.001\ \mathrm{Nm}.
\]

Its pointwise error from hard saturation is at most \(\epsilon/2\). The MuJoCo plant retains hard saturation. This earlier modeling approximation must be distinguished from the later compiled-derivative speedup: compilation changes evaluation of the same final symbolic equations, not the model or integration resolution.

## 2. Car frame and relative-velocity regularization

Messages describe the car's ground origin \(p_c\). The image and following-region center is \(c=p_c+(0,0,0.75)^\top\). Define

\[
r=R_z(\hat\psi_c)^\top(p_W-\hat c),\qquad
J_z=\begin{bmatrix}0&-1&0\\1&0&0\\0&0&0\end{bmatrix},
\]
\[
e_v=v_W-\hat v_c-\hat\omega_cJ_z(p_W-\hat c).
\]

Thus \(e_v=R_z(\hat\psi_c)\dot r\). It vanishes for any constant relative position moving with the rotating car frame. It does **not** attract the drone toward a particular point inside the preferred region. All three matched objectives use this same regularizer. See [relative_velocity_mpc.py](../src/drone_following/relative_velocity_mpc.py).

All forecasts in these final studies are causal CTRV: current and previously received headings and their timestamps estimate turn rate, with zero turn rate at the first packet. No future true car state is used. Messages arrive every 100 ms with no packet loss or communication delay in these particular studies.

## 3. Image center and area

The rigid camera has a 25° downward mount, horizontal/vertical FOV 70°/45°, and no camera translation. Its rotation follows the **predicted actual attitude**, not the desired attitude. Let \(q_C=(X,Y,Z)^\top=R_{WC}^\top(\hat c-p_W)\). The image-center residual used in the objective is

\[
\zeta(Z)=\tfrac12(Z+\sqrt{Z^2+0.2^2})+0.1,\qquad
s=\begin{bmatrix}X/(\zeta\tan35^\circ)\\Y/(\zeta\tan22.5^\circ)\end{bmatrix}.
\]

The area is a **local projected-ellipsoid proxy**, not a silhouette or detector output. Let

\[
P_\zeta=\begin{bmatrix}1/\zeta&0&-X/\zeta^2\\0&1/\zeta&-Y/\zeta^2\end{bmatrix},
\quad B=P_\zeta R_{CV}\operatorname{diag}(2,0.9,0.75),
\]
\[
A_\zeta=\pi\sqrt{\sum_{i<j}(B_{1i}B_{2j}-B_{1j}B_{2i})^2+10^{-24}}.
\]

The guarded depth is substituted into the physical pinhole Jacobian; \(P_\zeta\) is not the derivative of the guarded center map. The objective compares against the same guarded nominal-rear reference \(A_{\mathrm{ref},\zeta}=0.017229992083657594\). Evaluation uses physical depth and its corresponding reference \(A_{\mathrm{ref}}=0.017493216599137724\). Both are normalized-image areas, not pixel areas. See [framing.py](../src/drone_following/framing.py) and [framing_metrics.py](../src/drone_following/framing_metrics.py).

## 4. Actual objective and weights

For prediction stages \(j=1,\ldots,N\), define

\[
L_j=4\|e_{p,j}\|^2+\|e_{v,j}/3\|^2+4\|s_j\|^2
+w_A(A_{\zeta,j}/A_{\mathrm{ref},\zeta}-1)^2.
\]

| Variant | Position residual \(e_p\) | \(w_A\) |
|---|---|---:|
| Fixed | \(\operatorname{diag}(2,2,1)^{-1}(p-p_{\rm ref})\) | 0 |
| Region | \(\operatorname{diag}(2,2,1,2,2,1)^{-1}\varepsilon\) | 0 |
| Region + area | Same preferred-face residual as Region | 1 |

The fixed reference is \(p_{\rm ref}=\hat c+R_z(\hat\psi_c)(-12,0,5.5956918979)^\top\). For the region variants, six nonnegative preferred-face slacks \(\varepsilon=(\varepsilon_+,\varepsilon_-)\) satisfy

\[
r\le r^+_{\rm pref}+\varepsilon_+,\qquad
-r\le-r^-_{\rm pref}+\varepsilon_-.
\]

The preferred bounds are \((-15,-4,5)\) to \((-6,4,10)\) m. At zero preferred slack, the position term is zero everywhere inside this box. Image center, area (when enabled), relative motion, and control effort determine the selected position; there is no hidden fixed-point position tether in the region objective.

The complete implemented cost is

\[
J=\sum_{j=1}^{N-1}L_j+3L_N+\sum_{k=0}^{N-1}\left[
0.2\left\|\frac{s_{k+1}-s_k}{\Delta t}\right\|^2
+0.3\|a_k/3\|^2+0.2\omega_k^2
+0.6\|D_\Delta^{-1}(u_k-u_{k-1})\|^2
+1000(\mathbf1^\top\sigma_k+\|\sigma_k\|^2)
+1000(\mathbf1^\top\bar\eta_k+\|\bar\eta_k\|^2)\right],
\]

where \(D_\Delta=\operatorname{diag}(10\Delta t,10\Delta t,10\Delta t,3\Delta t)\), \(\Delta t=0.1\) s, \(u_{-1}\) is the actual held input, and \(\bar\eta=\eta/(1\ \mathrm m)\). There is **one** terminal multiplier of 3 on \(L_N\), not an additional terminal cost added to an already counted \(L_N\). Image-motion, effort, input-change, and common/outer slack penalties retain their ordinary stage weights at the last interval. No separate heading-equals-car penalty is present.

\(\sigma=(\sigma_d,\sigma_f,\sigma_z)\ge0\) are dimensionless common separation/FOV/depth slacks. \(\eta\ge0\) are six outer-box face slacks in meters. Preferred slacks occur in \(L_j\); they do not also receive the 1000-weight penalty. The authoritative base expression is [tracking_mpc.py](../src/drone_following/tracking_mpc.py), followed by the relative-velocity substitution above. [set_objective_cost.py](../tools/set_objective_cost.py) independently reconstructs the full cost including the saved slacks.

## 5. Constraints and their meaning

Dynamics and the initial state are equality constraints. At future prediction nodes, hard bounds include \(z\ge2\) m, \(\|v\|\le15\) m/s, actual predicted roll/pitch within ±35°, and body-center optical depth \(Z\ge1\) m. Commands satisfy componentwise \(|a_i|\le6\) m/s², \(|\omega|\le2\) rad/s,

\[
a_x^2+a_y^2\le[(g+a_z)\tan35^\circ]^2,\qquad
\|a+ge_3\|^2\le25^2.
\]

The operating outer box, \((-25,-12,3)\) to \((-3,12,15)\) m, uses the same face inequalities as the preferred box but with \(\eta\) and its stronger penalty. **Both boxes are soft** in the final study. This outer box is not a proven safety/viability set.

Separation is measured to the **ground origin**, unlike the body-center camera/region target:

\[
\|p_W-\hat p_c\|^2/4^2\ge1-\sigma_d.
\]

For each of the car's eight box corners in optical coordinates \((X_i,Y_i,Z_i)\), the soft visibility inequalities are

\[
Z_i/4\ge0.8-\sigma_z,\qquad
\frac{\pm X_i}{d_{\rm ref}\tan35^\circ}\le0.85\frac{Z_i}{d_{\rm ref}}+\sigma_f,
\quad
\frac{\pm Y_i}{d_{\rm ref}\tan22.5^\circ}\le0.85\frac{Z_i}{d_{\rm ref}}+\sigma_f,
\]

with \(d_{\rm ref}=13.240535027549901\) m. One FOV slack and one corner-depth slack are shared by all eight corners at a stage, so their penalties are not multiplied by eight. Predicted constraints are checked separately from the 2 ms actual-state audit; sampled satisfaction is not a proof of intersample safety or recursive feasibility.

## 6. Execution and solver

The no-computation-delay study updates every 100 ms. The prescribed 200 ms study holds the active command while the solve is pending, propagates all 13 drone states to application time, and aligns the car forecast to that same time using only the packet available at submission. Every solve has a 20-stage horizon starting at application time. The 200 ms control schedule adds

\[
u_{2i+1}=u_{2i},\qquad i=0,\ldots,9.
\]

These move-blocking equalities restrict the feasible input sequence to match execution. They are not a reduction in state/model fidelity. Initial hover lasts 0.2 s; applications occur at 0.2, 0.4, …, 17.8 s (89 updates). See [relative_velocity_schedule_mpc.py](../src/drone_following/relative_velocity_schedule_mpc.py) and [run_set_delay.py](../scripts/run_set_delay.py).

CasADi supplies exact derivatives to IPOPT (`mu_strategy=adaptive`, `max_iter=250`). An accepted solution must have successful status, finite values, and full constraint residual within \(10^{-4}\). A failed solve may receive one cold restart, clearing optimizer guesses but retaining actual input/plant memory; rejected controls are not applied. Neither the iteration cap nor prescribed latency enforces a real-time deadline.

Compiled exact-derivative evaluation is an optional implementation experiment. The ordinary standalone path remains runnable without generated C or a platform-specific library. Do not describe frozen-problem timing alone as validated closed-loop timing or as a hardware real-time guarantee.

## 7. How to use this in the report

Use a single 13-state model for the final method. Keep the common car-frame, camera projection, optimal-control problem, and receding-horizon definitions from the original formulation where they still apply. A brief sentence can explain why attitude/body-rate/yaw-reference states extend the initial translational model; a second complete seven-state derivation is unnecessary.

The main comparison is **fixed versus region versus region + area with the shared model, forecast, and regularizer**. The region allows a framing/control-effort tradeoff; the area term helps the lane-change case but does not improve every metric on the weave route. Older shot-pattern and CV/CTRV experiments support the choice of reference and forecast; they are not substitutes for this matched set-objective comparison. Keep those distinctions when selecting the report's figures and claims.
