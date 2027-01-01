# MPC formulation

The state is `z = [x, y, ψ, v]` (reference-point position, heading, speed). The input is `u = [a, turn]`. Both vehicle types
share `ẋ = v cos ψ`, `ẏ = v sin ψ` and `v̇ = a`. They differ in the turn input:

| | Ackermann | Skid-steer |
|---|---|---|
| Reference point | rear axle | geometric center |
| Turn input | steering angle δ | yaw rate ω |
| Yaw dynamics | `ψ̇ = v tan δ / L` | `ψ̇ = ω` |
| Turn limits | `|δ| ≤ δ_max`, `|Δδ| ≤ δ̇_max·dt` | `|ω| ≤ ω_max`, `|Δω| ≤ ω̇_max·dt` |
| Coupled limits | none | each side: `|v ± ω B/2| ≤ v_side` (soft) |
| Curvature feedforward | `δ_ff = atan(L κ)` | `ω_ff = v κ` |
| Can turn at v = 0 | no | yes (pivot) |
| Solver-failure fallback | hold steering, brake gently | ω = 0, brake gently |

The skid-steer plant takes a speed setpoint and a yaw rate, and mixes them into side speed targets,
`v_l,r = v_sp ∓ ω m B/2`. The factor `m` is the `track_width_multiplier` of the vehicle file (1.2 for the Warthog). The
sides scrub in a turn, so they must run faster than the geometry says. With `m`, the body yaws at about the commanded
rate on firm ground. Each side then lags, has a rate limit and saturates independently.

The MPC sees only the vehicle speed and yaw rate. Its coupled limit has the plain half track width `B/2`, without `m`. The
limit lets the MPC trade forward speed for yaw rate. The ground estimator learns how much of the commanded yaw rate the
vehicle reaches.

At each control period:

1. **Reference.**
   - Heading mode: a constant heading over the horizon. The speed rises from the measured speed to the commanded
     speed, at no more than the acceleration that the vehicle can reach. The controller does not track position.
   - Waypoint mode: the controller projects the measured position onto the path. It makes N+1 points that advance
     along the arc at the profiled speed, `s_{k+1} = s_k + v(s_k)·dt`. This spatial re-anchoring keeps the reference
     near a slow vehicle.
   - Off the path and facing away from it, the reference follows a Dubins path back to the course.
   - The reference yaw is unwrapped to be continuous with the vehicle heading.
   - The feedforward inputs `u_ff` are the curvature feedforward of the model (above) and `a_ff` = road load +
     `Δv_ref / dt`. The part that the ground and the path impose is `w`: the road load and the curvature, without the
     speed plan.
2. **Nominal trajectory.** The previous optimal inputs, shifted by the elapsed time, are rolled out from the measured
   state with the nonlinear RK4 model. The first solve uses the feedforward inputs.
3. **Linearize** along that trajectory: `z_{k+1} = A_k z_k + B_k u_k + c_k`. The affine term `c_k` makes the linear
   model match RK4 exactly at the nominal point.
   Two rules hold for the plan where the drive cannot hold the grade:
   - Under a heading command, `A_k` has no effect of the heading on the speed. A turn across a slope lowers the grade, and
     the plan would turn away from the commanded heading to keep `v ≥ 0`. The nominal trajectory has the true grade.
   - At a predicted `v < 0`, the lateral force has no `v·ψ̇` part. The real vehicle stands on its brakes there.
4. **Solve the QP** over `[u_0..u_{N-1}]` and the slacks. The slacks are `s^v_1..s^v_N` for the speed range,
   `s^f_0..s^f_{N-1}` for the friction polygon, and `s^c_0..s^c_{N-1}` for the coupled limits, if the model has any:

   ```
   min  Σ_{k=1..N} ½ (z_k − r_k)ᵀ Q_k (z_k − r_k)       (Q_N scaled by the terminal factor)
      + Σ_{k=0..N-1} ½ (u_k − u_ff,k)ᵀ R (u_k − u_ff,k)
      + Σ_{k=0..N-1} (dt_k / dt) · ½ ρ_kᵀ R_Δ ρ_k,   ρ_k = ((u_k − u_{k−1}) − (w_k − w_{k−1})) / dt_k
      + Σ_{all slacks} w_viol (s + ½ s²)
   with z_0 = measured state, z_{k+1} = A_k z_k + B_k u_k + c_k
   s.t. −a_brake ≤ a_k ≤ a_max,  |turn_k| ≤ turn_max
        |turn_k − turn_{k−1}| ≤ turn_rate_max · dt_k
        −s^v_k ≤ v_k ≤ v_max + s^v_k
        lower − s^c_k ≤ α v_k + β turn_k ≤ upper + s^c_k     (coupled limits)
        drive and lateral force within the friction polygon, widened by s^f_k
        all slacks ≥ 0
   ```

   - **Condensation.** The dynamics are not constraints. They go into the cost and the limits: `z_k = T_k u + t_k`. The QP
     then has 2N inputs and 2N or 3N slacks as variables, 120 or 150 at N = 30.
   - **Rate cost.** `u_{−1}` is the last applied command. `dt_0` is the time since that command, one control period. All
     other `dt_k` are `dt`. The cost takes off the change of the imposed feedforward `w`, so a crest or a bend is not
     jerk. Before the first step there is no feedforward: `w_0 − w_{−1}` is `(w_1 − w_0) · dt_0 / dt`.
   - **Slacks.** The linear term makes a limit exact when the QP can meet it. The slack keeps the QP feasible when the
     measured state already violates the limit.

   The position block of `Q_k` is `w_lon·t tᵀ + w_lat·n nᵀ`, where `t` and `n` are the tangent and normal of the
   reference. Cross-track and along-track errors thus have separate weights.
5. **SQP iterations > 1** linearize again around the new solution and solve again. This helps with large heading
   changes.
6. Apply `u_0` (zero-order hold). The next solve starts from the limits that are active in this one. If the solver gives no
   usable solution, the controller applies the fallback turn command of the model, brakes gently, and drops the warm start.
   These all count as no usable solution:
   - a QP with a value that is not finite
   - a solution that is not finite
   - an error of the solver
   - a solution that the check rejects (`QpChecker`, [DESIGN.md](../DESIGN.md) §12). It rejects the point of a solve at the
     cap on its iterations. Without the check (`mpc.qp_check.enabled`), that point, put within the limits of the inputs, is
     the plan.

   With more than one SQP iteration, a later one without a usable solution leaves the plan of the one before it. The cycle
   still counts as a solver failure, and the next solve starts cold.

The cost penalizes jerk, and no constraint limits it. A hard jerk limit together with `v ≥ 0` can be infeasible near a
stop. In this form, the QP is feasible from any measured state.
