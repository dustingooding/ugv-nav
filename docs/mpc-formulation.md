# MPC formulation

The state is `z = [x, y, ψ, v]` (reference-point position, heading, speed). The input is `u = [a, turn]`. Both vehicles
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

The skid-steer plant receives `[a, ω]` and mixes it into side speed targets, `v_l,r = v_sp ∓ ω B/2`. Each side then
lags, has a rate limit and saturates independently. A turn efficiency below 1 models side slip. The MPC sees only the
vehicle speed and yaw rate. The coupled limit lets it trade forward speed for yaw rate, so it plans only turns that the
sides can make.

At each control period:

1. **Reference.**
   - Heading mode: a constant heading and speed over the horizon. The controller does not track position.
   - Waypoint mode: the controller projects the measured position onto the path. It makes N+1 points that advance
     along the arc at the profiled speed, `s_{k+1} = s_k + v(s_k)·dt`. This spatial re-anchoring keeps the reference
     near a slow vehicle.
   - Off the path and facing away from it, the reference follows a Dubins path back to the course.
   - The reference yaw is unwrapped to be continuous with the vehicle heading.
   - The feedforward inputs are the curvature feedforward of the model (above) and `a_ff` = road load + `Δv_ref / dt`.
2. **Nominal trajectory.** The previous optimal inputs, shifted by the elapsed time, are rolled out from the measured
   state with the nonlinear RK4 model. The first solve uses the feedforward inputs.
3. **Linearize** along that trajectory: `z_{k+1} = A_k z_k + B_k u_k + c_k`. The affine term `c_k` makes the linear
   model match RK4 exactly at the nominal point.
4. **Solve the QP** over `[z_0..z_N, u_0..u_{N-1}]`:

   ```
   min  Σ_{k=1..N} ½ (z_k − r_k)ᵀ Q_k (z_k − r_k)       (Q_N scaled by the terminal factor)
      + Σ_{k=0..N-1} ½ (u_k − u_ff,k)ᵀ R (u_k − u_ff,k)
      + Σ_{k=0..N-1} ½ ((u_k − u_{k−1}) / dt)ᵀ R_Δ ((u_k − u_{k−1}) / dt)     (u_{−1} = last applied command)
   s.t. z_0 = measured state
        z_{k+1} = A_k z_k + B_k u_k + c_k
        −a_brake ≤ a_k ≤ a_max,  |turn_k| ≤ turn_max
        |turn_k − turn_{k−1}| ≤ turn_rate_max · dt
        0 ≤ v_k ≤ v_max                                          (soft)
        lower ≤ α v_k + β turn_k ± s_k ≤ upper,  s_k ≥ 0       (coupled limits, if the model has any)
        drive and lateral force within the friction polygon      (soft)
   ```

   Slacks `s_k` cost `w_viol·(s + s²)`. The L1 term makes a limit exact when the QP can meet it. The slack keeps the
   QP feasible when the measured state already violates the limit.

   The position block of `Q_k` is `w_lon·t tᵀ + w_lat·n nᵀ`, where `t` and `n` are the tangent and normal of the
   reference. Cross-track and along-track errors thus have separate weights.
5. **SQP iterations > 1** linearize again around the new solution and solve again. This helps with large heading
   changes.
6. Apply `u_0` (zero-order hold) and warm-start the next solve. If OSQP gives no usable solution, the controller
   applies the fallback turn command of the model, brakes gently, and drops the warm start.

The cost penalizes jerk, and no constraint limits it. A hard jerk limit together with `v ≥ 0` can be infeasible near a
stop. In this form, the QP is feasible from any measured state.
