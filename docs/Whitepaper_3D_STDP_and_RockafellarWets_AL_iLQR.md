# Whitepaper: Lightweight 3D Coupled Spatiotemporal DP + Exact $C^1$ Rockafellar–Wets AL-iLQR

## 1. Why Complex Interactive Driving Requires 3D Coupled Spatiotemporal DP (Instead of Spatial SL-DP)

In classical decoupled planning pipelines (spatial SL-DP for path topology followed by ST-DP for speed), lateral routing assumes obstacles are static or uses coarse constant-velocity snapshots. In **Scenario 2 (Dual-Lane Blockade: a slow truck ahead in the right lane paired with a fast two-car platoon sealing the left lane)**, spatial-only decoupling breaks down:
- Blindly changing left into the platoon causes spatiotemporal conflict.
- Cutting behind the slow truck without anticipating early deceleration hands the backend optimizer an infeasible initial guess that risks rear-end collision.

**Our Lightweight 3D Coupled Spatiotemporal DP** jointly searches discrete nodes $(m, l_i, v_j)$ across $M = 5$ time layers ($\Delta t_{\text{dp}} = 0.8\,\text{s},\; T = 4.0\,\text{s}$). Every transition edge evaluates **time-synchronized dynamic obstacle predictions at 5 sub-time points**, naturally discovering the globally optimal spatiotemporal homotopy: **"smoothly decelerate and yield (14.0 → 10.4 m/s) → wait for the left-lane platoon to clear → change lanes and overtake"**. In **Scenario 4 (Bidirectional Two-Lane Closed RHT Ring Road)**, it autonomously monitors oncoming traffic gaps in the opposing lane to execute safe counter-flow overtaking. Single-frame runtime in C++17 is **`1.57–2.44 ms`** on open roads (`5.62 ms` on the closed periodic ring).

---

## 2. Exact Smooth $C^1$ Rockafellar–Wets AL-iLQR Formulation

Consider the 5-state nonlinear trajectory optimization problem with state $x_k = [x, y, v, \psi, \delta]^\top$ and control $u_k = [a, \dot{\delta}]^\top$:

$$
\min_{u_{0:N-1}} \sum_{k=0}^{N-1} \left(\tfrac{1}{2}\|x_k - x_k^{\text{dp}}\|_Q^2 + \tfrac{1}{2}\|u_k\|_R^2 + \tfrac{1}{2}w_c\|x_k - x_k^{\text{prev}}\|^2\right) + \tfrac{1}{2}\|x_N - x_N^{\text{dp}}\|_{Q_f}^2
$$

$$
\text{s.t.}\quad x_{k+1} = f_{\text{RK4}}(x_k, u_k), \qquad c_j(x_k, u_k) \le 0
$$

where $f_{\text{RK4}}$ is 4th-order Runge–Kutta integration with **exact 4-stage chain-rule analytical Jacobians** (verified against central finite differences to **`7.71e-10`** across C++17, Python, and MATLAB), and $c_j \le 0$ encodes rotated dual-disc obstacle ellipses, road-corridor boundaries, and open-road terminal stop-line hard constraints.

We construct the smooth $C^1$ Rockafellar–Wets Augmented Lagrangian:

$$
\mathcal{L}_A(x, u; \lambda, \mu) = J(x, u) + \sum_{j} \frac{1}{2\mu}\Big(\max(0, \lambda_j + \mu c_j)^2 - \lambda_j^2\Big)
$$

- **Inner Loop (iLQR + Cholesky Regularization + Armijo Line Search)**: Holding $(\lambda, \mu)$ fixed, only active constraints in $\mathcal{I} = \{j \mid \lambda_j + \mu c_j > 0\}$ contribute gradient $(\lambda_j + \mu c_j)\nabla c_j$ and guaranteed positive-semidefinite Gauss–Newton Hessian $\mu \nabla c_j \nabla c_j^\top$.
- **Outer Loop (Exact Dual Ascent)**: Update $\lambda_j \leftarrow \operatorname{clip}(\lambda_j + \mu c_j,\, 0,\, \lambda_{\max})$. Terminate immediately when $\max_j c_j \le \epsilon_{\text{tol}} = 5\times 10^{-4}$; otherwise escalate $\mu \leftarrow \min(\mu_{\max},\, 4.0\,\mu)$.

---

## 3. Apples-to-Apples Benchmark Conclusions (`DP + AL-iLQR` vs. `DP + Barrier CILQR`)

Under strictly identical conditions (**same 3D STDP frontend, same 5-state RK4 dynamics & analytical Jacobians, same tracking/smoothness weights, same homotopy-aware warm start**):

1. **Sub-Millimeter Hard-Constraint Accuracy (>214× Better)**: On open-road terminal stop lines (S1–S3), fixed-weight Barrier `DP + CILQR` suffers `90.0–111.4 mm` stop-line violation. With 1–3 outer dual updates, `DP + AL-iLQR` locks stop-line violation to **`0.4–0.5 mm` (214×–225× reduction)**, keeps road-corridor violation `<= 0.5 mm`, achieves **`obsViol = 0.0000`** across all 4 scenarios, and yields larger exact physical SAT OBB clearances (`+1.67 / +0.60 / +1.07 / +0.75 m`) than `DP + CILQR` in every single scenario.
2. **Zero Free-Space Distortion**: Whenever $c_j < 0$ and $\lambda_j = 0$, the Rockafellar–Wets penalty is identically zero—avoiding the spurious lateral repulsion caused by exponential barriers in open corridors.
3. **Real-Time Speed & 3-Language Sub-Millimeter Parity**: C++17 `DP + AL-iLQR` solves in **`0.34–0.48 ms/step`** (`< 3 ms/step` full-stack including 3D STDP on open roads, `> 200 Hz`), paired with 100% mathematically equivalent **Pure-NumPy Python** and **0-Toolbox Base MATLAB** implementations (`7.71e-10` RK4 Jacobian agreement and sub-millimeter closed-loop parity across S1–S4).
