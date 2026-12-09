# Specification: FSG Driverless Path & Implicit-Corridor Evaluator

## 1. Objective
Build a modular, deterministic **Path & Implicit-Corridor Evaluator** for a Formula Student Germany (FSG) Driverless stack. The tool evaluates planned trajectories (`Trajectory` messages) against cone maps (`ConeMap`) and optional ground-truth track boundaries, outputting a pass/fail verdict, quantitative metrics, and a composite score for CI regression testing and planner tuning.

---

## 2. Implementation Stack & Architecture
* **Language:** Python 3.10+ (prioritize readability, vectorization, and fast CI execution).
* **Dependencies:** `numpy`, `scipy`, `shapely` (for polygon containment and ray-segment intersections), `pydantic` or `dataclasses`, and `matplotlib` (optional diagnostic plots).
* **Suggested Module Layout:**
  * `models.py`: Dataclasses mirroring `fsd_msgs` (`Cone`, `ConeMap`, `PathPoint`, `Trajectory`) plus `EvalConfig` and `EvalReport`.
  * `geometry.py`: Normal-vector corridor reconstruction, ray-segment intersection for ground-truth width $w^*$, polygon containment, and arc-length resampling/overlap alignment.
  * `velocity_profiler.py`: Deterministic forward-backward longitudinal velocity profiler for estimating lap time $T_{\text{lap}}$.
  * `evaluator.py`: Hard gates, soft metrics, temporal jitter computation, and composite scoring.
  * `cli.py`: CLI entry point supporting JSON/CSV inputs (and an optional ROS 2 bag/topic adapter).
  * `tests/`: Unit tests covering FSG edge cases.

---

## 3. Input Data Contract
The evaluator must adhere to the `fsd_interface_protocol.md` conventions (REP-103, SI units, CCW positive for `yaw` and `curvature`):

1. **Trajectory (`Trajectory`):**
   * `is_closed_loop: bool`, `ds: float`, `version: int`, `timestamp: float`
   * `points: list[PathPoint]` where each `PathPoint` has `s`, `x`, `y`, `yaw`, `curvature`, `w_left`, `w_right`, `v`, `a`.
2. **Cone Map (`ConeMap`):**
   * `cones: list[Cone]` with `x`, `y`, `color` (`BLUE=1`, `YELLOW=2`, `ORANGE_SMALL=3`, `ORANGE_BIG=4`).
3. **Ground Truth Track (Optional, for Simulation):**
   * Ordered left (`blue`) and right (`yellow`) boundary polylines, plus an optional reference centerline for $T_{\text{ref}}$.
4. **Previous Trajectory (Optional, for Online/Local Stability):**
   * Consecutive frame $P^{(t-1)}$ to compute temporal jitter against $P^{(t)}$.

---

## 4. Implicit Corridor Reconstruction
At each `PathPoint` $i$ with position $\mathbf{p}_i = (x_i, y_i)$ and heading $\psi_i$, compute the unit left-normal vector:

$$\mathbf{n}_i = (-\sin\psi_i,\; \cos\psi_i)$$

Reconstruct the implied left and right boundary points:

$$\mathbf{p}_{L,i} = \mathbf{p}_i + w_{\text{left},i}\,\mathbf{n}_i, \qquad \mathbf{p}_{R,i} = \mathbf{p}_i - w_{\text{right},i}\,\mathbf{n}_i$$

---

## 5. Tier 1: Hard Gates (Pass / Fail)
If **any** hard gate fails, set `passed = False` and `score = 0.0`, and record the exact failing indices and violation magnitudes.

### A. Path Hard Gates
1. **Sanity & Monotonicity:**
   * No `NaN` or `Inf` in any field.
   * For all $i$, $|(s_{i+1} - s_i) - ds| \le 0.05 \cdot ds$.
2. **Cone Clearance:**
   * Minimum Euclidean distance from every path point $\mathbf{p}_i$ to the nearest cone $\ge \frac{W_{\text{car}}}{2} + m_{\text{safety}}$ (default: $0.90\text{ m}$ for a $1.4\text{ m}$ wide car).
3. **Boundary Containment:**
   * When ground-truth polylines are provided, all path points must lie strictly inside the track polygon (`0` boundary crossings).
4. **Max Curvature:**
   * $\max_i |\kappa_i| \le \kappa_{\max}$ (default: $0.30\text{ m}^{-1}$, corresponding to $R_{\min} \approx 3.33\text{ m}$).
5. **Heading Continuity:**
   * Wrapped heading delta $|\text{wrap}(\psi_{i+1} - \psi_i)| \le \kappa_{\max} \cdot ds + 0.05\text{ rad}$.
6. **Closed-Loop Seam (if `is_closed_loop == True`):**
   * Distance between `points[-1]` and `points[0]` within $[0.5 \cdot ds,\; 1.5 \cdot ds]$.
   * $|\text{wrap}(\psi_0 - \psi_{-1})| < 0.05\text{ rad}$ and $|\kappa_0 - \kappa_{-1}| < 0.05\text{ m}^{-1}$.

### B. Implicit-Corridor Hard Gates
7. **Valid & Plausible Width:**
   * For valid points ($w \neq -1.0$), $w_{\text{left},i} > 0$, $w_{\text{right},i} > 0$, and total width $W_i = w_{\text{left},i} + w_{\text{right},i} \in [3.0\text{ m},\; 6.0\text{ m}]$.
8. **Zero Cone Intrusion:**
   * No cone may lie strictly inside the claimed corridor polygon by more than `max_cone_intrusion` (default: $0.15\text{ m}$).
9. **No Normal Folding:**
   * Prevent adjacent normals from crossing in tight turns:
     $$\kappa_i w_{\text{left},i} \le 0.85 \quad \text{and} \quad -\kappa_i w_{\text{right},i} \le 0.85$$

---

## 6. Tier 2: Soft Metrics
Compute all soft metrics regardless of pass/fail status (for debugging failed runs).

### A. Smoothness
* **Bending Energy:** $J_{\kappa} = \sum_i \kappa_i^2 \, ds$
* **Curvature Rate (Steering Velocity Proxy):**
  $$\text{Max}\!\left(\frac{d\kappa}{ds}\right) = \max_i \left|\frac{\kappa_{i+1} - \kappa_i}{ds}\right|, \qquad \text{RMS}\!\left(\frac{d\kappa}{ds}\right) = \sqrt{\frac{1}{N}\sum_i \left(\frac{\kappa_{i+1} - \kappa_i}{ds}\right)^2}$$

### B. Speed & Lap-Time Potential
* Implement a deterministic forward-backward velocity profiler using configurable vehicle limits ($v_{\max}$, $a_{x,\text{accel}}$, $a_{x,\text{brake}}$, $a_{y,\max}$):
  1. Curvature speed limit: $v_{\text{lat},i} = \min\!\left(v_{\max},\; \sqrt{\frac{a_{y,\max}}{\max(|\kappa_i|, 10^{-6})}}\right)$.
  2. Forward pass (acceleration): $v_i = \min\!\left(v_{\text{lat},i},\; \sqrt{v_{i-1}^2 + 2 a_{x,\text{accel}} ds}\right)$.
  3. Backward pass (braking): $v_i = \min\!\left(v_i,\; \sqrt{v_{i+1}^2 + 2 a_{x,\text{brake}} ds}\right)$.
  4. If `is_closed_loop == True`, run two passes around the loop so start/end velocities match seamlessly.
* **Estimated Lap Time:** $T_{\text{lap}} = \sum_i \frac{ds}{v_i}$.

### C. Geometric Margin
* Minimum clearance $\min_i \min(w_{\text{left},i}, w_{\text{right},i})$.
* Percentage of points within $0.20\text{ m}$ of the minimum safety margin.
* Mean centerline deviation: $\text{mean}_i |w_{\text{left},i} - w_{\text{right},i}|$ (useful for Lap 1 exploration).

### D. Implicit-Corridor Accuracy
* **With Ground Truth:** Intersect rays from $\mathbf{p}_i$ along $+\mathbf{n}_i$ and $-\mathbf{n}_i$ with ground-truth left/right polylines to obtain true widths $w^*_{\text{left},i}$ and $w^*_{\text{right},i}$.
* **Without Ground Truth (Online Fallback):** Project nearby observed cones within a longitudinal window onto $\pm\mathbf{n}_i$ to estimate $w^*_i$.
* Define signed error $e_i = w_i - w^*_i$ (pooled across left and right):
  * **Overestimation (Unsafe):** $e^+_i = \max(0, e_i)$ — report **Max** and **P95**.
  * **Underestimation (Conservative):** $e^-_i = \max(0, -e_i)$ — report **Mean** and **RMSE**.
* **Width Smoothness:**
  $$\text{RMS}\!\left(\frac{dw}{ds}\right) = \sqrt{\frac{1}{N}\sum_i \left(\frac{w_{i+1} - w_i}{ds}\right)^2}$$
* **Corridor Completeness:** Fraction of `PathPoint`s with valid $w_{\text{left}} > 0$ and $w_{\text{right}} > 0$.

### E. Temporal Stability (Optional, when $P^{(t-1)}$ is provided)
* Over the overlapping longitudinal range (e.g., $2\text{ m}$ to $15\text{ m}$ ahead of the vehicle), compute the mean and max lateral displacement between $P^{(t-1)}$ and $P^{(t)}$ (`jitter_lat_mean`, `jitter_lat_max`).

---

## 7. Composite Scoring & Profiles
Compute a 0–100 score using configurable weight profiles:

$$\text{BoundaryPenalty} = \alpha \cdot \text{P95}(e^+) + \beta \cdot \text{RMSE}(e^-) + \gamma \cdot \text{RMS}\!\left(\frac{dw}{ds}\right)$$

$$\text{Score} = \begin{cases} 0 & \text{if any Hard Gate fails} \\ \max\!\left(0,\; 100 - \left( w_1 \frac{T_{\text{lap}} - T_{\text{ref}}}{T_{\text{ref}}} + w_2 \cdot \text{RMS}\!\left(\frac{d\kappa}{ds}\right) + w_3 \cdot \text{Jitter}_{\text{lat}} + w_4 \cdot \text{MarginPenalty} + w_5 \cdot \text{BoundaryPenalty} \right)\right) & \text{otherwise} \end{cases}$$

Provide two built-in YAML/JSON presets in `EvalConfig`:
* `autocross_lap1`: High weights on `MarginPenalty`, `Jitter`, and `BoundaryPenalty` ($\alpha = 5.0, \beta = 1.0$).
* `trackdrive_lap2`: High weights on $T_{\text{lap}}$, $\text{RMS}(d\kappa/ds)$, and `BoundaryPenalty` ($\alpha = 5.0, \beta = 1.5$).

---

## 8. Outputs & Reporting
1. **JSON Report (`report.json`):** Full structured dump of `passed`, `score`, each hard gate's pass/fail status + worst violation index, and all soft metrics.
2. **CLI Summary:** Clean terminal table highlighting failed gates in red and key metrics ($T_{\text{lap}}$, max $|\kappa|$, $\text{P95}(e^+)$, $\text{RMS}(dw/ds)$, final score).
3. **Diagnostic Plot (`--plot out.png`, optional):** 2-panel Matplotlib figure:
   * Top-down track view showing cones, planned path, reconstructed implicit corridor ($\mathbf{p}_L, \mathbf{p}_R$), and markers on any hard-gate violations.
   * Subplots vs. arc length $s$ for $\kappa(s)$, $v(s)$, and $w_{\text{left}}(s), w_{\text{right}}(s)$ vs. $w^*(s)$.

---

## 9. Required Unit Tests (`pytest`)
Claude must implement synthetic test fixtures verifying:
1. **Clean Oval / Closed Loop:** Passes all gates, verifies two-pass velocity profiler seam continuity.
2. **Tight Hairpin ($R = 4.5\text{ m}$):** Triggers **Normal Folding** gate if $w_{\text{inner}}$ is too large, and **Max Curvature** gate if $R < R_{\min}$.
3. **Cone Intrusion:** Shifting a single cone $0.25\text{ m}$ inside the claimed corridor fails the **Zero Cone Intrusion** gate and increases $\text{P95}(e^+)$.
4. **Seam Glitch:** Introducing a $0.2\text{ rad}$ heading jump at `points[-1] -> points[0]` fails the **Closed-Loop Seam** gate.
5. **Temporal Jitter:** Shifting $P^{(t)}$ laterally by $0.3\text{ m}$ relative to $P^{(t-1)}$ produces `jitter_lat_mean` $\approx 0.3\text{ m}$.