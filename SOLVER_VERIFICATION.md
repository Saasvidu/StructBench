# Candidate Solver Verification Test-Suite Specification

> **TEMPORARY PER-PR VERIFICATION DOCUMENT — NOT FOR MERGE**
>
> This file lives at the repository root strictly for pull-request review during candidate solver evaluation, carrying the same temporary non-codebase status as `review-only/` (see `review-only/README.md`). **Remove or archive this file before merging into `main`.**
>
> **Governance boundaries (ADR-0079):**
> - This document is **not** a permanent Architecture Decision Record (ADR) and does **not** amend or supersede `docs/decisions/0079-how-a-further-solver-is-admitted.md`, `docs/decisions/0068-abaqus-second-solver.md`, or `docs/decisions/0066-reference-data-verification.md`.
> - This document does **not** specify a solver-agnostic execution pipeline or solver protocol abstraction (ADR-0068 clause 2 and ADR-0079 clauses 6–7 stand: neutral record types `Case`, `InputFacts`, and `RunEvidence` remain the whole interface, and pipeline stages after `check` remain restricted to `STAGE_SOLVERS = ("abaqus",)`).
> - This document does **not** select, endorse, or declare any candidate solver as "the second solver" (Abaqus is already admitted as the second solver under ADR-0068; any further solver enters as *experimental* and reaches *admitted* status solely through the maintainer-ratified conformance process in ADR-0079).
> - All normative test definitions, thresholds, and pass/fail gates in Sections 1–6 are **strictly solver-agnostic**. Concrete bugs and measurement traps observed during prior screening are quarantined in the non-normative [Appendix: Concrete Failure Modes That Motivated These Checks](#appendix-concrete-failure-modes-that-motivated-these-checks-non-normative).

---

## 1. Scope and Two-Gate Separation

Any candidate continuum structural-dynamics solver evaluated for potential entry under ADR-0079 MUST pass **two independent verification gates**. Passing either gate alone is necessary but never sufficient to establish fitness under the other.

### 1.1 Gate 1 — Elastic Impact Physics & Conservation Screening

A frictionless, linear-elastic axisymmetric rod bouncing off a rigid flat wall at $z = 0$:

| Parameter | Value (`g-mm-ms`) | SI Equivalent | Notes |
|---|---|---|---|
| Radius $R$ | $5.0\text{ mm}$ | $5.0\times 10^{-3}\text{ m}$ | Axisymmetric cylinder |
| Length $L$ | $20.0\text{ mm}$ | $2.0\times 10^{-2}\text{ m}$ | Aspect ratio $L/D = 2$ |
| Initial gap $g_0$ | $1.0\text{ mm}$ | $1.0\times 10^{-3}\text{ m}$ | Initial span $z \in [1.0,\, 21.0]\text{ mm}$ |
| Impact speed $v_0$ | $10.0\text{ mm/ms}$ | $10.0\text{ m/s}$ | $v_z(0) = -v_0$, $v_r(0) = 0$ |
| Young's modulus $E$ | $1000.0\text{ MPa}$ | $1.0\times 10^9\text{ Pa}$ | Isotropic linear elastic |
| Poisson's ratio $\nu$ | $0.3$ | $0.3$ | — |
| Density $\rho$ | $0.001\text{ g/mm}^3$ | $1000.0\text{ kg/m}^3$ | — |
| 1D bar wave speed $c_0 = \sqrt{E/\rho}$ | $1000.0\text{ mm/ms}$ | $1000.0\text{ m/s}$ | Dilatational $c_p \approx 1160.2\text{ mm/ms}$, shear $c_s \approx 620.2\text{ mm/ms}$ |
| Exact impact time $t_{\text{imp}} = g_0/v_0$ | $0.100\text{ ms}$ | $1.0\times 10^{-4}\text{ s}$ | End of free flight |
| 1D contact pulse $T_{\text{wave}} = 2L/c_0$ | $0.040\text{ ms}$ | $4.0\times 10^{-5}\text{ s}$ | 1D separation $t_{\text{sep}}^{\text{1D}} = 0.140\text{ ms}$ (dispersive 2D/3D $\approx 0.140\text{–}0.155\text{ ms}$) |
| Screening horizon $t_{\text{end}}$ | $0.800\text{ ms}$ | $8.0\times 10^{-4}\text{ s}$ | $\approx 16$ post-rebound wave transits |

Consistent `g-mm-ms` derived units: force $1\text{ g}\cdot\text{mm/ms}^2 = 1\text{ N}$, stress $1\text{ N/mm}^2 = 1\text{ MPa}$, energy $1\text{ N}\cdot\text{mm} = 1\text{ mJ}$, impulse/momentum $1\text{ g}\cdot\text{mm/ms} = 1\text{ N}\cdot\text{ms}$.

Exact analytic reference mass, initial kinetic energy $E_0 = \tfrac{1}{2}M v_0^2$, and initial axial momentum $P_z(0) = -M v_0$ by geometric sector convention:

| Sector convention | Exact mass $M$ | $M$ (`g`) | $E_0$ (`mJ`) | $P_z(0)$ (`N·ms`) |
|---|---|---|---|---|
| 2D axisymmetric, $1\text{ rad}$ sector | $\tfrac{1}{2}\rho R^2 L$ | $0.250000$ | $12.500000$ | $-2.500000$ |
| 2D axisymmetric, full $2\pi$ revolution | $\pi \rho R^2 L$ | $1.570796$ | $78.539816$ | $-15.707963$ |
| 3D single-element wedge, chord angle $\Delta\theta = 5^\circ$ | $\tfrac{1}{2}\rho R^2 L \sin(5^\circ)$ | $0.0217889$ | $1.089447$ | $-0.217889$ |
| 3D single-element wedge, chord angle $\Delta\theta = 2^\circ$ | $\tfrac{1}{2}\rho R^2 L \sin(2^\circ)$ | $0.00872487$ | $0.4362437$ | $-0.0872487$ |

Gate 1 isolates **energy conservation, impulse–momentum closure, clean elastic rebound, numerical damping, and zero-energy-mode (hourglass) pathology** with zero plastic dissipation to mask numerical energy loss.

### 1.2 Gate 2 — StructBench Canonical Admission Contract (Plastic Taylor Rod)

The canonical Taylor-rod impact case defined by `src/structbench/datagen/examples/abaqus_conformance/dataset.toml` and `problem.py`:

| Parameter | Value | Source on disk |
|---|---|---|
| Geometry | Axisymmetric rod, $L = 40.0\text{ mm}$, $D = 10.0\text{ mm}$ ($R = 5.0\text{ mm}$), frictionless rigid wall at impact face | `dataset.toml:30-31`, `problem.py:25-30` |
| Level-1 mesh (`refine = 1`) | $12 \times 96$ structured square quads ($1{,}152$ elements, $1{,}261$ nodes); pilot ladder `["1", "2", "4"]`, `symmetry = "axisymmetric"` | `problem.py:18, 23-30`, `dataset.toml:66-71` |
| Material (copper-like J2 linear hardening) | $E = 124{,}000\text{ MPa}$, $\nu = 0.34$, $\rho = 8.96\times 10^{-9}\text{ t/mm}^3$ ($8960\text{ kg/m}^3$), $\sigma_0 = 200\text{ MPa}$, $H = 500\text{ MPa}$ to $\bar{\varepsilon}_p = 10.0$ | `dataset.toml:27-33`, `problem.py:20, 43-44` |
| Velocity box & pilots | $v_0 \in [100,\, 200]\text{ m/s}$; pilot points $\{100,\, 150,\, 200\}\text{ m/s}$ (canonical single-case anchor: $150\text{ m/s}$) | `dataset.toml:39, 58-63` |
| Horizon & clock | $t_{\text{end}} = 0.40\text{ ms}$ ($4.0\times 10^{-4}\text{ s}$), $\Delta t_{\text{out}} = 0.001\text{ ms}$ ($1.0\times 10^{-6}\text{ s}$), $400$ intervals ($401$ stored frames), production `dt_scale = 0.5` | `dataset.toml:34-36` |
| Quantities of Interest (QoIs) | `final_length` (`m`, tol `0.01`), `face_radius` (`m`, tol `0.01`) | `dataset.toml:94-97`, `problem.py:93-103` |

Gate 2 checks conformance against StructBench's verified code contract: `src/structbench/verification/{criteria.py, quantities.py, measures/closure.py, measures/constitutive.py, measures/integrity.py, measures/run.py, measures/health.py}`, `src/structbench/datagen/{preflight.py, definition.py}`, `docs/datagen/solver-requirements.md`, and `docs/decisions/0079-how-a-further-solver-is-admitted.md`.

### 1.3 Why Gate 1 and Gate 2 Are Strictly Non-Substitutable

- **Passing Gate 1 does NOT prove Gate 2 fitness.** An elastic bounce run never exercises:
  1. Strict uniform field/history clock alignment (`sampling_clock_consistent = 0` within `_ALIGN = 1.0e-2` of the median stored interval, `src/structbench/verification/measures/closure.py:41, 59, 160-176`);
  2. Exact declared field completeness (`fields_match_declaration = 0`, `src/structbench/verification/measures/integrity.py:90-104`);
  3. Integration-point 2D axisymmetric tensor export — all four non-zero stress components ($\sigma_{rr}, \sigma_{zz}, \sigma_{\theta\theta}, \sigma_{rz}$) packed into 6-component Voigt with exact zeros on out-of-plane shear slots (`out_of_plane_shear_max <= 0.0`, `criteria.py:368-374`);
  4. Constitutive plasticity admissibility (`yield_saturation_min >= 0.5`, `state_variable_min >= 0.0`, `state_variable_decrease_max <= 0.0`, `plastic_dissipation_excess_max <= 1.0e-5`, `criteria.py:243-317`);
  5. Fail-closed reader semantics with zero silent default substitution and **no zero-filling of unprinted global channels** (`docs/datagen/solver-requirements.md`, `stored_globals_match_ledger <= 1.0e-5`);
  6. ADR-0079 reader-pair layout, fixture tests with licence text removed, and dependency-governance rules.

- **Passing StructBench's automated `verify` (`judge()`) does NOT prove Gate 1 physics fitness.** As verified directly in the current codebase:
  1. **Every energy-balance and hourglass criterion in `src/structbench/verification/criteria.py` is unratified (`ratified=False`)** — specifically `energy_gain_max`, `energy_loss_max`, `total_energy_change_final`, and all four `zero_energy_mode_*` rows (`criteria.py:160-182, 385-445`; ADR-0073 D9). Under `_judge_one` (`criteria.py:598-602`), unratified indicators return `not_assessable / no_ratified_criterion`, **never `FAIL`**. `energy_residual_final` has no criterion record at all.
  2. **`momentum_impulse_balance` is specified but unimplemented** (`Status.SPECIFIED`, `implemented=False` in `src/structbench/verification/quantities.py:652-658`), alongside `external_work_closure` (`quantities.py:645-651`), `contact_energy_ratio` / `contact_energy_negative_ratio` (`quantities.py:629-644`), and `internal_energy_closure` (`quantities.py:622-628`); `RunEvidence` carries no E7 reaction field yet (`src/structbench/core/evidence.py:521-522`).
  3. **`kinetic_energy_closure` is particle-only** and explicitly returns `AbsenceReason.UNSUPPORTED` whenever any part has discretisation in `{"solid", "shell", "beam"}` (`closure.py:42, 74-76`).
  4. **In `preflight.py`, `step_energy` checks `ENERGY_ROWS`** (`preflight.py:112-119`), but on meshed explicit runs only `plastic_dissipation_excess_max` and `stored_globals_match_ledger` can emit hard `FAIL` verdicts; a solver losing 8% of mechanical energy with zero plastic work and wrong wall impulse passes `step_energy` silently if `stored_globals_match_ledger` agrees with its own broken ledger.
  5. **`out_of_plane_shear_max` in `constitutive.py:187-195` currently reads `particle_field(case, "stress", ...)`** (`sph` block only), so Gate 2 must explicitly verify exact zero on `solid/stress[..., 4:6]` during contract testing rather than relying on `datacheck` alone.

---

## 2. Mandatory Pre-Flight Audits (Before Any Sweep Runs)

Every candidate solver MUST complete Audits 1–5 **before launching any parametric sweep**. Each audit produces a written, evidence-backed ruling citing the exact solver echo/output file or source line that established the fact (never from manual recall, mirroring `docs/datagen/solver-requirements.md`).

### Audit 1: Mass & Formulation Consistency

Verify that **one single, consistent mass discretization and sector weighting** governs all five subsystems:
1. Equations of motion (nodal lumped or consistent mass matrix $\mathbf{M}$);
2. Global and per-part kinetic energy ($KE = \tfrac{1}{2}\mathbf{v}^T \mathbf{M} \mathbf{v}$);
3. Global linear momentum ($\mathbf{P} = \sum_a m_a \mathbf{v}_a$);
4. Contact reaction force and impulse on rigid surfaces / contact interfaces;
5. Hourglass / stabilization force and work accounting.

**Required checks:**
- Nominal printed model mass $M_{\text{printed}}$ matches the exact analytic sector mass (Section 1.1) to within $\le 10^{-5}$ relative (for 2D axisymmetric or exact-chord 3D wedge).
- Unrequested added mass (`MASS ADDED` / mass-scaling delta) is **identically zero** ($0.0$) at $t = 0$ and throughout every non-mass-scaled run.
- Global `MASS` equals the sum of part `MASS` entries, and global `KE(t)` agrees with the sum of part `KE(t)` entries at every sampled instant (not merely at $t = 0$).
- In free flight ($t \in \text{FF}$), $KE(0) = \tfrac{1}{2}M_{\text{printed}} v_0^2$ and $P_z(0) = -M_{\text{printed}} v_0$ hold to storage precision, and post-rebound free-flight $P_z(t)$ has zero unphysical oscillation.

### Audit 2: Input Defaults, Hidden Damping & Knob Wiring

Verify what the solver *actually executes* from its resolved startup echo, never trusting raw input deck zeros:
1. **Zero-triggers-default traps:** Check every numeric control parameter — element formulation flag, quadratic/linear bulk viscosity ($q_a, q_b$), hourglass viscosity/stiffness ($h$), contact stiffness/damping — to confirm whether writing `0` disables the feature or silently injects a non-zero solver default. Record the explicit sentinel or small-positive override required to test near-zero values.
2. **Bulk / artificial viscosity energy bookkeeping:** Establish whether artificial/bulk viscosity dissipation is booked **inside** `IE` (internal energy) or in a separate viscous dissipation channel (`VD`). If booked inside `IE`, `KE + IE` **cannot** detect bulk-viscosity damping; Gate 1 must evaluate translational rebound KE and the post-rebound `IE` floor (see Track `A2`).
3. **Topology-safe option wiring:** Confirm that every element formulation flag, integration rule, kinematic frame option, and contact algorithm natively supports the chosen element topology (2D axisymmetric quads, or 3D prisms + hexahedra). Verify there are no silent downgrades, unsupported formulation indices, or out-of-bounds parameter table reads.
4. **Complete damping inventory:** Audit and log every active damping mechanism in the echo: Rayleigh mass/stiffness damping, global velocity damping, contact damping, hourglass viscous damping, and implicit time-integrator numerical dissipation (e.g., HHT-$\alpha$, Hilber–Hughes–Taylor, generalized-$\alpha$, Newmark $\beta/\gamma$).

### Audit 3: Contact-Signal Dimensionality & Sector Normalization

Before computing a single impulse or force integral:
1. **Physical dimension of reaction channel:** Verify from units, magnitude, and post-separation behaviour whether the solver's wall reaction output is:
   - **Instantaneous force** $F(t)$ (`[N]`), which drops to $0$ immediately upon separation ($t > t_{\text{sep}}$);
   - **Cumulative impulse** $J(t) = \int_0^t F(\tau)\,d\tau$ (`[N·ms]`), which rises monotonically during contact and holds a constant non-zero plateau for $t > t_{\text{sep}}$;
   - **Per-step / per-sample impulse** $\Delta J_k$ (`[N·ms]`), which resets between output writes.
2. **Sign convention:** Explicitly record whether positive wall reaction denotes force *of the wall on the rod* ($+z$, same sign as $+\Delta P_z$) or force *of the rod on the wall* ($-z$, opposite sign to $+\Delta P_z$).
3. **Sector normalization:** Verify that mass, kinetic energy, internal energy, momentum, external work, and wall reaction force/impulse all share the **identical** sector factor (`1 rad`, `2\pi`, or $\Delta\theta$ chord). Any factor discrepancy (e.g., planar unit thickness on contact vs `1 rad` on global `KE`) is a hard Audit 1 / Audit 3 finding.

### Audit 4: Symmetry & Contact Boundary-Condition Compatibility

1. **Axis constraint completeness:** In 2D axisymmetric models, all axis nodes ($r = 0$) MUST remain radially constrained ($u_r = 0$) along the entire rod length, **including the impact-face axis node** ($r = 0, z = z_{\text{face}}$). In 3D thin wedges, both symmetry planes ($\theta = 0$ and $\theta = \Delta\theta$) MUST enforce exact normal symmetry ($\mathbf{u}\cdot\hat{\mathbf{n}}_\theta = 0$), which automatically locks axis nodes ($r = 0$) to purely axial motion ($u_x = u_y = 0$).
2. **Orthogonality to contact:** Radial/in-plane symmetry constraints are orthogonal to the rigid wall's normal constraint ($z \ge 0$). Inspect solver startup and engine logs for kinematic-constraint conflict warnings between symmetry BCs and rigid-wall contact.
3. **Prohibition on axis release:** Never "clear" a kinematic-conflict warning by dropping the $r = 0$ radial constraint on the impact face. If a solver's rigid wall conflicts with an orthogonal BC on shared nodes, record the conflict verbatim, test whether the constraint actually drops one DOF, and escalate to an alternate contact formulation (`A5`) or 3D wedge (`Track B`).

### Audit 5: Reference-Parity Separation

Classify every tunable solver parameter into exactly one of two buckets **prior to running Gate 1**:

| Classification | Definition | Examples | Permitted in Gate 1 Production Pass? |
|---|---|---|---|
| **Production-Valid** | Physically defensible on large-deformation plastic impact (Gate 2 Taylor rod) and comparable to admitted reference defaults | Standard quadratic/linear bulk viscosity, validated hourglass control, kinematic or mesh-convergent penalty contact, CFL `dt_scale` $\in [0.5, 0.9]$, standard reduced or full integration supported on target topology | **Yes** (must pass `A1`/`A6` or `B1`/`B2` and transfer to `C1`/`C2`) |
| **Diagnostic-Only** | Altered solely to isolate an error mechanism on the elastic bounce test; unsafe, unstable, or invalid on high-speed plastic shock impact | Near-zero bulk viscosity ($q_a, q_b \to 0$), near-zero hourglass stabilization ($h \to 0$), single-purpose elastic-only switches, ultra-tiny non-production time steps | **No** (never allowed to claim a Gate 1 pass; used only in `A2`/`A3`/`A4` root-cause isolation) |

---

## 3. Solver-Agnostic 4-Track Test Suite

### 3.1 Common Mandatory Instrumentation (All Elastic Runs: Tracks A & B)

Every run in Tracks A and B MUST obey all five instrumentation invariants:
1. **Axis symmetry preserved at impact face:** $u_r = 0$ on all $r = 0$ nodes including the impact face (Audit 4).
2. **Extended horizon:** $t_{\text{end}} = 0.80\text{ ms}$ ($\approx 16$ post-rebound $T_{\text{wave}} = 0.040\text{ ms}$ wave transits) so free-flight leak slope is measured directly rather than extrapolated from a single frame.
3. **Fine history cadence:** $\Delta t_{\text{his}} \le 0.0005\text{ ms}$ ($\ge 80$ samples across the $0.040\text{ ms}$ contact pulse) for global ledger terms (`KE`, `IE`, `HG`, `CON`, `VD`, `W_ext`, `MASS`, `ADDED_MASS`), global momentum (`P_z`, `P_r`), and wall reaction channel(s).
4. **Cross-section axial velocity sensors:** Record nodal $v_z(r_i, z_m, t)$ at every radial node $r_0 = 0, \dots, r_{n_r} = R$ across at least **two** axial stations: the impact face ($z_1 = z_{\text{face}}$) and mid-rod ($z_2 = z_{\text{face}} + L/2$).
5. **Permanent artifact retention:** Archive all inputs, resolved echoes, stdout/stderr logs, time histories, and field exports under a persistent directory (Section 6.2). **Never run or store evidence exclusively under `/tmp`.**

---

### 3.2 Track 0 — Zero-Compute Signal & Ledger Re-Verification (`T0`)

**Purpose:** Eliminate measurement, typing, and baseline-interpretation bugs before burning any compute.

| ID | Check | Required Outputs |
|---|---|---|
| `T0` | Re-audit any existing baseline elastic/plastic history files on disk without launching new runs | 1. Signal type proof for wall reaction ($F(t)$ vs $J(t)$ vs $\Delta J_k$) + finite-difference $d(\text{signal})/dt$ plot/summary.<br>2. Mass/sector audit: `MASS`, `ADDED MASS`, part `MASS`, `KE(0)`, `P_z(0)`, and global vs part `KE(t)` residual.<br>3. Recomputed $\Delta P_z = \overline{P_z}_{\text{POST}} - P_z(0)$ with $P_z(0)$ taken **strictly from free flight `FF`**, never the first-contact sample.<br>4. Phase-split energy table (`FF`, `IMP`, `CON`, `POST`) separating named buckets (`IE`, `KE`, `HG`, `CON`, `VD`, `W_ext`) from unnamed remainder. |

---

### 3.3 Track A — Primary 2D Axisymmetric Elastic Screening Suite (`A1`–`A6`)

| ID | Test Name | Parity Class | Configuration Matrix | Primary Diagnostic Question |
|---|---|---|---|---|
| `A1` | **Mesh Convergence Ladder** | Production-Valid | `A1-1`: $4\times 16$<br>`A1-2`: $8\times 32$<br>`A1-3`: $16\times 64$<br>`A1-4`: $32\times 128$<br>Uniform square quads ($h_r = h_z = R/n_r$), production-valid defaults, kinematic rigid wall | Measure empirical convergence order $p$ of: (i) impact-step jump $\Delta E_{\text{imp}}/E_0$ (kinematic wall scales as $\mathcal{O}(h_z) = 1/(2n_z)$), (ii) hourglass fraction $HG/E_0$, (iii) post-rebound ripple, and (iv) post-rebound leak slope. Distinguishes mesh-convergent discretization error from non-convergent formulation bug. |
| `A2` | **Artificial / Bulk Viscosity Isolation** | **Diagnostic-Only** | `A2-1`: $4\times 16$, near-zero $q_a, q_b$ (verified via Audit 2 echo)<br>`A2-2`: $16\times 64$, near-zero $q_a, q_b$ | Quantify how much rebound loss is caused by bulk viscosity. **MUST be judged by translational kinetic energy $KE_{\text{trans}} = \overline{P_z}_{\text{POST}}^2 / (2M)$ and post-rebound `IE` floor**, NEVER by $KE + IE$ alone (which hides bulk-viscosity heating inside `IE`). Flag any shock-ringing or high-frequency velocity blow-up. |
| `A3` | **Hourglass / Stabilization & Formulation Sweep** | Mixed (default/valid = Production; near-zero $h$ = **Diagnostic-Only**) | `A3-1`: reduced $h$ (e.g. $0.5\times$ default) on $4\times 16$ & $16\times 64$<br>`A3-2`: near-zero $h$ on $4\times 16$ & $16\times 64$ (**Diagnostic-Only**)<br>`A3-3`: alternate kinematic frame / validated full-integration 2D axisymmetric element (ONLY if Audit 2 proves native topology support) | Isolate hourglass dissipation vs zero-energy-mode contamination. **Mandatory anti-gaming gate:** evaluate cross-section checkerboard metric $C_{\text{cb}}$ (Section 4.3, `#5b`) on every `A3` run so low $h$ cannot fake an energy pass by hiding spurious mode velocity inside `KE`. |
| `A4` | **Time-Step / CFL Scale Sensitivity** | Production-Valid (`0.5, 0.9`); Diagnostic (`0.25`) | `A4-1`: CFL scale `0.9` on $4\times 16$<br>`A4-2`: CFL scale `0.5` on $4\times 16$<br>`A4-3`: CFL scale `0.25` on $4\times 16$<br>(Repeat `0.5` vs `0.9` on $16\times 64$ if sensitivity $> 0.2\%$) | Separate temporal integration error (leapfrog phase error, algorithmic damping, or step-size instability) from spatial and contact errors. |
| `A5` | **Alternate Contact Formulation** | Production-Valid (subject to `C2` mesh-convergence check) | `A5-1`: Kinematic rigid wall (baseline)<br>`A5-2`: Penalty rigid wall (if available)<br>`A5-3`: Penalty deformable-to-rigid surface-to-surface contact against a fixed rigid plate (on $4\times 16$ and $16\times 64$) | Verify: (i) whether contact elastic/penalty/dissipated energy is explicitly logged in the energy ledger, (ii) whether kinematic $\mathcal{O}(h_z)$ impact-step energy removal disappears, (iii) whether wall impulse closes against $-\Delta P_z$ to $< 1.0\%$, and (iv) whether contact penetration stays bounded ($< 5\%$ of element thickness). |
| `A6` | **Combined Production-Valid 2D Confirmation** | **Production-Valid Only** | `A6-1`: $16\times 64$ with final production-valid settings<br>`A6-2`: $32\times 128$ (run only if `A6-1` is within $2\times$ of any threshold) | Final Gate 1 verdict for the 2D axisymmetric path using **zero** diagnostic-only settings. Every knob must be directly transferable to the Gate 2 plastic Taylor rod. |

---

### 3.4 Track B — 3D Thin Axisymmetric Wedge Control Suite (`B1`–`B2`)

**Purpose:** Provide an independent, native-3D axisymmetric control whenever a solver's 2D axisymmetric code path exhibits mass/sector inconsistency, hourglass/leak defects, unsupported full integration, or incomplete 2D stress-tensor export.

**Geometry & Boundary-Condition Requirements:**
- Single-element-thick 3D sector spanning $\theta \in [0, \Delta\theta]$:
  - **Fast screening:** $\Delta\theta = 5^\circ$ (chord mass factor $\sin(5^\circ)/(5^\circ\text{ rad}) = 0.99873$, $0.127\%$ geometry error; $2.5\times$ larger circumferential CFL step than $2^\circ$).
  - **Tight confirmation:** $\Delta\theta = 2^\circ$ (chord mass factor $\sin(2^\circ)/(2^\circ\text{ rad}) = 0.99980$, $0.020\%$ geometry error).
- Radial/axial meshes: `4x16x1` (coarse) and `8x32x1` (medium), escalating to `16x64x1` only if needed.
- Topology: 6-node triangular prisms (wedges) along the centerline ring ($r = 0$) and 8-node hexahedra radially outward.
- **Mandatory Track B pre-checks (Audit 1 & Audit 2):**
  1. Confirm the chosen 3D solid element formulation natively supports **both** 6-node prisms and 8-node hexahedra with zero silent formulation downgrades or degenerate-hex instability.
  2. Enforce exact planar symmetry BCs ($\mathbf{u}\cdot\hat{\mathbf{n}}_\theta = 0$) on both faces $\theta = 0$ and $\theta = \Delta\theta$, locking $r = 0$ axis nodes to $u_x = u_y = 0$ all the way to the impact face.
  3. Confirm one unified 3D mass matrix across dynamics, `KE`, `P_z`, and wall contact, with printed mass matching $M_{\text{chord}} = \tfrac{1}{2}\rho R^2 L \sin(\Delta\theta)$ to $\le 10^{-5}$ relative.

| ID | Test Name | Configuration Matrix | Primary Diagnostic Question |
|---|---|---|---|
| `B1` | **3D Wedge + Kinematic Rigid Wall** | `B1-1`: $5^\circ$, `4x16x1`<br>`B1-2`: $5^\circ$, `8x32x1`<br>`B1-3`: $2^\circ$, `8x32x1` confirmation | Determine whether 2D axisymmetric defects vanish in the solver's native 3D formulation; verify $\mathcal{O}(h_z)$ impact-step convergence, zero post-rebound momentum oscillation, zero free-flight leak, and $< 1\%$ impulse–momentum closure. |
| `B2` | **3D Wedge + Penalty Surface-to-Surface Contact** | `B2-1`: $5^\circ$, `4x16x1` vs fixed rigid plate<br>`B2-2`: $5^\circ$, `8x32x1` vs fixed rigid plate<br>`B2-3`: $2^\circ$, `8x32x1` confirmation | Verify logged contact energy (`CON`), elimination of kinematic impact-step loss, clean separation ($F(t) = 0$ for $t > t_{\text{sep}}$), and $< 1\%$ impulse–momentum closure. |

---

### 3.5 Track C — StructBench Canonical Contract & Plastic Taylor-Rod Gate (`C1`–`C3`)

| ID | Test Name | Configuration | Mandatory Verification Checklist |
|---|---|---|---|
| `C1` | **Canonical Level-1 Plastic Contract Export** | Canonical Taylor rod (`12x96`, $L = 40\text{ mm}$, $D = 10\text{ mm}$, copper-like J2 linear hardening, $v_0 = 150\text{ m/s}$ mid-pilot; plus $100, 200\text{ m/s}$ pilots for full box coverage), $t_{\text{end}} = 0.40\text{ ms}$, $\Delta t_{\text{out}} = 0.001\text{ ms}$ ($401$ frames), `dt_scale = 0.5`, production-valid settings from Gate 1 | Must satisfy **every** ratified StructBench criterion and contract requirement listed in Section 3.5.1 below, plus pass the ADR-0079 reader-dependency and fixture audit. |
| `C2` | **Temporal & Spatial Convergence** | `C2-1`: Time-step halving (`dt_scale` halved from production value, e.g. $0.5 \to 0.25$, mirroring `pilot.increment_factors = [0.5]` in `dataset.toml:80`)<br>`C2-2`: Spatial refinement to Level 2 (`24x192`, nested in `12x96`; plus Level 4 `48x384` on `fine_cases` for 3-level Richardson extrapolation per `preflight.py:569-660`) | Verify QoIs (`final_length`, `face_radius`) change by $< 1.0\%$ (`[qoi].tolerance = [0.01, 0.01]`, `dataset.toml:97`) under time-step halving and meet $1.0\%$ extrapolated spatial error. Also track diagnostic convergence of `max_plastic_strain` (region-averaged near impact face per `abaqus-lessons.md:94-96`) and wall reaction peak/impulse (exposes mesh-sensitive penalty contact per `abaqus-conformance.md:214-216`). |
| `C3` | **Optional 3D Thin-Wedge Plastic Parity** | $2^\circ$ thin wedge, `12x96x1` (Level 1) + `24x192x1` (Level 2) on canonical copper Taylor rod | Required **whenever Track B resolves 2D formulation or 2D tensor-export defects** (e.g., broken 2D mass weighting or missing hoop stress $\sigma_{\theta\theta}$). Must verify exact parity with 2D QoIs, clean integration-point stress projection into cylindrical $(r, z, \theta)$ components without averaging artifacts, and explicit handling of StructBench's 2D canonical `Case` layout (`docs/DATA_GENERATION.md:156-157`). |

#### 3.5.1 Detailed `C1` StructBench Contract Verification Checklist

Every item below maps to a verified StructBench requirement on disk:

1. **Run & Solver Health (`measures/run.py`, `measures/health.py`, `criteria.py`):**
   - `terminated_normally >= 1.0` (`criteria.py:198-208`)
   - `solver_error_count == 0` (`criteria.py:209`)
   - `reached_end_time >= 1.0 - 1.0e-6` (`criteria.py:327-334`)
   - `solver_identity_complete == 0` (`criteria.py:210-214`; or any unprinted E2 item explicitly documented as an accepted gap per `abaqus-lessons.md:127-131` and `dataset.toml:77`)
   - `solver_warning_count` logged and every warning explained; zero unexplained kinematic-condition or distortion warnings.
2. **Time Axis & Sampling Clock (`measures/integrity.py`, `measures/closure.py`, `criteria.py`):**
   - `nonfinite_count == 0` across all stored arrays (`criteria.py:220`)
   - `time_axis_monotone == 0` (strictly increasing, `criteria.py:221`; strictly uniform grid per ADR-0012 / ADR-0073 D13)
   - `sampling_clock_consistent == 0` (`criteria.py:222-226`): every on-grid stored frame has a matching ledger sample within `_ALIGN = 1.0e-2` of the median stored interval (`closure.py:41, 59, 160-176`) — i.e., within $10^{-5}\text{ ms}$ on a $0.001\text{ ms}$ output clock.
3. **Field Completeness & Tensor Export (`measures/integrity.py`, `core/io/abaqus.py`, `criteria.py`):**
   - `fields_match_declaration == 0` (`criteria.py:231-234`): exact set equality between stored fields and `[declaration].fields` (`dataset.toml:16-24`).
   - Nodal fields: `node/displacement`, `node/velocity`, `node/acceleration` in strict SI (`m`, `m/s`, `m/s^2`, float32).
   - Integration-point element fields (NOT nodal-averaged, E8 in `solver-requirements.md:56`):
     - `solid/stress`: 6-component Voigt `(T, E, 6)` in Pa carrying **all four axisymmetric stress components** ($\sigma_{rr}, \sigma_{zz}, \sigma_{\theta\theta}, \sigma_{rz}$ — specifically verifying non-zero hoop stress $\sigma_{\theta\theta}$ in slot 2).
     - `out_of_plane_shear_max == 0.0` (`criteria.py:368-374`): exact zeros in out-of-plane shear Voigt slots `[..., 4:6]` (checked directly on `solid/stress[..., 4:6]` since `constitutive.py:187-195` currently inspects `sph` only).
     - `solid/effective_plastic_strain`: `(T, E)` dimensionless at integration points.
   - Wall reaction global: rigid-wall resultant force history (`global/reaction_force_*`, SI `[N]`) sampled on the same uniform clock, dropping below $10^{-3}$ of peak after separation (`temporal.py:89-97`).
4. **Ledger Consistency & No Silent Zero-Filling (`measures/closure.py`, `solver-requirements.md`, `criteria.py`):**
   - `stored_globals_match_ledger <= 1.0e-5` (`criteria.py:342-352`, `closure.py:110-158`) across `kinetic_energy`, `internal_energy`, and `total_energy`.
   - Solver energy ledger identity closes to `IDENTITY_TOLERANCE = 1e-5` (`preflight.py:124`) with all active terms accounted for and no unmapped non-zero extra terms.
   - **No silent zero-filling (`solver-requirements.md:27-35, 67-68`):** Any global channel or ledger term the solver does not actually compute/print MUST be omitted (yielding honest `source_missing` or omitted from `[declaration].fields` if inapplicable), **never** synthesized as an array of zeros to pass `fields_match_declaration`.
5. **Constitutive Plasticity & Energy Account (`measures/constitutive.py`, `measures/integrity.py`, `criteria.py`):**
   - `state_variable_min >= 0.0` (`criteria.py:248-257`)
   - `state_variable_decrease_max <= 0.0` (`criteria.py:243-247`)
   - `yield_saturation_min >= 0.5` (`criteria.py:291-305`, `constitutive.py:129-146`)
   - `yield_ratio_max` reported and close to $1.0$ (no gross return-mapping or unit-conversion overshoot)
   - `plastic_dissipation_excess_max <= 1.0e-5` (`criteria.py:309-317`, `integrity.py:358-385`): plastic work never exceeds internal energy.
   - `elements_without_input_part == 0`, `declared_traits_match_input == 0`, `yield_table_monotone == 0`, `units_anchors_consistent == 0` (`criteria.py:227-290`).
6. **ADR-0079 Reader & Dependency Audit (`docs/decisions/0079-how-a-further-solver-is-admitted.md`):**
   - Confirm exact raw output format can be read into `Case`, `InputFacts`, `RunEvidence` via plain functions in `core/io/<solver>.py` and `core/io/<solver>_run.py` without importing the solver (`ADR-0079` clause 5).
   - If the solver writes a proprietary binary database readable only by its own interpreter, confirm a clean neutral intermediate exporter under `structbench.datagen.<solver>` (ADR-0068 clauses 5–6).
   - Audit every third-party Python package required by the reader: under ADR-0079 clause 5 and `CONTRIBUTING.md`, **any new runtime dependency requires its own ADR before merge**.
   - Confirm licence/host/path text scrubbing is deterministic and testable on fixture files (`CONTRIBUTING.md`, `solver-requirements.md:116-119`).

---

## 4. Canonical Phase Windows, Observables, and Anti-Gaming Rules

### 4.1 Phase Window Definitions (Gate 1 Elastic Bounce)

Let $T_{\text{wave}} = 2L / c_0 = 0.040\text{ ms}$ be the analytical 1D round-trip wave transit time, $t_{\text{end}} = 0.800\text{ ms}$, and $\Delta t_{\text{his}} \le 0.0005\text{ ms}$. Every elastic run is partitioned into four disjoint physical phases:

| Phase | Symbol | Exact Time Definition | Physical Role |
|---|---|---|---|
| **Free Flight** | `FF` | $t \in [0,\; 0.095\text{ ms}]$ | Pre-impact rigid translation ($0.005\text{ ms}$ guard before $t_{\text{imp}} = 0.100\text{ ms}$). Establishes ground-truth $E_0 = KE_{\text{FF}}$, $P_z(0) = P_{z,\text{FF}}$, and free-flight drift baseline. |
| **First Contact** | `IMP` | Single bracket $[t_{\text{imp}}^-,\; t_{\text{imp}}^+]$ spanning the first sample where contact activates ($|F_{\text{wall}}| > 0$ or $|J_{\text{wall}}| > 0$ or $|W_{\text{ext}}| > 0$ or $z_{\min} \le 0$) | Isolates discrete first-impact velocity projection / penalty engagement jump separately from wave propagation. |
| **Contact Pulse** | `CON` | $t \in [t_{\text{imp}}^-,\; t_{\text{sep}}]$, where $t_{\text{sep}}$ is the last sample with $|F_{\text{wall}}(t)| > 10^{-3}\max|F_{\text{wall}}|$ (using $F_{\text{wall}} = dJ_{\text{wall}}/dt$ for cumulative impulse) while impact-face nodes transition to $v_z > 0, z > 0$ | Compression and unloading wave transit; total momentum transfer $\Delta P_z$ and wall impulse $J_{\text{wall}}$ occur solely within `CON`. |
| **Post-Rebound Free Vibration** | `POST` | $t \in [t_{\text{sep}},\; 0.800\text{ ms}]$, partitioned into $K$ whole wave-transit windows $W_k = [t_{\text{sep}} + k T_{\text{wave}},\; t_{\text{sep}} + (k+1) T_{\text{wave}}]$ for $k = 0, 1, \dots, K-1$ ($K \approx 15\text{–}16$) | Rod flies freely in $+z$ with zero external force. Window-averaging over integer multiples of $T_{\text{wave}}$ cancels elastic $KE \leftrightarrow IE$ oscillation and half-step explicit staggering jitter, isolating true secular energy leak. |

### 4.2 Conserved Mechanical Energy Convention

Define the **physical conserved mechanical energy** $E_{\text{cons}}(t)$ **strictly excluding zero-energy-mode (hourglass) energy**:

$$E_{\text{cons}}(t) = KE(t) + IE_{\text{phys}}(t) + E_{\text{con,el}}(t)$$

where:
- $IE_{\text{phys}}(t) = IE(t)$ if hourglass energy $HG(t)$ is reported as a separate addend outside $IE$, **or** $IE_{\text{phys}}(t) = IE(t) - HG(t)$ if the solver's $IE$ contains $HG$ internally (identical to the normalization in `src/structbench/verification/measures/run.py:167-169`);
- $E_{\text{con,el}}(t)$ is reversible elastic contact penalty energy (zero outside `CON` after clean separation).

Because $HG(t)$ is excluded from $E_{\text{cons}}(t)$, **all hourglass energy automatically counts as unaccounted energy loss**.

### 4.3 Gate 1 Observables, Exact Formulas, and Thresholds

Let $\overline{X}_{W_k} = \frac{1}{|W_k|}\int_{W_k} X(t)\,dt$ denote the trapezoidal time average over wave transit $W_k$, $\overline{X}_{\text{POST}} = \frac{1}{K}\sum_{k=0}^{K-1}\overline{X}_{W_k}$ the multi-transit post-rebound mean, and $t_k = t_{\text{sep}} + (k + \tfrac{1}{2})T_{\text{wave}}$ the midpoint of $W_k$.

| # | Observable | Exact Formula | Gate 1 Pass Threshold | Failure Meaning |
|---|---|---|---|---|
| **1a** | Free-flight energy drift | $\displaystyle \max_{t \in \text{FF}} \frac{|E_{\text{cons}}(t) - E_0|}{E_0}$ | $< 0.01\%$ | Broken free-flight integrator, mass drift, or spurious initial stress/damping |
| **1b** | Free-flight momentum drift | $\displaystyle \max_{t \in \text{FF}} \frac{|P_z(t) - P_z(0)|}{|P_z(0)|}$ | $< 0.01\%$ | Spurious external force, mass inconsistency, or wrong rigid-body motion |
| **2** | Impact-step work discrepancy | $\displaystyle \frac{\big[(IE_{\text{phys}} + KE)_{t_{\text{imp}}^+} - (IE_{\text{phys}} + KE)_{t_{\text{imp}}^-}\big] - \Delta W_{\text{ext,imp}}}{E_0}$ | Kinematic wall: $|\cdot| < 0.5\%$ (and total step jump converges as $\mathcal{O}(h_z)$ on `A1`);<br>Penalty contact: $|\cdot| < 0.2\%$ | Unaccounted energy destroyed or created on the first contact step |
| **3** | Separation-transit unaccounted energy error | $\displaystyle \varepsilon_{E,0} = \frac{|\overline{E_{\text{cons}}}_{W_0} - E_0|}{E_0}$<br>*(Also log work-adjusted $|\overline{E_{\text{cons}}}_{W_0} - (E_0 + W_{\text{ext}}(t_{\text{sep}}))|/E_0$)* | $< 1.0\%$ (production-valid confirmation mesh) | Energy lost during contact pulse (hourglass, unlogged contact loss, or formulation defect) |
| **4a** | Post-rebound transit-averaged mean error | $\displaystyle \varepsilon_{E,\text{POST}} = \frac{|\overline{E_{\text{cons}}}_{\text{POST}} - E_0|}{E_0}$ | $< 1.0\%$ | Sustained mechanical energy deficit or artificial creation |
| **4b** | Post-rebound energy oscillation ripple | $\displaystyle \varepsilon_{\text{rip}} = \frac{\max_{t \in \text{POST}} \tilde{E}_{\text{cons}}(t) - \min_{t \in \text{POST}} \tilde{E}_{\text{cons}}(t)}{E_0}$<br>where $\tilde{E}_{\text{cons}}(t) = E_{\text{cons}}(t) - \hat{E}_{\text{lin}}(t)$ is linearly detrended over `POST` | $< 0.5\%$ | Mismatched mass/stiffness weighting between `KE` and `IE`, or severe staggered-step instability |
| **4c** | Post-rebound free-flight leak slope | $\displaystyle s_{\text{leak}} = \left|\frac{d}{dt}\left(\frac{\overline{E_{\text{cons}}}_{W_k}}{E_0}\right)\right|_{\text{OLS over } k=0\dots K-1}$ | $< 0.5\%/\text{ms}$ | Ongoing numerical dissipation or artificial energy growth in unconstrained elastic vibration |
| **5a** | Hourglass energy fraction | $\displaystyle \max_{t \in [0, t_{\text{end}}]} \frac{HG(t)}{E_0}$ | $< 1.0\%$ | Excessive zero-energy-mode work |
| **5b** | Cross-section velocity checkerboard metric | At each station $z_m \in \{z_{\text{face}}, z_{\text{mid}}\}$ across radial nodes $i = 0 \dots n_r$:<br>$\displaystyle C_{\text{cb}}(z_m, t) = \frac{1}{4 v_0}\max_{1 \le i \le n_r - 1}\big|v_z(r_{i-1}) - 2 v_z(r_i) + v_z(r_{i+1})\big|$ | $\mathrm{RMS}_{t \in \text{POST}}\, C_{\text{cb}}(z_m, t) < 0.05$ **and** $\max_{t \in \text{POST}} C_{\text{cb}}(z_m, t) < 0.15$ (no growing divergence vs baseline) | Zero-energy checkerboard modes hiding spurious kinetic energy inside `KE` |
| **6a** | Rebound restitution & translational KE | $\displaystyle \mathrm{COR} = \frac{-\overline{P_z}_{\text{POST}}}{P_z(0)}$, $\quad KE_{\text{trans}} = \frac{\overline{P_z}_{\text{POST}}^2}{2 M}$ | Clean rebound ($t_{\text{sep}} \in [0.135,\, 0.165]\text{ ms}$); $\mathrm{COR} \ge 0.90$ (converging with mesh); $KE_{\text{trans}}/E_0$ consistent with 2D/3D dispersion | Excessive bulk-viscosity damping or inelastic contact sticking |
| **6b** | Post-rebound `IE` floor & momentum constancy | $\displaystyle f_{\text{IE,floor}} = \min_{t \in \text{POST}} \frac{IE_{\text{phys}}(t)}{E_0}$;<br>$\displaystyle \varepsilon_{P,\text{POST}} = \max_{t \in \text{POST}} \frac{|P_z(t) - \overline{P_z}_{\text{POST}}|}{|P_z(0)|}$ | $f_{\text{IE,floor}} < 2.0\%$ (and shrinks under `A2`);<br>$\varepsilon_{P,\text{POST}} < 0.05\%$ | $f_{\text{IE,floor}}$ catches irreversible viscous heating hidden inside `IE`; $\varepsilon_{P,\text{POST}}$ catches non-conserving free-flight momentum |
| **7a** | Impulse–momentum balance | With $\Delta P_z = \overline{P_z}_{\text{POST}} - P_z(0)$ ($P_z(0)$ from `FF`) and wall-on-rod impulse $J_{\text{wall}} = -J_{\text{rod}\leftarrow\text{wall}}$ (sign-aligned per Audit 3):<br>$\displaystyle \varepsilon_J = \frac{|J_{\text{wall}} + \Delta P_z|}{|\Delta P_z|}$<br>• If cumulative impulse: $J_{\text{wall}} = J(t_{\text{end}})$<br>• If instantaneous force: $J_{\text{wall}} = \int_{t_{\text{imp}}^-}^{t_{\text{sep}}} F_{\text{wall}}(t)\,dt$ | $< 1.0\%$ | Wrong reaction sector/mass scaling, missing contact impulse, or dropped force samples |
| **7b** | Post-separation force zeroing | $\displaystyle \max_{t > t_{\text{sep}} + 2\Delta t_{\text{his}}} \frac{|F_{\text{wall}}(t)|}{\max_{\tau \in \text{CON}} |F_{\text{wall}}(\tau)|}$<br>*(using $F_{\text{wall}} = dJ_{\text{wall}}/dt$ if cumulative)* | $< 10^{-3}$ | Stuck contact state, phantom post-separation force, or misidentified signal type |

---

### 4.4 Anti-Gaming Checklist: False-Pass Traps & False-Fail Traps

Reviewers MUST explicitly check off every trap below before signing off on any Gate 1 or Gate 2 verdict.

#### False-Pass Traps (Results That Look Green But Are Invalid)

1. **Single-frame $t = 0.40\text{ ms}$ sampling:** Judging energy at one endpoint frame can land near the crest of a large post-rebound energy oscillation and completely miss a multi-percent secular free-flight leak. *Countermeasure:* Extended $t_{\text{end}} = 0.80\text{ ms}$, transit-averaged $\overline{E_{\text{cons}}}_{W_k}$, detrended ripple $\varepsilon_{\text{rip}}$, and OLS leak slope $s_{\text{leak}}$.
2. **Bulk viscosity hidden inside `IE`:** Many explicit solvers integrate bulk-viscosity stresses directly into element internal energy `IE`. Then `KE + IE` looks conserved even while artificial viscosity damps rebound speed and leaves permanent non-recoverable heat in `IE`. *Countermeasure:* Judge `A2` and rebound quality by translational kinetic energy $KE_{\text{trans}} = \overline{P_z}_{\text{POST}}^2 / (2M)$, `COR`, and post-rebound `IE` floor $f_{\text{IE,floor}}$.
3. **Zero-energy checkerboard modes hidden inside `KE`:** Lowering hourglass control ($h \to 0$) shrinks the printed `HG` bucket toward zero while allowing alternating-sign mesh hourglass velocities to store kinetic energy inside `KE`, faking energy conservation on a corrupt velocity field. *Countermeasure:* Mandatory cross-section velocity checkerboard check $C_{\text{cb}}$ (`#5b`) on every `A3` run, and prohibition on diagnostic-only low-$h$ settings in `A6`.
4. **Assuming StructBench `verify` checks energy or momentum conservation:** In StructBench today, every energy-balance and hourglass criterion has `ratified=False` (`criteria.py:181, 385-445`) and `momentum_impulse_balance` is `Status.SPECIFIED` (`quantities.py:652-658`). A clean `verify` exit code proves Gate 2 schema/constitutive hygiene, **not** Gate 1 conservation.
5. **Passing Gate 1 with diagnostic-only knobs:** Using $q_a = q_b = 0$, $h = 0$, or elastic-only parameters that diverge or invert elements on the plastic Taylor rod. *Countermeasure:* Audit 5 parity classification; `A6` and `B1`/`B2` production runs use only parameters proven stable on `C1`/`C2`.
6. **Silent zero-filling of unprinted globals:** Synthesizing zeros for an energy channel the solver never computed or printed to satisfy `fields_match_declaration`. *Countermeasure:* Strict enforcement of `solver-requirements.md` fail-closed rules and `stored_globals_match_ledger <= 1e-5`.

#### False-Fail Traps (Correct Solvers Wrongly Rejected by Analysis Bugs)

1. **Double-integrating cumulative impulse as instantaneous force:** Integrating a solver's cumulative impulse curve $J(t)$ over the $0.040\text{ ms}$ contact window yields $\int J\,dt \approx \mathcal{O}(0.04\,J)$ (off by $\sim 50\text{–}100\times$) and makes the constant post-separation plateau look like a "frozen non-zero force." *Countermeasure:* Audit 3 signal-type verification + Track `T0` $d(\text{signal})/dt$ check before computing $\varepsilon_J$.
2. **Reading $P_z(0)$ from the first-contact frame:** Taking momentum at the first frame where wall contact is already active understates $|\Delta P_z|$ by several percent and corrupts $\varepsilon_J$. *Countermeasure:* Always extract $P_z(0)$ and $E_0$ strictly from pre-impact free flight `FF` ($t \in [0, 0.095\text{ ms}]$).
3. **Mixing sector normalizations across channels:** Comparing a $1\text{ rad}$ momentum against a $2\pi$ or $\Delta\theta$-wedge force/energy creates exact constant-factor discrepancies ($2\pi$, $2.5\times$, $\sin\Delta\theta/\Delta\theta$). *Countermeasure:* Audit 1 and Audit 3 sector verification against Section 1.1 analytic table.
4. **Penalizing a coarse-mesh kinematic rigid wall for its analytical $\mathcal{O}(h_z)$ step jump:** Instantaneous kinematic velocity projection on the impact-face nodal row removes $\approx E_0 / (2 n_z)$ ($\approx 3.1\%$ at $n_z = 16$, shrinking to $0.78\%$ at $n_z = 64$). Rejecting a solver solely on coarse `4x16` kinematic impact loss without running `A1` mesh refinement or `A5`/`B2` penalty contact causes a false fail.
5. **Releasing the $r = 0$ axis BC at the impact face to clear a conflict warning:** Dropping $u_r = 0$ at $(r=0, z=z_{\text{face}})$ silences a warning at the cost of radial blow-up or non-physical axis drift. *Countermeasure:* Audit 4 mandates keeping $u_r = 0$ everywhere on $r = 0$.

---

## 5. Decision Matrix, 7-Unit Fast Path, and Stop Rules

### 5.1 Gate 1 × Gate 2 Decision Matrix

| Gate 1 (2D Axisymmetric) | Gate 1 (3D Thin Wedge) | Gate 2 (StructBench Contract `C1`–`C2` / `C3`) | Verdict | Required Action |
|---|---|---|---|---|
| **PASS** (`A6` meets all Table 4.3 thresholds with production-valid settings) | Not required (optional cross-check) | **PASS** (all ratified criteria, `1%` `C2` convergence, ADR-0079 reader audit clean) | **PASS (2D Axisymmetric)** | Eligible to prepare an ADR-0079 *experimental* PR (`core/io/<solver>*`, fixture tests, draft conformance page, example definition) and submit a private conformance run for maintainer admission. |
| **FAIL** (unresolvable 2D formulation, mass-sector, or leak defect) | **PASS** (`B1` or `B2` at $2^\circ$ meets all Table 4.3 thresholds with production-valid settings) | **PASS** on `C3` (3D wedge plastic parity + `1%` `C2` convergence + clean cylindrical tensor export + ADR-0079 reader audit) | **CONDITIONAL PASS (3D Wedge Path Only)** | Candidate viable **only** via the 3D thin-wedge formulation; 2D axisymmetric path explicitly rejected. Must document wedge-to-canonical-2D projection rules and verify `converge` / `convert` compatibility before ADR-0079 experimental PR. |
| **PASS** (2D or 3D wedge) | — | **FAIL** (missing hoop stress, broken clock alignment, plasticity violation, unapproved reader dependency, or $> 1\%$ `C2` non-convergence) | **HOLD / CONTRACT FAIL** | Physics passes, but solver cannot enter StructBench until the export, reader, or deck contract defect is resolved and `C1`–`C2` re-verified. |
| **FAIL** | **FAIL** (both `B1` and `B2` fail Table 4.3 thresholds with production-valid settings) | Any | **FAIL (Reject Candidate)** | Do not advance candidate to ADR-0079 experimental PR. Archive evidence and pivot to alternative candidate. |

### 5.2 7-Unit Fast Path (Minimal Compute Before Exhaustive Sweeps)

Execute these **7 work units in strict order** before launching `A2`–`A6`, `B2`, or `C2`–`C3`:

| Unit | Test ID | Scope | Purpose |
|---|---|---|---|
| **1** | `T0` + Audits 1–5 | Zero-compute re-verification & startup echo audit | Eliminate signal-typing, sector, default-knob, and BC-conflict blind spots before running compute. |
| **2** | `A1-1` | 2D axisymmetric elastic, $4\times 16$, $t_{\text{end}} = 0.80\text{ ms}$, $\Delta t_{\text{his}} \le 0.0005\text{ ms}$ | Baseline instrumentation check; measure `FF` drift, `IMP` jump, `POST` ripple/leak, $C_{\text{cb}}$, and $\varepsilon_J$. |
| **3** | `A1-2` | 2D axisymmetric elastic, $8\times 32$ | First mesh-convergence check (verify whether errors shrink at $\mathcal{O}(h)$ or stay flat). |
| **4** | `A1-3` | 2D axisymmetric elastic, $16\times 64$ | Production-density elastic check (kinematic $\mathcal{O}(h_z)$ step loss should drop below $1\%$). |
| **5** | `B1-1` | 3D thin wedge ($5^\circ$), `4x16x1`, kinematic rigid wall | Fast 3D control separating 2D-axisymmetric bugs from core solver/contact bugs. |
| **6** | `B1-2` | 3D thin wedge ($5^\circ$), `8x32x1`, kinematic rigid wall | Confirm 3D wedge mesh convergence and impulse–momentum closure. |
| **7** | `C1` | Level-1 (`12x96`) plastic copper Taylor rod (`150 m/s`, `401` frames) | Early contract gate: verify all 4 stress components (including $\sigma_{\theta\theta}$), `PEEQ`, clock alignment, ledger closure, and reader/dependency feasibility before investing in large sweeps. |

### 5.3 Hard Stop / Abort Rules

Stop immediately and branch — do **not** run exhaustive sweeps (`A2`–`A6`, `B2`, `C2`–`C3`) — if any stop trigger fires:

1. **Audit 1 Fatal Mismatch:** Printed mass disagrees with analytic sector mass, unrequested `ADDED MASS > 0` appears at $t = 0$, or post-rebound free-flight $P_z(t)$ oscillates with $\varepsilon_{P,\text{POST}} > 0.5\%$ $\implies$ **abort 2D Track A** immediately and test `B1-1`/`B1-2` to determine if the defect is 2D-only or solver-wide.
2. **Non-Convergent 2D Error on `A1-1..A1-3`:** If $\varepsilon_{E,\text{POST}}$ fails to shrink with mesh refinement (or leak slope $s_{\text{leak}} > 1.0\%/\text{ms}$ persists at $16\times 64$) $\implies$ **abort `A1-4`**; run targeted `A2`/`A3`/`A5` only if needed to confirm mechanism, otherwise escalate directly to Track B (`B1-1`, `B1-2`, `B2`).
3. **Both 2D (`A1-3`) and 3D Wedge (`B1-2` & `B2-2`) Fail Table 4.3:** If neither path achieves $\varepsilon_{E,\text{POST}} < 1.0\%$, $s_{\text{leak}} < 0.5\%/\text{ms}$, and $\varepsilon_J < 1.0\%$ under production-valid settings $\implies$ **STOP and issue Gate 1 FAIL** (do not spend compute on `C2` convergence ladders).
4. **Hard Contract Blocker on `C1`:** If the solver cannot export integration-point hoop stress $\sigma_{\theta\theta}$ or equivalent plastic strain, cannot align field and ledger outputs to `_ALIGN = 1.0e-2`, violates `plastic_dissipation_excess_max <= 1e-5` across all production-valid contact/time-step options, or requires an unapprovable proprietary reader dependency $\implies$ **STOP and issue Gate 2 HOLD/FAIL** until the contract blocker has a verified technical resolution.

---

## 6. Artifact Storage Layout and Canonical Logging Schema

### 6.1 Permanent Storage Rule

- **Never store verification inputs, logs, or histories solely in `/tmp`.** Every run listed in the master CSV MUST point to a persistent relative or archive path that survives reboots and can be independently re-scored by a reviewer.
- Strip or redact any licence/host/seat headers before placing any solver text file inside a tracked PR review folder (`CONTRIBUTING.md`, `docs/datagen/abaqus-conformance.md`).

### 6.2 Standard Directory Layout

```text
scratch/solver-eval/<candidate>/<YYYY-MM-DD>/
  AUDIT.md                      # Written Audits 1-5 rulings with exact echo citations
  runs.csv                      # Master run ledger (schema in Section 6.3)
  <run_id>/                     # e.g., A1-1_2d_4x16_kin, B1-2_3d5deg_8x32x1_kin, C1_copper_12x96
    input/                      # Exact resolved solver input deck(s)
    logs/                       # Solver startup echo + engine stdout/stderr
    history/                    # Fine-cadence global ledger, momentum, wall reaction, node sensors
    fields/                     # Full field exports / neutral intermediate (C1-C3, optional A/B)
    summary.json                # Machine-readable parsed observables & pass/fail flags
```

*(Note: `scratch/` is gitignored in StructBench. Only curated, licence-scrubbed evidence files needed for PR review are copied into a temporary PR-only review folder and deleted before merge.)*

### 6.3 Canonical Master CSV Schema (`runs.csv`)

Every executed run (Tracks `T0`, `A`, `B`, `C`) appends one row with the following standardized columns (leave inapplicable cells blank rather than fabricating zeros):

| Column Group | Required Columns |
|---|---|
| **Identity & Provenance** | `run_id`, `track`, `case_type` (`elastic`/`plastic`), `solver`, `solver_version`, `parity_class` (`production`/`diagnostic`), `artifact_path`, `logs_on_disk` (`yes`/`no`) |
| **Geometry, Mesh & Knobs** | `dim_formulation` (`2d_axi`/`3d_wedge_5deg`/`3d_wedge_2deg`), `mesh` (`nr x nz [x nt]`), `element_type`, `integration_rule`, `contact_type`, `dt_scale`, `qa_effective`, `qb_effective`, `hg_coeff_effective`, `other_damping`, `t_end_ms`, `dt_his_ms` |
| **Audit 1 & 3 Integrity** | `sector_convention`, `mass_analytic_g`, `mass_printed_g`, `added_mass_max_g`, `reaction_signal_type` (`force`/`cum_impulse`/`step_impulse`), `solver_error_count`, `solver_warning_count`, `kinematic_conflict_warnings` |
| **Phase-Split Energy (`Gate 1`)** | `e0_ff`, `ff_energy_drift_pct`, `imp_step_work_disc_pct`, `wext_sep_over_e0_pct`, `sep_transit_err_pct`, `post_mean_err_pct`, `post_ripple_pct`, `post_leak_slope_pct_per_ms`, `hg_max_over_e0_pct`, `ie_floor_post_pct`, `contact_energy_end_over_e0_pct` |
| **Kinematics & Anti-Gaming (`Gate 1`)** | `rebound` (`yes`/`no`), `t_sep_ms`, `pz_ff`, `pz_post_mean`, `ff_momentum_drift_pct`, `post_momentum_osc_pct`, `cor`, `ke_trans_over_e0_pct`, `j_wall_signed`, `delta_pz`, `impulse_err_pct`, `post_sep_force_ratio_max`, `checkerboard_rms`, `checkerboard_max` |
| **Contract & QoIs (`Gate 2`)** | `terminated_normally`, `clock_aligned_frames_missing`, `fields_match_decl_diff`, `hoop_stress_present` (`yes`/`no`), `out_of_plane_shear_max`, `yield_saturation_min`, `plastic_diss_excess_max`, `stored_globals_gap_max`, `final_length_mm`, `face_radius_mm`, `max_peeq` |
| **Verdicts** | `gate1_pass` (`pass`/`fail`/`na`), `gate2_pass` (`pass`/`fail`/`na`), `notes` |

---

## Appendix: Concrete Failure Modes That Motivated These Checks (Non-Normative)

*This appendix is **non-normative**. It records verified defects and measurement traps observed on disk during prior StructBench solver work and candidate screening solely to illustrate why Sections 2–5 exist. Nothing below endorses, rejects, or declares any candidate solver.*

1. **Silent `0`-triggers-default input substitution (motivated Audit 2):**
   In `review-only/elastic-rod/ROD_0000.rad:29-32`, the input deck specifies `Isolid = 0`, `q_a = 0`, `q_b = 0`, and `h = 0`. The resolved startup echo (`review-only/elastic-rod/ROD_0000.out:186, 196-202`) reveals the solver silently substituted `SOLID FORMULATION FLAG = 2`, quadratic bulk viscosity `QA = 1.1`, linear bulk viscosity `QB = 0.05`, and `HOURGLASS VISCOSITY = 0.1`. Reading only the input deck would falsely conclude bulk viscosity and hourglass damping were off.

2. **Unsupported element flag causing massive energy blow-up (motivated Audit 2 & `A3`):**
   In `opencourant-master-runs.csv` (row `fullint`), setting `element = 17` (`Isolid = 17`) on the 2D axisymmetric elastic rod produced `ke_end = 11.70156`, `ie_end = 8.868580` against `ke_start = 12.5` — a `+57.5%` energy creation failure — confirming that full-integration formulation flags must be verified against the exact element topology before testing.

3. **Mass/sector discrepancy, spurious initial `ADDED MASS`, and oscillating free-flight momentum (motivated Audit 1 & `#6b`):**
   In `review-only/elastic-rod/RODT01.csv`, `MASS = 0.250 g` matches the 1 rad axisymmetric rod, yet `ADDED MASS = 0.150 g` (`PERCENTAGE ADDED MASS = 60.0%`) appears from $t = 0$ despite zero mass scaling requested (`ROD_0000.out:304` prints `TOTAL ADDED MASS = 0.0`). In the same file, post-rebound global `Z-MOMENTUM` oscillates between `2.1167` and `2.1637` during unconstrained free flight (`RODT01.csv:72-201`), global `KINETIC ENERGY` differs from part `rod KE` (`10.54465` vs `10.41812` at $t = 0.1582\text{ ms}$), and the unnamed total-energy column oscillates above $E_0 = 12.5$ (`12.60164` at $t = 0.1601\text{ ms}$) while `ROD_0001.out:183` reports `-6.8%` energy error at $t \approx 0.39\text{ ms}$.

4. **Cumulative wall impulse misread as instantaneous force + post-contact $P_z(0)$ error (motivated Audit 3, Track `T0`, and False-Fail Traps 1–2):**
   In `review-only/elastic-rod/RODT01.csv:52-72`, the rigid-wall channel `FNZ` (`wall push`) rises monotonically during contact ($t = 0.1004\text{–}0.1406\text{ ms}$) and remains fixed at `-1.866561` after separation (`t > 0.1406 ms`). Integrating that cumulative signal over the $0.040\text{ ms}$ contact window produced `force_integral_contact = -0.042298` in `opencourant-master-runs.csv` (and was described in `opencourant-gate-log.md:7` as a force that "froze near -1.87 after the rod had left"). Furthermore, `opencourant-master-runs.csv` recorded `momentum_start_contact = -2.390247` from the first-contact sample ($t = 0.100444\text{ ms}$) rather than the free-flight momentum `-2.500000` ($t \le 0.0985\text{ ms}$).

5. **Kinematic BC vs rigid-wall warning and axis-node release hazard (motivated Audit 4):**
   In `review-only/elastic-rod/ROD_0000.out:520-531`, constraining the centerline and slice plane on nodes shared with `/RWALL/PLANE` raised `WARNING ID : 312` (`5 INCOMPATIBLE KINEMATIC CONDITIONS IN MODEL`). Removing impact-face nodes from the BC groups (`opencourant-gate-log.md:8`, `Run B`) cleared Warning 312 while leaving the ~7% energy deficit and wall-impulse gap unchanged — demonstrating that BC-conflict cleanup cannot substitute for physics diagnostics and must never release $r = 0$ radial symmetry at the impact face.

6. **Ephemeral `/tmp` run storage and missing logs on disk (motivated Section 6.1):**
   Multiple screening rows in `opencourant-master-runs.csv` (`fullint`, `paral`, `refine8`) point to `/tmp/structbench-second-solver/...`, and both rows in `calculix-runs.csv` record `logs_on_disk = no`, preventing independent post-hoc re-verification of phase-split energy or impulse–momentum closure.

7. **3D thin-wedge chord-mass precision (motivated Track B geometry table):**
   In `calculix-runs.csv`, the $2^\circ$ single-element-thick axisymmetric wedge (`4x16`) reported `printed_mass_g = 8.724874e-3`, matching the exact polygonal chord formula $\tfrac{1}{2}\rho R^2 L \sin(2^\circ) = 8.724874\times 10^{-3}\text{ g}$ to 7 significant digits (vs arc mass $8.726646\times 10^{-3}\text{ g}$), confirming why Track B specifies exact chord mass $M_{\text{chord}}(\Delta\theta)$ for Audit 1 and momentum/energy normalization.

8. **Silent energy creation and unrequested ledger terms in the admitted reference solver (motivated Section 1.3 & Gate 2 `C1`/`C2`):**
   As documented in `docs/datagen/abaqus-conformance.md:150-173, 197-223`, `docs/datagen/abaqus-lessons.md:84-90, 170-186`, and `docs/decisions/0066-reference-data-verification.md:915-955`:
   - Kinematic contact against an analytical rigid wall silently created up to ~10% of initial kinetic energy within a single output interval with **zero solver warnings or errors**, while `ALLPD` rose above `ALLIE`; because energy indicators are `ratified=False`, StructBench's verifier passed the run until `plastic_dissipation_excess_max <= 1.0e-5` was added as a definitional requirement.
   - Switching to penalty contact fixed the energy account on one mesh but caused `19–30%` wall-force non-convergence across $h \to h/2$ (because penalty stiffness scaled with element size), whereas halving `dt_scale` (`0.5`) with kinematic contact eliminated the energy creation cleanly — directly motivating Track `C2`'s joint time-step-halving and mesh-refinement gate.
   - Omitting `ALLPW` from `*Energy Output` left a `5e-4` to `1.2e-3` ledger-identity residual even under kinematic contact; requesting every energy output once established the closing identity to `6.6e-8` (float32 storage).
