English | [Español](solvers-dae.es.md)

# gtopt-dynamics DAE core: formulation and the two integrators

This document describes the formulation, the use of gtopt's sparse LU
and the two integrators. Solver A is BDF, with the trapezoidal rule as
a reference mode. Solver B is Chebyshev collocation. The validation
results are in `docs/dae-validation.md`.

## 1. Formulation

The system is a semi-explicit index-1 DAE, written in residual form
with a diagonal mass matrix:

    F(t, z, z') = M z' + φ(t, z) = 0,      M = diag(m_i).

- **Differential** (m_i > 0): δ (m = 1, with δ' = ω_b Δω), Δω (m = 2H),
  machine fluxes and EMFs (m = T'd0, T''d0, …) and control states
  (m = T).
- **Algebraic** (m_i = 0): bus voltages Vr, Vi, governor Pm and the PSS
  output.

The network enters as a current-injection block Y·V − I(z) = 0. The
stator equations are solved explicitly in (Id, Iq), so the machine adds
no algebraic unknowns. The reference frame is synchronous at nominal
frequency; the COI is pending.

The Newton Jacobian is J = ∂φ/∂z + α·M. Each model provides its
analytic blocks ∂φ/∂z through a `JacobianSink`. The pattern is fixed:
each model emits the same (row, column) sequence on every call and it
is recorded only once. All blocks are checked against central
differences (`test_jacobian.cpp`, including a synthetic case that
carries all the models at once). This way they are available for
small-signal analysis (F4).

### Use of the gtopt LU

- `DaeProblem::finalize` builds the pattern with `RawPatternBuilder`.
  It delivers the `Pattern` in CSC and the scatter map `slot`;
  assembling is adding into `values[slot[k]]` without lookups.
- `sparse_lu::analyze` creates the `Symbolic` **once** per pattern.
  `Numeric::refactor` is called on each update of J, reusing the pivot
  sequence; `factor` is only used if the refactor fails.
- The backend is gtopt's **builtin** LU on all systems; KLU, Eigen and
  SuperLU only run if requested (`--lu`, `DaeOptions::linear_solver`;
  `auto` = builtin). There is no automatic fallback: a rejected pivot
  ends the run with an error that names `--lu`.
- The builtin uses **static pivoting**: pivot k is column k in the
  given order. To make this safe:
  - the **imaginary** current-balance row of a bus is paired with Vr
    and the **real** one with Vi, so that the diagonal is
    (B_kk, −B_kk) and not (G_kk ≈ 0, …);
  - the device unknowns go first, and the buses after them in
    minimum-degree order;
  - if KLU was requested and it rejects the re-initialization matrix
    (its block triangular form is fixed in `analyze`), that single
    matrix is factorized with the builtin.
- The algebraic re-initialization uses the same pattern, with the
  differential rows replaced by the identity.
- The Chebyshev windows are solved decoupled with the real Schur form
  of D (§ solver B): blocks of BDF size in the order of the problem.
  The (optional) coupled window is ordered by unknown with the nodes
  reversed, because in node order the diagonal D_jj vanishes at the
  central node for every even N.

## 2. Events

The scheduled events are:

- bus fault: shunt admittance, bolted by default (1e6 p.u.);
- fault clearing;
- opening or closing of a line;
- admittance step.

The limiters are hybrid. There is an IEEE 421.5 anti-windup
(`NonWindup`) and an output saturation (`OutputClamp`). Their mode
changes are detected with root functions g(t, z).

After each accepted step or window:

1. Sign changes of g are searched for and the root is located with
   Illinois on the integrator's **dense output**:
   - BDF: the Lagrange polynomial through the last k + 1 points;
   - trapezoidal: cubic Hermite;
   - Chebyshev: the Chebyshev series evaluated with Clenshaw.
2. The state is interpolated at the root and the mode change is
   applied; a state that ends up outside its limit is projected onto
   the limit.
3. `reinit_algebraic` solves the algebraic unknowns with the
   differential ones frozen and recomputes z'. The modes are
   re-evaluated and the solve is repeated if any of them changes.
4. The integrator restarts from the consistent point:
   - BDF: order 1 and a virtual point z0 − h·z'0;
   - trapezoidal: two implicit Euler steps;
   - Chebyshev: direct start of the polynomial from the consistent
     point; the damping implicit Euler steps are optional
     (`cheb_post_event_be_steps`, 0 by default) because they limit the
     accuracy.

## 3. Solver A: variable-order, variable-step BDF (+ trapezoidal)

**Why.** It is the pattern of the open industrial simulators: Dynawo
and GridKit integrate the residual DAE with SUNDIALS IDA
(`docs/open-source-dae.md`). Three reasons:

- it is L-stable at orders 1–2 and A(α)-stable up to order 5, so it
  damps the stiff modes (T''d0 = 30 ms, TE = 0.1 s) and no small fixed
  step is needed;
- local error control and variable order adapt the step: small steps
  during the fault and long ones in the slow electromechanical
  oscillation;
- the dishonest Newton reuses the LU over many steps.

**Implementation** (`bdf_solver.cpp`, following Brenan, Campbell and
Petzold, *Numerical Solution of IVPs in DAEs*, SIAM 1996, and Hindmarsh
et al., *SUNDIALS*, ACM TOMS 31(3), 2005):

- **Variable coefficients.** z'_{n+1} = α z_{n+1} + β, with the exact
  Lagrange weights over the actual times of the history.
  α = Σ 1/(t_{n+1} − t_{n+1−j}). A step change does not require
  interpolating the history.
- **Predictor** with the polynomial through the last k + 1 points.
- **Local error.** LTE = c_k(t)·‖z_corr − z_pred‖, in the RMS norm
  weighted by 1/(rtol·|z| + atol). Only the differential variables
  enter, like IDA's `suppressalg`.
- **Order selection.** The error at k − 1 and k + 1 is estimated from
  divided differences of the history and the order that allows the
  longest step is chosen. The order only changes after k + 1 steps at
  the same order. The step ratio stays in [0.5, 2] and the reduction
  after a rejection in [0.2, 0.9].
- **Dishonest Newton:**
  - ∂φ/∂z is stored and recombined with the new α;
  - it is refactorized only if α/α_ref leaves [0.6, 1.67];
  - with an outdated α, the correction is scaled by 2/(1 + α/α_ref),
    as in IDA;
  - IDA's convergence criterion (rate ρ, tolerance 0.33, at most 4
    iterations);
  - if Newton fails with an old Jacobian, it is recomputed once before
    shrinking the step.

**Trapezoidal** (`trapezoidal_solver.cpp`). It is the baseline of
PowerFactory RMS, ANDES and implicit PSS/E:

- fixed step h, with z'_{n+1} = (2/h)(z_{n+1} − z_n) − z'_n in the
  differential rows;
- simultaneous Newton with a very dishonest Jacobian, kept between
  steps;
- at most 12 iterations are solved and the step is halved if Newton
  fails;
- two implicit Euler steps after each discontinuity damp the "ringing"
  of the algebraic variables, which the trapezoidal rule does not
  dissipate because it is not L-stable.

SUNDIALS IDA can be added as one more backend of `DaeSolverBackend`
(optional, BSD-3). It is not necessary: the in-house BDF avoids the
dependency and shares gtopt's LU.

## 4. Solver B: windowed Chebyshev collocation

**Literature review.** Full notes in
`~/data/fuentes/papers/power_system_dae/NOTES.md`.

- There is no published work on Chebyshev collocation in time for
  transient stability.
- The closest are the semi-analytical solutions of Kai Sun's group
  (Adomian, power series, differential transformation). They report
  speed-ups of about 10 times over the trapezoidal rule.
- In numerical mathematics, collocation at the
  Chebyshev–Gauss–Lobatto (CGL) nodes **is** an implicit Runge–Kutta
  method with Clenshaw–Curtis weights. Its properties:
  - it is A-stable and stiffly accurate (the final value satisfies
    g = 0), but **not** L-stable [Atallah & Bani Younes,
    arXiv:2211.14530; Vigo-Aguiar & Ramos 2007];
  - with N + 1 nodes, the order at the window end is N + 1 if N is odd
    and N + 2 if N is even;
  - inside a smooth window the accuracy is spectral.
- Chebyshev–Gauss–Radau is not A-stable for most N.
- For the series truncation criterion: Aurentz & Trefethen,
  *Chopping a Chebyshev series*, ACM TOMS 43(4), 2017.

**Method** (`chebyshev_solver.cpp`):

- **Polynomial per window.** In each window [t0, t0 + H], each unknown
  is a polynomial of degree N on the N + 1 CGL nodes (node 0 = the
  start, consistent). The N·n nodal unknowns Z_1..Z_N solve

      M·(2/H) Σ_k D_jk Z_k + φ(t_j, Z_j) = 0,   j = 1..N,

  with D the Trefethen differentiation matrix (*Spectral Methods in
  MATLAB*, 2000), with ascending nodes.
- **Newton over the whole window.** The matrix is
  I⊗J + (2/H)·D_sub⊗M.
  - In the simplified Newton, J is frozen at the start of the window
    (an exact Kronecker sum) and reused as long as H, N and J do not
    change.
  - If it does not converge, J is recomputed and then it switches to
    Newton with per-node Jacobians.
  - **Decoupled solve** (`cheb_linear = "schur"`, the default): with
    the real Schur form D_sub = Q T Qᵀ (Q orthogonal; the eigenvector
    basis has cond(V) ≈ 7e2 at N = 8 and 7e5 at N = 16), the matrix is
    transformed into I⊗J + (2/H)·T⊗M, quasi-upper-triangular by nodes.
    Each 1×1 block is J + (2/H)·t_kk·M, with the BDF pattern, and each
    complex pair a real 2n×2n system with the copies interleaved:
    ⌈N/2⌉ builtin LUs per window, analyzed once (`SymbolicCache`) and
    refactorized when H or J change. It is the idea of RADAU5 (Hairer
    and Wanner, §IV.8).
  - **Coupled window** (`cheb_linear = "coupled"`, and always in the
    Newton with per-node Jacobians): the pattern I⊗P(J) ∪ D_sub⊗P(M)
    is analyzed once per degree, in order by unknown with the nodes
    reversed (`cheb_coupled_node_major` restores the node order).
  - `cheb_h_freeze` (off): keep H if the proposed growth is in [1, X],
    to reuse the factorizations.
- **Error and adaptivity:**
  - the error is the tail |a_{N−1}| + |a_N| of the Chebyshev
    coefficients, in the weighted norm of the differential variables;
  - H follows the rule err ∝ H^{N+1};
  - N moves by 2 between the limits, according to the observed decay
    rate of the coefficients.
- **Dense output** with the Chebyshev series (Clenshaw). The same
  series locates the event roots.
- **Restart** directly from the consistent point. Since the method is
  not L-stable, damping implicit Euler steps can be requested
  (`cheb_post_event_be_steps`). They are off by default: in Kundur,
  two 1 ms steps set an error floor of 8.8e-4 rad.

**Cost compared with A.**

- Per window a system of N·n unknowns is solved, with fill-in of dense
  N×N blocks for each differential unknown.
- In exchange, a window of degree N advances an H equivalent to many
  BDF steps and the evaluations are per node (parallelizable).
- The measured comparison (Newton iterations, factorizations, windows,
  time) is in `docs/dae-validation.md`.

**Future work:**

- decoupling the system by the eigenvalues of D (RADAU5 / Butcher),
  which is safe only up to about 8–10 nodes because of the
  conditioning of the eigenvectors;
- spectral deferred corrections (SDC) as a high-order alternative with
  systems the size of one step.
