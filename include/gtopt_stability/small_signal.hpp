// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      small_signal.hpp
 * @brief     Small-signal (modal) analysis of the RMS DAE
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Linearisation.  The DAE is M z' + phi(t, z) = 0 (dae_problem.hpp), the
 * differential unknowns x (mass m_i > 0) and the algebraic ones y.  At an
 * operating point (t, z) its linearisation is
 *
 *     M_x Δx' = −(F_x Δx + F_y Δy),     0 = G_x Δx + G_y Δy,
 *
 * with [F_x F_y; G_x G_y] = dphi/dz (the analytic Jacobian the devices
 * assemble for the integrators, `DaeProblem::jacobian_phi`), so the state
 * matrix is
 *
 *     A = −M_x⁻¹ (F_x − F_y G_y⁻¹ G_x).
 *
 * The algebraic elimination reuses the consistent re-initialisation
 * matrix R = [I 0; G_x G_y] (`AssemblyMode::algebraic_reinit`, the matrix
 * every restart already factors with gtopt-lu in the problem's
 * order): R w = e_j gives w = [e_j; −G_y⁻¹ G_x e_j], and column j of A is
 * −M_x⁻¹ times the differential rows of dphi/dz · w.  One factorisation,
 * one solve per state; no new LU.
 *
 * Dense eigen-solve (small / medium systems): LAPACK dgeevx on A
 * (balanced), every eigenvalue with its right and left eigenvectors.
 *
 * Sparse shift-invert Arnoldi (large systems, e.g. the SEN): the pencil
 * (dphi/dz, M) is never reduced.  An eigenpair satisfies
 * (J + λ M) z = 0, so for a shift σ
 *
 *     (J + σ M)⁻¹ M z = θ z,      λ = σ − 1/θ,
 *
 * and the eigenvalues nearest σ dominate.  The operator is applied with
 * one complex solve of J + σ M, done in real arithmetic with gtopt's
 * gtopt-lu on the 2n×2n real form of the complex matrix: the real and
 * imaginary copies of each unknown interleaved (the problem's order, as
 * the Chebyshev Schur blocks, schur_window.hpp), every row multiplied by
 * the unit complex number that makes its diagonal real and positive
 * (J_ii + σ m_i is purely imaginary for an integrator state such as the
 * rotor angle at Re σ = 0, which a static real pivot cannot take), and
 * one or two steps of iterative refinement.  A static pivot that still
 * fails rotates that row by a further 90° and refactors.  The Krylov
 * subspace is restarted with Stewart's Krylov–Schur method (complex
 * Schur form of the small Rayleigh quotient, LAPACK zgees / ztrsen /
 * ztrevc).  Several shifts j·2π·f cover a frequency band.
 *
 * Left eigenvectors.  For a pencil eigenpair the left vector u (uᴴ(J +
 * λM) = 0) restricted to the states gives the left eigenvector of A,
 * w = M_x u_x.  Sparse path: two to three steps of inverse iteration
 * with Jᵀ + (λ̄ + δ) M (the transposed pattern, same gtopt-lu).
 *
 * Participation factors (Kundur 1994, §12.2.2): p_ki = v_ki ψ_ik with
 * ψ_i = wᴴ / (wᴴ v_i), so Σ_k p_ki = 1 (complex); the reported magnitude
 * is |p_ki| / max_k |p_ki|.  A mode is electromechanical when it
 * oscillates and the rotor angles and speeds dominate it: their summed
 * participation outweighs the rest (Σ_{δ,ω} |p| / Σ_other |p| > 1, the
 * electromechanical-mode ratio of PST / PSAT), or its largest single
 * participant is a rotor angle or speed (with AVRs and PSSs the flux and
 * controller states of a swing mode can together outweigh the rotor
 * ones: Kundur two-area, inter-area ratio 0.92).  Mode shapes: the
 * rotor-speed (and
 * angle) components of v_i, scaled to the largest one.
 */

#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

using Complex = std::complex<double>;

/// How the eigenvalues are computed (`--ss-method`).
enum class EigenMethod : std::uint8_t
{
  automatic,  ///< dense up to `dense_max_states` states, else arnoldi
  dense,  ///< the full state matrix, LAPACK dgeevx
  arnoldi,  ///< shift-invert Krylov–Schur on the sparse pencil
};

[[nodiscard]] std::optional<EigenMethod> parse_eigen_method(
    std::string_view s) noexcept;
[[nodiscard]] std::string_view eigen_method_name(EigenMethod m) noexcept;

struct SmallSignalOptions
{
  EigenMethod method {EigenMethod::automatic};
  /// `automatic`: dense up to this many states.
  int dense_max_states {1500};
  // ---- shift-invert Arnoldi -------------------------------------------
  /// Shift frequencies [Hz]: one Krylov–Schur run per shift
  /// σ = shift_real + j·2π·f.  The default, every 0.1 Hz over 0.1–2 Hz,
  /// found every mode with ζ < 0.1 of the SEN (119 machines, checked
  /// against the dense solve); a sparser grid (0.4 Hz) missed some.
  std::vector<double> shift_hz {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7,
                                0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4,
                                1.5, 1.6, 1.7, 1.8, 1.9, 2.0};
  /// Real part of every shift [1/s].
  double shift_real {0.0};
  /// Eigenvalues wanted per shift (the nearest ones).
  int modes_per_shift {12};
  /// Krylov subspace dimension (0: max(2·modes + 10, 30)).
  int krylov_dim {0};
  int max_restarts {200};
  /// Ritz residual tolerance, relative to |θ|.
  double tol {1e-10};
  /// Inverse-iteration steps of the sparse left eigenvectors.
  int left_iterations {3};
  /// "gtopt-lu" (the gtopt sparse LU library, the default; "" and "auto"
  /// are the same, "builtin" its legacy name) | "klu" | "eigen" |
  /// "superlu" (an explicit pivoting backend, never a fallback).
  std::string linear_solver {"gtopt-lu"};
  // ---- the modes reported (output and log) ----------------------------
  double f_min_hz {0.0};
  double f_max_hz {std::numeric_limits<double>::infinity()};
  /// Only modes with a damping ratio below this.
  double damping_max {std::numeric_limits<double>::infinity()};
  bool electromechanical_only {false};
  /// Participating states listed per mode (log, summary).
  int top_participants {5};
  /// `VarScaling::nominal` (CLI `--var-scaling`): the dense eigen-solve
  /// works on S⁻¹ A S, the states in z̃ = z/s (`DaeProblem::var_scale`).
  /// The eigenvalues and participation factors are invariant under the
  /// diagonal similarity; the eigenvectors are mapped back (v = S ṽ, w =
  /// S⁻¹ w̃), so mode shapes are reported in physical units.  The
  /// Arnoldi path works on the unscaled pencil whatever this says.
  VarScaling var_scaling {VarScaling::none};
};

/// What a state is (for the electromechanical classification and the
/// mode shapes).
enum class StateRole : std::uint8_t
{
  other,
  rotor_angle,
  rotor_speed,
};

struct StateInfo
{
  VarIdx var {};
  std::string name {};
  std::string device {};  ///< owning device name
  StateRole role {StateRole::other};
  double mass {1.0};
};

struct Mode
{
  Complex lambda {};
  double freq_hz {0.0};  ///< Im λ / 2π
  double damping {1.0};  ///< −Re λ / |λ| (0 for a `reference` mode)
  /// λ cannot be told from zero: the common angle of a system without
  /// infinite bus (a double zero without governors or damping), or a state
  /// with no restoring term.  It has no damping ratio and no stability
  /// meaning: listed last, never in a list by damping.
  bool reference {false};
  bool electromechanical {false};
  double em_ratio {0.0};  ///< Σ_{δ,ω} |p| / Σ_other |p|
  /// ||(J + λM) z|| relative (sparse) or ||A v − λ v|| / (||A|| ||v||).
  double residual {0.0};
  int shift {-1};  ///< Arnoldi: index of the shift that found it
  std::vector<Complex> right {};  ///< v (state order), unit 2-norm
  std::vector<Complex> left {};  ///< ψᴴ: ψ v = 1, i.e. Σ p = 1
  std::vector<Complex> participation {};  ///< p_k = v_k ψ_k
};

struct SmallSignalResult
{
  double t {0.0};
  EigenMethod method {EigenMethod::dense};
  int unknowns {0};
  std::vector<StateInfo> states {};
  /// Every computed mode with Im λ >= 0 (one of each conjugate pair),
  /// ascending damping ratio, the `reference` ones last.
  std::vector<Mode> modes {};
  /// Dense: the state matrix A (column-major, states × states).
  std::vector<double> a {};
  // costs
  double linearize_s {0.0};
  double eigen_s {0.0};
  long factorizations {0};
  long solves {0};
  int restarts {0};  ///< Arnoldi restarts over all shifts
  std::string linear_backend {};
  std::vector<std::string> notes {};
};

/// The state matrix at (t, z): A column-major, `states` its row /
/// column order (the differential unknowns that are not frozen).
struct StateMatrix
{
  std::vector<VarIdx> states {};
  std::vector<double> a {};
  long factorizations {0};
  long solves {0};
};

[[nodiscard]] std::expected<StateMatrix, std::string> state_matrix(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    std::string_view linear_solver = "gtopt-lu");

/// The states of @p problem (differential, not frozen) with their roles.
[[nodiscard]] std::vector<StateInfo> state_infos(const DaeProblem& problem);

/// Modal analysis at (t, z).
[[nodiscard]] std::expected<SmallSignalResult, std::string> small_signal(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    const SmallSignalOptions& opts = {});

class Simulation;
struct SimulationOptions;

/// Modal analysis of a built simulation at time @p t: t <= 0 is the
/// initial (steady-state) point; t > 0 integrates to t with @p run_opts
/// (its scheduled events included), projects the algebraic unknowns
/// onto phi_alg = 0 and linearises there (the devices keep the modes
/// they have at t).  The simulation must be fresh (`reset` after a run).
[[nodiscard]] std::expected<SmallSignalResult, std::string> small_signal_at(
    Simulation& sim,
    double t,
    const SimulationOptions& run_opts,
    const SmallSignalOptions& opts = {});

/// Indices into `r.modes` of the modes passing the selection of
/// @p opts (frequency band, damping threshold, electromechanical).
[[nodiscard]] std::vector<std::size_t> select_modes(
    const SmallSignalResult& r, const SmallSignalOptions& opts);

/// (state index, |p| / max |p|) of the @p k largest participations.
[[nodiscard]] std::vector<std::pair<std::size_t, double>> top_participants(
    const Mode& m, std::size_t k);

/// The complex solve of the shift-invert operator: (J + σ M) x = b, or
/// its transpose, in the LU order of the problem's pattern, with gtopt's
/// sparse LU on the interleaved real 2n×2n form (see the file comment).
class PencilSolver
{
public:
  /// @p jpattern: the n×n pattern of dphi/dz (`DaeProblem::pattern`).
  [[nodiscard]] std::expected<void, std::string> setup(
      const sparse_lu::Pattern& jpattern,
      bool transpose,
      std::string_view linear_solver,
      sparse_lu::SymbolicCache* cache = nullptr);
  /// Factor J + σ M (@p jvals: CSC values of the pattern; @p mass_lu: m
  /// by LU position).
  [[nodiscard]] std::expected<void, std::string> factor(
      std::span<const double> jvals,
      std::span<const double> mass_lu,
      Complex sigma);
  /// Solve in place (LU order).  Returns the relative residual after
  /// the refinement.
  [[nodiscard]] std::expected<double, std::string> solve(std::span<Complex> x);
  [[nodiscard]] long factorizations() const noexcept { return m_factors_; }
  [[nodiscard]] long solves() const noexcept { return m_solves_; }
  [[nodiscard]] int flips() const noexcept { return m_flip_count_; }

private:
  void apply(std::span<const Complex> x, std::span<Complex> y) const;

  std::size_t m_n_ {0};
  bool m_transpose_ {false};
  sparse_lu::Backend m_backend_ {sparse_lu::Backend::builtin};
  sparse_lu::Pattern m_base_ {};
  sparse_lu::Pattern m_pat2_ {};
  sparse_lu::SymbolicPtr m_symbolic_ {};
  std::optional<sparse_lu::Numeric> m_numeric_ {};
  /// per base CSC slot: the four slots of its 2×2 real block
  std::vector<Index> m_s00_ {}, m_s01_ {}, m_s10_ {}, m_s11_ {};
  std::vector<Index> m_diag_ {};  ///< base CSC slot of (p, p)
  std::vector<Complex> m_vals_ {};  ///< complex matrix by base slot
  std::vector<Complex> m_rot_ {};  ///< row rotation (matrix row order)
  std::vector<std::uint8_t> m_flip_ {};  ///< extra 90° per row
  std::vector<double> m_real_ {};
  std::vector<double> m_rhs_ {};
  std::vector<Complex> m_r_ {}, m_b_ {};
  long m_factors_ {0};
  long m_solves_ {0};
  int m_flip_count_ {0};
};

/// Write the selected modes: `<dir>/modes.<ext>` (one row per mode),
/// `<dir>/participation.<ext>` (mode, state, |p| normalised, Re/Im p)
/// and `<dir>/mode_shapes.<ext>` (mode, machine, rotor-speed and angle
/// components: magnitude scaled to the largest, angle [deg]), as CSV
/// (gtopt's CsvRows) or Parquet (gtopt's atomic writer, zstd).
[[nodiscard]] std::expected<void, std::string> write_small_signal(
    const SmallSignalResult& r,
    std::span<const std::size_t> selected,
    const std::filesystem::path& dir,
    bool parquet);

/// The summary table through spdlog (info): one line per selected mode
/// with its top participants.
void log_small_signal(const SmallSignalResult& r,
                      std::span<const std::size_t> selected,
                      int top_n);

}  // namespace gtopt::stab
