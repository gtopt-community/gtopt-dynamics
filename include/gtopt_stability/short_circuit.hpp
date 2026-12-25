// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      short_circuit.hpp
 * @brief     IEC 60909-0:2016 short-circuit currents and short-circuit
 *            ratios (SCR, WSCR, CSCR) of a stability network
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The method of the equivalent voltage source at the fault location
 * (IEC 60909-0:2016 §5): every machine is replaced by its corrected
 * subtransient impedance (K_G, K_S / K_SO, K_T), loads, line charging
 * and shunts are left out of the positive- and negative-sequence
 * systems, and the only driving voltage is c·U_n/√3 at the fault.  The
 * three sequence admittance matrices are built once on the case's
 * per-unit base and factored with gtopt's sparse LU (a complex system
 * as its real 2n form); one column of the impedance matrix per fault
 * location gives I''k, the partial currents of the machines (I_b) and
 * the coupling of the converter current sources.
 *
 * Converter-interfaced plants (`full_converter`) are current sources:
 *  - `IbrMode::iec60909_2016`: I_skPF = k·I_rG added by superposition,
 *    I''k = I''k,max + (1/|Z_ii|)·|Σ Z_ij·I_skPF,j| (IEC 60909-0:2016
 *    eq. 29, magnitudes added: the conservative sum of the standard);
 *  - `IbrMode::limited_injection`: a voltage-controlled reactive current
 *    I_q = min(k_dv·ΔU, k)·I_r, 90° behind the terminal voltage, the
 *    k-factor practice of the grid codes (VDE-AR-N 4120, IEEE 2800),
 *    solved by a fixed point with the network voltages;
 *  - `IbrMode::off`: no contribution.
 * Only the maximum case takes them (IEC 60909-0:2016 §4.3.2).
 *
 * The short-circuit ratios use the plain network (c = 1, no correction
 * factor, no converter contribution): SCR = S''k(POI)/P_r, WSCR (ERCOT)
 * = Σ S''k,i·P_i / (Σ P_i)², CSCR = S''k of the POIs tied together /
 * Σ P_i (NERC, the composite of the group's POIs: 1/(1ᵀ Z_G⁻¹ 1)).
 * ESCR uses the CIGRE convention:
 * ESCR = (S''k(POI) − Q_sh) / P_r, Q_sh the shunt / filter reactive
 * power at the POI at nominal voltage and P_r the nominal rating; the
 * AT IBR 2026 text S''k / (P_r + K) only with `EscrMode::at_ibr_2026`.
 * Next to it the CIGRE multi-infeed MIESCR (TB 364, WG B4.41, 2008) =
 * (S''k − Q_sh) / (P_r + Σ_j MIIF_ij·P_r,j), MIIF_ij = |Z_ij|/|Z_jj|.
 */

#pragma once

#include <complex>
#include <cstdint>
#include <expected>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/short_circuit_data.hpp>

namespace gtopt::stab
{

enum class FaultType : std::uint8_t
{
  three_phase = 0,  ///< "3ph"
  line_to_line,  ///< "2ph" (LL, isolated)
  line_to_ground,  ///< "1ph" (LG)
  line_to_line_to_ground,  ///< "2phg" (LLG)
};

enum class ScCase : std::uint8_t
{
  max = 0,
  min,
};

enum class KappaMethod : std::uint8_t
{
  b = 0,  ///< κ(R/X at the fault)·1.15 (IEC 60909-0 eq. 59)
  c,  ///< equivalent frequency f_c (IEC 60909-0 §8.1.3 c)
};

enum class IbrMode : std::uint8_t
{
  off = 0,
  iec60909_2016,
  limited_injection,
};

/// Definition of the effective short-circuit ratio of a converter POI.
enum class EscrMode : std::uint8_t
{
  /// CIGRE convention, the default:
  /// ESCR = (S''k − Q_sh) / P_r, Q_sh the shunt / filter reactive power
  /// at the POI at nominal voltage (capacitive > 0), P_r the NOMINAL
  /// rated power of the converters there (never the dispatched P).
  cigre = 0,
  /// AT IBR 2026 (CNE) Art. 4-8 text, only on explicit request:
  /// ESCR = S''k / (P_r + K), K the multi-infeed interaction factor.
  at_ibr_2026,
};

/// What a generator without short-circuit data becomes.
enum class MissingMachine : std::uint8_t
{
  /// synchronous, X''d = 0.2 on S_r = |S| of its point / 0.85 (warning)
  default_data = 0,
  skip,  ///< no source (warning)
  error,
};

[[nodiscard]] std::string_view fault_type_name(FaultType f) noexcept;
[[nodiscard]] std::optional<FaultType> parse_fault_type(
    std::string_view s) noexcept;
[[nodiscard]] std::optional<IbrMode> parse_ibr_mode(
    std::string_view s) noexcept;
[[nodiscard]] std::string_view ibr_mode_name(IbrMode m) noexcept;
[[nodiscard]] std::optional<EscrMode> parse_escr_mode(
    std::string_view s) noexcept;
[[nodiscard]] std::string_view escr_mode_name(EscrMode m) noexcept;

struct ScOptions
{
  ScCase sc_case {ScCase::max};
  KappaMethod kappa {KappaMethod::c};
  IbrMode ibr {IbrMode::iec60909_2016};
  /// fault duration T_k of I_th [s]
  double tk {1.0};
  /// minimum time delay t_min of I_b [s]
  double tmin {0.1};
  /// LV tolerance (6 or 10 %): c_max of U_n <= 1 kV is 1.05 or 1.10
  double lv_tol_pct {10.0};
  std::optional<double> c_max {};  ///< override of every bus's c_max
  std::optional<double> c_min {};  ///< override of every bus's c_min
  /// conductor end temperature θ_e of the minimum case [°C]
  double line_end_temp_c {80.0};
  /// zero-sequence line charging (isolated / resonance-earthed networks)
  bool zero_sequence_capacitance {false};
  /// fault impedance Z_F [Ω] (earth path: 3·Z_F of LG, Z_F of LLG)
  std::complex<double> z_fault_ohm {0.0, 0.0};
  MissingMachine missing {MissingMachine::default_data};
  /// limited injection: fixed-point tolerance [p.u.] and iterations
  double ibr_tol {1e-8};
  int ibr_max_iter {200};
  /// network frequency [Hz] (unset: the case's f_base)
  std::optional<double> f_hz {};
  /// the plain network of the SCR: c = 1, no K factor, no converter
  bool nominal {false};
  /// c of the SCR's S''k (with `nominal`)
  double scr_c {1.0};
  /// Extra shunts of the NEGATIVE-sequence system by bus (bus_array
  /// order; empty: none) [p.u.]: the constant-admittance loads the RMS
  /// engine adds for its unbalanced faults (IEC 60909 leaves loads out).
  std::vector<std::complex<double>> y2_shunt_by_bus {};
  /// Compliance limits of the SCR report: SCR >= 3 and ESCR >= 1.5 at
  /// the POI of a GFL IBR (AT IBR 2026, CNE, Art. 4-8); below them the
  /// report warns that the positive-sequence RMS model is not reliable
  /// and recommends an EMT study.  <= 0 disables the check.
  double scr_min {3.0};
  double escr_min {1.5};
  /// ESCR definition (default CIGRE; the AT IBR 2026 text only when
  /// asked for, `--escr-mode at_ibr_2026`)
  EscrMode escr_mode {EscrMode::cigre};
};

/// One fault at one bus.
struct ScBusResult
{
  Uid bus {unknown_uid};
  Name name {};
  FaultType fault {FaultType::three_phase};
  double un_kv {0.0};  ///< U_n of the bus [kV]
  double c {1.0};
  double ikss_ka {0.0};  ///< I''k [kA] (phase current; LLG: max phase)
  double ikss_pf_ka {0.0};  ///< converter part of I''k [kA]
  double ike_ka {0.0};  ///< earth current 3·I0 [kA] (LG, LLG)
  double ip_ka {0.0};  ///< peak i_p [kA]
  double ib_ka {0.0};  ///< symmetrical breaking I_b [kA] at t_min
  double ith_ka {0.0};  ///< thermal equivalent I_th [kA] for T_k
  double skss_mva {0.0};  ///< S''k = √3·U_n·I''k (LL: U_n·I''k/√3·...)
  double kappa {0.0};
  double rx {0.0};  ///< R/X of Z_k
  std::complex<double> z1_ohm {};  ///< Z(1) at the fault [Ω]
  std::complex<double> z2_ohm {};
  std::complex<double> z0_ohm {};  ///< ∞ (inf) without earth path
  int ibr_iterations {0};  ///< limited injection: fixed-point steps
};

/// The short-circuit ratio of one point of interconnection.
struct ScrPoi
{
  Uid bus {unknown_uid};
  Name name {};
  double un_kv {0.0};
  double s_sc_mva {0.0};  ///< S''k at the POI (plain network) [MVA]
  double p_mw {0.0};  ///< Σ P_r of the converters there [MW]
  double scr {0.0};
  /// IBR interaction factor K = Σ_j MIIF_ij·P_j over the other POIs
  /// [MW], MIIF_ij = |ΔU_i / ΔU_j| for a small reactive step at j =
  /// |Z_ij| / |Z_jj| (CIGRE TB 364 multi-infeed interaction factor; AT
  /// IBR 2026 Art. 4-8; P_j the rated power here); in the MIESCR, and
  /// in the ESCR only with `EscrMode::at_ibr_2026`
  double k_mw {0.0};
  /// Q_sh: net shunt susceptance of the POI's buses (`b_shunt`, the
  /// filters / capacitor banks) at nominal voltage [MVAr], capacitive > 0
  double q_shunt_mvar {0.0};
  /// cigre (default): (S''k − Q_sh) / P; at_ibr_2026: S''k / (P + K)
  double escr {0.0};
  /// CIGRE multi-infeed ESCR (TB 364, WG B4.41, 2008), reported next to
  /// the ESCR: (S''k − Q_sh) / (P + K), K = Σ_j MIIF_ij·P_j with
  /// MIIF_ij = ΔU_i/ΔU_j for a small reactive step at j = |Z_ij|/|Z_jj|.
  /// Not in `compliant`; a warning when it is below `escr_min` while
  /// the ESCR passes (the plain ESCR overstates the strength).
  double miescr {0.0};
  bool compliant {true};  ///< SCR >= scr_min and ESCR >= escr_min
  std::vector<Uid> machines {};
};

struct ScrGroupResult
{
  Uid uid {unknown_uid};
  Name name {};
  double p_mw {0.0};  ///< Σ P_r [MW]
  double wscr {0.0};  ///< ERCOT weighted SCR
  double cscr {0.0};  ///< composite SCR (POIs tied together)
  double cs_sc_mva {0.0};  ///< composite S''k [MVA]
  std::vector<Uid> pois {};
};

struct ScrReport
{
  EscrMode escr_mode {EscrMode::cigre};  ///< definition of `ScrPoi::escr`
  std::vector<ScrPoi> pois {};
  std::vector<ScrGroupResult> groups {};
  /// One line per POI below the compliance limits (EMT recommended).
  std::vector<std::string> warnings {};
};

/// Thevenin impedances of the three sequence networks at a fault point
/// [p.u. on s_base and the point's nominal voltage].  `earth` false: no
/// zero-sequence path there (Z0 infinite, `z0` meaningless).
struct SequenceImpedance
{
  std::complex<double> z1 {};
  std::complex<double> z2 {};
  std::complex<double> z0 {};
  bool earth {false};
  bool live {false};  ///< false: no source reaches the point
};

/// The shunt that a fault of type @p f with fault impedance @p zf
/// [p.u.] puts on the POSITIVE-sequence network at the point (the
/// classic sequence-network connection): 3ph Z_F, LL Z2 + Z_F, LG
/// Z2 + Z0 + 3·Z_F, LLG Z2 ∥ (Z0 + 3·Z_F).  Infinite (no fault) for an
/// LG without earth path; an LLG without earth path is an LL.  This is
/// what the RMS engine inserts at a bus (or line point) to simulate an
/// unbalanced fault on its positive-sequence network.
[[nodiscard]] std::complex<double> fault_shunt_impedance(
    FaultType f, const SequenceImpedance& z, std::complex<double> zf = {});

/// One entry of a sequence admittance matrix (node indices).
struct SequenceEntry
{
  int i {0};
  int j {0};
  std::complex<double> y {};
};

/// A sequence admittance matrix in the case's bus space: buses joined
/// by zero-impedance ties share a node (`node_of_bus`, bus_array order);
/// machines enter as shunts (their Z2, their earthed Z0).
struct SequenceMatrix
{
  int nodes {0};
  std::vector<int> node_of_bus {};
  std::vector<SequenceEntry> entries {};
};

/// The sequence networks of a case, factored, for one `ScOptions`.
/// Built with `ScOptions::nominal` (c = 1, no correction factor) it is
/// the plain physical sequence model the RMS engine reuses for
/// unbalanced faults (`build_sequence_networks`).
class ShortCircuitModel
{
public:
  /// @p dyn (optional) supplies the machine data the side-car lacks
  /// (GENROU / GENSAL / sixth-order X''d, GENCLS X'd, REGC_A ratings).
  [[nodiscard]] static std::expected<std::unique_ptr<ShortCircuitModel>,
                                     std::string>
  build(const NetworkCase& nc,
        const ShortCircuitData& data,
        const DynamicSystem* dyn,
        const ScOptions& opts);

  ShortCircuitModel(const ShortCircuitModel&) = delete;
  ShortCircuitModel& operator=(const ShortCircuitModel&) = delete;
  ShortCircuitModel(ShortCircuitModel&&) = delete;
  ShortCircuitModel& operator=(ShortCircuitModel&&) = delete;
  ~ShortCircuitModel();

  /// Fault @p fault at bus @p bus_uid.
  [[nodiscard]] std::expected<ScBusResult, std::string> fault(
      Uid bus_uid, FaultType fault) const;
  /// Every energised bus with a nominal voltage, in bus_array order.
  [[nodiscard]] std::expected<std::vector<ScBusResult>, std::string> fault_all(
      FaultType fault) const;

  /// SCR per POI and WSCR / CSCR per group (on a `nominal` model).
  [[nodiscard]] std::expected<ScrReport, std::string> scr() const;

  /// Thevenin sequence impedances at a bus.
  [[nodiscard]] std::expected<SequenceImpedance, std::string>
  sequence_impedance(Uid bus_uid) const;
  /// ... at the point @p alpha ∈ [0, 1] along a line from its bus_a
  /// (not a transformer): Z_pp = (1−α)²Z_aa + α²Z_bb + 2α(1−α)Z_ab +
  /// α(1−α)·z_line, per sequence, without a new node.
  [[nodiscard]] std::expected<SequenceImpedance, std::string>
  sequence_impedance_on_line(Uid line_uid, double alpha) const;
  /// The admittance matrix of sequence @p seq (1, 2 or 0).
  [[nodiscard]] SequenceMatrix sequence_matrix(int seq) const;
  /// The series impedance [p.u.] that @p open_poles (1 or 2) open
  /// poles of line @p line_uid (at both ends) put in series with its
  /// POSITIVE-sequence impedance (the classic open-conductor
  /// connection): one pole Z2'·Z0'/(Z2' + Z0'), two poles Z2' + Z0',
  /// with Zk' the impedance of sequence k seen across the opening, the
  /// line's own series impedance plus the rest of the network between
  /// its ends, Zk' = z_k² / (z_k − Z_th,k), Z_th,k = Z_aa + Z_bb − 2·Z_ab
  /// of the network with the line.  Infinite (the line carries no
  /// positive-sequence current) when the line is the only path; no
  /// zero-sequence path at the line: Z0' infinite.
  [[nodiscard]] std::expected<std::complex<double>, std::string>
  open_pole_impedance(Uid line_uid, int open_poles = 1) const;

  /// Defaults taken and data ignored, one line each.
  [[nodiscard]] const std::vector<std::string>& warnings() const noexcept;

  struct Impl;

private:
  explicit ShortCircuitModel(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> m_impl_;
};

/// The plain sequence networks (c = 1, no K factor, no converter
/// source): the component the RMS engine shares with the short-circuit
/// calculation.
[[nodiscard]] std::expected<std::unique_ptr<ShortCircuitModel>, std::string>
build_sequence_networks(const NetworkCase& nc,
                        const ShortCircuitData& data,
                        const DynamicSystem* dyn);
/// The same with extra negative-sequence shunts by bus (the RMS
/// engine's loads, `ScOptions::y2_shunt_by_bus`).
[[nodiscard]] std::expected<std::unique_ptr<ShortCircuitModel>, std::string>
build_sequence_networks(const NetworkCase& nc,
                        const ShortCircuitData& data,
                        const DynamicSystem* dyn,
                        std::vector<std::complex<double>> y2_shunt_by_bus);

/// Read a short-circuit side-car (strict parser, as the network files).
[[nodiscard]] std::expected<ShortCircuitData, std::string>
load_short_circuit_data(const std::string& path);
[[nodiscard]] std::expected<ShortCircuitData, std::string>
parse_short_circuit_data(std::string text);
/// Several side-cars merged (their arrays appended in order), as
/// `--sc` repeats.
[[nodiscard]] std::expected<ShortCircuitData, std::string>
load_short_circuit_files(const std::vector<std::string>& paths);

/// The report of `gtopt_dyn --short-circuit` (JSON).
struct ShortCircuitReport
{
  std::string sc_case {};  ///< "max" | "min"
  std::string ibr_mode {};
  double tk {0.0};
  double tmin {0.0};
  std::vector<ScBusResult> results {};
  std::optional<ScrReport> scr {};
  std::vector<std::string> warnings {};
  double seconds {0.0};  ///< build + every fault
};

[[nodiscard]] std::string short_circuit_report_json(
    const ShortCircuitReport& r);

/// What `gtopt_dyn --short-circuit ...` prints and returns.
struct ScCommandResult
{
  int exit_code {0};
  std::string out {};  ///< stdout (the table, or the JSON without --out)
  std::string err {};  ///< stderr
};

/// Run a `--short-circuit` command line (argv without the program
/// name); nullopt when `--short-circuit` is absent.
[[nodiscard]] std::optional<ScCommandResult> short_circuit_command(
    const std::vector<std::string_view>& args);

/// The usage text of `--short-circuit`.
[[nodiscard]] std::string_view short_circuit_usage() noexcept;

}  // namespace gtopt::stab
