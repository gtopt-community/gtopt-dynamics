// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      gtopt_case.hpp
 * @brief     A stability case from a gtopt planning and its AC operating
 *            point
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One source of truth for the network: the branches are gtopt's own
 * `acpf::network_from_system` (the same π stamp, impedance base and unit
 * convention the AC check and the AC-OPF use), re-based to the stability
 * `s_base`; the state of the block — commitment, P / Q, voltage
 * set-points, taps, switched shunts, open lines, the slack — comes from
 * the operating point gtopt writes with
 * `model_options.ac_check_emit_operating_points` (`ac_check_op_*`).  The
 * planning's network fingerprint must equal the operating point's, so a
 * point is never put on another network.
 *
 * The reactive capability of every machine travels with the case
 * (`q_limits`, from `Generator.qmin` / `qmax`, else ±√(smax² − P²)).
 * The Q of every machine is the point's (`q_machine`): gtopt splits a
 * bus's reactive generation with `acpf::split_bus_q`, the one split of
 * both tools; stability never splits on its own (review DUP-3).
 *
 * Every column a table needs must be there and non-null: a missing
 * `status` or `in_service` is an error, never a default (review P0-E).
 * Zero-impedance branches follow `GtoptCaseOptions::zero_impedance`
 * (acpf::ZeroImpedanceMode, the one policy enum): floored or open via
 * `acpf::stamped_impedance`, or their buses merged; never 1/(0 + 0j).
 * DC links become two demands with their own uids past the planning's
 * demands (`GtoptCase::dc_link_ends` records the map).
 */

#pragma once

#include <complex>
#include <cstddef>
#include <expected>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt/ac_network.hpp>
#include <gtopt/basic_types.hpp>
#include <gtopt/model_options.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>

namespace gtopt
{
class SystemLP;
class StageLP;
}  // namespace gtopt

namespace gtopt::stab
{

/// The block an operating point belongs to.
struct OpKey
{
  int scenario {1};
  int stage {1};
  int block {1};
};

/// One block of `ac_check_op_*` (units: V [p.u.], angle [rad], P [MW],
/// Q [MVAr], shunts [MVAr at 1 p.u.], shift [deg]).
struct OperatingPoint
{
  struct Bus
  {
    Uid uid {unknown_uid};
    double vm {1.0};
    double va {0.0};
    bool slack {false};
    double b_shunt {0.0};
  };
  struct Generator
  {
    Uid uid {unknown_uid};
    int status {1};
    double p {0.0};
    double q {0.0};
    double vset {std::numeric_limits<double>::quiet_NaN()};
  };
  struct Demand
  {
    Uid uid {unknown_uid};
    double p {0.0};
    double q {0.0};
  };
  struct Line
  {
    Uid uid {unknown_uid};
    bool in_service {true};
    double tap {1.0};
    double shift_deg {0.0};
    /// flows a -> b at the a end [MW] when the table has them (NaN: not
    /// written): the LP's (DC) and the AC check's
    double p_lp {std::numeric_limits<double>::quiet_NaN()};
    double p_ac {std::numeric_limits<double>::quiet_NaN()};
  };

  /// a gtopt DC link: the LP's injections at its two ends [MW], loss
  /// included (p_a + p_b = −loss)
  struct DcLink
  {
    Uid uid {unknown_uid};
    Uid bus_a {unknown_uid};
    Uid bus_b {unknown_uid};
    double p_a {0.0};
    double p_b {0.0};
  };

  OpKey key {};
  bool converged {false};
  std::string network {};  ///< "sha256:<hex>" of the stage network
  std::vector<Bus> buses {};
  std::vector<Generator> generators {};
  std::vector<Demand> demands {};
  std::vector<Line> lines {};
  std::vector<DcLink> dc_links {};
};

/// Read block @p key from the `ac_check_op_<class>_s*_p*` tables in
/// @p dir (`.parquet`, in a build with Arrow, or `.csv`, also `.gz` /
/// `.zst`).
[[nodiscard]] std::expected<OperatingPoint, std::string> read_operating_point(
    const std::filesystem::path& dir, const OpKey& key);

/// Reactive capability of one machine [MVAr] (±inf: unbounded).
struct MachineQLimits
{
  Uid uid {unknown_uid};
  double qmin {-std::numeric_limits<double>::infinity()};
  double qmax {std::numeric_limits<double>::infinity()};
};

struct GtoptCaseOptions
{
  double s_base {100.0};  ///< stability base [MVA]
  /// gtopt's `ac_check_base_mva`: the base of p.u. lines (no voltage)
  double pu_base_mva {100.0};
  /// [Hz]; unset: the planning's `model_options.f_base`, else
  /// 50 Hz.  Given here, it overrides the planning's (an approximation
  /// line records a disagreement).
  std::optional<double> f_base {};
  /// zero-impedance branches; unset: the mode gtopt's AC check solved
  /// the point with (`model_options.ac_check_tie_mode`,
  /// `gtopt_run_tie_mode`), so the stability network is the point's
  std::optional<acpf::ZeroImpedanceMode> zero_impedance {};
  /// A `zero_impedance` other than the run's is an error (the load flow
  /// starts from a point solved on another network: on the CEN ties it
  /// stalls); true makes it a warning in `approximations` instead.
  bool allow_tie_mode_mismatch {false};
  /// The run's tie mode as its manifest records it (`load_gtopt_case`
  /// reads `gtopt_manifest.json`); unset: from the planning options.
  std::optional<acpf::ZeroImpedanceMode> run_tie_mode {};
  /// A unit the point has off (`status` 0, gtopt's commitment u = 0)
  /// stays in the case as `active = false` (out_of_service.hpp: off the
  /// load flow, its machine model resolves and is tripped at t = 0);
  /// false: it leaves the case (the earlier behaviour, and then a
  /// machine model naming it is a `ref.generator` error).
  bool off_units_inactive {true};
};

/// The tie mode `gtopt_manifest.json` records for @p stage_uid
/// (`network_fingerprints[].zero_impedance_mode`), looked up in @p dir
/// and its parent: nullopt when there is no manifest or no entry; an
/// error for an unreadable manifest or an unknown mode.
[[nodiscard]] std::expected<std::optional<acpf::ZeroImpedanceMode>, std::string>
gtopt_manifest_tie_mode(const std::filesystem::path& dir, Uid stage_uid);

/// The tie mode gtopt's AC check uses for @p mo: the one resolution
/// (`AcCheckConfig::from`), no second default or threshold here.
[[nodiscard]] acpf::ZeroImpedanceMode gtopt_run_tie_mode(
    const ModelOptions& mo);

/// A stability network built from gtopt.
struct GtoptCase
{
  NetworkCase network {};
  /// per `network.generator_array` entry, at its operating P
  std::vector<MachineQLimits> q_limits {};
  /// per `network.generator_array` entry: the operating point's Q [MVAr]
  std::vector<double> q_machine {};
  std::string network_sha256 {};  ///< the planning stage's fingerprint
  /// gtopt DC links: not branches here, each one modelled as two
  /// constant-P injections (Q = 0) at its ends, from the point's flow
  /// incl. losses — an explicit approximation (listed in
  /// `approximations`): the dynamic model (`vsc_hvdc_array`,
  /// docs/hvdc.md) needs converter data the planning case does not
  /// carry, so a study adds it by hand
  std::vector<Uid> dc_links {};
  /// provenance of every approximation made (one line each)
  std::vector<std::string> approximations {};
  /// the planning stage's fingerprint rows, built by gtopt
  /// (`acpf::network_rows`): `gtopt_case_sha256` hashes them, nothing
  /// recomputes them from the stability network (review DUP-2)
  std::vector<acpf::NetworkRow> network_rows {};
  /// gtopt DC links: the link, its ends, and the derived uids of the two
  /// demands that model them (unknown_uid: the end bus is not energised)
  struct DcEnds
  {
    Uid uid {unknown_uid};
    Uid bus_a {unknown_uid};
    Uid bus_b {unknown_uid};
    Uid demand_a {unknown_uid};
    Uid demand_b {unknown_uid};
  };
  std::vector<DcEnds> dc_link_ends {};
  /// lines with zero impedance (|z| < acpf::k_min_branch_z)
  std::vector<Uid> zero_impedance_lines {};
  /// `merge`: (bus, the representative it was merged into)
  std::vector<std::pair<Uid, Uid>> merged_buses {};
  /// The planning's `Demand.zip`, one record per demand of the
  /// case that carries it: the shares verbatim; a triple all zero (or
  /// unset) is constant power, gtopt's "fixed PQ" (pp = 1 / qp = 1).
  /// A demand without `zip` gets no record (the engine's default, or
  /// the dyn.json's own record).  `merge_zip_loads` adds them to a
  /// dynamic system.
  std::vector<ZipLoad> zip_loads {};
};

/// Adds @p zips (a `GtoptCase::zip_loads`) to @p dyn: a demand the
/// dyn.json already gives a `zip_load_array` record keeps it (the
/// study's data wins over the planning's).  Returns the records added.
std::size_t merge_zip_loads(DynamicSystem& dyn,
                            const std::vector<ZipLoad>& zips);

/**
 * @brief The fingerprint rows of a stability network (`--case`), built
 *        with gtopt's row builders (`acpf::bus_row_per_unit`,
 *        `acpf::branch_row_per_unit`) on the case's own base
 *
 * The cross-tool convention (pinned by test_gtopt_case.cpp):
 *  - bus `b` = `b_shunt` [MVAr at 1 p.u.], capacitive > 0 — the sign of
 *    gtopt `Bus.shunt_q` (both feed acpf `b_shunt`);
 *  - line r, x, b in p.u. on `s_base`: the builder makes them Ω/kV² and
 *    MVAr; no unit conversion in stability;
 *  - tap and shift [deg] one to one: both tools put the ratio
 *    t = tap·e^{j·shift} at bus_a (the MATPOWER from side, acpf::ratio),
 *    the same sign;
 *  - bus kV = `voltage`.
 * Every bus and line of the case is a row (an inactive line too: the
 * fingerprint is the network, not the block's switching state).  A
 * loaded gtopt case does not use this: it carries gtopt's own rows.
 */
[[nodiscard]] std::vector<acpf::NetworkRow> stab_network_rows(
    const NetworkCase& nc);

/// SHA-256 hex of @p rows as the gtopt-network-v1 text.
[[nodiscard]] std::string network_rows_sha256(
    const std::vector<acpf::NetworkRow>& rows);

/// SHA-256 hex of `stab_network_rows`.
[[nodiscard]] std::string stab_network_sha256(const NetworkCase& nc);

/// The fingerprint of a loaded gtopt case: the hash of gtopt's rows
/// (`GtoptCase::network_rows`), equal to the planning's own.
[[nodiscard]] std::string gtopt_case_sha256(const GtoptCase& gc);

/// The case of @p stage with the state of @p op.  Fails when the
/// fingerprints differ, the point did not converge, or an element of the
/// point is unknown to the planning.
[[nodiscard]] std::expected<GtoptCase, std::string> gtopt_case_from_system(
    const SystemLP& system,
    const StageLP& stage,
    const OperatingPoint& op,
    const GtoptCaseOptions& case_options = {});

/// Parse @p planning_files (gtopt's `parse_planning_files`: the same
/// strict parser and file merge, dynamic sections tolerated), build the
/// stage of @p key and load its operating point from @p op_dir.
[[nodiscard]] std::expected<GtoptCase, std::string> load_gtopt_case(
    const std::vector<std::string>& planning_files,
    const std::filesystem::path& op_dir,
    const OpKey& key,
    const GtoptCaseOptions& options = {});

/// "s,t,b" → the block key (nullopt: not three integers).
[[nodiscard]] std::optional<OpKey> parse_op_key(std::string_view text);

/// `gtopt_dyn ... --fingerprint`: which network to hash.
struct FingerprintRequest
{
  std::string case_path {};  ///< `--case NET.json` (a stability case)
  std::string gtopt_case_path {};  ///< `--gtopt-case PLANNING.json`
  std::string op_dir {};  ///< `--operating-point DIR` (with gtopt-case)
  OpKey key {};  ///< `--block s,t,b` (the stage of a bare planning)
  bool rows {false};  ///< `--rows`: also emit the canonical rows
};

/// What the command prints (stdout) and returns.
struct FingerprintResult
{
  int exit_code {0};
  std::string json {};
};

/**
 * @brief The network fingerprint of a stability case or a gtopt case
 *
 * Prints `{"algorithm": "gtopt-network-v1", "network": "<hex>"}` (plus
 * `"rows"`: the canonical row strings, with `--rows`), daw_json_link
 * serialised; exit 0.  A load error gives exit 1 and
 * `{"ok": false, "errors": [{"severity": "error", "family":
 * "fingerprint", "rule": "load", "message": ...}]}` (the validation
 * framework's diagnostic shape).
 *
 *  - `--case`: the stability network as is (`stab_network_sha256`);
 *  - `--gtopt-case` + `--operating-point`: the loaded case
 *    (`gtopt_case_sha256`: gtopt's own rows), equal to the planning's
 *    own fingerprint;
 *  - `--gtopt-case` alone: the planning's stage `key.stage`
 *    (`acpf::network_fingerprint` on its `ac_check_base_mva`).
 */
[[nodiscard]] FingerprintResult run_fingerprint(const FingerprintRequest& req);

/// Parse a `--fingerprint` command line (argv without the program
/// name); nullopt when `--fingerprint` is absent.  Bad arguments: exit 2
/// with the error JSON.
[[nodiscard]] std::optional<FingerprintResult> fingerprint_command(
    const std::vector<std::string_view>& args);

}  // namespace gtopt::stab
