// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_projection.hpp
 * @brief     Reduced -> full network projection of a gtopt dispatch
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * gtopt dispatches reduced networks (CEN: ~245 buses); stability needs
 * the full network.  A `NetworkMap` (uid-keyed, many-to-one; written by
 * gtopt's `gtopt_reduce_network` as `<case>.network_map.json`) ties every
 * full bus, branch, unit and demand to its reduced element.  The
 * projection puts the reduced dispatch on the full network with one
 * deterministic allocation rule (explicit `share`, else pro rata of the
 * full network's base P, else equal parts), a controllable PST takes its
 * dispatch-solved tap and angle (never 0 by default), and the full
 * network is solved with the engine's load flow (gtopt's acpf with the
 * gtopt-lu: no other Newton).  The report compares every reduced
 * corridor's flow with the sum of its full members' flows [MW, %], the
 * injections per reduced bus [MW] and the voltages of the
 * representative buses [p.u., deg].
 */

#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/basic_types.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

// ---- the map ---------------------------------------------------------

struct MapBus
{
  Uid full_uid {unknown_uid};
  Uid reduced_uid {unknown_uid};
  /// this full bus carries the reduced bus's voltage in the comparison
  /// (unset: the full bus of the reduced bus's uid, if any)
  OptBool representative {};
};

struct MapLine
{
  Uid full_uid {unknown_uid};
  /// the reduced corridor this branch is a member of; unset: a branch
  /// inside one reduced bus (both ends in the same group)
  OptUid reduced_uid {};
  /// this branch is the controllable phase shifter the corridor's
  /// dispatch solved: it takes the corridor's tap and angle
  OptBool pst {};
};

/// A full unit or demand and the reduced one it belongs to.
struct MapElement
{
  Uid full_uid {unknown_uid};
  Uid reduced_uid {unknown_uid};
  /// allocation weight; all members of a reduced element give it, or
  /// none (then pro rata of the full base P, else equal parts)
  OptReal share {};
};

struct NetworkMap
{
  OptName name {};
  /// `stab_network_sha256` of the full network (checked when set)
  OptName full_network {};
  /// `stab_network_sha256` of the reduced network (informative)
  OptName reduced_network {};
  Array<MapBus> bus_array {};
  Array<MapLine> line_array {};
  Array<MapElement> generator_array {};
  Array<MapElement> demand_array {};
};

[[nodiscard]] std::expected<NetworkMap, std::string> parse_network_map(
    std::string text);
[[nodiscard]] std::expected<NetworkMap, std::string> load_network_map(
    const std::filesystem::path& path);
[[nodiscard]] std::string network_map_json(const NetworkMap& map);

// ---- the reduced dispatch -------------------------------------------

/// One block of the reduced network's solution (MW, MVAr, p.u., deg).
struct ReducedDispatch
{
  struct Bus
  {
    Uid uid {unknown_uid};
    double vm {std::numeric_limits<double>::quiet_NaN()};  ///< [p.u.]
    double va_deg {std::numeric_limits<double>::quiet_NaN()};  ///< [deg]
  };
  struct Unit
  {
    Uid uid {unknown_uid};
    Uid bus {unknown_uid};  ///< reduced bus (unknown_uid: not checked)
    int status {1};
    double p {0.0};  ///< [MW]
    double q {std::numeric_limits<double>::quiet_NaN()};  ///< [MVAr]
    double vset {std::numeric_limits<double>::quiet_NaN()};  ///< [p.u.]
  };
  struct Load
  {
    Uid uid {unknown_uid};
    Uid bus {unknown_uid};  ///< reduced bus (unknown_uid: not checked)
    double p {0.0};  ///< [MW]
    double q {0.0};  ///< [MVAr]
  };
  struct Branch
  {
    Uid uid {unknown_uid};
    Uid bus_a {unknown_uid};
    Uid bus_b {unknown_uid};
    bool in_service {true};
    double tap {1.0};
    /// solved phase shift [deg] (unset: the dispatch has none)
    std::optional<double> shift_deg {};
    /// active flow at bus_a, a -> b [MW] (unset: not known)
    std::optional<double> p_ab {};
  };
  std::vector<Bus> buses {};
  std::vector<Unit> units {};
  std::vector<Load> loads {};
  std::vector<Branch> branches {};
  double losses_mw {std::numeric_limits<double>::quiet_NaN()};
};

/// Which reduced flow a corridor is compared with.
enum class ReducedFlow : std::uint8_t
{
  ac,  ///< the AC check's flow of the reduced network (`p_ac`)
  lp,  ///< the LP's DC flow (`p_lp`)
};

/// The dispatch of a gtopt operating point (`ac_check_op_*`) on the
/// reduced network @p reduced (its buses, line ends and unit buses; e.g.
/// `GtoptCase::network`).  Corridor flows: the table's @p flow column
/// (unset where it is NaN or absent).
[[nodiscard]] ReducedDispatch dispatch_from_operating_point(
    const OperatingPoint& op,
    const NetworkCase& reduced,
    ReducedFlow flow = ReducedFlow::ac);

/// The dispatch of a reduced case: units in its generator array are in
/// service (`status` 1) unless `active = false` (`status` 0); with @p lf (its
/// solved load flow) the bus voltages, the slack's P, the branch flows and the
/// losses come from the solution.
[[nodiscard]] std::expected<ReducedDispatch, std::string> dispatch_from_case(
    const NetworkCase& reduced, const LoadFlowPoint* lf = nullptr);

// ---- flows -----------------------------------------------------------

struct BranchFlow
{
  Uid uid {unknown_uid};
  double p_from {0.0};  ///< [MW] into the branch at bus_a
  double q_from {0.0};  ///< [MVAr]
  double p_to {0.0};  ///< [MW] into the branch at bus_b
  double q_to {0.0};  ///< [MVAr]
};

/// Branch flows of a solved case (the π stamp of acpf::branch_blocks
/// under the case's zero-impedance mode; open branches carry 0).
[[nodiscard]] std::expected<std::vector<BranchFlow>, std::string> branch_flows(
    const NetworkCase& nc, const LoadFlowPoint& lf);

// ---- projection ------------------------------------------------------

/// Who closes the full network's balance in `project_and_solve`: the
/// reduced dispatch is solved with the reduced network's losses, so the
/// full load flow must find the difference (CEN-size reductions: tens of
/// MW) somewhere.  Measured on IEEE 39 -> 18
/// (cases/ieee39_reduced_projection/slack_decomposition.py): `single` puts
/// all of it (+16.8 MW) on the slack's corridor and makes the corridor
/// flows depend on where the slack sits (up to 16.8 MW at the same
/// dispatch); a distributed rule makes them independent of it.
enum class SlackDistribution : std::uint8_t
{
  single,  ///< the full slack takes all (default; the earlier behaviour)
  /// every in-service unit by its scheduled P (max(P, 0)), the slack
  /// included
  pro_rata,
  /// the units of `ProjectionOptions::participation` by their weights
  /// (e.g. gtopt's marginal units of the block)
  participation,
};

/// "single" | "pro_rata" | "participation"; nullopt otherwise.
[[nodiscard]] std::optional<SlackDistribution> parse_slack_distribution(
    std::string_view name) noexcept;
[[nodiscard]] std::string_view slack_distribution_name(
    SlackDistribution mode) noexcept;

/// A full unit's weight in `SlackDistribution::participation`.
struct SlackParticipation
{
  Uid unit {unknown_uid};  ///< full generator uid
  double weight {0.0};  ///< >= 0, any scale (normalised over the units)
};

struct ProjectionOptions
{
  /// full units / demands without a map entry keep their base P (and
  /// are listed in `notes`); false: an error
  bool keep_unmapped {false};
  /// corridors below this |P_red| get no % error [MW]
  double min_flow_mw {1.0};
  /// tolerance of the per-reduced-bus injection balance [MW]
  double balance_tol_mw {1e-6};
  /// seed the full load flow with the reduced bus voltages
  bool warm_start {true};
  /// full members of a reduced unit committed off (`status` 0, or not
  /// in the dispatch) stay in the case as `active = false`
  /// (out_of_service.hpp: off the load flow, their machine models
  /// resolve and are tripped at t = 0); false: they leave the case (the
  /// earlier behaviour)
  bool off_units_inactive {true};
  /// `project_and_solve` only: who takes the reduced-vs-full mismatch
  /// (losses).  Not `single`: an outer fixed point moves the slack's
  /// redispatch onto the participating units' `pgen` and solves again
  /// (warm) until it is below `slack_tol_mw`; one island only.
  SlackDistribution slack_distribution {SlackDistribution::single};
  /// the units and weights of `SlackDistribution::participation`
  std::vector<SlackParticipation> participation {};
  double slack_tol_mw {1e-6};  ///< [MW]
  int slack_max_iterations {20};
  LoadFlowOptions load_flow {};
};

/// How a reduced element's P was split among its full members.
struct Allocation
{
  Uid full_uid {unknown_uid};
  Uid reduced_uid {unknown_uid};
  double weight {0.0};
  double p {0.0};  ///< [MW]
  /// "share" | "base" | "equal" | "one" | "off" | "unmapped"
  std::string rule {};
};

struct ProjectedCase
{
  NetworkCase network {};  ///< the full network in the reduced state
  std::vector<Allocation> units {};
  std::vector<Allocation> loads {};
  /// full branches that took a corridor's solved PST angle
  std::vector<Uid> pst_lines {};
  std::vector<std::string> notes {};
};

/// Put @p dispatch on @p full through @p map.  Fails on an incomplete
/// or inconsistent map, a reduced element with P but no members, a full
/// network that is not the map's, or a controllable PST without a
/// solved angle.
[[nodiscard]] std::expected<ProjectedCase, std::string> project_dispatch(
    const NetworkCase& full,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options = {});

// ---- report ----------------------------------------------------------

struct CorridorMismatch
{
  Uid reduced_uid {unknown_uid};
  int members {0};
  double p_reduced {0.0};  ///< [MW] at the corridor's bus_a
  double p_full {0.0};  ///< [MW] Σ members at the bus_a group's end
  double error_mw {0.0};  ///< p_full − p_reduced
  /// 100·|error|/|p_reduced| [%]; NaN below `min_flow_mw`
  double error_pct {std::numeric_limits<double>::quiet_NaN()};
};

struct InjectionBalance
{
  Uid reduced_bus {unknown_uid};
  double gen_reduced {0.0};  ///< [MW]
  double gen_full {0.0};  ///< [MW] scheduled, before the load flow
  double load_reduced {0.0};  ///< [MW]
  double load_full {0.0};  ///< [MW]
};

struct VoltageMismatch
{
  Uid reduced_bus {unknown_uid};
  Uid full_bus {unknown_uid};
  double vm_reduced {0.0};  ///< [p.u.]
  double vm_full {0.0};  ///< [p.u.]
  double dvm {0.0};  ///< vm_full − vm_reduced [p.u.]
  double dva_deg {0.0};  ///< relative to the reference group [deg]
};

struct ProjectionReport
{
  std::vector<CorridorMismatch> corridors {};
  std::vector<InjectionBalance> injections {};
  std::vector<VoltageMismatch> voltages {};
  double max_error_mw {0.0};  ///< over corridors with a known P_red
  double rms_error_mw {0.0};
  double max_error_pct {0.0};  ///< over corridors >= min_flow_mw
  Uid worst_corridor {unknown_uid};
  double max_injection_error_mw {0.0};
  double max_dvm {0.0};  ///< [p.u.]
  double max_dva_deg {0.0};  ///< [deg]
  double losses_full_mw {0.0};
  double losses_reduced_mw {std::numeric_limits<double>::quiet_NaN()};
  /// full slack P after the load flow − its scheduled P [MW] (with a
  /// distributed slack: after the distribution, ~0)
  double slack_redispatch_mw {0.0};
  /// the rule that closed the balance (`ProjectionOptions`)
  SlackDistribution slack_distribution {SlackDistribution::single};
  /// MW moved onto the participating units, Σ (final − projected P)
  /// (`single`: 0)
  double distributed_mw {0.0};
  /// load flows of the distribution's fixed point (`single`: 1)
  int slack_iterations {1};
  int lf_iterations {0};
  double lf_mismatch {0.0};  ///< [p.u.]
  std::vector<std::string> notes {};
};

/// Compare the solved projected case with the reduced dispatch.
[[nodiscard]] std::expected<ProjectionReport, std::string> projection_report(
    const ProjectedCase& projected,
    const LoadFlowPoint& full_lf,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options = {});

struct ProjectionResult
{
  ProjectedCase projected {};
  LoadFlowPoint load_flow {};
  ProjectionReport report {};
};

/// project_dispatch → solve_load_flow → projection_report.  With a
/// distributed slack (`ProjectionOptions::slack_distribution`), the
/// returned `projected.network` holds the units' distributed `pgen` (the
/// case to simulate); `projected.units` keeps the allocation of the
/// reduced dispatch, so the injection balance stays the reduced one.
[[nodiscard]] std::expected<ProjectionResult, std::string> project_and_solve(
    const NetworkCase& full,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options = {});

/// The report as JSON (daw_json_link; NaN written as null).
[[nodiscard]] std::string projection_report_json(const ProjectionReport& r);

}  // namespace gtopt::stab
