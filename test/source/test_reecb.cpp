// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_reecb.cpp
 * @brief     REEC_B (PSS/E REECB1) graph: steady state and Jacobian in
 *            the eight REECB1 SMIB tests (cases/openipsl_reecb1), four
 *            against OpenIPSL REECB1 at tight tolerance, REEC_B = REEC_A
 *            where their structures agree (no injection, flat VDL tables;
 *            the voltage-control tests, where OpenIPSL's REECB1 PIs wind
 *            up), Iqinj added outside the dip, the trace log of the
 *            root crossings, validation
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/validate_case.hpp>
#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

constexpr std::string_view k_dir = "openipsl_reeca1/";
constexpr std::string_view k_dir_b = "openipsl_reecb1/";
constexpr std::array<std::string_view, 8> k_tests {
    "CurrentLimitP",
    "CurrentLimitQ",
    "CurrentLimitCircle",
    "VoltageDipInjection",
    "VoltageDipTiqHold",
    "VoltageControl",
    "VoltageControlP",
    "VoltageQControl",
};

/// The REEC_B fields of a REEC_A record (no VDL, Vref1, Thld, PFLAG).
Reecb to_reecb(const Reeca& a)
{
  return {
      .uid = a.uid,
      .name = a.name,
      .generator = a.generator,
      .pfflag = a.pfflag,
      .vflag = a.vflag,
      .qflag = a.qflag,
      .pqflag = a.pqflag,
      .vdip = a.vdip,
      .vup = a.vup,
      .trv = a.trv,
      .dbd1 = a.dbd1,
      .dbd2 = a.dbd2,
      .kqv = a.kqv,
      .iqh1 = a.iqh1,
      .iql1 = a.iql1,
      .vref0 = a.vref0,
      .tp = a.tp,
      .qmax = a.qmax,
      .qmin = a.qmin,
      .vmax = a.vmax,
      .vmin = a.vmin,
      .kqp = a.kqp,
      .kqi = a.kqi,
      .kvp = a.kvp,
      .kvi = a.kvi,
      .tiq = a.tiq,
      .dpmax = a.dpmax,
      .dpmin = a.dpmin,
      .pmax = a.pmax,
      .pmin = a.pmin,
      .imax = a.imax,
      .tpord = a.tpord,
      .tpfilt = a.tpfilt,
      .t_track = a.t_track,
      .rate_convention = a.rate_convention,
  };
}

LoadedCase reeca_case(std::string_view test)
{
  return load_case(std::string {k_dir} + "openipsl_reeca1.json",
                   std::string {k_dir} + std::string {test} + ".dyn.json");
}

/// The REECB1 SMIB test (cases/openipsl_reecb1).
LoadedCase reecb_case(std::string_view test)
{
  return load_case(std::string {k_dir_b} + "openipsl_reecb1.json",
                   std::string {k_dir_b} + std::string {test} + ".dyn.json");
}

/// The REECA1 test with its REEC_A replaced by the REEC_B of the same data.
LoadedCase swapped_case(std::string_view test)
{
  auto c = reeca_case(test);
  for (const auto& a : c.dyn.reeca_array) {
    c.dyn.reecb_array.push_back(to_reecb(a));
  }
  c.dyn.reeca_array.clear();
  return c;
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

SimulationOptions tight()
{
  SimulationOptions o;
  o.t_end = 6.0;
  o.output_dt = 0.001;
  o.dae.rtol = 1e-8;
  o.dae.atol = 1e-9;
  o.dae.h_max = 1e-3;
  return o;
}

/// A trace-level default logger into `sink` for the scope.
class LoggerSwap
{
public:
  explicit LoggerSwap(std::shared_ptr<spdlog::sinks::sink> sink)
      : m_old_(spdlog::default_logger())
  {
    auto lg = std::make_shared<spdlog::logger>("capture", std::move(sink));
    lg->set_level(spdlog::level::trace);
    spdlog::set_default_logger(std::move(lg));
  }
  LoggerSwap(const LoggerSwap&) = delete;
  LoggerSwap& operator=(const LoggerSwap&) = delete;
  LoggerSwap(LoggerSwap&&) = delete;
  LoggerSwap& operator=(LoggerSwap&&) = delete;
  ~LoggerSwap() { spdlog::set_default_logger(m_old_); }

private:
  std::shared_ptr<spdlog::logger> m_old_;
};

Trajectory run(const LoadedCase& c, const SimulationOptions& opts)
{
  auto sim = build(c);
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return traj;
}

}  // namespace

TEST_CASE("REEC_B: exact steady state in the OpenIPSL REECA1 tests")  // NOLINT
{
  CHECK(find_model_kind("reecb")->validation == "openipsl-unverified");
  for (const auto t : k_tests) {
    CAPTURE(t);
    auto c = reecb_case(t);
    c.dyn.event_array.clear();
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    auto& pb = sim->problem();
    (void)pb.update_modes(0.0, z);
    std::vector<std::string> msgs;
    CHECK(fd_jacobian_mismatches(pb, z, 0.0, &msgs) == 0);
    for (const auto& m : msgs) {
      MESSAGE(m);
    }
  }
}

TEST_CASE("REEC_B: four OpenIPSL REECB1 tests at tight tolerance")  // NOLINT
{
  // the tests whose PIs stay off their limits (OpenIPSL's REECB1 PIs
  // wind up) and that start at a steady state (VoltageDipInjection does
  // not in OpenIPSL: its Tiq lag starts at Iqcmd0 − Iqinj0 with the input
  // Qext/V = Iqcmd0)
  for (const std::string_view t : {"CurrentLimitP",
                                   "CurrentLimitQ",
                                   "CurrentLimitCircle",
                                   "VoltageDipTiqHold"})
  {
    CAPTURE(t);
    const auto tr = run(reecb_case(t), tight());
    const auto ref =
        case_path(std::string {k_dir_b} + "reference/openipsl_REECB1"
                  + std::string {t} + ".csv");
    const auto vt = read_xy(ref, 0, 1);
    const auto ipcmd = read_xy(ref, 0, 9);
    const auto iqcmd = read_xy(ref, 0, 10);
    REQUIRE(vt.size() > 1000);
    const int cr = tr.column("GEN1.vr");
    const int ci = tr.column("GEN1.vi");
    const int cq = tr.column("RenewableController.iqcmd");
    const int cp = tr.column("RenewableController.ipcmd");
    REQUIRE((cr >= 0 && ci >= 0 && cq >= 0 && cp >= 0));
    // both sides of an event at one t in the reference: skip ±2 ms
    std::vector<double> events;
    for (std::size_t k = 1; k < vt.size(); ++k) {
      if (vt[k].first == vt[k - 1].first) {
        events.push_back(vt[k].first);
      }
    }
    const auto err = [&](const auto& r, const auto& f)
    {
      double m = 0.0;
      for (const auto& [s, y] : r) {
        if (std::ranges::any_of(
                events, [&](double te) { return std::abs(s - te) < 2e-3; }))
        {
          continue;
        }
        m = std::max(m, std::abs(f(s) - y));
      }
      return m;
    };
    const double ev = err(
        vt, [&](double s) { return std::hypot(tr.at(cr, s), tr.at(ci, s)); });
    const double eq = err(iqcmd, [&](double s) { return tr.at(cq, s); });
    const double ep = err(ipcmd, [&](double s) { return tr.at(cp, s); });
    std::println(
        "| OpenIPSL REECB1 {} | Vt {:.2e} | Iqcmd {:.2e} | Ipcmd {:.2e} "
        "p.u. |",
        t,
        ev,
        eq,
        ep);
    CHECK(ev < 1e-6);
    CHECK(eq < 1e-6);
    CHECK(ep < 1e-5);
  }
}

TEST_CASE("REEC_B: equals REEC_A without injection and VDL")  // NOLINT
{
  // Kqv = 0 and VDL tables at 1.5 p.u. > Imax = 1.1: the two graphs make
  // the same commands through the fault (both PIs on their limits)
  for (const std::string_view t :
       {"CurrentLimitCircle", "VoltageControl", "VoltageQControl"})
  {
    CAPTURE(t);
    const auto ta = run(reeca_case(t), tight());
    const auto tb = run(swapped_case(t), tight());
    double e = 0.0;
    for (const std::string_view col : {"GEN1.vr",
                                       "GEN1.vi",
                                       "RenewableController.iqcmd",
                                       "RenewableController.ipcmd",
                                       "RenewableController.piv"})
    {
      const int ca = ta.column(col);
      const int cb = tb.column(col);
      REQUIRE((ca >= 0 && cb >= 0));
      for (int k = 0; k <= 6000; ++k) {
        const double s = 0.001 * k;
        e = std::max(e, std::abs(ta.at(ca, s) - tb.at(cb, s)));
      }
    }
    std::println("| REEC_B vs REEC_A {} | max {:.2e} p.u. |", t, e);
    CHECK(e < 1e-6);
  }
}

TEST_CASE("REEC_B: Iqinj is added outside the dip too")  // NOLINT
{
  // CurrentLimitQ without the dip logic (Vdip −99, Vup 99): REEC_A makes
  // no injection, REEC_B adds Kqv·(V0 − Vf) (Q priority, Iqmax = Imax)
  auto c = reecb_case("CurrentLimitQ");
  auto& p = c.dyn.reecb_array.front();
  p.vdip = -99.0;
  p.vup = 99.0;
  const auto tr = run(c, tight());
  const int cq = tr.column("RenewableController.iqcmd");
  const int ct = tr.column("RenewableController.tiq");
  const int cf = tr.column("RenewableController.vf");
  REQUIRE((cq >= 0 && ct >= 0 && cf >= 0));
  const double v0 = tr.at(cf, 0.0);
  double e = 0.0;
  double inj = 0.0;
  for (int k = 0; k <= 6000; ++k) {
    const double s = 0.001 * k;
    // the fault and its clearing: both sides at one t, skip ±2 ms
    if (std::abs(s - 2.0) < 2e-3 || std::abs(s - 2.15) < 2e-3) {
      continue;
    }
    const double iqinj = std::clamp(p.kqv * (v0 - tr.at(cf, s)), -1.5, 1.5);
    const double want = std::clamp(tr.at(ct, s) + iqinj, -p.imax, p.imax);
    e = std::max(e, std::abs(tr.at(cq, s) - want));
    inj = std::max(inj, std::abs(iqinj));
  }
  std::println(
      "| REEC_B Iqinj without dip | Iqcmd vs Tiq + Iqinj {:.2e} p.u. | "
      "max Iqinj {:.2f} p.u. |",
      e,
      inj);
  CHECK(e < 1e-9);
  CHECK(inj > 0.5);
}

TEST_CASE("REEC_B: the trace log names the block of each root")  // NOLINT
{
  // --log-level trace: one line per root crossing of a block graph, with
  // the block id, its local root, t and the modes before it (the PIV of
  // VoltageControl reaches Iqmax at 2.02 s, in the fault)
  const auto sink =
      std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(1U << 16U);
  sink->set_pattern("%l|%v");
  std::vector<std::string> lines;
  {
    const LoggerSwap swap(sink);
    auto opts = tight();
    opts.t_end = 2.1;
    const auto tr = run(reecb_case("VoltageControl"), opts);
    CHECK(tr.column("RenewableController.piv") >= 0);
    lines = sink->last_formatted();
  }
  const auto piv = std::ranges::find_if(
      lines,
      [](std::string_view l)
      {
        // last_formatted() keeps the sink's end of line
        while (l.ends_with('\n') || l.ends_with('\r')) {
          l.remove_suffix(1);
        }
        return l.starts_with("trace|reecb 'RenewableController': root ")
            && l.contains("= block 'piv' root 0 at t = 2.0")
            && l.contains("modes before 0 0, limit modes ");
      });
  CHECK(piv != lines.end());
}

TEST_CASE("REEC_B: validation rules")  // NOLINT
{
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  { return gtopt::stab::count_rule(r, rule) > 0; };
  SUBCASE("the bundled cases validate")
  {
    for (const auto t : k_tests) {
      auto c = reecb_case(t);
      const auto r = validate_case(c.net, c.dyn);
      CAPTURE(t);
      CHECK(r.errors.empty());
    }
  }
  SUBCASE("a REEC_A and a REEC_B on one converter err")
  {
    auto c = reeca_case("VoltageControl");
    c.dyn.reecb_array.push_back(to_reecb(c.dyn.reeca_array.front()));
    c.dyn.reecb_array.front().uid = 99;
    CHECK(has(validate_case(c.net, c.dyn), "ref.duplicate_controller"));
  }
  SUBCASE("bad flags, limits and convention err")
  {
    auto c = reecb_case("VoltageControl");
    auto& p = c.dyn.reecb_array.front();
    p.qflag = 2;
    p.tiq = 0.0;
    p.rate_convention = std::string {"psse"};
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "enum.qflag"));
    CHECK(has(r, "range.positive"));
    CHECK(has(r, "enum.rate_convention"));
  }
}
