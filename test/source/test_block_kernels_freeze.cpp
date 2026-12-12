// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The REEC kernels pi_vl (the non-windup PI with its limits as signals
 * and a freeze input) and lag_freeze (a lag frozen by a signal, with
 * optional non-windup limits), on a governor of the k_all case:
 *  - analytic Jacobian vs centred finite differences at the steady
 *    state, at a perturbed point and after switching every root;
 *  - the steady state they initialise to;
 *  - through a fault that drives Vt below the freeze threshold: the
 *    states hold while frozen (up to round-off), and move again after.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <expected>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::check_case;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Fz
{
  std::string name {};
  Uid generator {unknown_uid};
  double vmin {0.0};
  double vmax {5.0};
};

constexpr std::array<FieldDecl<Fz>, 2> fz_fields {{
    {.name = "vmin", .get = [](const Fz& p) { return p.vmin; }},
    {.name = "vmax", .get = [](const Fz& p) { return p.vmax; }},
}};
constexpr std::array<SignalDecl, 6> fz_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "dw", .endpoint = "machine.dw"},
    {.id = "vt", .endpoint = "machine.vt"},
    {.id = "zero", .endpoint = "const", .param = "0"},
    {.id = "one", .endpoint = "const", .param = "1"},
    {.id = "lo", .endpoint = "const", .param = "vmin"},
}};
constexpr std::array<SignalDecl, 5> lf_in {{
    fz_in[0],
    fz_in[1],
    fz_in[2],
    fz_in[3],
    fz_in[4],
}};
constexpr std::array<SignalDecl, 1> fz_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
// frozen (1) while Vt < 0.8, the voltage dip of the REEC models
constexpr std::array<ParamDecl<Fz>, 1> dip_thr {
    {{.name = "thr", .text = "0.8"}}};
constexpr std::array<ParamDecl<Fz>, 3> pivl_p {{
    {.name = "kp", .text = "2"},
    {.name = "ki", .text = "5"},
    {.name = "thr", .text = "0.5"},
}};
// the upper limit, a signal: vmax·Vt
constexpr std::array<ParamDecl<Fz>, 1> hi_k {{{.name = "k", .text = "vmax"}}};
constexpr std::array<ParamDecl<Fz>, 2> lf_p {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.3"},
}};

// ---- PV: e = pref − Δω → pi_vl(e, vmin, vmax·Vt, dip) → pm -------------
constexpr std::array<BlockDecl<Fz>, 6> pv_blocks {{
    {.id = "e", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "dip", .kernel = Kernel::select_switch, .params = dip_thr},
    {.id = "d", .kernel = Kernel::sum, .state = "dip", .signs = "+"},
    {.id = "hi", .kernel = Kernel::gain, .params = hi_k},
    {.id = "k", .kernel = Kernel::pi_vl, .params = pivl_p, .state = "x"},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 13> pv_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "dw", .to = "e.in2"},
    {.from = "zero", .to = "dip.in"},
    {.from = "one", .to = "dip.in2"},
    {.from = "vt", .to = "dip.in3"},
    {.from = "dip.out", .to = "d.in"},
    {.from = "vt", .to = "hi.in"},
    {.from = "e.out", .to = "k.in"},
    {.from = "lo", .to = "k.in2"},
    {.from = "hi.out", .to = "k.in3"},
    {.from = "d.out", .to = "k.in4"},
    {.from = "k.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Fz> pv_graph {.model = "kpvl",
                                  .fields = fz_fields,
                                  .inputs = fz_in,
                                  .outputs = fz_out,
                                  .blocks = pv_blocks,
                                  .edges = pv_edges};
static_assert(graph_ok(pv_graph));

constexpr std::array<ParamDecl<Fz>, 1> k_zero {{{.name = "k", .text = "0"}}};

// ---- LF: pref − Δω → lag_freeze (limited [vmin, vmax]) and a free one
//          on Vt, frozen by the dip; pm = the limited lag ------------------
template<LimitKind L>
struct LfBlocks
{
  static constexpr std::array<BlockDecl<Fz>, 7> blocks {{
      {.id = "e", .kernel = Kernel::sum, .signs = "+-"},
      {.id = "dip", .kernel = Kernel::select_switch, .params = dip_thr},
      {.id = "d", .kernel = Kernel::sum, .state = "dip", .signs = "+"},
      {.id = "l",
       .kernel = Kernel::lag_freeze,
       .params = lf_p,
       .limit = L,
       .lim_min = {.name = "min", .text = "vmin"},
       .lim_max = {.name = "max", .text = "vmax"},
       .state = "x"},
      {.id = "lv", .kernel = Kernel::lag_freeze, .params = lf_p, .state = "v"},
      {.id = "z", .kernel = Kernel::gain, .params = k_zero},
      {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
  }};
};
constexpr std::array<EdgeDecl, 14> lf_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "dw", .to = "e.in2"},
    {.from = "zero", .to = "dip.in"},
    {.from = "one", .to = "dip.in2"},
    {.from = "vt", .to = "dip.in3"},
    {.from = "dip.out", .to = "d.in"},
    {.from = "e.out", .to = "l.in"},
    {.from = "d.out", .to = "l.in2"},
    {.from = "vt", .to = "lv.in"},
    {.from = "d.out", .to = "lv.in2"},
    {.from = "l.out", .to = "o.in"},
    {.from = "lv.out", .to = "z.in"},
    {.from = "z.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Fz> lf_graph {
    .model = "klf",
    .fields = fz_fields,
    .inputs = lf_in,
    .outputs = fz_out,
    .blocks = LfBlocks<LimitKind::nonwindup>::blocks,
    .edges = lf_edges};
static_assert(graph_ok(lf_graph));

using Devs = std::vector<std::pair<const GraphDecl<Fz>*, Fz>>;

Fz fz(std::string name, Uid gen, double vmin = 0.0, double vmax = 5.0)
{
  return {
      .name = std::move(name), .generator = gen, .vmin = vmin, .vmax = vmax};
}

std::expected<std::unique_ptr<Simulation>, std::string> build(const Devs& d)
{
  return build_k_all(with_graph_devices(d));
}

/// k_all plus a fault at bus B4 0.2–0.3 s (x = 0.02 p.u.).
std::expected<std::unique_ptr<Simulation>, std::string> build_fault(
    const Devs& d)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  dyn->event_array.push_back({.uid = 1,
                              .name = "f",
                              .time = 0.2,
                              .type = "bus_fault",
                              .bus = 4,
                              .x = 0.02});
  dyn->event_array.push_back(
      {.uid = 2, .name = "c", .time = 0.3, .type = "clear_fault", .bus = 4});
  return Simulation::build(*net, *dyn, with_graph_devices(d));
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

std::size_t column(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

/// Most |Δx| between consecutive samples where the dip column is 1, and
/// the number of such pairs.
std::pair<double, int> frozen_drift(const Trajectory& tr,
                                    std::size_t dip,
                                    std::size_t x)
{
  double worst = 0.0;
  int pairs = 0;
  for (std::size_t s = 1; s < tr.z.size(); ++s) {
    if (tr.z[s - 1][dip] > 0.5 && tr.z[s][dip] > 0.5) {
      worst = std::max(worst, std::abs(tr.z[s][x] - tr.z[s - 1][x]));
      ++pairs;
    }
  }
  return {worst, pairs};
}

}  // namespace

TEST_CASE("pi_vl and lag_freeze: Jacobian, every mode, steady state")  // NOLINT
{
  const auto mk_pv = [] { return build({{&pv_graph, fz("p6", 6, 0.0, 5.0)}}); };
  const auto mk_lf = [] { return build({{&lf_graph, fz("l6", 6, 0.0, 5.0)}}); };
  const std::array<std::function<decltype(mk_pv())()>, 2> mks {mk_pv, mk_lf};
  for (const auto& mk : mks) {
    auto sim = mk();
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-8);
    check_case(**sim);
  }
  {
    auto sim = mk_pv();
    REQUIRE(sim.has_value());
    const auto& s = **sim;
    CHECK(value(s, "p6.x") == doctest::Approx(value(s, "p6.pm")));
    CHECK(value(s, "p6.dip") == doctest::Approx(0.0));
  }
  {
    auto sim = mk_lf();
    REQUIRE(sim.has_value());
    const auto& s = **sim;
    CHECK(value(s, "l6.x") == doctest::Approx(value(s, "l6.pm")));
    const double vt = std::hypot(value(s, "B6.vr"), value(s, "B6.vi"));
    CHECK(value(s, "l6.v") == doctest::Approx(vt));
  }
  // pi_vl: clamp 2 + hold 1 + freeze 1; lag_freeze: freeze 1 (twice) +
  // non-windup 2.  A root that does not switch from the initial mode is
  // skipped by check_each_mode.
  CHECK(check_each_mode(mk_pv, "p6") >= 3);
  CHECK(check_each_mode(mk_lf, "l6") >= 3);
}

TEST_CASE("pi_vl and lag_freeze: init errors name the block")  // NOLINT
{
  // pm above vmax: the backward initialisation reports it
  auto pv = build({{&pv_graph, fz("p6", 6, 0.0, 0.1)}});
  REQUIRE_FALSE(pv.has_value());
  CHECK(pv.error().find("'k'") != std::string::npos);
  auto lf = build({{&lf_graph, fz("l6", 6, 0.0, 0.1)}});
  REQUIRE_FALSE(lf.has_value());
  CHECK(lf.error().find("'l'") != std::string::npos);
}

TEST_CASE("pi_vl and lag_freeze: states hold while frozen")  // NOLINT
{
  SimulationOptions opts;
  opts.t_end = 1.5;
  opts.output_dt = 0.002;
  SUBCASE("pi_vl")
  {
    auto sim = build_fault({{&pv_graph, fz("p6", 6, 0.0, 5.0)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto [drift, pairs] =
        frozen_drift(tr, column(**sim, "p6.dip"), column(**sim, "p6.x"));
    REQUIRE(pairs > 10);  // the fault drives Vt below 0.8 p.u.
    CHECK(drift < 1e-12);  // the corrector's round-off only
    // the integrator moves after the dip (Δω ≠ 0 drives it)
    const auto x = column(**sim, "p6.x");
    CHECK(std::abs(tr.z.back()[x] - tr.z.front()[x]) > 1e-6);
  }
  SUBCASE("lag_freeze")
  {
    auto sim = build_fault({{&lf_graph, fz("l6", 6, 0.0, 5.0)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto dip = column(**sim, "l6.dip");
    for (const std::string_view st : {"l6.x", "l6.v"}) {
      CAPTURE(st);
      const auto [drift, pairs] = frozen_drift(tr, dip, column(**sim, st));
      REQUIRE(pairs > 10);
      CHECK(drift < 1e-12);  // the corrector's round-off only
    }
    // the free lag on Vt recovers towards Vt after the dip
    const auto v = column(**sim, "l6.v");
    CHECK(std::abs(tr.z.back()[v] - tr.z.front()[v]) < 0.05);
  }
}
