// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * sqrt with eps > 0 (the circle current limit √(Imax² − I²)): out = 0
 * until in rises above eps, √in until it falls below eps/2.  While the
 * priority command sits on Imax the argument is 0 only up to rounding,
 * and √ turns ±1 ulp into ~1e-8 of noise on an algebraic unknown, above
 * a tight Newton tolerance: the step size crawls to h_min.
 *  - eps = 0 is the plain √max(in, 0) (and fails at this tolerance:
 *    h_min at the departure, reported);
 *  - FD Jacobian in both modes;
 *  - through a fault the argument leaves 0 and returns to it: with
 *    eps > 0 the run completes at rtol 1e-8 / atol 1e-9 and
 *    |out − √max(in, 0)| ≤ √eps at every sample.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <expected>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_fd;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Sq
{
  std::string name {};
  Uid generator {unknown_uid};
  double eps {1e-12};
};

constexpr std::array<FieldDecl<Sq>, 1> sq_fields {{
    {.name = "eps", .get = [](const Sq& p) { return p.eps; }},
}};
constexpr std::array<SignalDecl, 6> sq_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
    {.id = "c_hi", .endpoint = "const", .param = "1.1"},
    {.id = "c_lo", .endpoint = "const", .param = "-1.1"},
    {.id = "c_i2", .endpoint = "const", .param = "1.21"},
    {.id = "zero", .endpoint = "const", .param = "0"},
}};
constexpr std::array<SignalDecl, 1> sq_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Sq>, 1> sq_k2 {{{.name = "k", .text = "2"}}};
constexpr std::array<ParamDecl<Sq>, 1> sq_eps {{
    {.name = "eps", .text = "eps"},
}};
constexpr std::array<ParamDecl<Sq>, 1> sq_k0 {{{.name = "k", .text = "0"}}};
// i = clamp(2·Vt, ±1.1) (on 1.1 at Vt ≈ 1, free in a fault);
// s = √(1.21 − i²), reaching pm through a gain 0
constexpr std::array<BlockDecl<Sq>, 9> sq_blocks {{
    {.id = "w", .kernel = Kernel::gain, .params = sq_k2},
    {.id = "c", .kernel = Kernel::var_clamp},
    {.id = "i", .kernel = Kernel::sum, .state = "i", .signs = "+"},
    {.id = "i2", .kernel = Kernel::product},
    {.id = "a", .kernel = Kernel::sum, .state = "a", .signs = "+-"},
    {.id = "r", .kernel = Kernel::sqrt, .params = sq_eps},
    {.id = "s", .kernel = Kernel::sum, .state = "s", .signs = "+"},
    {.id = "kz", .kernel = Kernel::gain, .params = sq_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+++"},
}};
constexpr std::array<EdgeDecl, 16> sq_edges {{
    {.from = "vt", .to = "w.in"},
    {.from = "w.out", .to = "c.in"},
    {.from = "c_lo", .to = "c.in2"},
    {.from = "c_hi", .to = "c.in3"},
    {.from = "c.out", .to = "i.in"},
    {.from = "i.out", .to = "i2.in"},
    {.from = "i.out", .to = "i2.in2"},
    {.from = "c_i2", .to = "a.in"},
    {.from = "i2.out", .to = "a.in2"},
    {.from = "a.out", .to = "r.in"},
    {.from = "r.out", .to = "s.in"},
    {.from = "s.out", .to = "kz.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "kz.out", .to = "o.in2"},
    {.from = "zero", .to = "o.in3"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Sq> sq_graph {.model = "ksq",
                                  .fields = sq_fields,
                                  .inputs = sq_in,
                                  .outputs = sq_out,
                                  .blocks = sq_blocks,
                                  .edges = sq_edges};
static_assert(graph_ok(sq_graph));

/// k_all plus a fault at bus B4 0.2–0.3 s (x = 0.02 p.u.).
std::expected<std::unique_ptr<Simulation>, std::string> build(const Sq& p)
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
  return Simulation::build(
      *net,
      *dyn,
      with_graph_devices(
          std::vector<std::pair<const GraphDecl<Sq>*, Sq>> {{&sq_graph, p}}));
}

std::size_t column(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

SimulationOptions tight()
{
  SimulationOptions o;
  o.t_end = 0.6;
  o.output_dt = 0.001;
  o.dae.rtol = 1e-8;
  o.dae.atol = 1e-9;
  o.dae.h_max = 1e-3;
  return o;
}

}  // namespace

TEST_CASE("sqrt eps: Jacobian in both modes")  // NOLINT
{
  auto sim = build(Sq {.name = "q6", .generator = 6});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  auto& pb = s.problem();
  std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
  const auto ia = column(s, "q6.a");
  const auto is = column(s, "q6.s");
  // at the steady state i is on 1.1 and the sqrt off (mode 0)
  CHECK(std::abs(z[ia]) < 1e-12);
  CHECK(z[is] == 0.0);
  SUBCASE("mode 0: out = 0, no dependence on in")
  {
    check_fd(pb, z, 0.0);
  }
  SUBCASE("mode 1: √in")
  {
    int first = -1;
    for (int k = 0; k < pb.num_roots(); ++k) {
      const auto [dev, local] = pb.root_owner(RootIdx {k});
      if (dev != nullptr && dev->name() == "q6") {
        first = k;
        break;
      }
    }
    REQUIRE(first >= 0);
    // the clamp first (2 roots), then the sqrt entry
    REQUIRE(pb.on_root(RootIdx {first + 2}, 0.0, z));
    z[ia] = 0.04;
    z[is] = 0.2;
    check_fd(pb, z, 0.0);
  }
}

TEST_CASE("sqrt eps: eps = 0 is the plain sqrt")  // NOLINT
{
  auto sim = build(Sq {.name = "q6", .generator = 6, .eps = 0.0});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  SimulationOptions o;
  o.t_end = 0.6;
  o.output_dt = 0.001;
  Trajectory tr;
  const auto rep = s.run(o, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ia = column(s, "q6.a");
  const auto is = column(s, "q6.s");
  double left = 0.0;
  for (const auto& z : tr.z) {
    // s and a are separate unknowns: equal to the Newton tolerance
    CHECK(std::abs(z[is] - std::sqrt(std::max(z[ia], 0.0))) < 1e-6);
    left = std::max(left, z[ia]);
  }
  CHECK(left > 0.1);  // the fault frees i
}

TEST_CASE("sqrt eps: through a fault at tight tolerance")  // NOLINT
{
  SUBCASE("eps = 1e-12: completes, |out − √in| ≤ √eps")
  {
    auto sim = build(Sq {.name = "q6", .generator = 6});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    Trajectory tr;
    const auto rep = s.run(tight(), tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ia = column(s, "q6.a");
    const auto is = column(s, "q6.s");
    double dev = 0.0;
    double left = 0.0;
    double back = 1.0;
    for (std::size_t k = 0; k < tr.z.size(); ++k) {
      const auto& z = tr.z[k];
      dev = std::max(dev, std::abs(z[is] - std::sqrt(std::max(z[ia], 0.0))));
      left = std::max(left, z[ia]);
      if (tr.t[k] > 0.55) {
        back = std::min(back, std::abs(z[ia]));
      }
    }
    CAPTURE(dev);
    CHECK(left > 0.1);  // the argument left 0 in the fault ...
    CHECK(back < 1e-12);  // ... and returned to it (i on 1.1 again)
    CHECK(dev <= 1e-6 + 1e-12);
  }
  SUBCASE("eps = 0 at the same tolerance (reported)")
  {
    auto sim = build(Sq {.name = "q6", .generator = 6, .eps = 0.0});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(tight(), tr);
    if (rep.has_value()) {
      MESSAGE("eps = 0 at rtol 1e-8: completes, ",
              rep->stats.rejected_newton,
              " Newton rejections");
    } else {
      MESSAGE("eps = 0 at rtol 1e-8: ", gtopt::stab::test::error_of(rep));
    }
  }
}
