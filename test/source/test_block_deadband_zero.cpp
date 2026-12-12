// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * deadband with lo == hi (dbd1 = dbd2 = 0, the REEC default): no band,
 * out = in − lo.  With the clamp roots of a real band the two crossings
 * meet at one point; an input that starts at 0 (a steady state) or passes
 * back through it could leave the mode at 0 and hold the output at 0
 * while the input was away from the band.  The zero-wide band has no
 * modes and no roots:
 *  - FD Jacobian at the steady state;
 *  - through a fault out tracks in = Vt − lag(Vt) (both signs, back to
 *    0) to the Newton tolerance.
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

struct Db
{
  std::string name {};
  Uid generator {unknown_uid};
  double band {0.0};
};

constexpr std::array<FieldDecl<Db>, 1> db_fields {{
    {.name = "band", .get = [](const Db& p) { return p.band; }},
}};
constexpr std::array<SignalDecl, 3> db_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
    {.id = "zero", .endpoint = "const", .param = "0"},
}};
constexpr std::array<SignalDecl, 1> db_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Db>, 2> db_lag {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.05"},
}};
constexpr std::array<ParamDecl<Db>, 2> db_band {{
    {.name = "lo", .text = "band"},
    {.name = "hi", .text = "band"},
}};
constexpr std::array<ParamDecl<Db>, 1> db_k0 {{{.name = "k", .text = "0"}}};
// d = Vt − lag(Vt) (0 at the steady state), o = db(d), into pm by a gain 0
constexpr std::array<BlockDecl<Db>, 6> db_blocks {{
    {.id = "l", .kernel = Kernel::lag, .params = db_lag, .state = "l"},
    {.id = "d", .kernel = Kernel::sum, .state = "d", .signs = "+-+"},
    {.id = "b", .kernel = Kernel::deadband, .params = db_band},
    {.id = "o", .kernel = Kernel::sum, .state = "o", .signs = "+"},
    {.id = "kz", .kernel = Kernel::gain, .params = db_k0},
    {.id = "p", .kernel = Kernel::sum, .state = "pm", .signs = "+++"},
}};
constexpr std::array<EdgeDecl, 11> db_edges {{
    {.from = "vt", .to = "l.in"},
    {.from = "vt", .to = "d.in"},
    {.from = "l.out", .to = "d.in2"},
    {.from = "d.out", .to = "b.in"},
    {.from = "b.out", .to = "o.in"},
    {.from = "o.out", .to = "kz.in"},
    {.from = "pref", .to = "p.in"},
    {.from = "kz.out", .to = "p.in2"},
    {.from = "zero", .to = "p.in3"},
    {.from = "p.out", .to = "pm"},
    {.from = "zero", .to = "d.in3"},
}};
constexpr GraphDecl<Db> db_graph {.model = "kdb",
                                  .fields = db_fields,
                                  .inputs = db_in,
                                  .outputs = db_out,
                                  .blocks = db_blocks,
                                  .edges = db_edges};
static_assert(graph_ok(db_graph));

/// k_all plus a fault at bus B4 0.2–0.3 s (x = 0.02 p.u.).
std::expected<std::unique_ptr<Simulation>, std::string> build(const Db& p)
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
          std::vector<std::pair<const GraphDecl<Db>*, Db>> {{&db_graph, p}}));
}

std::size_t column(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

}  // namespace

TEST_CASE("deadband lo == hi: Jacobian at the steady state")  // NOLINT
{
  auto sim = build(Db {.name = "d6", .generator = 6});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
  CHECK(std::abs(z[column(s, "d6.d")]) < 1e-12);
  check_fd(s.problem(), z, 0.0);
}

TEST_CASE("deadband lo == hi: out = in − lo through a fault")  // NOLINT
{
  for (const double band : {0.0, 0.01}) {
    CAPTURE(band);
    auto sim = build(Db {.name = "d6", .generator = 6, .band = band});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    SimulationOptions o;
    o.t_end = 0.8;
    o.output_dt = 0.001;
    Trajectory tr;
    const auto rep = s.run(o, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto id = column(s, "d6.d");
    const auto io = column(s, "d6.o");
    double e = 0.0;
    double lo = 0.0;
    double hi = 0.0;
    for (const auto& z : tr.z) {
      e = std::max(e, std::abs(z[io] - (z[id] - band)));
      lo = std::min(lo, z[id]);
      hi = std::max(hi, z[id]);
    }
    CHECK(lo < -0.01);  // the input swings both ways
    CHECK(hi > 0.01);
    CHECK(e < 1e-9);
  }
}
