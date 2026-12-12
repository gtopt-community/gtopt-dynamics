// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Fixed bug (repro for the BlockDiagramDae review): a select_switch whose
 * control sits exactly on its threshold.  The kernel is
 * out = in3 > thr ? in1 : in2, so in3 == thr must select in2.  But
 * initialize() resets every mode to 0 (= in1) and gen_update() leaves the
 * mode unchanged when in3 − thr == 0, so the switch starts (and, with a
 * constant control, stays) on in1.  Seen with the REEC_A Vref0 switch
 * (Vref0 = 0 against thr 0).  Fix: the initial mode comes from the
 * comparison at t = 0 (BlockDiagramDae::switch_mode_t0).
 */
#include <array>
#include <expected>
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
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Ss
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 5> ss_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "ctl", .endpoint = "const", .param = "0"},
    {.id = "one", .endpoint = "const", .param = "1"},
    {.id = "two", .endpoint = "const", .param = "2"},
    {.id = "zero", .endpoint = "const", .param = "0"},
}};
constexpr std::array<SignalDecl, 1> ss_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ss>, 1> ss_thr {{{.name = "thr", .text = "0"}}};
constexpr std::array<ParamDecl<Ss>, 1> ss_k0 {{{.name = "k", .text = "0"}}};
// sw = ctl > 0 ? 1 : 2 with ctl = 0: must be 2.  pm = pref + 0·sw.
constexpr std::array<BlockDecl<Ss>, 4> ss_blocks {{
    {.id = "sw", .kernel = Kernel::select_switch, .params = ss_thr},
    {.id = "so", .kernel = Kernel::sum, .state = "sw", .signs = "+"},
    {.id = "kz", .kernel = Kernel::gain, .params = ss_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+++"},
}};
constexpr std::array<EdgeDecl, 9> ss_edges {{
    {.from = "one", .to = "sw.in"},
    {.from = "two", .to = "sw.in2"},
    {.from = "ctl", .to = "sw.in3"},
    {.from = "sw.out", .to = "so.in"},
    {.from = "so.out", .to = "kz.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "kz.out", .to = "o.in2"},
    {.from = "zero", .to = "o.in3"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ss> ss_graph {.model = "kss",
                                  .inputs = ss_in,
                                  .outputs = ss_out,
                                  .blocks = ss_blocks,
                                  .edges = ss_edges};
static_assert(graph_ok(ss_graph));

}  // namespace

TEST_CASE(
    "select_switch: a control exactly at the threshold selects in2")  // NOLINT
{
  auto sim = build_k_all(
      with_graph_devices(std::vector<std::pair<const GraphDecl<Ss>*, Ss>> {
          {&ss_graph, Ss {.name = "s6", .generator = 6}},
      }));
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& s = **sim;
  const int i = s.var_index("s6.sw");
  REQUIRE(i >= 0);
  // in3 = thr = 0: not "in3 > thr", so in2 = 2
  CHECK(s.initial_state()[static_cast<std::size_t>(i)] == doctest::Approx(2.0));
}
