// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Root hold policy of the limiters and anti-windup (RootPolicy::held):
 * the native output clamp and non-windup helpers (control_dae.hpp, used
 * by SEXS, IEEET1, TGOV1, STAB1, SVC, HYGOV, IEEEG1 and the lag /
 * integrator blocks) and the block kernels that had no hold (table,
 * timer).  Each hovers at its threshold ± {0.1, 0.5, 0.9}·mode_hold for 200
 * points (root_hover.hpp): one mode change, the mask held, a genuine exit
 * detected; without the hold the mode changes at every point.
 */
#include <array>
#include <expected>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "root_hover.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::check_hover_holds;
using gtopt::stab::test::global_root;
using gtopt::stab::test::Hover;
using gtopt::stab::test::hover_toggles_without_hold;
using gtopt::stab::test::with_graph_devices;

namespace
{

/// An output clamp on u (roots 0, 1) and a non-windup state x driven by
/// f = u (roots 2, 3), as the native controllers use them.
class LimiterToy final : public DaeDevice
{
public:
  LimiterToy()
  {
    m_clamp_.vmin = -1.0;
    m_clamp_.vmax = 1.0;
    m_nw_.vmin = -2.0;
    m_nw_.vmax = 2.0;
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "limiter_toy";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_u_ = problem.add_var("toy.u", VarKind::differential, 1.0);
    m_x_ = problem.add_var("toy.x", VarKind::differential, 1.0);
  }
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> /*phi*/) const override
  {
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_u_), m_u_, 0.0);
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    m_clamp_.roots(z[m_u_.pos()], g.subspan(0, 2));
    m_nw_.roots(z[m_x_.pos()], z[m_u_.pos()], g.subspan(2, 2));
  }
  bool on_root(int k, double /*t*/, std::span<double> z) override
  {
    if (k < 2) {
      return m_clamp_.on_root(k);
    }
    const double f = z[m_u_.pos()];  // the drive: u
    return m_nw_.on_root(k - 2, z[m_x_.pos()], f, mode_hold_tol());
  }
  bool update_modes(double /*t*/, std::span<const double> z) override
  {
    const bool a = m_clamp_.update(z[m_u_.pos()], mode_hold_tol());
    const bool b = m_nw_.update(z[m_x_.pos()], z[m_u_.pos()], mode_hold_tol());
    return a || b;
  }
  [[nodiscard]] int root_hold_sign(int k) const override
  {
    return k < 2 ? OutputClamp::hold_sign() : m_nw_.hold_sign();
  }
  [[nodiscard]] RootPolicy root_policy(int k) const override
  {
    return k < 2 ? OutputClamp::policy() : NonWindup::policy();
  }
  [[nodiscard]] int clamp_mode() const noexcept { return m_clamp_.mode; }
  [[nodiscard]] int nw_mode() const noexcept { return m_nw_.mode; }
  [[nodiscard]] VarIdx var_u() const noexcept { return m_u_; }
  [[nodiscard]] VarIdx var_x() const noexcept { return m_x_; }

private:
  std::string m_name_ {"toy"};
  OutputClamp m_clamp_ {};
  NonWindup m_nw_ {};
  VarIdx m_u_ {};
  VarIdx m_x_ {};
};

struct ToyProblem
{
  std::unique_ptr<DaeProblem> pb {};
  LimiterToy* toy {nullptr};
};

ToyProblem make_toy()
{
  ToyProblem t;
  t.pb = std::make_unique<DaeProblem>();
  auto d = std::make_unique<LimiterToy>();
  t.toy = d.get();
  t.pb->add_device(std::move(d));
  auto r = t.pb->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return t;
}

// A table (x 0, 1, 2) and a timer (thr 1) on one algebraic input u.
struct Hg
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 2> hg_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "c", .endpoint = "const", .param = "0.5"},
}};
constexpr std::array<SignalDecl, 1> hg_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Hg>, 8> hg_pts {{
    {.name = "x1", .text = "0"},
    {.name = "y1", .text = "0"},
    {.name = "x2", .text = "1"},
    {.name = "y2", .text = "1"},
    {.name = "x3", .text = "2"},
    {.name = "y3", .text = "1.5"},
    {.name = "x4", .text = "3"},
    {.name = "y4", .text = "2"},
}};
constexpr std::array<ParamDecl<Hg>, 2> hg_thr {{
    {.name = "thr", .text = "1"},
    {.name = "t_reset", .text = "0.001"},
}};
constexpr std::array<ParamDecl<Hg>, 1> hg_k0 {{{.name = "k", .text = "0"}}};
constexpr std::array<BlockDecl<Hg>, 6> hg_blocks {{
    {.id = "u", .kernel = Kernel::sum, .state = "u", .signs = "+"},
    {.id = "tb", .kernel = Kernel::table, .params = hg_pts},
    {.id = "tm", .kernel = Kernel::timer, .params = hg_thr, .state = "tpu"},
    {.id = "k0", .kernel = Kernel::gain, .params = hg_k0},
    {.id = "k1", .kernel = Kernel::gain, .params = hg_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+++"},
}};
constexpr std::array<EdgeDecl, 9> hg_edges {{
    {.from = "c", .to = "u.in"},
    {.from = "u.out", .to = "tb.in"},
    {.from = "u.out", .to = "tm.in"},
    {.from = "tb.out", .to = "k0.in"},
    {.from = "tm.out", .to = "k1.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "k1.out", .to = "o.in3"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Hg> hg_graph {.model = "khold",
                                  .inputs = hg_in,
                                  .outputs = hg_out,
                                  .blocks = hg_blocks,
                                  .edges = hg_edges};
static_assert(graph_ok(hg_graph));

}  // namespace

TEST_CASE("Root hold: the native output clamp hovering at vmax")  // NOLINT
{
  auto t = make_toy();
  auto& pb = *t.pb;
  auto& toy = *t.toy;
  std::vector<double> z(static_cast<std::size_t>(pb.size()), 0.0);
  const auto iu = toy.var_u().pos();
  const Hover h {
      .pb = &pb,
      .z = &z,
      .root = global_root(pb, &toy, 0),
      .place = [&](double x) { z[iu] = 1.0 + x; },
      .in_mode = [&] { return toy.clamp_mode() > 0; },
      .enter = 1e-6,
  };
  check_hover_holds(h);
  CHECK(hover_toggles_without_hold(h) >= 19);
}

TEST_CASE("Root hold: the non-windup release hovering at f = 0")  // NOLINT
{
  // x on its upper bound, f = u hovering at 0: the release is held
  auto t = make_toy();
  auto& pb = *t.pb;
  auto& toy = *t.toy;
  std::vector<double> z(static_cast<std::size_t>(pb.size()), 0.0);
  const auto iu = toy.var_u().pos();
  z[toy.var_x().pos()] = 2.0;
  const Hover h {
      .pb = &pb,
      .z = &z,
      .root = global_root(pb, &toy, 2),
      .place = [&](double x) { z[iu] = x; },
      .in_mode = [&] { return toy.nw_mode() > 0; },
      .enter = 1e-6,
  };
  check_hover_holds(h);
  CHECK(hover_toggles_without_hold(h) >= 19);
  // free, the bound roots guard the state itself: not masked.  The
  // hover above ends on the held side (+0.5·tol at x = 2, f > 0); a
  // non-windup state is released only by its drive turning back (f < 0),
  // so the drive is reversed before the free mode is checked
  z[iu] = -0.5;
  (void)pb.update_modes(0.0, z);
  CHECK(toy.nw_mode() == 0);
  CHECK(toy.root_hold_sign(2) == 0);
  CHECK(toy.root_hold_sign(3) == 0);
}

TEST_CASE("Root hold: table and timer blocks hovering at an edge")  // NOLINT
{
  auto sim = build_k_all(
      with_graph_devices(std::vector<std::pair<const GraphDecl<Hg>*, Hg>> {
          {&hg_graph, Hg {.name = "h6", .generator = 6}},
      }));
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const BlockDiagramDae* dev = nullptr;
  for (const auto& d : pb.devices()) {
    if (d->name() == "h6") {
      dev = dynamic_cast<const BlockDiagramDae*>(d.get());
    }
  }
  REQUIRE(dev != nullptr);
  const int iu = (*sim)->var_index("h6.u");
  REQUIRE(iu >= 0);
  // local roots: the table's two edges first, then the timer
  int k_table = -1;
  int k_timer = -1;
  for (int k = 0; k < dev->num_roots(); ++k) {
    if (dev->root_policy(k).reason.starts_with("table")) {
      k_table = k_table < 0 ? k : k_table;
    } else if (dev->root_policy(k).reason.starts_with("in - thr")) {
      k_timer = k;
    }
  }
  REQUIRE(k_table >= 0);
  REQUIRE(k_timer >= 0);
  struct Spec
  {
    const char* block;
    int local;
    int entered;  ///< the block mode once the quantity is above 1
  };
  // entering segment 2 of the table (u above x2 = 1), its lower edge
  // (the first root, u − x2) is the one at the surface
  for (const auto& sp : {Spec {.block = "tb", .local = k_table, .entered = 2},
                         Spec {.block = "tm", .local = k_timer, .entered = 1}})
  {
    CAPTURE(sp.block);
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    (void)pb.update_modes(0.0, z);
    CHECK(dev->root_policy(sp.local).kind == RootHold::hold);
    const Hover h {
        .pb = &pb,
        .z = &z,
        .root = global_root(pb, dev, sp.local),
        .place = [&](double x) { z[static_cast<std::size_t>(iu)] = 1.0 + x; },
        .in_mode = [&]
        { return dev->block_mode(sp.block).value_or(-1) == sp.entered; },
        .enter = 1e-6,
    };
    check_hover_holds(h);
    CHECK(hover_toggles_without_hold(h) >= 19);
  }
}

TEST_CASE("Root hold: every kernel with roots declares a policy")  // NOLINT
{
  // the kernels with zero-crossing functions (block_roots) and their
  // local roots; sqrt keeps its own hysteresis
  struct K
  {
    Kernel kernel;
    LimitKind limit;
    int roots;
  };
  constexpr std::array ks {
      K {.kernel = Kernel::lag, .limit = LimitKind::nonwindup, .roots = 2},
      K {.kernel = Kernel::integrator,
         .limit = LimitKind::nonwindup,
         .roots = 2},
      K {.kernel = Kernel::exciter_field_vl,
         .limit = LimitKind::none,
         .roots = 2},
      K {.kernel = Kernel::limiter, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::max_gate, .limit = LimitKind::none, .roots = 1},
      K {.kernel = Kernel::min_gate, .limit = LimitKind::none, .roots = 1},
      K {.kernel = Kernel::select_switch, .limit = LimitKind::none, .roots = 1},
      K {.kernel = Kernel::freeze_integrator,
         .limit = LimitKind::none,
         .roots = 1},
      K {.kernel = Kernel::timer, .limit = LimitKind::none, .roots = 1},
      K {.kernel = Kernel::sqrt, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::deadband, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::var_clamp, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::table, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::rate_limiter, .limit = LimitKind::none, .roots = 2},
      K {.kernel = Kernel::pi, .limit = LimitKind::none, .roots = 3},
      K {.kernel = Kernel::rate_integrator,
         .limit = LimitKind::nonwindup,
         .roots = 4},
      K {.kernel = Kernel::pi_vl, .limit = LimitKind::none, .roots = 4},
      K {.kernel = Kernel::lag_freeze,
         .limit = LimitKind::nonwindup,
         .roots = 3},
  };
  for (const auto& kk : ks) {
    for (int k = 0; k < kk.roots; ++k) {
      const auto p =
          BlockDiagramDae::kernel_root_policy(kk.kernel, kk.limit, k);
      CAPTURE(static_cast<int>(kk.kernel));
      CAPTURE(k);
      CHECK(p.declared());
      CHECK(
          p.kind
          == (kk.kernel == Kernel::sqrt ? RootHold::no_hold : RootHold::hold));
    }
  }
}
