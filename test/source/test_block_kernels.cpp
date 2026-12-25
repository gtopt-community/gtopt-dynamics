// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The F5 block vocabulary (block_kernels.cpp), each kernel:
 *  - analytic Jacobian vs centred finite differences at the steady state,
 *    at a perturbed point and after switching EVERY one of its roots
 *    (each mode of every gate, clamp, deadband, table segment, switch,
 *    rate limit, PI hold, freeze);
 *  - the steady state it initialises to, against the formula;
 *  - its behaviour through a fault: rate limits respected, PI and
 *    rate-limited integrator limits held, lead_lag2 equal to the
 *    lead-lag cascade with the same polynomials.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <expected>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtlu/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::check_case;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Kp
{
  std::string name {};
  Uid generator {unknown_uid};
  double vmin {0.0};
  double vmax {5.0};
};

constexpr std::array<FieldDecl<Kp>, 2> kp_fields {{
    {.name = "vmin", .get = [](const Kp& p) { return p.vmin; }},
    {.name = "vmax", .get = [](const Kp& p) { return p.vmax; }},
}};
constexpr std::array<SignalDecl, 2> vt_pe {{
    {.id = "vt", .endpoint = "machine.vt"},
    {.id = "pe", .endpoint = "machine.pe"},
}};
constexpr std::array<SignalDecl, 1> y_out {{
    {.id = "y", .endpoint = "slot.probe.y"},
}};
constexpr std::array<ParamDecl<Kp>, 1> lag_t {{{.name = "t", .text = "0.2"}}};
constexpr std::array<ParamDecl<Kp>, 1> neg1 {{{.name = "k", .text = "-1"}}};
constexpr std::array<ParamDecl<Kp>, 2> db_p {{
    {.name = "lo", .text = "-0.1"},
    {.name = "hi", .text = "0.1"},
}};

// ---- A: algebraic kernels, each into its own lag ---------------------------
constexpr std::array<BlockDecl<Kp>, 17> a_blocks {{
    {.id = "gmax", .kernel = Kernel::max_gate},
    {.id = "gmin", .kernel = Kernel::min_gate},
    {.id = "prod", .kernel = Kernel::product},
    {.id = "div", .kernel = Kernel::divide},
    {.id = "sq", .kernel = Kernel::sqrt, .label = "sqrt"},
    {.id = "neg", .kernel = Kernel::gain, .params = neg1},
    {.id = "vc", .kernel = Kernel::var_clamp},
    {.id = "db", .kernel = Kernel::deadband, .params = db_p},
    {.id = "la", .kernel = Kernel::lag, .params = lag_t, .state = "a"},
    {.id = "lb", .kernel = Kernel::lag, .params = lag_t, .state = "b"},
    {.id = "lc", .kernel = Kernel::lag, .params = lag_t, .state = "c"},
    {.id = "ld", .kernel = Kernel::lag, .params = lag_t, .state = "d"},
    {.id = "le", .kernel = Kernel::lag, .params = lag_t, .state = "e"},
    {.id = "lf", .kernel = Kernel::lag, .params = lag_t, .state = "f"},
    {.id = "lg", .kernel = Kernel::lag, .params = lag_t, .state = "g"},
    {.id = "lp", .kernel = Kernel::lag, .params = lag_t, .state = "p"},
    {.id = "s", .kernel = Kernel::sum, .signs = "++++++++"},
}};
constexpr std::array<EdgeDecl, 31> a_edges {{
    {.from = "vt", .to = "gmax.in"},     {.from = "pe", .to = "gmax.in2"},
    {.from = "vt", .to = "gmin.in"},     {.from = "pe", .to = "gmin.in2"},
    {.from = "vt", .to = "prod.in"},     {.from = "pe", .to = "prod.in2"},
    {.from = "pe", .to = "div.in"},      {.from = "vt", .to = "div.in2"},
    {.from = "pe", .to = "sq.in"},       {.from = "vt", .to = "neg.in"},
    {.from = "pe", .to = "vc.in"},       {.from = "neg.out", .to = "vc.in2"},
    {.from = "vt", .to = "vc.in3"},      {.from = "pe", .to = "db.in"},
    {.from = "gmax.out", .to = "la.in"}, {.from = "gmin.out", .to = "lb.in"},
    {.from = "prod.out", .to = "lc.in"}, {.from = "div.out", .to = "ld.in"},
    {.from = "sq.out", .to = "le.in"},   {.from = "vc.out", .to = "lf.in"},
    {.from = "db.out", .to = "lg.in"},   {.from = "pe", .to = "lp.in"},
    {.from = "la.out", .to = "s.in"},    {.from = "lb.out", .to = "s.in2"},
    {.from = "lc.out", .to = "s.in3"},   {.from = "ld.out", .to = "s.in4"},
    {.from = "le.out", .to = "s.in5"},   {.from = "lf.out", .to = "s.in6"},
    {.from = "lg.out", .to = "s.in7"},   {.from = "lp.out", .to = "s.in8"},
    {.from = "s.out", .to = "y"},
}};
constexpr GraphDecl<Kp> a_graph {.model = "ka",
                                 .fields = kp_fields,
                                 .inputs = vt_pe,
                                 .outputs = y_out,
                                 .blocks = a_blocks,
                                 .edges = a_edges};
static_assert(graph_ok(a_graph));

// ---- B: table, switch, rate limiter, lead_lag2 (orders 2, 1, 0) and the
//         lead-lag cascades with the same polynomials -------------------------
constexpr std::array<ParamDecl<Kp>, 8> tab_p {{
    {.name = "x1", .text = "0.5"},
    {.name = "y1", .text = "0"},
    {.name = "x2", .text = "0.9"},
    {.name = "y2", .text = "0.2"},
    {.name = "x3", .text = "1.1"},
    {.name = "y3", .text = "1.0"},
    {.name = "x4", .text = "1.5"},
    {.name = "y4", .text = "1.2"},
}};
constexpr std::array<ParamDecl<Kp>, 1> sw_p {{{.name = "thr", .text = "0.5"}}};
constexpr std::array<ParamDecl<Kp>, 3> rl_p {{
    {.name = "t", .text = "0.05"},
    {.name = "rmin", .text = "-0.5"},
    {.name = "rmax", .text = "0.5"},
}};
// (1 + 0.2 s)(1 + 0.1 s) / ((1 + 0.5 s)(1 + 0.05 s))
constexpr std::array<ParamDecl<Kp>, 4> ll2_p {{
    {.name = "b1", .text = "0.3"},
    {.name = "b2", .text = "0.02"},
    {.name = "a1", .text = "0.55"},
    {.name = "a2", .text = "0.025"},
}};
constexpr std::array<ParamDecl<Kp>, 2> ll1_p {{
    {.name = "b1", .text = "0.1"},
    {.name = "a1", .text = "0.3"},
}};
constexpr std::array<ParamDecl<Kp>, 2> lla_p {{
    {.name = "t1", .text = "0.2"},
    {.name = "t2", .text = "0.5"},
}};
constexpr std::array<ParamDecl<Kp>, 2> llb_p {{
    {.name = "t1", .text = "0.1"},
    {.name = "t2", .text = "0.05"},
}};
constexpr std::array<ParamDecl<Kp>, 2> llc_p {{
    {.name = "t1", .text = "0.1"},
    {.name = "t2", .text = "0.3"},
}};
constexpr std::array<BlockDecl<Kp>, 17> b_blocks {{
    {.id = "tab", .kernel = Kernel::table, .params = tab_p},
    {.id = "sw", .kernel = Kernel::select_switch, .params = sw_p},
    {.id = "rl", .kernel = Kernel::rate_limiter, .params = rl_p, .state = "r"},
    {.id = "l2", .kernel = Kernel::lead_lag2, .params = ll2_p, .state = "q2"},
    {.id = "l1", .kernel = Kernel::lead_lag2, .params = ll1_p, .state = "q1"},
    {.id = "l0", .kernel = Kernel::lead_lag2, .state = "q0"},
    {.id = "lla", .kernel = Kernel::lead_lag, .params = lla_p, .state = "ca"},
    {.id = "llb", .kernel = Kernel::lead_lag, .params = llb_p, .state = "cb"},
    {.id = "llc", .kernel = Kernel::lead_lag, .params = llc_p, .state = "cc"},
    {.id = "lh", .kernel = Kernel::lag, .params = lag_t, .state = "h"},
    {.id = "li", .kernel = Kernel::lag, .params = lag_t, .state = "i"},
    {.id = "lj", .kernel = Kernel::lag, .params = lag_t, .state = "j"},
    {.id = "lk", .kernel = Kernel::lag, .params = lag_t, .state = "k"},
    {.id = "ll", .kernel = Kernel::lag, .params = lag_t, .state = "l"},
    {.id = "lm", .kernel = Kernel::lag, .params = lag_t, .state = "m"},
    {.id = "ln", .kernel = Kernel::lag, .params = lag_t, .state = "n"},
    {.id = "s", .kernel = Kernel::sum, .signs = "++++++++"},
}};
constexpr std::array<EdgeDecl, 27> b_edges {{
    {.from = "vt", .to = "tab.in"},     {.from = "pe", .to = "sw.in"},
    {.from = "vt", .to = "sw.in2"},     {.from = "vt", .to = "sw.in3"},
    {.from = "pe", .to = "rl.in"},      {.from = "pe", .to = "l2.in"},
    {.from = "pe", .to = "l1.in"},      {.from = "pe", .to = "l0.in"},
    {.from = "pe", .to = "lla.in"},     {.from = "lla.out", .to = "llb.in"},
    {.from = "pe", .to = "llc.in"},     {.from = "tab.out", .to = "lh.in"},
    {.from = "sw.out", .to = "li.in"},  {.from = "l2.out", .to = "lj.in"},
    {.from = "l1.out", .to = "lk.in"},  {.from = "l0.out", .to = "ll.in"},
    {.from = "llb.out", .to = "lm.in"}, {.from = "llc.out", .to = "ln.in"},
    {.from = "lh.out", .to = "s.in"},   {.from = "li.out", .to = "s.in2"},
    {.from = "rl.out", .to = "s.in3"},  {.from = "lj.out", .to = "s.in4"},
    {.from = "lk.out", .to = "s.in5"},  {.from = "ll.out", .to = "s.in6"},
    {.from = "lm.out", .to = "s.in7"},  {.from = "ln.out", .to = "s.in8"},
    {.from = "s.out", .to = "y"},
}};
constexpr GraphDecl<Kp> b_graph {.model = "kb",
                                 .fields = kp_fields,
                                 .inputs = vt_pe,
                                 .outputs = y_out,
                                 .blocks = b_blocks,
                                 .edges = b_edges};
static_assert(graph_ok(b_graph));

// ---- C: governors (backward initialisation through the kernel) -----------
constexpr std::array<SignalDecl, 3> gov_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "dw", .endpoint = "machine.dw"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> gov_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Kp>, 2> pi_p {{
    {.name = "kp", .text = "2"},
    {.name = "ki", .text = "5"},
}};
constexpr std::array<ParamDecl<Kp>, 3> ri_p {{
    {.name = "k", .text = "5"},
    {.name = "rmin", .text = "-0.1"},
    {.name = "rmax", .text = "0.1"},
}};
constexpr std::array<ParamDecl<Kp>, 2> fz_p {{
    {.name = "k", .text = "5"},
    {.name = "thr", .text = "2"},
}};
constexpr std::array<ParamDecl<Kp>, 1> vt_gain {{{.name = "k", .text = "0"}}};

template<Kernel K, std::size_t NP>
struct GovGraph
{
  static constexpr bool limits = K != Kernel::freeze_integrator;
  static constexpr std::array<BlockDecl<Kp>, 4> blocks(
      const std::array<ParamDecl<Kp>, NP>& p)
  {
    return {{
        {.id = "e", .kernel = Kernel::sum, .signs = "+-+"},
        {.id = "z", .kernel = Kernel::gain, .params = vt_gain},
        {.id = "k",
         .kernel = K,
         .params = p,
         .limit = limits ? LimitKind::nonwindup : LimitKind::none,
         .lim_min = {.name = "min", .text = "vmin"},
         .lim_max = {.name = "max", .text = "vmax"},
         .state = "x"},
        {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
    }};
  }
};

// e = pref − Δω + 0·vt; the freeze integrator reads vt on its freeze port
constexpr auto pi_blocks = GovGraph<Kernel::pi, 2>::blocks(pi_p);
constexpr auto ri_blocks = GovGraph<Kernel::rate_integrator, 3>::blocks(ri_p);
constexpr auto fz_blocks = GovGraph<Kernel::freeze_integrator, 2>::blocks(fz_p);
constexpr std::array<EdgeDecl, 7> gov_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "dw", .to = "e.in2"},
    {.from = "z.out", .to = "e.in3"},
    {.from = "vt", .to = "z.in"},
    {.from = "e.out", .to = "k.in"},
    {.from = "k.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr std::array<EdgeDecl, 8> fz_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "dw", .to = "e.in2"},
    {.from = "z.out", .to = "e.in3"},
    {.from = "vt", .to = "z.in"},
    {.from = "e.out", .to = "k.in"},
    {.from = "vt", .to = "k.in2"},
    {.from = "k.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Kp> pi_graph {.model = "kpi",
                                  .fields = kp_fields,
                                  .inputs = gov_in,
                                  .outputs = gov_out,
                                  .blocks = pi_blocks,
                                  .edges = gov_edges};
constexpr GraphDecl<Kp> ri_graph {.model = "kri",
                                  .fields = kp_fields,
                                  .inputs = gov_in,
                                  .outputs = gov_out,
                                  .blocks = ri_blocks,
                                  .edges = gov_edges};
constexpr GraphDecl<Kp> fz_graph {.model = "kfz",
                                  .fields = kp_fields,
                                  .inputs = gov_in,
                                  .outputs = gov_out,
                                  .blocks = fz_blocks,
                                  .edges = fz_edges};
static_assert(graph_ok(pi_graph));
static_assert(graph_ok(ri_graph));
static_assert(graph_ok(fz_graph));

// ---- M: machine signals qe, id, iq beside pe, Vt and It --------------------
constexpr std::array<SignalDecl, 8> m_in {{
    {.id = "pe", .endpoint = "machine.pe"},
    {.id = "qe", .endpoint = "machine.qe"},
    {.id = "id", .endpoint = "machine.id"},
    {.id = "iq", .endpoint = "machine.iq"},
    {.id = "vre", .endpoint = "machine.vt_re"},
    {.id = "vim", .endpoint = "machine.vt_im"},
    {.id = "ire", .endpoint = "machine.it_re"},
    {.id = "iim", .endpoint = "machine.it_im"},
}};
constexpr std::array<BlockDecl<Kp>, 9> m_blocks {{
    {.id = "l0", .kernel = Kernel::lag, .params = lag_t, .state = "pe"},
    {.id = "l1", .kernel = Kernel::lag, .params = lag_t, .state = "qe"},
    {.id = "l2", .kernel = Kernel::lag, .params = lag_t, .state = "id"},
    {.id = "l3", .kernel = Kernel::lag, .params = lag_t, .state = "iq"},
    {.id = "l4", .kernel = Kernel::lag, .params = lag_t, .state = "vre"},
    {.id = "l5", .kernel = Kernel::lag, .params = lag_t, .state = "vim"},
    {.id = "l6", .kernel = Kernel::lag, .params = lag_t, .state = "ire"},
    {.id = "l7", .kernel = Kernel::lag, .params = lag_t, .state = "iim"},
    {.id = "s", .kernel = Kernel::sum, .signs = "++++++++"},
}};
constexpr std::array<EdgeDecl, 17> m_edges {{
    {.from = "pe", .to = "l0.in"},
    {.from = "qe", .to = "l1.in"},
    {.from = "id", .to = "l2.in"},
    {.from = "iq", .to = "l3.in"},
    {.from = "vre", .to = "l4.in"},
    {.from = "vim", .to = "l5.in"},
    {.from = "ire", .to = "l6.in"},
    {.from = "iim", .to = "l7.in"},
    {.from = "l0.out", .to = "s.in"},
    {.from = "l1.out", .to = "s.in2"},
    {.from = "l2.out", .to = "s.in3"},
    {.from = "l3.out", .to = "s.in4"},
    {.from = "l4.out", .to = "s.in5"},
    {.from = "l5.out", .to = "s.in6"},
    {.from = "l6.out", .to = "s.in7"},
    {.from = "l7.out", .to = "s.in8"},
    {.from = "s.out", .to = "y"},
}};
constexpr GraphDecl<Kp> m_graph {.model = "km",
                                 .fields = kp_fields,
                                 .inputs = m_in,
                                 .outputs = y_out,
                                 .blocks = m_blocks,
                                 .edges = m_edges};
static_assert(graph_ok(m_graph));

// ---- FEX: the rectifier loading function on three segments --------------
// IN = k·|Vt| with k chosen so each FEX sits inside one segment
constexpr std::array<ParamDecl<Kp>, 1> fx_k1 {{{.name = "k", .text = "0.2"}}};
constexpr std::array<ParamDecl<Kp>, 1> fx_k2 {{{.name = "k", .text = "0.6"}}};
constexpr std::array<ParamDecl<Kp>, 1> fx_k3 {{{.name = "k", .text = "0.88"}}};
constexpr std::array<BlockDecl<Kp>, 10> fx_blocks {{
    {.id = "g1", .kernel = Kernel::gain, .params = fx_k1},
    {.id = "g2", .kernel = Kernel::gain, .params = fx_k2},
    {.id = "g3", .kernel = Kernel::gain, .params = fx_k3},
    {.id = "f1", .kernel = Kernel::rectifier_fex, .label = "FEX"},
    {.id = "f2", .kernel = Kernel::rectifier_fex, .label = "FEX"},
    {.id = "f3", .kernel = Kernel::rectifier_fex, .label = "FEX"},
    {.id = "l1", .kernel = Kernel::lag, .params = lag_t, .state = "x1"},
    {.id = "l2", .kernel = Kernel::lag, .params = lag_t, .state = "x2"},
    {.id = "l3", .kernel = Kernel::lag, .params = lag_t, .state = "x3"},
    {.id = "s", .kernel = Kernel::sum, .signs = "+++"},
}};
constexpr std::array<EdgeDecl, 13> fx_edges {{
    {.from = "vt", .to = "g1.in"},
    {.from = "vt", .to = "g2.in"},
    {.from = "vt", .to = "g3.in"},
    {.from = "g1.out", .to = "f1.in"},
    {.from = "g2.out", .to = "f2.in"},
    {.from = "g3.out", .to = "f3.in"},
    {.from = "f1.out", .to = "l1.in"},
    {.from = "f2.out", .to = "l2.in"},
    {.from = "f3.out", .to = "l3.in"},
    {.from = "l1.out", .to = "s.in"},
    {.from = "l2.out", .to = "s.in2"},
    {.from = "l3.out", .to = "s.in3"},
    {.from = "s.out", .to = "y"},
}};
constexpr std::array<SignalDecl, 1> fx_in {{
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr GraphDecl<Kp> fx_graph {.model = "kfx",
                                  .fields = kp_fields,
                                  .inputs = fx_in,
                                  .outputs = y_out,
                                  .blocks = fx_blocks,
                                  .edges = fx_edges};
static_assert(graph_ok(fx_graph));

// ---- exciter_field_vl: VE with a variable (signal) upper limit -----------
// TE VE' = 50 (vref − |Vt|) − VE between vmin and clip(vmax·|Vt|, vmin,
// 1e3): the upper limit falls with |Vt| in a fault while VE rises
constexpr std::array<SignalDecl, 2> ve_in {{
    {.id = "vref", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> ve_out {{
    {.id = "efd", .endpoint = "machine.efd"},
}};
constexpr std::array<ParamDecl<Kp>, 1> ve_ka {{{.name = "k", .text = "50"}}};
constexpr std::array<ParamDecl<Kp>, 1> ve_kup {{{.name = "k", .text = "vmax"}}};
constexpr std::array<ParamDecl<Kp>, 2> ve_p {{
    {.name = "ke", .text = "1"},
    {.name = "te", .text = "0.5"},
}};
constexpr std::array<BlockDecl<Kp>, 4> ve_blocks {{
    {.id = "err", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "ka", .kernel = Kernel::gain, .params = ve_ka},
    {.id = "up", .kernel = Kernel::gain, .params = ve_kup},
    {.id = "ve",
     .kernel = Kernel::exciter_field_vl,
     .params = ve_p,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "=1e3", .value = [](const Kp&) { return 1e3; }},
     .state = "ve"},
}};
constexpr std::array<EdgeDecl, 7> ve_edges {{
    {.from = "vref", .to = "err.in"},
    {.from = "vt", .to = "err.in2"},
    {.from = "err.out", .to = "ka.in"},
    {.from = "ka.out", .to = "ve.in"},
    {.from = "vt", .to = "up.in"},
    {.from = "up.out", .to = "ve.in2"},
    {.from = "ve.out", .to = "efd"},
}};
constexpr GraphDecl<Kp> ve_graph {.model = "kve",
                                  .fields = kp_fields,
                                  .inputs = ve_in,
                                  .outputs = ve_out,
                                  .blocks = ve_blocks,
                                  .edges = ve_edges};
static_assert(graph_ok(ve_graph));

constexpr std::array<SignalDecl, 2> pid_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "dw", .endpoint = "machine.dw"},
}};
// ---- a PID governor: Kp + Ki / s (pi) and Kd s / (1 + s Td) on the
// same error; the derivative is a zero branch of the backward init
constexpr std::array<ParamDecl<Kp>, 1> pid_r {{{.name = "k", .text = "20"}}};
constexpr std::array<ParamDecl<Kp>, 2> pid_pi {{
    {.name = "kp", .text = "2"},
    {.name = "ki", .text = "1"},
}};
constexpr std::array<ParamDecl<Kp>, 2> pid_d {{
    {.name = "k", .text = "0.5"},
    {.name = "t", .text = "0.1"},
}};
constexpr std::array<ParamDecl<Kp>, 2> pid_turb {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.5"},
}};
constexpr std::array<BlockDecl<Kp>, 6> pid_blocks {{
    {.id = "r", .kernel = Kernel::gain, .params = pid_r},
    {.id = "e", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "pi",
     .kernel = Kernel::pi,
     .params = pid_pi,
     .limit = LimitKind::nonwindup,
     .lim_min = {.name = "min", .text = "vmin"},
     .lim_max = {.name = "max", .text = "vmax"},
     .state = "x"},
    {.id = "d", .kernel = Kernel::washout, .params = pid_d, .state = "d"},
    {.id = "pid", .kernel = Kernel::sum, .signs = "++"},
    {.id = "turb", .kernel = Kernel::lag, .params = pid_turb, .state = "pm"},
}};
constexpr std::array<EdgeDecl, 9> pid_edges {{
    {.from = "dw", .to = "r.in"},
    {.from = "pref", .to = "e.in"},
    {.from = "r.out", .to = "e.in2"},
    {.from = "e.out", .to = "pi.in"},
    {.from = "e.out", .to = "d.in"},
    {.from = "pi.out", .to = "pid.in"},
    {.from = "d.out", .to = "pid.in2"},
    {.from = "pid.out", .to = "turb.in"},
    {.from = "turb.out", .to = "pm"},
}};
constexpr GraphDecl<Kp> pid_graph {.model = "kpid",
                                   .fields = kp_fields,
                                   .inputs = pid_in,
                                   .outputs = gov_out,
                                   .blocks = pid_blocks,
                                   .edges = pid_edges};
static_assert(graph_ok(pid_graph));
// ---- constants: the source's MVA base and const inputs with a value --------
constexpr std::array<SignalDecl, 4> k_in {{
    {.id = "mb", .endpoint = "machine.mbase"},
    {.id = "c", .endpoint = "const", .param = "2.5"},
    {.id = "cv", .endpoint = "const", .param = "vmax"},
    {.id = "c0", .endpoint = "const"},
}};
constexpr std::array<BlockDecl<Kp>, 5> k_blocks {{
    {.id = "la", .kernel = Kernel::lag, .params = lag_t, .state = "a"},
    {.id = "lb", .kernel = Kernel::lag, .params = lag_t, .state = "b"},
    {.id = "lc", .kernel = Kernel::lag, .params = lag_t, .state = "c"},
    {.id = "ld", .kernel = Kernel::lag, .params = lag_t, .state = "d"},
    {.id = "s", .kernel = Kernel::sum, .signs = "++++"},
}};
constexpr std::array<EdgeDecl, 9> k_edges {{
    {.from = "mb", .to = "la.in"},
    {.from = "c", .to = "lb.in"},
    {.from = "cv", .to = "lc.in"},
    {.from = "c0", .to = "ld.in"},
    {.from = "la.out", .to = "s.in"},
    {.from = "lb.out", .to = "s.in2"},
    {.from = "lc.out", .to = "s.in3"},
    {.from = "ld.out", .to = "s.in4"},
    {.from = "s.out", .to = "y"},
}};
constexpr GraphDecl<Kp> k_graph {.model = "kk",
                                 .fields = kp_fields,
                                 .inputs = k_in,
                                 .outputs = y_out,
                                 .blocks = k_blocks,
                                 .edges = k_edges};
static_assert(graph_ok(k_graph));
// ---- steady-state init: a linear multi-path sum and the Newton fallback ----
// pm = 0.8·a − 0.3·a with a = lag(pref): two linear chains from one root
constexpr std::array<ParamDecl<Kp>, 1> g08 {{{.name = "k", .text = "0.8"}}};
constexpr std::array<ParamDecl<Kp>, 1> g03 {{{.name = "k", .text = "0.3"}}};
constexpr std::array<BlockDecl<Kp>, 4> mp_blocks {{
    {.id = "la", .kernel = Kernel::lag, .params = lag_t, .state = "a"},
    {.id = "g1", .kernel = Kernel::gain, .params = g08},
    {.id = "g2", .kernel = Kernel::gain, .params = g03},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+-"},
}};
constexpr std::array<EdgeDecl, 6> mp_edges {{
    {.from = "pref", .to = "la.in"},
    {.from = "la.out", .to = "g1.in"},
    {.from = "la.out", .to = "g2.in"},
    {.from = "g1.out", .to = "o.in"},
    {.from = "g2.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
// pm = 0.3·a + a·|Vt|: the product is not a linear chain, so the
// backward pass fails and the steady-state Newton solves it
constexpr std::array<BlockDecl<Kp>, 4> nw_blocks {{
    {.id = "la", .kernel = Kernel::lag, .params = lag_t, .state = "a"},
    {.id = "g1", .kernel = Kernel::gain, .params = g03},
    {.id = "pr", .kernel = Kernel::product},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 7> nw_edges {{
    {.from = "pref", .to = "la.in"},
    {.from = "la.out", .to = "g1.in"},
    {.from = "la.out", .to = "pr.in"},
    {.from = "vt", .to = "pr.in2"},
    {.from = "g1.out", .to = "o.in"},
    {.from = "pr.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr std::array<SignalDecl, 2> init_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> init_only {{
    {.id = "pref", .endpoint = "init"},
}};
constexpr GraphDecl<Kp> mp_graph {.model = "kmp",
                                  .fields = kp_fields,
                                  .inputs = init_only,
                                  .outputs = gov_out,
                                  .blocks = mp_blocks,
                                  .edges = mp_edges};
constexpr GraphDecl<Kp> nw_graph {.model = "knw",
                                  .fields = kp_fields,
                                  .inputs = init_in,
                                  .outputs = gov_out,
                                  .blocks = nw_blocks,
                                  .edges = nw_edges};
static_assert(graph_ok(mp_graph));
static_assert(graph_ok(nw_graph));

// pm = lag(2·pref + washout(pref)): the washout branch reaches the init
// input too, but is 0 at the steady state (the zero-branch rule)
constexpr std::array<ParamDecl<Kp>, 1> g2k {{{.name = "k", .text = "2"}}};
constexpr std::array<ParamDecl<Kp>, 2> wo_p {{
    {.name = "k", .text = "0.7"},
    {.name = "t", .text = "0.5"},
}};
constexpr std::array<BlockDecl<Kp>, 4> zb_blocks {{
    {.id = "gk", .kernel = Kernel::gain, .params = g2k},
    {.id = "wo", .kernel = Kernel::washout, .params = wo_p, .state = "w"},
    {.id = "e", .kernel = Kernel::sum, .signs = "++"},
    {.id = "lg", .kernel = Kernel::lag, .params = lag_t, .state = "pm"},
}};
constexpr std::array<EdgeDecl, 6> zb_edges {{
    {.from = "pref", .to = "gk.in"},
    {.from = "pref", .to = "wo.in"},
    {.from = "gk.out", .to = "e.in"},
    {.from = "wo.out", .to = "e.in2"},
    {.from = "e.out", .to = "lg.in"},
    {.from = "lg.out", .to = "pm"},
}};
constexpr GraphDecl<Kp> zb_graph {.model = "kzb",
                                  .fields = kp_fields,
                                  .inputs = init_only,
                                  .outputs = gov_out,
                                  .blocks = zb_blocks,
                                  .edges = zb_edges};
static_assert(graph_ok(zb_graph));

using Devs = std::vector<std::pair<const GraphDecl<Kp>*, Kp>>;

std::expected<std::unique_ptr<Simulation>, std::string> build(const Devs& d)
{
  return build_k_all(with_graph_devices(d));
}

Kp kp(std::string name, Uid gen, double vmin = 0.0, double vmax = 5.0)
{
  return {
      .name = std::move(name), .generator = gen, .vmin = vmin, .vmax = vmax};
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

/// k_all plus a bolted fault at bus B4 0.2–0.3 s.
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

/// k_all with the exciter graph on GENROU 2 (its IEEET1 + STAB1
/// removed); `fault`: a bolted fault at B4 0.2–0.3 s.
std::expected<std::unique_ptr<Simulation>, std::string> build_ve(const Kp& p,
                                                                 bool fault)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  std::erase_if(dyn->ieeet1_array,
                [](const auto& e) { return e.generator == Uid {2}; });
  std::erase_if(dyn->stab1_array,
                [](const auto& e) { return e.generator == Uid {2}; });
  if (fault) {
    dyn->event_array.push_back({.uid = 1,
                                .name = "f",
                                .time = 0.2,
                                .type = "bus_fault",
                                .bus = 4,
                                .x = 0.02});
    dyn->event_array.push_back(
        {.uid = 2, .name = "c", .time = 0.3, .type = "clear_fault", .bus = 4});
  }
  return Simulation::build(
      *net, *dyn, with_graph_devices(Devs {{&ve_graph, p}}));
}

}  // namespace

TEST_CASE("Block kernels: Jacobian vs finite differences")  // NOLINT
{
  // A and B on GENROU (2) and the sixth-order machine (3); the governors
  // on GENSAL (6), one build each
  const Devs ab {
      {&a_graph, kp("a2", 2)},
      {&b_graph, kp("b2", 2)},
      {&a_graph, kp("a3", 3)},
      {&b_graph, kp("b3", 3)},
  };
  {
    auto sim = build(ab);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-8);
    check_case(**sim);
  }
  for (const auto* g : {&pi_graph, &ri_graph, &fz_graph}) {
    CAPTURE(g->model);
    auto sim = build({{g, kp("g6", 6)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-8);
    check_case(**sim);
  }
}

TEST_CASE("Block kernels: Jacobian in every mode")  // NOLINT
{
  // gates 1 + 1, var_clamp 2, deadband 2 (A); table 2, switch 1, rate
  // limiter 2 (B); pi 3, rate_integrator 4, freeze 1 (C).  A root that
  // does not switch from the initial mode (OutputClamp-style release
  // roots) is skipped by check_each_mode.
  const int a =
      check_each_mode([] { return build({{&a_graph, kp("a2", 2)}}); }, "a2");
  CHECK(a >= 5);
  const int b =
      check_each_mode([] { return build({{&b_graph, kp("b2", 2)}}); }, "b2");
  CHECK(b >= 5);
  const int p =
      check_each_mode([] { return build({{&pi_graph, kp("g6", 6)}}); }, "g6");
  CHECK(p >= 3);
  const int r =
      check_each_mode([] { return build({{&ri_graph, kp("g6", 6)}}); }, "g6");
  CHECK(r >= 4);
  const int f =
      check_each_mode([] { return build({{&fz_graph, kp("g6", 6)}}); }, "g6");
  CHECK(f == 1);
}

TEST_CASE(
    "Steady-state init: linear multi-path sum, Newton fallback")  // NOLINT
{
  SUBCASE("two linear chains from one lag: no Newton")
  {
    const long n0 = BlockDiagramDae::newton_init_count();
    auto sim = build({{&mp_graph, kp("m6", 6)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const double pm = value(**sim, "m6.pm");
    CHECK(value(**sim, "m6.a") == doctest::Approx(pm / 0.5));
    CHECK(BlockDiagramDae::newton_init_count() == n0);
    CHECK((*sim)->init_residual() < 1e-10);
  }
  SUBCASE("Kp path beside a washout branch: no Newton")
  {
    const long n0 = BlockDiagramDae::newton_init_count();
    auto sim = build({{&zb_graph, kp("z6", 6)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const double pm = value(**sim, "z6.pm");
    // pref = pm / 2; the washout state sits at k·pref (output 0)
    CHECK(value(**sim, "z6.w") == doctest::Approx(0.7 * pm / 2.0));
    CHECK(BlockDiagramDae::newton_init_count() == n0);
    CHECK((*sim)->init_residual() < 1e-10);
  }
  SUBCASE("a product on one path: the Newton fallback")
  {
    const long n0 = BlockDiagramDae::newton_init_count();
    auto sim = build({{&nw_graph, kp("n6", 6)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto& s = **sim;
    const double vt = std::hypot(value(s, "B6.vr"), value(s, "B6.vi"));
    const double pm = value(s, "n6.pm");
    CHECK(value(s, "n6.a") == doctest::Approx(pm / (0.3 + vt)).epsilon(1e-10));
    CHECK(BlockDiagramDae::newton_init_count() == n0 + 1);
    CHECK(s.init_residual() < 1e-10);
  }
}

TEST_CASE("Block kernels: steady state matches the formulas")  // NOLINT
{
  auto sim = build({{&a_graph, kp("a2", 2)}, {&b_graph, kp("b2", 2)}});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& s = **sim;
  const double pe = value(s, "a2.p");
  const double vr = value(s, "B2.vr");
  const double vi = value(s, "B2.vi");
  const double vt = std::hypot(vr, vi);
  REQUIRE(pe > 0.1);
  REQUIRE(vt > 0.9);
  CHECK(value(s, "a2.a") == doctest::Approx(std::max(vt, pe)));
  CHECK(value(s, "a2.b") == doctest::Approx(std::min(vt, pe)));
  CHECK(value(s, "a2.c") == doctest::Approx(vt * pe));
  CHECK(value(s, "a2.d") == doctest::Approx(pe / vt));
  CHECK(value(s, "a2.e") == doctest::Approx(std::sqrt(pe)));
  CHECK(value(s, "a2.f") == doctest::Approx(std::clamp(pe, -vt, vt)));
  CHECK(value(s, "a2.g") == doctest::Approx(pe - 0.1));
  // table: segment (0.9, 0.2)–(1.1, 1.0)
  const double tab =
      vt < 1.1 ? 0.2 + ((vt - 0.9) * 4.0) : 1.0 + ((vt - 1.1) * 0.5);
  CHECK(value(s, "b2.h") == doctest::Approx(tab));
  CHECK(value(s, "b2.i") == doctest::Approx(pe));  // vt > 0.5: in1
  CHECK(value(s, "b2.r") == doctest::Approx(pe));
  for (const auto* n : {"b2.j", "b2.k", "b2.l", "b2.m", "b2.n"}) {
    CAPTURE(n);
    CHECK(value(s, n) == doctest::Approx(pe));  // DC gain 1
  }
  CHECK(value(s, "b2.q2_d") == doctest::Approx(0.0));
}

TEST_CASE("Block graph constants: machine.mbase, const values")  // NOLINT
{
  // generator 2 (GENROU r2) has MBASE 150 MVA; vmax of the record is 5
  auto sim = build({{&k_graph, kp("k2", 2)}});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& s = **sim;
  CHECK(value(s, "k2.a") == doctest::Approx(150.0));
  CHECK(value(s, "k2.b") == doctest::Approx(2.5));
  CHECK(value(s, "k2.c") == doctest::Approx(5.0));
  CHECK(value(s, "k2.d") == doctest::Approx(0.0));
  CHECK(is_source_endpoint("machine.mbase"));
  CHECK(is_source_endpoint("converter.mbase"));
}

TEST_CASE("Block kernels: behaviour through a fault")  // NOLINT
{
  SimulationOptions opts;
  opts.t_end = 2.0;
  opts.output_dt = 0.002;

  SUBCASE("rate limiter slope and lead_lag2 = lead-lag cascades")
  {
    auto sim = build_fault({{&b_graph, kp("b2", 2)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto r = tr.series("b2.r");
    double slope = 0.0;
    for (std::size_t i = 1; i < r.size(); ++i) {
      slope =
          std::max(slope, std::abs(r[i] - r[i - 1]) / (tr.t[i] - tr.t[i - 1]));
    }
    CHECK(slope <= 0.5 * (1.0 + 1e-6));
    CHECK(slope > 0.4);  // the limit was reached
    // order 2 vs (1+0.2s)/(1+0.5s) · (1+0.1s)/(1+0.05s); order 1 vs
    // (1+0.1s)/(1+0.3s): the same filters, different realisations
    const auto j = tr.series("b2.j");
    const auto m = tr.series("b2.m");
    const auto k = tr.series("b2.k");
    const auto n = tr.series("b2.n");
    double d2 = 0.0;
    double d1 = 0.0;
    double span = 0.0;
    for (std::size_t i = 0; i < j.size(); ++i) {
      d2 = std::max(d2, std::abs(j[i] - m[i]));
      d1 = std::max(d1, std::abs(k[i] - n[i]));
      span = std::max(span, std::abs(j[i] - j.front()));
    }
    CHECK(span > 1e-2);  // the fault moved them
    CHECK(d2 < 2e-3 * std::max(1.0, span));
    CHECK(d1 < 2e-3 * std::max(1.0, span));
  }
  SUBCASE("PI and rate-limited integrator hold their limits")
  {
    double pm0 = 0.0;
    {
      auto s0 = build({{&pi_graph, kp("g6", 6)}});
      REQUIRE(s0.has_value());
      pm0 = value(**s0, "g6.x");
    }
    for (const auto* g : {&pi_graph, &ri_graph}) {
      CAPTURE(g->model);
      // a lower limit just under Pm0: the fault speeds the machine up
      // (Δω > 0 drives Pm down) and the limit must hold
      const double vmin = pm0 - 0.005;
      auto sim = build_fault({{g, kp("g6", 6, vmin, 5.0)}});
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      Trajectory tr;
      const auto rep = (*sim)->run(opts, tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      CHECK(rep->mode_events > 0);
      const auto pm = tr.series("g6.pm");
      const auto x = tr.series("g6.x");
      CHECK(*std::ranges::min_element(pm) >= vmin - 1e-6);
      if (g == &ri_graph) {
        CHECK(*std::ranges::min_element(x) >= vmin - 1e-6);
        double slope = 0.0;
        for (std::size_t i = 1; i < x.size(); ++i) {
          slope = std::max(slope,
                           std::abs(x[i] - x[i - 1]) / (tr.t[i] - tr.t[i - 1]));
        }
        CHECK(slope <= 0.1 * (1.0 + 1e-6));
      }
    }
  }
}

TEST_CASE("Rectifier FEX: IEEE 421.5-2016 Annex D values")  // NOLINT
{
  // FEX = 1 − 0.577 IN (IN ≤ 0.433), √(0.75 − IN²) (< 0.75),
  // 1.732 (1 − IN) (≤ 1), 0 beyond; 1 for IN ≤ 0
  const auto f = [](double in) { return rectifier_fex(in).first; };
  CHECK(f(0.2) == doctest::Approx(1.0 - (0.577 * 0.2)).epsilon(1e-12));
  CHECK(f(0.433) == doctest::Approx(std::sqrt(0.75 - (0.433 * 0.433))));
  CHECK(f(0.6) == doctest::Approx(std::sqrt(0.75 - 0.36)).epsilon(1e-12));
  CHECK(f(0.75) == doctest::Approx(1.732 * 0.25).epsilon(1e-12));
  CHECK(f(0.9) == doctest::Approx(1.732 * 0.1).epsilon(1e-12));
  // edges: a negative IN is clamped, IN ≥ 1 collapses
  CHECK(f(-0.3) == doctest::Approx(1.0));
  CHECK(rectifier_fex(-0.3).second == doctest::Approx(0.0));
  CHECK(f(0.0) == doctest::Approx(1.0));
  CHECK(f(1.0) == doctest::Approx(0.0));
  CHECK(f(1.4) == doctest::Approx(0.0));
  CHECK(rectifier_fex(1.4).second == doctest::Approx(0.0));
  // continuous up to the standard's rounded coefficients
  constexpr double h = 1e-9;
  CHECK(std::abs(f(0.433 - h) - f(0.433)) < 2e-4);
  CHECK(std::abs(f(0.75 - h) - f(0.75)) < 2e-5);
  CHECK(std::abs(f(1.0 - h) - f(1.0)) < 1e-8);
  // one-sided derivatives at the two kinks
  SUBCASE("kink at 0.433")
  {
    CHECK(rectifier_fex(0.433 - h).second == doctest::Approx(-0.577));
    CHECK(rectifier_fex(0.433).second
          == doctest::Approx(-0.433 / std::sqrt(0.75 - (0.433 * 0.433))));
  }
  SUBCASE("kink at 0.75")
  {
    CHECK(rectifier_fex(0.75 - h).second
          == doctest::Approx(-(0.75 - h)
                             / std::sqrt(0.75 - ((0.75 - h) * (0.75 - h)))));
    CHECK(rectifier_fex(0.75).second == doctest::Approx(-1.732));
  }
  // the derivative against central differences inside each segment
  for (const double in : {0.1, 0.3, 0.5, 0.65, 0.8, 0.95}) {
    CAPTURE(in);
    constexpr double e = 1e-7;
    const double fd = (f(in + e) - f(in - e)) / (2.0 * e);
    CHECK(rectifier_fex(in).second == doctest::Approx(fd).epsilon(1e-6));
  }
}

TEST_CASE("Rectifier FEX block: steady state and Jacobian")  // NOLINT
{
  // GENROU (2) and GENSAL (6): IN = 0.2, 0.6, 0.88 times |Vt| ~ 1 sits
  // inside the first, second and third segment
  auto sim = build({{&fx_graph, kp("x2", 2)}, {&fx_graph, kp("x6", 6)}});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& s = **sim;
  CHECK(s.init_residual() < 1e-8);
  for (const auto* d : {"x2", "x6"}) {
    CAPTURE(d);
    const std::string bus = std::string {d} == "x2" ? "B2" : "B6";
    const double vt = std::hypot(value(s, bus + ".vr"), value(s, bus + ".vi"));
    const double in1 = 0.2 * vt;
    const double in2 = 0.6 * vt;
    const double in3 = 0.88 * vt;
    REQUIRE(in1 < 0.433);
    REQUIRE((in2 > 0.433 && in2 < 0.75));
    REQUIRE((in3 > 0.75 && in3 < 1.0));
    const auto v = [&](std::string_view n)
    { return value(s, std::string {d} + "." + std::string {n}); };
    CHECK(v("x1") == doctest::Approx(1.0 - (0.577 * in1)));
    CHECK(v("x2") == doctest::Approx(std::sqrt(0.75 - (in2 * in2))));
    CHECK(v("x3") == doctest::Approx(1.732 * (1.0 - in3)));
  }
  check_case(**sim);
}

TEST_CASE("Block kernels: bad numbers are build errors")  // NOLINT
{
  static constexpr std::array<ParamDecl<Kp>, 4> bad_tab_p {{
      {.name = "x1", .text = "1"},
      {.name = "y1", .text = "0"},
      {.name = "x2", .text = "0.5"},
      {.name = "y2", .text = "1"},
  }};
  static constexpr std::array<BlockDecl<Kp>, 2> blocks {{
      {.id = "tab", .kernel = Kernel::table, .params = bad_tab_p},
      {.id = "l", .kernel = Kernel::lag, .params = lag_t, .state = "x"},
  }};
  static constexpr std::array<EdgeDecl, 3> edges {{
      {.from = "vt", .to = "tab.in"},
      {.from = "tab.out", .to = "l.in"},
      {.from = "l.out", .to = "y"},
  }};
  static constexpr std::array<SignalDecl, 1> in {{
      {.id = "vt", .endpoint = "machine.vt"},
  }};
  static constexpr GraphDecl<Kp> g {.model = "bad",
                                    .fields = kp_fields,
                                    .inputs = in,
                                    .outputs = y_out,
                                    .blocks = blocks,
                                    .edges = edges};
  static_assert(graph_ok(g));  // well formed; the numbers are wrong
  const auto r = build({{&g, kp("t2", 2)}});
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().contains("table x values must increase"));
}

TEST_CASE(
    "Machine signals: Qe, Id, Iq agree with V·I* and are exact")  // NOLINT
{
  // every machine model of k_all: GENROU 2, sixth 3, GENCLS 5, GENSAL 6
  const Devs d {
      {&m_graph, kp("m2", 2)},
      {&m_graph, kp("m3", 3)},
      {&m_graph, kp("m5", 5)},
      {&m_graph, kp("m6", 6)},
  };
  auto sim = build(d);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  check_case(**sim);
  for (const auto* m : {"m2", "m3", "m5", "m6"}) {
    CAPTURE(m);
    const auto v = [&](std::string_view n)
    { return value(**sim, std::string {m} + "." + std::string {n}); };
    // S = V·conj(I), machine base
    const double p = (v("vre") * v("ire")) + (v("vim") * v("iim"));
    const double q = (v("vim") * v("ire")) - (v("vre") * v("iim"));
    CHECK(v("pe") == doctest::Approx(p).epsilon(1e-10));
    CHECK(v("qe") == doctest::Approx(q).epsilon(1e-10));
    CHECK(std::hypot(v("id"), v("iq"))
          == doctest::Approx(std::hypot(v("ire"), v("iim"))).epsilon(1e-10));
    CHECK(std::abs(v("qe")) > 1e-3);  // a real reactive output
  }
}

TEST_CASE("Machine attributes: cosn, rated power, nominal frequency")  // NOLINT
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  REQUIRE(net.has_value());
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(dyn.has_value());
  REQUIRE_FALSE(dyn->genrou_array.empty());
  dyn->genrou_array.front().cosn = 0.85;
  const MachineDae* m = nullptr;
  const MachineDae* c = nullptr;
  BuildOptions opts;
  opts.extra_controllers =
      [&](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    auto a = cb.machine_for(2, "probe");
    auto b = cb.machine_for(5, "probe");
    if (!a || !b) {
      return std::unexpected(std::string {"no machine"});
    }
    m = *a;
    c = *b;
    return {};
  };
  auto sim = Simulation::build(*net, *dyn, opts);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  REQUIRE(m != nullptr);
  CHECK(m->cosn() == doctest::Approx(0.85));
  CHECK(m->p_rated() == doctest::Approx(150.0 * 0.85));
  CHECK(m->f_nominal() == doctest::Approx(50.0));
  REQUIRE(c != nullptr);
  CHECK(c->cosn() == doctest::Approx(1.0));  // default

  dyn->genrou_array.front().cosn = 1.2;
  const auto bad = Simulation::build(*net, *dyn, BuildOptions {});
  REQUIRE_FALSE(bad.has_value());
  CHECK(bad.error().contains("cosn"));
}

TEST_CASE("exciter_field_vl: variable upper limit")  // NOLINT
{
  // steady state free (upper 5·|Vt| far above VE0); FD Jacobian at init
  // and with each limit forced
  double ve0 = 0.0;
  double vt0 = 0.0;
  {
    auto sim = build_ve(kp("v2", 2), /*fault=*/false);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto& s = **sim;
    CHECK(s.init_residual() < 1e-8);
    ve0 = value(s, "v2.ve");
    vt0 = std::hypot(value(s, "B2.vr"), value(s, "B2.vi"));
    REQUIRE(ve0 > 0.5);
    check_case(**sim);
  }
  CHECK(check_each_mode([] { return build_ve(kp("v2", 2), /*fault=*/false); },
                        "v2")
        == 2);

  SimulationOptions opts;
  opts.t_end = 1.5;
  opts.output_dt = 0.001;
  const double kup = 1.02 * ve0 / vt0;  // 2 % headroom at t = 0
  SUBCASE("the falling limit binds and VE tracks it")
  {
    auto sim = build_ve(kp("v2", 2, 0.0, kup), /*fault=*/true);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    CHECK(rep->mode_events > 0);
    const auto ve = tr.series("v2.ve");
    const auto vr = tr.series("B2.vr");
    const auto vi = tr.series("B2.vi");
    double over = 0.0;
    double t_over = 0.0;
    double gap_min = 1e9;
    for (std::size_t i = 0; i < ve.size(); ++i) {
      const double up = kup * std::hypot(vr[i], vi[i]);
      const double t = tr.t[i];
      if (ve[i] - up > over) {
        over = ve[i] - up;
        t_over = t;
      }
      if (tr.t[i] > 0.21 && tr.t[i] < 0.3) {
        gap_min = std::min(gap_min, std::abs(up - ve[i]));
      }
    }
    MESSAGE("VE above the limit by at most ",
            over,
            " at t = ",
            t_over,
            ", closest gap ",
            gap_min);
    // clamped, VE = the bound exactly (an algebraic row)
    CHECK(over < 1e-9);
    CHECK(gap_min < 1e-12);  // it bound
  }
  SUBCASE("an upper limit below VEMIN: the lower limit wins")
  {
    const double vmin = 0.9 * ve0;  // the fault takes kup·|Vt| below it
    auto sim = build_ve(kp("v2", 2, vmin, kup), /*fault=*/true);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ve = tr.series("v2.ve");
    const auto vr = tr.series("B2.vr");
    const auto vi = tr.series("B2.vi");
    bool below = false;
    for (std::size_t i = 0; i < ve.size(); ++i) {
      CHECK(ve[i] >= vmin - 1e-9);
      if (kup * std::hypot(vr[i], vi[i]) < vmin - 1e-3 && tr.t[i] > 0.21) {
        below = true;
        CHECK(ve[i] == doctest::Approx(vmin).epsilon(1e-4));
      }
    }
    CHECK(below);
  }
}

TEST_CASE(  // NOLINT
    "Engine changes leave the existing graphs bit-identical (pre-kernel "
    "goldens)")
{
  // Trajectories written by gtopt_dyn at commit 33400ed, before the
  // exciter_field_vl / init_state / 48-block commit (--t-end 5 --dt
  // 0.25, default options): ESST4B (static exciter), SEXS and the
  // Kundur case (SEXS + TGOV1 + STAB1); the exciter_field kernel path
  // through IEEET1 is the legacy bit-for-bit test of test_block_graph.
  // Every value must be equal (==): the new vocabulary, unwired, changes
  // nothing.  The Kundur golden was rewritten after review-refactor
  // 608ccd7 (a free limited output is clipped algebraically: the STAB1
  // limiter, by design; it moved G2.delta by at most 3.5e-4 rad from
  // t = 1.25 s), with gtopt_dyn --t-end 5 --dt 0.25.
  //
  // The bits are those of one gtopt-lu arithmetic (the files as they are:
  // 0.4.0; the three were rewritten for it with the command above, which
  // gives the former files byte for byte with 0.3.0).  0.4.0 adds the entry
  // next to the diagonal last in a row of U of a bus's two equations, so every
  // solve moves in its last bits (its changelog says so) and no engine code can
  // give the old ones back.  A gtopt pin that changes the LU's arithmetic
  // therefore comes with new goldens, in the commit of the pin and after a look
  // at the difference this test prints; with the LU unchanged a difference is a
  // change of the engine.
  const std::array<std::array<std::string_view, 3>, 3> cases {{
      {"openipsl_esst4b/openipsl_esst4b.json",
       "openipsl_esst4b/openipsl_esst4b.dyn.json",
       "openipsl_esst4b/reference/golden_pre_kernel.csv"},
      {"psd_three_bus/three_bus.json",
       "psd_three_bus/sexs.dyn.json",
       "psd_three_bus/reference/sexs_golden_pre_kernel.csv"},
      {"kundur_k2a/k2a.json",
       "kundur_k2a/k2a.dyn.json",
       "kundur_k2a/reference/k2a_golden_pre_kernel.csv"},
  }};
  const long newton0 = BlockDiagramDae::newton_init_count();
  for (const auto& [net, dyn, gold] : cases) {
    CAPTURE(dyn);
    auto c = gtopt::stab::test::load_case(std::string {net}, std::string {dyn});
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.t_end = 5.0;
    opts.output_dt = 0.25;
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto csv = gtopt::read_csv_strings_file(
        gtopt::stab::test::case_path(std::string {gold}));
    REQUIRE(csv.has_value());
    REQUIRE(csv->rows.size() == tr.t.size());
    std::size_t differ = 0;
    std::size_t compared = 0;
    double worst = 0.0;
    std::string worst_col;
    double worst_t = 0.0;
    // first sample that moved by more than the last bits (c·eps, c = 1e3,
    // of the value): from there on a step, Newton or root decision differs
    double t_moved = -1.0;
    for (std::size_t j = 0; j < csv->header.size(); ++j) {
      const int col = j == 0 ? -1 : tr.column(csv->header[j]);
      REQUIRE_MESSAGE((j == 0 || col >= 0), csv->header[j]);
      for (std::size_t s = 0; s < tr.t.size(); ++s) {
        const double ref = std::stod(csv->rows[s][j]);
        const double v =
            j == 0 ? tr.t[s] : tr.z[s][static_cast<std::size_t>(col)];
        if (v != ref) {
          ++differ;
          if (std::abs(v - ref) > worst) {
            worst = std::abs(v - ref);
            worst_col = csv->header[j];
            worst_t = tr.t[s];
          }
          const double last_bits = k_default_roundoff_factor
              * std::numeric_limits<double>::epsilon()
              * std::max(1.0, std::abs(ref));
          if (std::abs(v - ref) > last_bits
              && (t_moved < 0.0 || tr.t[s] < t_moved))
          {
            t_moved = tr.t[s];
          }
        }
        ++compared;
      }
    }
    MESSAGE(compared,
            " values compared, ",
            differ,
            " differ (most ",
            worst,
            " in ",
            worst_col,
            " at ",
            worst_t,
            " s; beyond the last bits from ",
            t_moved,
            " s, -1: never); gtopt-lu ",
            gtlu::version(),
            "; steps ",
            rep->stats.steps,
            ", Newton ",
            rep->stats.newton_iters,
            ", factors ",
            rep->stats.factorizations,
            ", roots ",
            rep->stats.roots,
            ", re-inits ",
            rep->reinits);
    CHECK(differ == 0);
  }
  // the steady-state Newton is a fallback only: none of these uses it
  CHECK(BlockDiagramDae::newton_init_count() == newton0);
}

TEST_CASE(
    "PID with a derivative: backward init, Jacobian, flat start")  // NOLINT
{
  // the Kd branch meets the Kp + Ki/s path at the sum: 0 at steady
  // state (its state = Kd·e), not a second init path
  const auto mk = [] { return build({{&pid_graph, kp("p6", 6, -5.0, 5.0)}}); };
  auto sim = mk();
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  CHECK(s.init_residual() < 1e-8);
  CHECK(value(s, "p6.d") == doctest::Approx(0.0));  // Kd·e, e = 0
  CHECK(value(s, "p6.x") == doctest::Approx(value(s, "p6.pm")));
  check_case(s);
  CHECK(check_each_mode(mk, "p6") >= 2);
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.5;
  Trajectory tr;
  const auto rep = s.run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : tr.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - tr.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE(
    "Exciter saturation SE: IEEE 421.5 quadratic and exponential")  // NOLINT
{
  // IEEE 421.5-2016 Annex H, AC7B sample data: SE(6.3) = 0.44,
  // SE(3.02) = 0.075; the quadratic B (x − A)² / x passes through both
  const auto [a, b] = quadratic_saturation(6.3, 0.44, 3.02, 0.075);
  CHECK(quadratic_saturation_at(6.3, a, b).first
        == doctest::Approx(0.44).epsilon(1e-12));
  CHECK(quadratic_saturation_at(3.02, a, b).first
        == doctest::Approx(0.075).epsilon(1e-12));
  CHECK(a > 0.0);
  CHECK(a < 3.02);
  CHECK(quadratic_saturation_at(0.5 * a, a, b).first == 0.0);  // below A
  for (const double x : {3.5, 5.0, 8.0}) {
    const double h = 1e-6;
    const double fd = (quadratic_saturation_at(x + h, a, b).first
                       - quadratic_saturation_at(x - h, a, b).first)
        / (2.0 * h);
    CHECK(quadratic_saturation_at(x, a, b).second
          == doctest::Approx(fd).epsilon(1e-6));
  }
  // IEEET1 sample (PSS/E): E1 = 2.8, SE1 = 0.04, E2 = 3.73, SE2 = 0.33
  const auto [a1, b1] = quadratic_saturation(2.8, 0.04, 3.73, 0.33);
  CHECK(quadratic_saturation_at(2.8, a1, b1).first
        == doctest::Approx(0.04).epsilon(1e-12));
  CHECK(quadratic_saturation_at(3.73, a1, b1).first
        == doctest::Approx(0.33).epsilon(1e-12));
  // a missing point, or two points on SE·x = const: no saturation
  CHECK(quadratic_saturation(0.0, 0.0, 3.0, 0.1).second == 0.0);
  CHECK(quadratic_saturation(2.0, 0.1, 4.0, 0.05).second == 0.0);
}

TEST_CASE(
    "Rectifier EFD = VE·FEX(KC·IFD / VE): round trip, partials")  // NOLINT
{
  // forward then backward in every FEX segment and at both kinks
  for (const double c : {0.1, 0.4, 1.2}) {
    for (const double in : {0.0, 0.1, 0.3, 0.433, 0.5, 0.7, 0.75, 0.8, 0.95}) {
      CAPTURE(c);
      CAPTURE(in);
      const double ve = in > 0.0 ? c / in : 2.0;
      const double cc = in > 0.0 ? c : 0.0;
      const auto f = rectifier_efd(ve, cc);
      const auto back = rectifier_efd_inverse(f.efd, cc);
      REQUIRE(back.has_value());
      CHECK(back.value_or(-1.0) == doctest::Approx(ve).epsilon(1e-12));
    }
  }
  // OpenIPSL invFEX (PSS/E PAGV2 §15.2.4) values, one per segment; the
  // standard's rounded coefficients, not 1/sqrt(3)-like constants
  constexpr double k_b = 0.577;  // NOLINT(modernize-use-std-numbers)
  constexpr double k_d = 1.732;  // NOLINT(modernize-use-std-numbers)
  const auto inv = [](double efd, double c)
  {
    if (c <= 0.0) {
      return efd;
    }
    if (c / (efd + (k_b * c)) <= 0.433) {
      return efd + (k_b * c);
    }
    const double v = std::sqrt(((efd * efd) + (c * c)) / 0.75);
    if (c / v > 0.433 && c / v < 0.75) {
      return v;
    }
    return (efd + (k_d * c)) / k_d;
  };
  for (const auto& [efd, c] : {std::pair {1.5, 0.2},
                               std::pair {1.0, 0.6},
                               std::pair {0.3, 0.9},
                               std::pair {2.0, 0.0}})
  {
    CAPTURE(efd);
    CAPTURE(c);
    CHECK(rectifier_efd_inverse(efd, c).value_or(-1.0)
          == doctest::Approx(inv(efd, c)).epsilon(1e-12));
  }
  // no VE: EFD <= 0 with KC·IFD > 0
  CHECK_FALSE(rectifier_efd_inverse(0.0, 0.5).has_value());
  CHECK_FALSE(rectifier_efd_inverse(-0.2, 0.5).has_value());
  // partials vs central differences, away from the kinks
  for (const auto& [ve, c] :
       {std::pair {2.0, 0.3}, std::pair {1.0, 0.55}, std::pair {1.0, 0.85}})
  {
    const double h = 1e-7;
    const auto r = rectifier_efd(ve, c);
    CHECK(r.d_ve
          == doctest::Approx(
                 (rectifier_efd(ve + h, c).efd - rectifier_efd(ve - h, c).efd)
                 / (2.0 * h))
                 .epsilon(1e-6));
    CHECK(r.d_c
          == doctest::Approx(
                 (rectifier_efd(ve, c + h).efd - rectifier_efd(ve, c - h).efd)
                 / (2.0 * h))
                 .epsilon(1e-6));
  }
}
