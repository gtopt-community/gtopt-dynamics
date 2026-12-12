// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      controller_graphs.cpp
 * @brief     Block-graph declarations of SEXS, IEEET1, TGOV1, STAB1 and
 *            the model registry
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Each declaration is the single source of its model: the DAE device
 * (BlockDiagramDae), the GUI block diagram (schema registry) and the
 * checks below.  Block order fixes the order of the unknowns.
 */

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>

#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/governor_dae.hpp>
#include <gtopt_stability/models/inverter_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>

namespace gtopt::stab
{

namespace
{

constexpr double cg_nan = std::numeric_limits<double>::quiet_NaN();

double cg_opt(const OptReal& v) noexcept
{
  return v.value_or(cg_nan);
}

// ---- SEXS (PSS/E simplified excitation system) ----------------------------

constexpr std::array<FieldDecl<Sexs>, 6> sexs_fields {{
    {.name = "ta_tb", .get = [](const Sexs& p) { return p.ta_tb; }},
    {.name = "tb", .get = [](const Sexs& p) { return p.tb; }},
    {.name = "k", .get = [](const Sexs& p) { return p.k; }},
    {.name = "te", .get = [](const Sexs& p) { return p.te; }},
    {.name = "emin", .get = [](const Sexs& p) { return p.emin; }},
    {.name = "emax", .get = [](const Sexs& p) { return p.emax; }},
}};
constexpr std::array<SignalDecl, 3> sexs_in {{
    {.id = "vt", .label = "|Vt|", .unit = "p.u.", .endpoint = "machine.vt"},
    {.id = "vref", .label = "Vref", .unit = "p.u.", .endpoint = "init"},
    {.id = "vs",
     .label = "Vs",
     .unit = "p.u.",
     .endpoint = "slot.pss.vs",
     .optional = true},
}};
constexpr std::array<SignalDecl, 1> sexs_out {{
    {.id = "efd", .label = "Efd", .unit = "p.u.", .endpoint = "machine.efd"},
}};
constexpr std::array<ParamDecl<Sexs>, 3> sexs_ll {{
    {.name = "t1",
     .text = "=ta_tb*tb",
     .value = [](const Sexs& p) { return p.ta_tb * p.tb; },
     .use = ParamUse::gui},
    {.name = "t2", .text = "tb"},
    {.name = "ratio", .text = "ta_tb", .use = ParamUse::engine},
}};
constexpr std::array<ParamDecl<Sexs>, 2> sexs_exc {{
    {.name = "k", .text = "k"},
    {.name = "t", .text = "te"},
}};
constexpr std::array<BlockDecl<Sexs>, 3> sexs_blocks {{
    {.id = "sum", .kernel = Kernel::sum, .signs = "+-+"},
    {.id = "leadlag",
     .kernel = Kernel::lead_lag,
     .params = sexs_ll,
     .state = "x1"},
    {.id = "exc",
     .kernel = Kernel::lag,
     .params = sexs_exc,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "emin"},
     .lim_max = {.text = "emax"},
     .state = "efd"},
}};
constexpr std::array<EdgeDecl, 6> sexs_edges {{
    {.from = "vref", .to = "sum.in"},
    {.from = "vt", .to = "sum.in2"},
    {.from = "vs", .to = "sum.in3"},
    {.from = "sum.out", .to = "leadlag.in"},
    {.from = "leadlag.out", .to = "exc.in"},
    {.from = "exc.out", .to = "efd"},
}};
constexpr GraphDecl<Sexs> sexs_graph {
    .model = "sexs",
    .reference =
        "PSS/E SEXS (simplified excitation system), PSS/E Model "
        "Library",
    .fields = sexs_fields,
    .inputs = sexs_in,
    .outputs = sexs_out,
    .blocks = sexs_blocks,
    .edges = sexs_edges,
};
static_assert(graph_ok(sexs_graph));

// ---- IEEET1 (IEEE type 1 DC exciter) ---------------------------------------

constexpr std::array<FieldDecl<Ieeet1>, 15> ieeet1_fields {{
    {.name = "tr", .get = [](const Ieeet1& p) { return p.tr; }},
    {.name = "ka", .get = [](const Ieeet1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Ieeet1& p) { return p.ta; }},
    {.name = "vrmax", .get = [](const Ieeet1& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Ieeet1& p) { return p.vrmin; }},
    {.name = "ke", .get = [](const Ieeet1& p) { return p.ke; }},
    {.name = "te", .get = [](const Ieeet1& p) { return p.te; }},
    {.name = "kf", .get = [](const Ieeet1& p) { return p.kf; }},
    {.name = "tf", .get = [](const Ieeet1& p) { return p.tf; }},
    {.name = "e1", .get = [](const Ieeet1& p) { return cg_opt(p.e1); }},
    {.name = "se1", .get = [](const Ieeet1& p) { return cg_opt(p.se1); }},
    {.name = "e2", .get = [](const Ieeet1& p) { return cg_opt(p.e2); }},
    {.name = "se2", .get = [](const Ieeet1& p) { return cg_opt(p.se2); }},
    {.name = "sat_a", .get = [](const Ieeet1& p) { return cg_opt(p.sat_a); }},
    {.name = "sat_b", .get = [](const Ieeet1& p) { return cg_opt(p.sat_b); }},
}};
constexpr std::array<SignalDecl, 3> ieeet1_in {{
    {.id = "vt", .label = "|Vt|", .unit = "p.u.", .endpoint = "machine.vt"},
    {.id = "vref", .label = "Vref", .unit = "p.u.", .endpoint = "init"},
    {.id = "vs",
     .label = "Vs",
     .unit = "p.u.",
     .endpoint = "slot.pss.vs",
     .optional = true},
}};
constexpr std::array<SignalDecl, 1> ieeet1_out {{
    {.id = "efd", .label = "Efd", .unit = "p.u.", .endpoint = "machine.efd"},
}};
constexpr std::array<ParamDecl<Ieeet1>, 1> ieeet1_vm {{
    {.name = "t", .text = "tr"},
}};
constexpr std::array<ParamDecl<Ieeet1>, 2> ieeet1_vr {{
    {.name = "k", .text = "ka"},
    {.name = "t", .text = "ta"},
}};
constexpr std::array<ParamDecl<Ieeet1>, 8> ieeet1_exc {{
    {.name = "ke", .text = "ke"},
    {.name = "te", .text = "te"},
    {.name = "e1", .text = "e1"},
    {.name = "se1", .text = "se1"},
    {.name = "e2", .text = "e2"},
    {.name = "se2", .text = "se2"},
    {.name = "sat_a", .text = "sat_a"},
    {.name = "sat_b", .text = "sat_b"},
}};
constexpr std::array<ParamDecl<Ieeet1>, 2> ieeet1_fb {{
    {.name = "k", .text = "kf"},
    {.name = "t", .text = "tf"},
}};
constexpr std::array<BlockDecl<Ieeet1>, 5> ieeet1_blocks {{
    {.id = "vm", .kernel = Kernel::lag, .params = ieeet1_vm, .state = "vm"},
    {.id = "sum", .kernel = Kernel::sum, .signs = "+-+-"},
    {.id = "vr",
     .kernel = Kernel::lag,
     .params = ieeet1_vr,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vrmin"},
     .lim_max = {.text = "vrmax"},
     .state = "vr"},
    {.id = "exc",
     .kernel = Kernel::exciter_field,
     .params = ieeet1_exc,
     .state = "efd",
     .label = "1/(KE + SE(Efd) + sTE)"},
    {.id = "fb",
     .kernel = Kernel::washout_ff,
     .params = ieeet1_fb,
     .state = "xf"},
}};
constexpr std::array<EdgeDecl, 9> ieeet1_edges {{
    {.from = "vt", .to = "vm.in"},
    {.from = "vref", .to = "sum.in"},
    {.from = "vm.out", .to = "sum.in2"},
    {.from = "vs", .to = "sum.in3"},
    {.from = "fb.out", .to = "sum.in4"},
    {.from = "sum.out", .to = "vr.in"},
    {.from = "vr.out", .to = "exc.in"},
    {.from = "exc.out", .to = "fb.in"},
    {.from = "exc.out", .to = "efd"},
}};
constexpr GraphDecl<Ieeet1> ieeet1_graph {
    .model = "ieeet1",
    .reference =
        "IEEE type 1 (DC1) exciter, IEEE Committee Report 1968; "
        "PSS/E IEEET1",
    .fields = ieeet1_fields,
    .inputs = ieeet1_in,
    .outputs = ieeet1_out,
    .blocks = ieeet1_blocks,
    .edges = ieeet1_edges,
};
static_assert(graph_ok(ieeet1_graph));

// ---- TGOV1 (steam turbine governor) -----------------------------------------

constexpr std::array<FieldDecl<Tgov1>, 7> tgov1_fields {{
    {.name = "r", .get = [](const Tgov1& p) { return p.r; }},
    {.name = "t1", .get = [](const Tgov1& p) { return p.t1; }},
    {.name = "vmax", .get = [](const Tgov1& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Tgov1& p) { return p.vmin; }},
    {.name = "t2", .get = [](const Tgov1& p) { return p.t2; }},
    {.name = "t3", .get = [](const Tgov1& p) { return p.t3; }},
    // dt absent = 0, the block stays (same sparsity either way)
    {.name = "dt", .get = [](const Tgov1& p) { return p.dt.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 2> tgov1_in {{
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
    {.id = "pref", .label = "Pref", .unit = "p.u.", .endpoint = "init"},
}};
constexpr std::array<SignalDecl, 1> tgov1_out {{
    {.id = "pm", .label = "Pm", .unit = "p.u.", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Tgov1>, 2> tgov1_droop {{
    {.name = "den", .text = "r", .use = ParamUse::engine},
    {.name = "k",
     .text = "=1/r",
     .value = [](const Tgov1& p) { return 1.0 / p.r; },
     .use = ParamUse::gui},
}};
constexpr std::array<ParamDecl<Tgov1>, 1> tgov1_valve {{
    {.name = "t", .text = "t1"},
}};
constexpr std::array<ParamDecl<Tgov1>, 2> tgov1_turbine {{
    {.name = "t1", .text = "t2"},
    {.name = "t2", .text = "t3"},
}};
constexpr std::array<ParamDecl<Tgov1>, 1> tgov1_damp {{
    {.name = "k", .text = "dt"},
}};
constexpr std::array<BlockDecl<Tgov1>, 6> tgov1_blocks {{
    {.id = "sum1", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "droop", .kernel = Kernel::gain_inv, .params = tgov1_droop},
    {.id = "valve",
     .kernel = Kernel::lag,
     .params = tgov1_valve,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "x1"},
    {.id = "turbine",
     .kernel = Kernel::lead_lag_inc,
     .params = tgov1_turbine,
     .state = "x2"},
    {.id = "damp", .kernel = Kernel::gain, .params = tgov1_damp},
    {.id = "sum2", .kernel = Kernel::sum, .state = "pm", .signs = "+-"},
}};
constexpr std::array<EdgeDecl, 9> tgov1_edges {{
    {.from = "pref", .to = "sum1.in"},
    {.from = "dw", .to = "sum1.in2"},
    {.from = "sum1.out", .to = "droop.in"},
    {.from = "droop.out", .to = "valve.in"},
    {.from = "valve.out", .to = "turbine.in"},
    {.from = "turbine.out", .to = "sum2.in"},
    {.from = "dw", .to = "damp.in"},
    {.from = "damp.out", .to = "sum2.in2"},
    {.from = "sum2.out", .to = "pm"},
}};
constexpr GraphDecl<Tgov1> tgov1_graph {
    .model = "tgov1",
    .reference = "PSS/E TGOV1 (steam turbine-governor), PSS/E Model Library",
    .fields = tgov1_fields,
    .inputs = tgov1_in,
    .outputs = tgov1_out,
    .blocks = tgov1_blocks,
    .edges = tgov1_edges,
};
static_assert(graph_ok(tgov1_graph));

// ---- STAB1 (speed-sensitive stabiliser)
// --------------------------------------

constexpr std::array<FieldDecl<Stab1>, 7> stab1_fields {{
    {.name = "k_t", .get = [](const Stab1& p) { return p.k_t; }},
    {.name = "t", .get = [](const Stab1& p) { return p.t; }},
    {.name = "t1_t3", .get = [](const Stab1& p) { return p.t1_t3; }},
    {.name = "t3", .get = [](const Stab1& p) { return p.t3; }},
    {.name = "t2_t4", .get = [](const Stab1& p) { return p.t2_t4; }},
    {.name = "t4", .get = [](const Stab1& p) { return p.t4; }},
    {.name = "hlim", .get = [](const Stab1& p) { return p.hlim; }},
}};
constexpr std::array<SignalDecl, 1> stab1_in {{
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
}};
constexpr std::array<SignalDecl, 1> stab1_out {{
    {.id = "vs", .label = "Vs", .unit = "p.u.", .endpoint = "slot.exciter.vs"},
}};
// PSS/E CONs are the ratios K/T, T1/T3, T2/T4
constexpr std::array<ParamDecl<Stab1>, 2> stab1_wo {{
    {.name = "k",
     .text = "=k_t*t",
     .value = [](const Stab1& p) { return p.k_t * p.t; }},
    {.name = "t", .text = "t"},
}};
constexpr std::array<ParamDecl<Stab1>, 2> stab1_ll1 {{
    {.name = "t1",
     .text = "=t1_t3*t3",
     .value = [](const Stab1& p) { return p.t1_t3 * p.t3; }},
    {.name = "t2", .text = "t3"},
}};
constexpr std::array<ParamDecl<Stab1>, 2> stab1_ll2 {{
    {.name = "t1",
     .text = "=t2_t4*t4",
     .value = [](const Stab1& p) { return p.t2_t4 * p.t4; }},
    {.name = "t2", .text = "t4"},
}};
constexpr std::array<BlockDecl<Stab1>, 4> stab1_blocks {{
    {.id = "washout",
     .kernel = Kernel::washout,
     .params = stab1_wo,
     .state = "w"},
    {.id = "ll1",
     .kernel = Kernel::lead_lag,
     .params = stab1_ll1,
     .state = "l1"},
    {.id = "ll2",
     .kernel = Kernel::lead_lag,
     .params = stab1_ll2,
     .state = "l2"},
    {.id = "lim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "=-hlim",
                 .value = [](const Stab1& p) { return -p.hlim; }},
     .lim_max = {.text = "hlim"},
     .state = "vs"},
}};
constexpr std::array<EdgeDecl, 5> stab1_edges {{
    {.from = "dw", .to = "washout.in"},
    {.from = "washout.out", .to = "ll1.in"},
    {.from = "ll1.out", .to = "ll2.in"},
    {.from = "ll2.out", .to = "lim.in"},
    {.from = "lim.out", .to = "vs"},
}};
constexpr GraphDecl<Stab1> stab1_graph {
    .model = "stab1",
    .reference =
        "PSS/E STAB1 (speed-sensitive stabilising model), PSS/E "
        "Model Library",
    .fields = stab1_fields,
    .inputs = stab1_in,
    .outputs = stab1_out,
    .blocks = stab1_blocks,
    .edges = stab1_edges,
};
static_assert(graph_ok(stab1_graph));

// ---- IEEEST (PSS/E IEEE stabiliser) -----------------------------------------

/// Order of 1 + a s + b s² (2, 1 or 0).
constexpr int ieeest_order(double a, double b)
{
  if (b > 0.0) {
    return 2;
  }
  return a > 0.0 ? 1 : 0;
}
/// The filter (1 + A5 s + A6 s²)/((1 + A1 s + A2 s²)(1 + A3 s + A4 s²))
/// as two biquads: the numerator over the higher-order factor, then 1
/// over the other (each proper whenever the whole filter is).  The GUI
/// texts name A1..A4 in the usual order; the engine swaps the factors
/// when (A3, A4) is the higher-order one.
constexpr bool ieeest_first_12(const Ieeest& p)
{
  return ieeest_order(p.a1, p.a2) >= ieeest_order(p.a3, p.a4);
}
/// A threshold that never trips (cut-off not used: VCU / VCL = 0).
constexpr double k_ieeest_off = 1e30;

constexpr std::array<FieldDecl<Ieeest>, 19> ieeest_fields {{
    {.name = "ics",
     .get = [](const Ieeest& p)
     { return static_cast<double>(p.ics.value_or(1)); }},
    {.name = "a1", .get = [](const Ieeest& p) { return p.a1; }},
    {.name = "a2", .get = [](const Ieeest& p) { return p.a2; }},
    {.name = "a3", .get = [](const Ieeest& p) { return p.a3; }},
    {.name = "a4", .get = [](const Ieeest& p) { return p.a4; }},
    {.name = "a5", .get = [](const Ieeest& p) { return p.a5; }},
    {.name = "a6", .get = [](const Ieeest& p) { return p.a6; }},
    {.name = "t1", .get = [](const Ieeest& p) { return p.t1; }},
    {.name = "t2", .get = [](const Ieeest& p) { return p.t2; }},
    {.name = "t3", .get = [](const Ieeest& p) { return p.t3; }},
    {.name = "t4", .get = [](const Ieeest& p) { return p.t4; }},
    {.name = "t5", .get = [](const Ieeest& p) { return p.t5; }},
    {.name = "t6", .get = [](const Ieeest& p) { return p.t6; }},
    {.name = "ks", .get = [](const Ieeest& p) { return p.ks; }},
    {.name = "lsmax", .get = [](const Ieeest& p) { return p.lsmax; }},
    {.name = "lsmin", .get = [](const Ieeest& p) { return p.lsmin; }},
    {.name = "vcu", .get = [](const Ieeest& p) { return p.vcu.value_or(0.0); }},
    {.name = "vcl", .get = [](const Ieeest& p) { return p.vcl.value_or(0.0); }},
    {.name = "ib",
     .get = [](const Ieeest& p)
     { return static_cast<double>(p.ib.value_or(0)); }},
}};
// ICS: 1 speed, 2 bus frequency deviation, 3 electrical power, 4
// accelerating power, 5 terminal voltage; 6 (dV/dt) is not supported
constexpr std::array<std::string_view, 6> ieeest_ics {
    "machine.dw",
    "bus.f",
    "machine.pe",
    "machine.pacc",
    "machine.vt",
    "",
};
constexpr std::array<SignalDecl, 3> ieeest_in {{
    {.id = "u",
     .label = "input (ICS)",
     .unit = "p.u.",
     .endpoint = "select",
     .param = "0.02",  // ICS 2: the shared bus-frequency meter
     .select = "ics",
     .choices = ieeest_ics},
    {.id = "vt", .label = "VCT", .unit = "p.u.", .endpoint = "machine.vt"},
    {.id = "zero", .label = "0", .unit = "p.u.", .endpoint = "const"},
}};
constexpr std::array<SignalDecl, 1> ieeest_out {{
    {.id = "vs",
     .label = "VOTHSG",
     .unit = "p.u.",
     .endpoint = "slot.exciter.vs"},
}};
constexpr std::array<ParamDecl<Ieeest>, 4> ieeest_f1 {{
    {.name = "b1", .text = "a5"},
    {.name = "b2", .text = "a6"},
    {.name = "a1",
     .text = "a1",
     .value = [](const Ieeest& p) { return ieeest_first_12(p) ? p.a1 : p.a3; }},
    {.name = "a2",
     .text = "a2",
     .value = [](const Ieeest& p) { return ieeest_first_12(p) ? p.a2 : p.a4; }},
}};
constexpr std::array<ParamDecl<Ieeest>, 4> ieeest_f2 {{
    {.name = "b1", .text = "=0", .value = [](const Ieeest&) { return 0.0; }},
    {.name = "b2", .text = "=0", .value = [](const Ieeest&) { return 0.0; }},
    {.name = "a1",
     .text = "a3",
     .value = [](const Ieeest& p) { return ieeest_first_12(p) ? p.a3 : p.a1; }},
    {.name = "a2",
     .text = "a4",
     .value = [](const Ieeest& p) { return ieeest_first_12(p) ? p.a4 : p.a2; }},
}};
// (1 + T1 s)(1 + T3 s)/((1 + T2 s)(1 + T4 s)) as one biquad
constexpr std::array<ParamDecl<Ieeest>, 4> ieeest_ll {{
    {.name = "b1",
     .text = "=t1+t3",
     .value = [](const Ieeest& p) { return p.t1 + p.t3; }},
    {.name = "b2",
     .text = "=t1*t3",
     .value = [](const Ieeest& p) { return p.t1 * p.t3; }},
    {.name = "a1",
     .text = "=t2+t4",
     .value = [](const Ieeest& p) { return p.t2 + p.t4; }},
    {.name = "a2",
     .text = "=t2*t4",
     .value = [](const Ieeest& p) { return p.t2 * p.t4; }},
}};
// KS T5 s/(1 + T6 s)
constexpr std::array<ParamDecl<Ieeest>, 2> ieeest_wo {{
    {.name = "k",
     .text = "=ks*t5",
     .value = [](const Ieeest& p) { return p.ks * p.t5; }},
    {.name = "t", .text = "t6"},
}};
// output cut-off: 0 when VCT > VCU or VCT < VCL (each only when > 0)
constexpr std::array<ParamDecl<Ieeest>, 1> ieeest_cu {{
    {.name = "thr",
     .text = "vcu",
     .value = [](const Ieeest& p)
     { return p.vcu.value_or(0.0) > 0.0 ? *p.vcu : k_ieeest_off; }},
}};
constexpr std::array<ParamDecl<Ieeest>, 1> ieeest_cl {{
    {.name = "thr",
     .text = "vcl",
     .value = [](const Ieeest& p)
     { return p.vcl.value_or(0.0) > 0.0 ? *p.vcl : -k_ieeest_off; }},
}};
constexpr std::array<BlockDecl<Ieeest>, 7> ieeest_blocks {{
    {.id = "f1",
     .kernel = Kernel::lead_lag2,
     .params = ieeest_f1,
     .state = "f1"},
    {.id = "f2",
     .kernel = Kernel::lead_lag2,
     .params = ieeest_f2,
     .state = "f2"},
    {.id = "ll",
     .kernel = Kernel::lead_lag2,
     .params = ieeest_ll,
     .state = "ll"},
    {.id = "wo", .kernel = Kernel::washout, .params = ieeest_wo, .state = "w"},
    {.id = "lim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "lsmin"},
     .lim_max = {.text = "lsmax"},
     .state = "vss"},
    {.id = "cu", .kernel = Kernel::select_switch, .params = ieeest_cu},
    {.id = "cl", .kernel = Kernel::select_switch, .params = ieeest_cl},
}};
constexpr std::array<EdgeDecl, 12> ieeest_edges {{
    {.from = "u", .to = "f1.in"},
    {.from = "f1.out", .to = "f2.in"},
    {.from = "f2.out", .to = "ll.in"},
    {.from = "ll.out", .to = "wo.in"},
    // cu: VCT > VCU ? 0 : washout output
    {.from = "zero", .to = "cu.in"},
    {.from = "wo.out", .to = "cu.in2"},
    {.from = "vt", .to = "cu.in3"},
    // cl: VCT > VCL ? cu : 0
    {.from = "cu.out", .to = "cl.in"},
    {.from = "zero", .to = "cl.in2"},
    {.from = "vt", .to = "cl.in3"},
    // the limits after the cut-off (a cut 0 stays 0): the output state
    {.from = "cl.out", .to = "lim.in"},
    {.from = "lim.out", .to = "vs"},
}};
constexpr GraphDecl<Ieeest> ieeest_graph {
    .model = "ieeest",
    .reference = "PSS/E IEEEST (IEEE 421.5-1981 PSS), PSS/E Model Library",
    .fields = ieeest_fields,
    .inputs = ieeest_in,
    .outputs = ieeest_out,
    .blocks = ieeest_blocks,
    .edges = ieeest_edges,
};
static_assert(graph_ok(ieeest_graph));

// ---- ESST4B (IEEE 421.5 ST4B, PSS/E ESST4B) --------------------------------
//
// PI voltage regulator → TA lag → PI inner field-voltage loop (KG·Efd
// feedback) → times VB = min(VE·FEX(IN), VBMAX), with the compound
// source VE = |KP·e^{jθp}·Vt + j(KI + KP·e^{jθp}·XL)·It| and IN =
// KC·IFD/VE (OpenIPSL PSSE.ES.ESST4B, PSS/E verified).  Vt network
// frame, It and IFD machine base.  The OEL low-value gate and VUEL are
// not modelled (no OEL/UEL models yet).

double esst4b_a(const Esst4b& p)  // KP cos θp
{
  return p.kp * std::cos(p.thetap.value_or(0.0) * std::numbers::pi / 180.0);
}
double esst4b_b(const Esst4b& p)  // KP sin θp
{
  return p.kp * std::sin(p.thetap.value_or(0.0) * std::numbers::pi / 180.0);
}
// j·(KI + KP e^{jθp} XL) = cr + j ci
double esst4b_cr(const Esst4b& p)
{
  return -esst4b_b(p) * p.xl.value_or(0.0);
}
double esst4b_ci(const Esst4b& p)
{
  return p.ki.value_or(0.0) + (esst4b_a(p) * p.xl.value_or(0.0));
}
/// VB has no lower limit in PSS/E (VBMAX only); VE·FEX >= 0, so a floor
/// below 0 never binds (finite: a forced mode stays well scaled).
constexpr double k_esst4b_vb_floor = -1.0;

constexpr std::array<FieldDecl<Esst4b>, 17> esst4b_fields {{
    {.name = "tr", .get = [](const Esst4b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esst4b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esst4b& p) { return p.kir; }},
    {.name = "vrmax", .get = [](const Esst4b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esst4b& p) { return p.vrmin; }},
    {.name = "ta", .get = [](const Esst4b& p) { return p.ta; }},
    {.name = "kpm", .get = [](const Esst4b& p) { return p.kpm; }},
    {.name = "kim", .get = [](const Esst4b& p) { return p.kim; }},
    {.name = "vmmax", .get = [](const Esst4b& p) { return p.vmmax; }},
    {.name = "vmmin", .get = [](const Esst4b& p) { return p.vmmin; }},
    {.name = "kg", .get = [](const Esst4b& p) { return p.kg.value_or(0.0); }},
    {.name = "kp", .get = [](const Esst4b& p) { return p.kp; }},
    {.name = "ki", .get = [](const Esst4b& p) { return p.ki.value_or(0.0); }},
    {.name = "vbmax",
     .get = [](const Esst4b& p) { return p.vbmax.value_or(99.0); }},
    {.name = "kc", .get = [](const Esst4b& p) { return p.kc; }},
    {.name = "xl", .get = [](const Esst4b& p) { return p.xl.value_or(0.0); }},
    {.name = "thetap",
     .get = [](const Esst4b& p) { return p.thetap.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 8> esst4b_in {{
    {.id = "vt", .label = "|Vt|", .unit = "p.u.", .endpoint = "machine.vt"},
    {.id = "vref", .label = "Vref", .unit = "p.u.", .endpoint = "init"},
    {.id = "vs",
     .label = "VOTHSG",
     .unit = "p.u.",
     .endpoint = "slot.pss.vs",
     .optional = true},
    {.id = "vre",
     .label = "Re Vt",
     .unit = "p.u.",
     .endpoint = "machine.vt_re"},
    {.id = "vim",
     .label = "Im Vt",
     .unit = "p.u.",
     .endpoint = "machine.vt_im"},
    {.id = "ire",
     .label = "Re It",
     .unit = "p.u.",
     .endpoint = "machine.it_re"},
    {.id = "iim",
     .label = "Im It",
     .unit = "p.u.",
     .endpoint = "machine.it_im"},
    {.id = "ifd", .label = "IFD", .unit = "p.u.", .endpoint = "machine.ifd"},
}};
constexpr std::array<SignalDecl, 1> esst4b_out {{
    {.id = "efd", .label = "Efd", .unit = "p.u.", .endpoint = "machine.efd"},
}};
constexpr std::array<ParamDecl<Esst4b>, 2> esst4b_tr {{
    {.name = "k", .text = "=1", .value = [](const Esst4b&) { return 1.0; }},
    {.name = "t", .text = "tr"},
}};
constexpr std::array<ParamDecl<Esst4b>, 2> esst4b_pir {{
    {.name = "kp", .text = "kpr"},
    {.name = "ki", .text = "kir"},
}};
constexpr std::array<ParamDecl<Esst4b>, 2> esst4b_ta {{
    {.name = "k", .text = "=1", .value = [](const Esst4b&) { return 1.0; }},
    {.name = "t", .text = "ta"},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_kg {{
    {.name = "k", .text = "kg"},
}};
constexpr std::array<ParamDecl<Esst4b>, 2> esst4b_pim {{
    {.name = "kp", .text = "kpm"},
    {.name = "ki", .text = "kim"},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_ga {{
    {.name = "k", .text = "=kp*cos(thetap)", .value = esst4b_a},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_gb {{
    {.name = "k", .text = "=kp*sin(thetap)", .value = esst4b_b},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_gnb {{
    {.name = "k",
     .text = "=-kp*sin(thetap)",
     .value = [](const Esst4b& p) { return -esst4b_b(p); }},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_gcr {{
    {.name = "k", .text = "=-kp*sin(thetap)*xl", .value = esst4b_cr},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_gci {{
    {.name = "k", .text = "=ki+kp*cos(thetap)*xl", .value = esst4b_ci},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_gnci {{
    {.name = "k",
     .text = "=-(ki+kp*cos(thetap)*xl)",
     .value = [](const Esst4b& p) { return -esst4b_ci(p); }},
}};
constexpr std::array<ParamDecl<Esst4b>, 1> esst4b_kc {{
    {.name = "k", .text = "kc"},
}};
constexpr std::array<BlockDecl<Esst4b>, 28> esst4b_blocks {{
    {.id = "tr", .kernel = Kernel::lag, .params = esst4b_tr, .state = "vc"},
    {.id = "err", .kernel = Kernel::sum, .signs = "+-+"},
    {.id = "pir",
     .kernel = Kernel::pi,
     .params = esst4b_pir,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vrmin"},
     .lim_max = {.text = "vrmax"},
     .state = "vrp"},
    {.id = "ta", .kernel = Kernel::lag, .params = esst4b_ta, .state = "va"},
    {.id = "kg", .kernel = Kernel::gain, .params = esst4b_kg},
    {.id = "fb", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "pim",
     .kernel = Kernel::pi,
     .params = esst4b_pim,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vmmin"},
     .lim_max = {.text = "vmmax"},
     .state = "vmi"},
    // VE: Re = a vr − b vi + cr ir − ci ii, Im = b vr + a vi + ci ir + cr ii
    {.id = "g_avr", .kernel = Kernel::gain, .params = esst4b_ga},
    {.id = "g_bvi", .kernel = Kernel::gain, .params = esst4b_gnb},
    {.id = "g_crir", .kernel = Kernel::gain, .params = esst4b_gcr},
    {.id = "g_ciii", .kernel = Kernel::gain, .params = esst4b_gnci},
    {.id = "g_bvr", .kernel = Kernel::gain, .params = esst4b_gb},
    {.id = "g_avi", .kernel = Kernel::gain, .params = esst4b_ga},
    {.id = "g_ciir", .kernel = Kernel::gain, .params = esst4b_gci},
    {.id = "g_crii", .kernel = Kernel::gain, .params = esst4b_gcr},
    {.id = "ve_re", .kernel = Kernel::sum, .signs = "++++"},
    {.id = "ve_im", .kernel = Kernel::sum, .signs = "++++"},
    {.id = "re2", .kernel = Kernel::product},
    {.id = "im2", .kernel = Kernel::product},
    {.id = "ve2", .kernel = Kernel::sum, .signs = "++"},
    {.id = "ve", .kernel = Kernel::sqrt, .label = "|·|"},
    {.id = "kc", .kernel = Kernel::gain, .params = esst4b_kc},
    {.id = "in", .kernel = Kernel::divide},
    {.id = "fex", .kernel = Kernel::rectifier_fex, .label = "FEX"},
    {.id = "vbx", .kernel = Kernel::product},
    {.id = "vb",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "=-1",
                 .value = [](const Esst4b&) { return k_esst4b_vb_floor; }},
     .lim_max = {.text = "vbmax"},
     .state = "vb"},
    {.id = "vbvm", .kernel = Kernel::product},
    {.id = "out", .kernel = Kernel::sum, .state = "efd", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 44> esst4b_edges {{
    {.from = "vt", .to = "tr.in"},
    {.from = "vref", .to = "err.in"},
    {.from = "tr.out", .to = "err.in2"},
    {.from = "vs", .to = "err.in3"},
    {.from = "err.out", .to = "pir.in"},
    {.from = "pir.out", .to = "ta.in"},
    {.from = "out.out", .to = "kg.in"},
    {.from = "ta.out", .to = "fb.in"},
    {.from = "kg.out", .to = "fb.in2"},
    {.from = "fb.out", .to = "pim.in"},
    {.from = "vre", .to = "g_avr.in"},
    {.from = "vim", .to = "g_bvi.in"},
    {.from = "ire", .to = "g_crir.in"},
    {.from = "iim", .to = "g_ciii.in"},
    {.from = "vre", .to = "g_bvr.in"},
    {.from = "vim", .to = "g_avi.in"},
    {.from = "ire", .to = "g_ciir.in"},
    {.from = "iim", .to = "g_crii.in"},
    {.from = "g_avr.out", .to = "ve_re.in"},
    {.from = "g_bvi.out", .to = "ve_re.in2"},
    {.from = "g_crir.out", .to = "ve_re.in3"},
    {.from = "g_ciii.out", .to = "ve_re.in4"},
    {.from = "g_bvr.out", .to = "ve_im.in"},
    {.from = "g_avi.out", .to = "ve_im.in2"},
    {.from = "g_ciir.out", .to = "ve_im.in3"},
    {.from = "g_crii.out", .to = "ve_im.in4"},
    {.from = "ve_re.out", .to = "re2.in"},
    {.from = "ve_re.out", .to = "re2.in2"},
    {.from = "ve_im.out", .to = "im2.in"},
    {.from = "ve_im.out", .to = "im2.in2"},
    {.from = "re2.out", .to = "ve2.in"},
    {.from = "im2.out", .to = "ve2.in2"},
    {.from = "ve2.out", .to = "ve.in"},
    {.from = "ifd", .to = "kc.in"},
    {.from = "kc.out", .to = "in.in"},
    {.from = "ve.out", .to = "in.in2"},
    {.from = "in.out", .to = "fex.in"},
    {.from = "ve.out", .to = "vbx.in"},
    {.from = "fex.out", .to = "vbx.in2"},
    {.from = "vbx.out", .to = "vb.in"},
    {.from = "pim.out", .to = "vbvm.in"},
    {.from = "vb.out", .to = "vbvm.in2"},
    {.from = "vbvm.out", .to = "out.in"},
    {.from = "out.out", .to = "efd"},
}};
constexpr GraphDecl<Esst4b> esst4b_graph {
    .model = "esst4b",
    .reference =
        "IEEE 421.5-2016 ST4B; PSS/E ESST4B, PSS/E Model Library "
        "(OpenIPSL PSSE.ES.ESST4B, PSS/E verified)",
    .fields = esst4b_fields,
    .inputs = esst4b_in,
    .outputs = esst4b_out,
    .blocks = esst4b_blocks,
    .edges = esst4b_edges,
};
static_assert(graph_ok(esst4b_graph));

// ---- ESAC7B (IEEE 421.5-2016 AC7B, PSS/E ESAC7B) --------------------------
//
// PID voltage regulator (KPR + KIR/s + KDR s/(1 + s TDR), non-windup
// [VRMIN, VRMAX]) → − KF1·EFD − KF2·VFE → PI (KPA, KIA) non-windup
// [VAMIN, VAMAX] → × KP·VT, floored at −KL·VFE (as OpenIPSL) → rotating
// exciter TE VE' = VR − VFE, VFE = (KE + SE(VE)) VE + KD·IFD, VE in
// [VEMIN, (VFEMAX − KD·IFD)/(KE + SE(VE))] (an exact variable limit) →
// EFD = VE·FEX(KC·IFD/VE); KF3 s/(1 + s TF3) rate feedback of VFE.
// OpenIPSL PSSE.ES.AC7B (not marked verified).  The PID is a non-windup
// PI plus the derivative, clamped at [VRMIN, VRMAX]; OpenIPSL's PID
// resets its integrator instead (documented difference).

/// a limit that never binds (finite: a forced mode stays well scaled)
constexpr double k_esac7b_off = 1e3;

constexpr std::array<FieldDecl<Esac7b>, 27> esac7b_fields {{
    {.name = "tr", .get = [](const Esac7b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esac7b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esac7b& p) { return p.kir; }},
    {.name = "kdr", .get = [](const Esac7b& p) { return p.kdr; }},
    {.name = "tdr", .get = [](const Esac7b& p) { return p.tdr; }},
    {.name = "vrmax", .get = [](const Esac7b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esac7b& p) { return p.vrmin; }},
    {.name = "kpa", .get = [](const Esac7b& p) { return p.kpa; }},
    {.name = "kia", .get = [](const Esac7b& p) { return p.kia; }},
    {.name = "vamax", .get = [](const Esac7b& p) { return p.vamax; }},
    {.name = "vamin", .get = [](const Esac7b& p) { return p.vamin; }},
    {.name = "kp", .get = [](const Esac7b& p) { return p.kp; }},
    {.name = "kl", .get = [](const Esac7b& p) { return p.kl; }},
    {.name = "te", .get = [](const Esac7b& p) { return p.te; }},
    {.name = "kc", .get = [](const Esac7b& p) { return p.kc; }},
    {.name = "kd", .get = [](const Esac7b& p) { return p.kd; }},
    {.name = "ke", .get = [](const Esac7b& p) { return p.ke; }},
    {.name = "kf1", .get = [](const Esac7b& p) { return p.kf1; }},
    {.name = "kf2", .get = [](const Esac7b& p) { return p.kf2; }},
    {.name = "kf3", .get = [](const Esac7b& p) { return p.kf3; }},
    {.name = "tf3", .get = [](const Esac7b& p) { return p.tf3; }},
    {.name = "vemin", .get = [](const Esac7b& p) { return p.vemin; }},
    {.name = "vfemax", .get = [](const Esac7b& p) { return p.vfemax; }},
    {.name = "e1", .get = [](const Esac7b& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esac7b& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esac7b& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esac7b& p) { return p.se2.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 6> esac7b_in {{
    {.id = "vt", .label = "|Vt|", .unit = "p.u.", .endpoint = "machine.vt"},
    {.id = "vref", .label = "Vref", .unit = "p.u.", .endpoint = "init"},
    {.id = "vs",
     .label = "VOTHSG",
     .unit = "p.u.",
     .endpoint = "slot.pss.vs",
     .optional = true},
    {.id = "ifd", .label = "IFD", .unit = "p.u.", .endpoint = "machine.ifd"},
    {.id = "ke_c",
     .label = "KE",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "ke"},
    {.id = "vfemax_c",
     .label = "VFEMAX",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "vfemax"},
}};
constexpr std::array<SignalDecl, 1> esac7b_out {{
    {.id = "efd", .label = "Efd", .unit = "p.u.", .endpoint = "machine.efd"},
}};
constexpr std::array<ParamDecl<Esac7b>, 2> esac7b_tr {{
    {.name = "k", .text = "=1", .value = [](const Esac7b&) { return 1.0; }},
    {.name = "t", .text = "tr"},
}};
constexpr std::array<ParamDecl<Esac7b>, 2> esac7b_pir {{
    {.name = "kp", .text = "kpr"},
    {.name = "ki", .text = "kir"},
}};
constexpr std::array<ParamDecl<Esac7b>, 2> esac7b_dr {{
    {.name = "k", .text = "kdr"},
    {.name = "t", .text = "tdr"},
}};
constexpr std::array<ParamDecl<Esac7b>, 2> esac7b_pia {{
    {.name = "kp", .text = "kpa"},
    {.name = "ki", .text = "kia"},
}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kf1 {
    {{.name = "k", .text = "kf1"}}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kf2 {
    {{.name = "k", .text = "kf2"}}};
constexpr std::array<ParamDecl<Esac7b>, 2> esac7b_kf3 {{
    {.name = "k", .text = "kf3"},
    {.name = "t", .text = "tf3"},
}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kp {
    {{.name = "k", .text = "kp"}}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kl {{
    {.name = "k",
     .text = "=-kl",
     .value = [](const Esac7b& p) { return -p.kl; }},
}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kd {
    {{.name = "k", .text = "kd"}}};
constexpr std::array<ParamDecl<Esac7b>, 1> esac7b_kc {
    {{.name = "k", .text = "kc"}}};
constexpr std::array<ParamDecl<Esac7b>, 6> esac7b_ve {{
    {.name = "ke", .text = "ke"},
    {.name = "te", .text = "te"},
    {.name = "e1", .text = "e1"},
    {.name = "se1", .text = "se1"},
    {.name = "e2", .text = "e2"},
    {.name = "se2", .text = "se2"},
}};
constexpr std::array<ParamDecl<Esac7b>, 4> esac7b_se {{
    {.name = "e1", .text = "e1"},
    {.name = "se1", .text = "se1"},
    {.name = "e2", .text = "e2"},
    {.name = "se2", .text = "se2"},
}};

constexpr std::array<BlockDecl<Esac7b>, 27> esac7b_blocks {{
    {.id = "tr", .kernel = Kernel::lag, .params = esac7b_tr, .state = "vc"},
    {.id = "verr", .kernel = Kernel::sum, .signs = "+-+-"},
    // PID regulator VR
    {.id = "pir",
     .kernel = Kernel::pi,
     .params = esac7b_pir,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vrmin"},
     .lim_max = {.text = "vrmax"},
     .state = "vri"},
    {.id = "dr",
     .kernel = Kernel::washout,
     .params = esac7b_dr,
     .state = "vrd"},
    {.id = "pid", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vr",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vrmin"},
     .lim_max = {.text = "vrmax"},
     .state = "vr"},
    // field-current loop VA
    {.id = "g_f1", .kernel = Kernel::gain, .params = esac7b_kf1},
    {.id = "g_f2", .kernel = Kernel::gain, .params = esac7b_kf2},
    {.id = "aerr", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "va",
     .kernel = Kernel::pi,
     .params = esac7b_pia,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vamin"},
     .lim_max = {.text = "vamax"},
     .state = "va"},
    {.id = "g_kp", .kernel = Kernel::gain, .params = esac7b_kp},
    {.id = "kpvt", .kernel = Kernel::product},
    {.id = "g_kl", .kernel = Kernel::gain, .params = esac7b_kl},
    {.id = "ic", .kernel = Kernel::max_gate},
    // rotating exciter VE, VFE and its variable upper limit
    {.id = "g_kd", .kernel = Kernel::gain, .params = esac7b_kd},
    {.id = "ex_in", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "ve",
     .kernel = Kernel::exciter_field_vl,
     .params = esac7b_ve,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vemin"},
     .lim_max = {.text = "=1000",
                 .value = [](const Esac7b&) { return k_esac7b_off; }},
     .state = "ve"},
    {.id = "se", .kernel = Kernel::saturation, .params = esac7b_se},
    {.id = "kse", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vfe_p", .kernel = Kernel::product},
    {.id = "vfe", .kernel = Kernel::sum, .signs = "++"},
    {.id = "num", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "up", .kernel = Kernel::divide},
    {.id = "f3",
     .kernel = Kernel::washout,
     .params = esac7b_kf3,
     .state = "vf3"},
    // rectifier: EFD = VE·FEX(KC·IFD/VE)
    {.id = "g_kc", .kernel = Kernel::gain, .params = esac7b_kc},
    {.id = "rect", .kernel = Kernel::rectifier_efd},
    {.id = "efd_s", .kernel = Kernel::sum, .state = "efd", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 44> esac7b_edges {{
    {.from = "vt", .to = "tr.in"},
    {.from = "vref", .to = "verr.in"},
    {.from = "tr.out", .to = "verr.in2"},
    {.from = "vs", .to = "verr.in3"},
    {.from = "f3.out", .to = "verr.in4"},
    {.from = "verr.out", .to = "pir.in"},
    {.from = "verr.out", .to = "dr.in"},
    {.from = "pir.out", .to = "pid.in"},
    {.from = "dr.out", .to = "pid.in2"},
    {.from = "pid.out", .to = "vr.in"},
    {.from = "efd_s.out", .to = "g_f1.in"},
    {.from = "vfe.out", .to = "g_f2.in"},
    {.from = "vr.out", .to = "aerr.in"},
    {.from = "g_f1.out", .to = "aerr.in2"},
    {.from = "g_f2.out", .to = "aerr.in3"},
    {.from = "aerr.out", .to = "va.in"},
    {.from = "vt", .to = "g_kp.in"},
    {.from = "g_kp.out", .to = "kpvt.in"},
    {.from = "va.out", .to = "kpvt.in2"},
    {.from = "vfe.out", .to = "g_kl.in"},
    {.from = "kpvt.out", .to = "ic.in"},
    {.from = "g_kl.out", .to = "ic.in2"},
    {.from = "ifd", .to = "g_kd.in"},
    {.from = "ic.out", .to = "ex_in.in"},
    {.from = "g_kd.out", .to = "ex_in.in2"},
    {.from = "ex_in.out", .to = "ve.in"},
    {.from = "up.out", .to = "ve.in2"},
    {.from = "ve.out", .to = "se.in"},
    {.from = "ke_c", .to = "kse.in"},
    {.from = "se.out", .to = "kse.in2"},
    {.from = "kse.out", .to = "vfe_p.in"},
    {.from = "ve.out", .to = "vfe_p.in2"},
    {.from = "vfe_p.out", .to = "vfe.in"},
    {.from = "g_kd.out", .to = "vfe.in2"},
    {.from = "vfemax_c", .to = "num.in"},
    {.from = "g_kd.out", .to = "num.in2"},
    {.from = "num.out", .to = "up.in"},
    {.from = "kse.out", .to = "up.in2"},
    {.from = "vfe.out", .to = "f3.in"},
    {.from = "ifd", .to = "g_kc.in"},
    {.from = "ve.out", .to = "rect.in"},
    {.from = "g_kc.out", .to = "rect.in2"},
    {.from = "rect.out", .to = "efd_s.in"},
    {.from = "efd_s.out", .to = "efd"},
}};
constexpr GraphDecl<Esac7b> esac7b_graph {
    .model = "esac7b",
    .reference =
        "IEEE Std 421.5-2016 AC7B; PSS/E ESAC7B (OpenIPSL "
        "PSSE.ES.AC7B, not marked verified)",
    .fields = esac7b_fields,
    .inputs = esac7b_in,
    .outputs = esac7b_out,
    .blocks = esac7b_blocks,
    .edges = esac7b_edges,
};
static_assert(graph_ok(esac7b_graph));

// ---- PSS2A / PSS2B (IEEE 421.5 dual-input stabilizer) ----------------------
//
// Input j → [PSS2B limit VSIjMIN..VSIjMAX] → two washouts sT/(1+sT)
// (T = 0: bypassed) → path 1: 1/(1+sT6), path 2: KS2/(1+sT7);
// RTF[path 1 + KS3·path 2] − path 2 → KS1 → (1+sT1)/(1+sT2) →
// (1+sT3)/(1+sT4) → (1+sT10)/(1+sT11) (PSS2B) → [VSTMIN, VSTMAX].  The
// ramp-tracking filter [(1+sT8)/(1+sT9)^M]^N = (1+sT8)^N/(1+sT9)^{MN}
// (M·N <= 8) is spread over four second-order sections, factors 2k and
// 2k+1 in section k (an unused factor is 1).

int pss2a_mn(const Pss2a& p)
{
  return p.m.value_or(5) * p.n.value_or(1);
}
/// Order (0, 1, 2) of section k of a factor repeated `total` times.
constexpr int pss2a_order(int total, int k)
{
  return std::clamp(total - (2 * k), 0, 2);
}
/// b1 / b2 (numerator, T8) or a1 / a2 (denominator, T9) of section k.
template<int K, bool Den, int Coef>
double pss2a_rtf(const Pss2a& p)
{
  const int d = pss2a_order(Den ? pss2a_mn(p) : p.n.value_or(1), K);
  const double t = Den ? p.t9 : p.t8;
  if constexpr (Coef == 1) {
    return static_cast<double>(d) * t;
  } else {
    return d == 2 ? t * t : 0.0;
  }
}
/// A limit that never binds (PSS2A, or a PSS2B limit not given): far
/// beyond any input signal, finite so a forced mode stays well scaled.
constexpr double k_pss2a_off = 1e3;
/// The washout switch: in3 (0) > thr selects the washout, else the
/// bypass (T = 0).
template<Real Pss2a::* T>
double pss2a_wo_thr(const Pss2a& p)
{
  return p.*T > 0.0 ? -1.0 : 1.0;
}
/// The washout time constant (1 when bypassed: finite, unused).
template<Real Pss2a::* T>
double pss2a_wo_t(const Pss2a& p)
{
  return p.*T > 0.0 ? p.*T : 1.0;
}

constexpr std::array<FieldDecl<Pss2a>, 29> pss2a_fields {{
    {.name = "ics1",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ics1.value_or(1)); }},
    {.name = "ics2",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ics2.value_or(3)); }},
    {.name = "ib1",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ib1.value_or(0)); }},
    {.name = "ib2",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ib2.value_or(0)); }},
    {.name = "m",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.m.value_or(5)); }},
    {.name = "n",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.n.value_or(1)); }},
    {.name = "tw1", .get = [](const Pss2a& p) { return p.tw1; }},
    {.name = "tw2", .get = [](const Pss2a& p) { return p.tw2; }},
    {.name = "t6", .get = [](const Pss2a& p) { return p.t6; }},
    {.name = "tw3", .get = [](const Pss2a& p) { return p.tw3; }},
    {.name = "tw4", .get = [](const Pss2a& p) { return p.tw4; }},
    {.name = "t7", .get = [](const Pss2a& p) { return p.t7; }},
    {.name = "ks2", .get = [](const Pss2a& p) { return p.ks2; }},
    {.name = "ks3", .get = [](const Pss2a& p) { return p.ks3; }},
    {.name = "t8", .get = [](const Pss2a& p) { return p.t8; }},
    {.name = "t9", .get = [](const Pss2a& p) { return p.t9; }},
    {.name = "ks1", .get = [](const Pss2a& p) { return p.ks1; }},
    {.name = "t1", .get = [](const Pss2a& p) { return p.t1; }},
    {.name = "t2", .get = [](const Pss2a& p) { return p.t2; }},
    {.name = "t3", .get = [](const Pss2a& p) { return p.t3; }},
    {.name = "t4", .get = [](const Pss2a& p) { return p.t4; }},
    {.name = "vstmax", .get = [](const Pss2a& p) { return p.vstmax; }},
    {.name = "vstmin", .get = [](const Pss2a& p) { return p.vstmin; }},
    {.name = "t10", .get = [](const Pss2a& p) { return p.t10.value_or(0.0); }},
    {.name = "t11", .get = [](const Pss2a& p) { return p.t11.value_or(0.0); }},
    {.name = "vsi1max",
     .get = [](const Pss2a& p) { return p.vsi1max.value_or(k_pss2a_off); }},
    {.name = "vsi1min",
     .get = [](const Pss2a& p) { return p.vsi1min.value_or(-k_pss2a_off); }},
    {.name = "vsi2max",
     .get = [](const Pss2a& p) { return p.vsi2max.value_or(k_pss2a_off); }},
    {.name = "vsi2min",
     .get = [](const Pss2a& p) { return p.vsi2min.value_or(-k_pss2a_off); }},
}};
constexpr std::array<SignalDecl, 3> pss2a_in {{
    {.id = "u1",
     .label = "VSI1 (ICS1)",
     .unit = "p.u.",
     .endpoint = "select",
     .param = "0.02",  // ICS 2: the shared bus-frequency meter
     .select = "ics1",
     .choices = ieeest_ics},
    {.id = "u2",
     .label = "VSI2 (ICS2)",
     .unit = "p.u.",
     .endpoint = "select",
     .param = "0.02",
     .select = "ics2",
     .choices = ieeest_ics},
    {.id = "zero", .label = "0", .unit = "p.u.", .endpoint = "const"},
}};
constexpr std::array<SignalDecl, 1> pss2a_out {{
    {.id = "vs", .label = "VST", .unit = "p.u.", .endpoint = "slot.exciter.vs"},
}};
// washout k = t = TW (sT/(1+sT)); the switch after it keeps the
// washout when TW > 0, else its input
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_wo1 {{
    {.name = "k", .text = "=tw1", .value = pss2a_wo_t<&Pss2a::tw1>},
    {.name = "t", .text = "=tw1", .value = pss2a_wo_t<&Pss2a::tw1>},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_sw1 {{
    {.name = "thr", .text = "=1-2*(tw1>0)", .value = pss2a_wo_thr<&Pss2a::tw1>},
}};
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_wo2 {{
    {.name = "k", .text = "=tw2", .value = pss2a_wo_t<&Pss2a::tw2>},
    {.name = "t", .text = "=tw2", .value = pss2a_wo_t<&Pss2a::tw2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_sw2 {{
    {.name = "thr", .text = "=1-2*(tw2>0)", .value = pss2a_wo_thr<&Pss2a::tw2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_wo3 {{
    {.name = "k", .text = "=tw3", .value = pss2a_wo_t<&Pss2a::tw3>},
    {.name = "t", .text = "=tw3", .value = pss2a_wo_t<&Pss2a::tw3>},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_sw3 {{
    {.name = "thr", .text = "=1-2*(tw3>0)", .value = pss2a_wo_thr<&Pss2a::tw3>},
}};
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_wo4 {{
    {.name = "k", .text = "=tw4", .value = pss2a_wo_t<&Pss2a::tw4>},
    {.name = "t", .text = "=tw4", .value = pss2a_wo_t<&Pss2a::tw4>},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_sw4 {{
    {.name = "thr", .text = "=1-2*(tw4>0)", .value = pss2a_wo_thr<&Pss2a::tw4>},
}};
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_t6 {{
    {.name = "k", .text = "=1", .value = [](const Pss2a&) { return 1.0; }},
    {.name = "t", .text = "t6"},
}};
constexpr std::array<ParamDecl<Pss2a>, 2> pss2a_t7 {{
    {.name = "k", .text = "ks2"},
    {.name = "t", .text = "t7"},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_ks3 {{
    {.name = "k", .text = "ks3"},
}};
constexpr std::array<ParamDecl<Pss2a>, 1> pss2a_ks1 {{
    {.name = "k", .text = "ks1"},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_rtf0 {{
    {.name = "b1",
     .text = "=min(max(n-0,0),2)*t8",
     .value = pss2a_rtf<0, false, 1>},
    {.name = "b2", .text = "=(n-0>1)*t8*t8", .value = pss2a_rtf<0, false, 2>},
    {.name = "a1",
     .text = "=min(max(m*n-0,0),2)*t9",
     .value = pss2a_rtf<0, true, 1>},
    {.name = "a2", .text = "=(m*n-0>1)*t9*t9", .value = pss2a_rtf<0, true, 2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_rtf1 {{
    {.name = "b1",
     .text = "=min(max(n-2,0),2)*t8",
     .value = pss2a_rtf<1, false, 1>},
    {.name = "b2", .text = "=(n-2>1)*t8*t8", .value = pss2a_rtf<1, false, 2>},
    {.name = "a1",
     .text = "=min(max(m*n-2,0),2)*t9",
     .value = pss2a_rtf<1, true, 1>},
    {.name = "a2", .text = "=(m*n-2>1)*t9*t9", .value = pss2a_rtf<1, true, 2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_rtf2 {{
    {.name = "b1",
     .text = "=min(max(n-4,0),2)*t8",
     .value = pss2a_rtf<2, false, 1>},
    {.name = "b2", .text = "=(n-4>1)*t8*t8", .value = pss2a_rtf<2, false, 2>},
    {.name = "a1",
     .text = "=min(max(m*n-4,0),2)*t9",
     .value = pss2a_rtf<2, true, 1>},
    {.name = "a2", .text = "=(m*n-4>1)*t9*t9", .value = pss2a_rtf<2, true, 2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_rtf3 {{
    {.name = "b1",
     .text = "=min(max(n-6,0),2)*t8",
     .value = pss2a_rtf<3, false, 1>},
    {.name = "b2", .text = "=(n-6>1)*t8*t8", .value = pss2a_rtf<3, false, 2>},
    {.name = "a1",
     .text = "=min(max(m*n-6,0),2)*t9",
     .value = pss2a_rtf<3, true, 1>},
    {.name = "a2", .text = "=(m*n-6>1)*t9*t9", .value = pss2a_rtf<3, true, 2>},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_ll1 {{
    {.name = "b1", .text = "t1"},
    {.name = "b2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
    {.name = "a1", .text = "t2"},
    {.name = "a2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_ll2 {{
    {.name = "b1", .text = "t3"},
    {.name = "b2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
    {.name = "a1", .text = "t4"},
    {.name = "a2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
}};
constexpr std::array<ParamDecl<Pss2a>, 4> pss2a_ll3 {{
    {.name = "b1", .text = "t10"},
    {.name = "b2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
    {.name = "a1", .text = "t11"},
    {.name = "a2", .text = "=0", .value = [](const Pss2a&) { return 0.0; }},
}};
constexpr std::array<BlockDecl<Pss2a>, 24> pss2a_blocks {{
    {.id = "vsi1",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vsi1min"},
     .lim_max = {.text = "vsi1max"},
     .state = "vsi1"},
    {.id = "wo1",
     .kernel = Kernel::washout,
     .params = pss2a_wo1,
     .state = "w1"},
    {.id = "sw1", .kernel = Kernel::select_switch, .params = pss2a_sw1},
    {.id = "wo2",
     .kernel = Kernel::washout,
     .params = pss2a_wo2,
     .state = "w2"},
    {.id = "sw2", .kernel = Kernel::select_switch, .params = pss2a_sw2},
    {.id = "lag6", .kernel = Kernel::lag, .params = pss2a_t6, .state = "x6"},
    {.id = "vsi2",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vsi2min"},
     .lim_max = {.text = "vsi2max"},
     .state = "vsi2"},
    {.id = "wo3",
     .kernel = Kernel::washout,
     .params = pss2a_wo3,
     .state = "w3"},
    {.id = "sw3", .kernel = Kernel::select_switch, .params = pss2a_sw3},
    {.id = "wo4",
     .kernel = Kernel::washout,
     .params = pss2a_wo4,
     .state = "w4"},
    {.id = "sw4", .kernel = Kernel::select_switch, .params = pss2a_sw4},
    {.id = "lag7", .kernel = Kernel::lag, .params = pss2a_t7, .state = "x7"},
    {.id = "ks3", .kernel = Kernel::gain, .params = pss2a_ks3},
    {.id = "sum1", .kernel = Kernel::sum, .signs = "++"},
    {.id = "rtf0",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_rtf0,
     .state = "r0"},
    {.id = "rtf1",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_rtf1,
     .state = "r1"},
    {.id = "rtf2",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_rtf2,
     .state = "r2"},
    {.id = "rtf3",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_rtf3,
     .state = "r3"},
    {.id = "sum2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "ks1", .kernel = Kernel::gain, .params = pss2a_ks1},
    {.id = "ll1",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_ll1,
     .state = "l1"},
    {.id = "ll2",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_ll2,
     .state = "l2"},
    {.id = "ll3",
     .kernel = Kernel::lead_lag2,
     .params = pss2a_ll3,
     .state = "l3"},
    {.id = "vst",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vstmin"},
     .lim_max = {.text = "vstmax"},
     .state = "vst"},
}};
constexpr std::array<EdgeDecl, 35> pss2a_edges {{
    {.from = "u1", .to = "vsi1.in"},
    {.from = "vsi1.out", .to = "wo1.in"},
    {.from = "wo1.out", .to = "sw1.in"},
    {.from = "vsi1.out", .to = "sw1.in2"},
    {.from = "zero", .to = "sw1.in3"},
    {.from = "sw1.out", .to = "wo2.in"},
    {.from = "wo2.out", .to = "sw2.in"},
    {.from = "sw1.out", .to = "sw2.in2"},
    {.from = "zero", .to = "sw2.in3"},
    {.from = "sw2.out", .to = "lag6.in"},
    {.from = "u2", .to = "vsi2.in"},
    {.from = "vsi2.out", .to = "wo3.in"},
    {.from = "wo3.out", .to = "sw3.in"},
    {.from = "vsi2.out", .to = "sw3.in2"},
    {.from = "zero", .to = "sw3.in3"},
    {.from = "sw3.out", .to = "wo4.in"},
    {.from = "wo4.out", .to = "sw4.in"},
    {.from = "sw3.out", .to = "sw4.in2"},
    {.from = "zero", .to = "sw4.in3"},
    {.from = "sw4.out", .to = "lag7.in"},
    {.from = "lag7.out", .to = "ks3.in"},
    {.from = "lag6.out", .to = "sum1.in"},
    {.from = "ks3.out", .to = "sum1.in2"},
    {.from = "sum1.out", .to = "rtf0.in"},
    {.from = "rtf0.out", .to = "rtf1.in"},
    {.from = "rtf1.out", .to = "rtf2.in"},
    {.from = "rtf2.out", .to = "rtf3.in"},
    {.from = "rtf3.out", .to = "sum2.in"},
    {.from = "lag7.out", .to = "sum2.in2"},
    {.from = "sum2.out", .to = "ks1.in"},
    {.from = "ks1.out", .to = "ll1.in"},
    {.from = "ll1.out", .to = "ll2.in"},
    {.from = "ll2.out", .to = "ll3.in"},
    {.from = "ll3.out", .to = "vst.in"},
    {.from = "vst.out", .to = "vs"},
}};
constexpr GraphDecl<Pss2a> pss2a_graph {
    .model = "pss2a",
    .reference =
        "IEEE 421.5-2005 PSS2A / PSS2B; PSS/E PSS2A, PSS2B, PSS/E Model "
        "Library",
    .fields = pss2a_fields,
    .inputs = pss2a_in,
    .outputs = pss2a_out,
    .blocks = pss2a_blocks,
    .edges = pss2a_edges,
};
static_assert(graph_ok(pss2a_graph));

// ---- generic plumbing
// ----------------------------------------------------------

/// GUI view of a declaration (gui/docs/block-graph-schema.md).
template<class P>
SchemaBlockGraph describe_graph(const GraphDecl<P>& g)
{
  SchemaBlockGraph s {.version = 1, .reference = Name {g.reference}};
  const auto signal = [](const SignalDecl& d, bool input)
  {
    SchemaSignal x {.id = Name {d.id}};
    if (!d.label.empty()) {
      x.label = Name {d.label};
    }
    if (!d.unit.empty()) {
      x.unit = Name {d.unit};
    }
    (input ? x.source : x.sink) = Name {d.endpoint};
    if (d.optional) {
      x.optional = true;
    }
    if (d.init_fallback) {
      x.init_fallback = true;
    }
    if (!d.param.empty()) {
      x.param = Name {d.param};
    }
    if (!d.bus.empty()) {
      x.bus = Name {d.bus};
    }
    if (!d.branch.empty()) {
      x.branch = Name {d.branch};
    }
    if (!d.select.empty()) {
      x.select = Name {d.select};
      std::map<Name, Name> ch;
      for (std::size_t k = 0; k < d.choices.size(); ++k) {
        if (!d.choices[k].empty()) {
          ch.emplace(std::to_string(k + 1), Name {d.choices[k]});
        }
      }
      x.choices = std::move(ch);
    }
    return x;
  };
  for (const auto& d : g.inputs) {
    s.inputs.push_back(signal(d, true));
  }
  for (const auto& d : g.outputs) {
    s.outputs.push_back(signal(d, false));
  }
  for (const auto& b : g.blocks) {
    SchemaBlock x {
        .id = Name {b.id},
        .type = Name {kernel_info(b.kernel).gui_type},
    };
    if (!b.label.empty()) {
      x.label = Name {b.label};
    }
    if (b.kernel == Kernel::sum) {
      x.signs = Name {b.signs};
      Array<Name> ins(b.signs.size());
      for (const auto& e : g.edges) {
        const auto p = graph_detail::split_port(e.to);
        if (p.block == b.id) {
          const int k = graph_detail::port_index(p.port);
          ins[static_cast<std::size_t>(k)] = Name {e.from};
        }
      }
      x.inputs = std::move(ins);
    }
    for (const auto& p : b.params) {
      if (p.use != ParamUse::engine) {
        x.params.emplace(Name {p.name}, Name {p.text});
      }
    }
    if (b.limit != LimitKind::none) {
      x.limits = SchemaBlockLimits {
          .min = Name {b.lim_min.text},
          .max = Name {b.lim_max.text},
          .kind = Name {to_string(b.limit)},
      };
    }
    if (!b.state.empty()) {
      x.state = Name {b.state};
    }
    s.blocks.push_back(std::move(x));
  }
  for (const auto& e : g.edges) {
    SchemaEdge x {.from = Name {e.from}, .to = Name {e.to}};
    if (!e.state.empty()) {
      x.state = Name {e.state};
    }
    s.edges.push_back(std::move(x));
  }
  return s;
}

template<class P>
std::vector<std::string> problems_of(const GraphDecl<P>& g)
{
  std::vector<std::string> out;
  visit_graph_problems(
      g,
      [&out, &g](std::string_view what, std::string_view where)
      { out.push_back(std::format("{}: {}: '{}'", g.model, what, where)); });
  return out;
}

template<class P>
std::vector<std::string_view> fields_of(const GraphDecl<P>& g)
{
  std::vector<std::string_view> out;
  out.reserve(g.fields.size());
  for (const auto& f : g.fields) {
    out.push_back(f.name);
  }
  return out;
}

/// One BlockDiagramDae per record of `records`.
std::string cg_upper(std::string_view s)
{
  std::string u {s};
  for (auto& c : u) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return u;
}

}  // namespace

std::expected<SignalSource*, std::string> bound_source(
    std::string_view target,
    Uid generator,
    std::string_view what,
    const ControllerBuild& cb)
{
  if (target == "converter") {
    if (!cb.converter_for) {
      return std::unexpected(
          std::format("{}: no converters are available here", what));
    }
    auto c = cb.converter_for(generator, what);
    if (!c) {
      return std::unexpected(c.error());
    }
    return static_cast<SignalSource*>(*c);
  }
  auto m = cb.machine_for(generator, what);
  if (!m) {
    return std::unexpected(m.error());
  }
  return static_cast<SignalSource*>(*m);
}

namespace
{

template<class P>
std::expected<void, std::string> build_graph_devices(
    const GraphDecl<P>& g,
    ModelRole role,
    const std::vector<P>& records,
    ControllerBuild& cb)
{
  for (const auto& p : records) {
    auto src = bound_source(g.target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    BlockDiagramDae* raw = nullptr;
    try {
      auto cg = compile_graph(g, p);
      if (auto r = resolve_buses(cg, cb.bus_index); !r) {
        return std::unexpected(
            std::format("{} '{}': {}", cg_upper(g.model), p.name, r.error()));
      }
      if (auto r = resolve_branches(cg, cb.branch_index, cb.network); !r) {
        return std::unexpected(
            std::format("{} '{}': {}", cg_upper(g.model), p.name, r.error()));
      }
      auto dev = std::make_unique<BlockDiagramDae>(
          *cb.ctx, p.name, std::move(cg), **src, cb.bus_frequency);
      raw = dev.get();
      cb.problem->add_device(std::move(dev));  // declares the unknowns
    } catch (const std::invalid_argument& e) {
      return std::unexpected(
          std::format("{} '{}': {}", cg_upper(g.model), p.name, e.what()));
    }
    BuiltController bc {.generator = p.generator, .role = role, .device = raw};
    if constexpr (requires { p.uid; }) {
      bc.uid = p.uid;
    }
    if (g.fanout != nullptr) {
      auto f = g.fanout(p);
      bc.targets = std::move(f.targets);
      bc.share_init = f.share_init;
    }
    cb.built.push_back(std::move(bc));
    cb.controllers.emplace_back(p.generator, raw);
  }
  return {};
}

/// One hand-written device per record (models outside the block-graph
/// vocabulary, e.g. HYGOV's turbine q²/g² and its rate-limited PI).
template<class Dev, class P>
std::expected<void, std::string> build_native_devices(
    const std::vector<P>& records, ControllerBuild& cb)
{
  for (const auto& p : records) {
    auto m = cb.machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Dev>(*cb.ctx, p, **m);
    cb.controllers.emplace_back(p.generator, dev.get());
    cb.problem->add_device(std::move(dev));
  }
  return {};
}

/// Registry row of a graph-declared controller.
// ---- GGOV1 (PSS/E GGOV1, GE general governor) ------------------------------
// OpenIPSL PSSE.TG.GGOV1 (PSS/E verified): droop on Pe / FSR / stroke,
// PI speed governor (FSRN), load limiter (FSRT, windup PI as PSS/E;
// load_limiter: nonwindup stops it at 1), acceleration limiter (FSRA),
// LV gate, rate-limited valve, turbine Kturb (Wf − Wfnl), lead-lag,
// Dm ω.  PSS/E's FSRA = FSR(previous step) + Ka·DELT·(Aset − dω/dt) is
// discrete; here FSR(previous step) is FSR lagged by DELT, so an active
// limiter gives FSR' = Ka (Aset − dω/dt) (GE PSLF), O(DELT) from PSS/E.
// Kdgov s / (1 + s Tdgov) on the limited error (init: a zero branch);
// Kimw: the supervisory load controller, Pmwset = the initial filtered
// Pe (as OpenIPSL), its integrator limited to ±1.1 R; Trate > 0: the
// governor works on the turbine base (Pe·MBASE/Trate in, Pm·Trate/MBASE
// out).  Not modelled (validate_case rejects them): Teng > 0, Dm < 0;
// Rup / Rdown are ignored (as OpenIPSL).
double ggov1_rsel(const Ggov1& p, int k)  // R when rselect = k
{
  return p.rselect.value_or(1) == k ? p.r : 0.0;
}
double ggov1_delt(const Ggov1& p)
{
  return p.delt.value_or(0.005);
}
bool ggov1_nonwindup(const Ggov1& p)
{
  return p.load_limiter.value_or("pss_e") == "nonwindup";
}
/// a limit that never binds (finite: a forced mode stays well scaled)
constexpr double k_ggov1_off = 1e3;

double ggov1_kimw_lim(const Ggov1& p)  // ±1.1 R; unlimited at R = 0
{
  return p.r > 1e-6 ? 1.1 * p.r : k_ggov1_off;
}

constexpr std::array<FieldDecl<Ggov1>, 34> ggov1_fields {{
    {.name = "rselect",
     .get = [](const Ggov1& p)
     { return static_cast<double>(p.rselect.value_or(1)); }},
    {.name = "flag",
     .get = [](const Ggov1& p)
     { return static_cast<double>(p.flag.value_or(1)); }},
    {.name = "r", .get = [](const Ggov1& p) { return p.r; }},
    {.name = "tpelec", .get = [](const Ggov1& p) { return p.tpelec; }},
    {.name = "maxerr", .get = [](const Ggov1& p) { return p.maxerr; }},
    {.name = "minerr", .get = [](const Ggov1& p) { return p.minerr; }},
    {.name = "kpgov", .get = [](const Ggov1& p) { return p.kpgov; }},
    {.name = "kigov", .get = [](const Ggov1& p) { return p.kigov; }},
    {.name = "kdgov",
     .get = [](const Ggov1& p) { return p.kdgov.value_or(0.0); }},
    {.name = "tdgov",
     .get = [](const Ggov1& p) { return p.tdgov.value_or(1.0); }},
    {.name = "kimw",
     .get = [](const Ggov1& p) { return p.kimw.value_or(0.0); }},
    {.name = "trate",
     .get = [](const Ggov1& p) { return p.trate.value_or(0.0); }},
    {.name = "vmax", .get = [](const Ggov1& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Ggov1& p) { return p.vmin; }},
    {.name = "tact", .get = [](const Ggov1& p) { return p.tact; }},
    {.name = "kturb", .get = [](const Ggov1& p) { return p.kturb; }},
    {.name = "wfnl", .get = [](const Ggov1& p) { return p.wfnl; }},
    {.name = "tb", .get = [](const Ggov1& p) { return p.tb; }},
    {.name = "tc", .get = [](const Ggov1& p) { return p.tc.value_or(0.0); }},
    {.name = "tfload", .get = [](const Ggov1& p) { return p.tfload; }},
    {.name = "kpload", .get = [](const Ggov1& p) { return p.kpload; }},
    {.name = "kiload", .get = [](const Ggov1& p) { return p.kiload; }},
    {.name = "ldref", .get = [](const Ggov1& p) { return p.ldref; }},
    {.name = "dm", .get = [](const Ggov1& p) { return p.dm.value_or(0.0); }},
    {.name = "ropen", .get = [](const Ggov1& p) { return p.ropen; }},
    {.name = "rclose", .get = [](const Ggov1& p) { return p.rclose; }},
    {.name = "aset", .get = [](const Ggov1& p) { return p.aset; }},
    {.name = "ka", .get = [](const Ggov1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Ggov1& p) { return p.ta; }},
    {.name = "db", .get = [](const Ggov1& p) { return p.db.value_or(0.0); }},
    {.name = "tsa", .get = [](const Ggov1& p) { return p.tsa; }},
    {.name = "tsb", .get = [](const Ggov1& p) { return p.tsb; }},
    {.name = "delt", .get = ggov1_delt},
    {.name = "load_limiter",  // 1: nonwindup, 0: pss_e
     .get = [](const Ggov1& p) { return ggov1_nonwindup(p) ? 1.0 : 0.0; }},
}};
constexpr std::array<SignalDecl, 9> ggov1_in {{
    {.id = "pref", .label = "Pref", .unit = "p.u.", .endpoint = "init"},
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
    {.id = "pe", .label = "Pelec", .unit = "p.u.", .endpoint = "machine.pe"},
    {.id = "one",
     .label = "1",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "1"},
    {.id = "wfnl_c",
     .label = "Wfnl",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "wfnl"},
    {.id = "ldref_c",
     .label = "Ldref",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "ldref"},
    {.id = "aset_c",
     .label = "Aset",
     .unit = "p.u./s",
     .endpoint = "const",
     .param = "aset"},
    {.id = "mbase",
     .label = "MBASE",
     .unit = "MVA",
     .endpoint = "machine.mbase"},
    {.id = "trate_c",
     .label = "Trate",
     .unit = "MW",
     .endpoint = "const",
     .param = "trate"},
}};
constexpr std::array<SignalDecl, 1> ggov1_out {{
    {.id = "pm", .label = "PMECH", .unit = "p.u.", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_pe {{
    {.name = "k", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
    {.name = "t", .text = "tpelec"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gpe {{
    {.name = "k",
     .text = "=r*(rselect>0)",
     .value = [](const Ggov1& p) { return ggov1_rsel(p, 1); }},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gfsr {{
    {.name = "k",
     .text = "=r*(rselect<0)*(rselect>-2)",
     .value = [](const Ggov1& p) { return ggov1_rsel(p, -1); }},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gvs {{
    {.name = "k",
     .text = "=r*(rselect<-1)",
     .value = [](const Ggov1& p) { return ggov1_rsel(p, -2); }},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_db {{
    {.name = "lo",
     .text = "=-db",
     .value = [](const Ggov1& p) { return -p.db.value_or(0.0); }},
    {.name = "hi", .text = "db"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_gov {{
    {.name = "kp", .text = "kpgov"},
    {.name = "ki", .text = "kigov"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_acc {{
    {.name = "k", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
    {.name = "t", .text = "ta"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_fsrp {{
    {.name = "k", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
    {.name = "t", .text = "delt"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_ga {{
    {.name = "k",
     .text = "=ka*delt",
     .value = [](const Ggov1& p) { return p.ka * ggov1_delt(p); }},
}};
constexpr std::array<ParamDecl<Ggov1>, 4> ggov1_valve {{
    {.name = "k",
     .text = "=1/tact",
     .value = [](const Ggov1& p) { return 1.0 / p.tact; }},
    {.name = "t", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
    {.name = "rmin", .text = "rclose"},
    {.name = "rmax", .text = "ropen"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gflag {{
    {.name = "k", .text = "flag"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_kt {{
    {.name = "k", .text = "kturb"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_tctb {{
    {.name = "t1", .text = "tc"},
    {.name = "t2", .text = "tb"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gdm {{
    {.name = "k", .text = "dm"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_tsab {{
    {.name = "t1", .text = "tsa"},
    {.name = "t2", .text = "tsb"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_tfl {{
    {.name = "k", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
    {.name = "t", .text = "tfload"},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gld {{
    {.name = "k",
     .text = "=1/kturb",
     .value = [](const Ggov1& p) { return 1.0 / p.kturb; }},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_ll {{
    {.name = "kp", .text = "kpload"},
    {.name = "ki", .text = "kiload"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_deriv {{
    {.name = "k", .text = "kdgov"},
    {.name = "t", .text = "tdgov"},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_hold {{
    {.name = "k", .text = "=0", .value = [](const Ggov1&) { return 0.0; }},
    {.name = "t", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
}};
constexpr std::array<ParamDecl<Ggov1>, 2> ggov1_kimw {{
    {.name = "k", .text = "kimw"},
    {.name = "t", .text = "=1", .value = [](const Ggov1&) { return 1.0; }},
}};
constexpr std::array<ParamDecl<Ggov1>, 1> ggov1_gmb {{
    {.name = "k",
     .text = "=1-(trate>0)",
     .value = [](const Ggov1& p)
     { return p.trate.value_or(0.0) > 0.0 ? 0.0 : 1.0; }},
}};
constexpr ParamDecl<Ggov1> ggov1_zero {
    .text = "=0", .value = [](const Ggov1&) { return 0.0; }};
constexpr ParamDecl<Ggov1> ggov1_off_lo {
    .text = "=-1000", .value = [](const Ggov1&) { return -k_ggov1_off; }};
constexpr ParamDecl<Ggov1> ggov1_off_hi {
    .text = "=1000", .value = [](const Ggov1&) { return k_ggov1_off; }};
constexpr ParamDecl<Ggov1> ggov1_one {
    .text = "=1", .value = [](const Ggov1&) { return 1.0; }};

constexpr std::array<BlockDecl<Ggov1>, 46> ggov1_blocks {{
    // the turbine base: ratio = MBASE / Trate (1 when Trate = 0)
    {.id = "g_mb", .kernel = Kernel::gain, .params = ggov1_gmb},
    {.id = "tbase", .kernel = Kernel::sum, .signs = "++"},
    {.id = "ratio", .kernel = Kernel::divide},
    {.id = "pe_t", .kernel = Kernel::product},
    {.id = "tc_m", .kernel = Kernel::divide},
    {.id = "dm_m", .kernel = Kernel::divide},
    // droop feedback and the PID speed governor (FSRN)
    {.id = "pe_f", .kernel = Kernel::lag, .params = ggov1_pe, .state = "pe_f"},
    {.id = "g_pe", .kernel = Kernel::gain, .params = ggov1_gpe},
    {.id = "g_fsr", .kernel = Kernel::gain, .params = ggov1_gfsr},
    {.id = "g_vs", .kernel = Kernel::gain, .params = ggov1_gvs},
    {.id = "err", .kernel = Kernel::sum, .signs = "+----+"},
    {.id = "db", .kernel = Kernel::deadband, .params = ggov1_db},
    {.id = "elim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "minerr"},
     .lim_max = {.text = "maxerr"},
     .state = "err"},
    {.id = "gov",
     .kernel = Kernel::pi,
     .params = ggov1_gov,
     .limit = LimitKind::nonwindup,
     .lim_min = ggov1_off_lo,
     .lim_max = ggov1_off_hi,
     .state = "gov"},
    {.id = "deriv",
     .kernel = Kernel::washout,
     .params = ggov1_deriv,
     .state = "deriv"},
    {.id = "fsrn", .kernel = Kernel::sum, .signs = "++"},
    // supervisory load controller: Kimw / s (Pmwset − Pe), ±1.1 R
    {.id = "pmw",
     .kernel = Kernel::integrator,
     .params = ggov1_hold,
     .state = "pmwset",
     .init_state = ggov1_zero,
     .init_from = "pe_f"},
    {.id = "mw_err", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "s7",
     .kernel = Kernel::integrator,
     .params = ggov1_kimw,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "=-1.1*r-1000*(r<0.000001)",
                 .value = [](const Ggov1& p) { return -ggov1_kimw_lim(p); }},
     .lim_max = {.text = "=1.1*r+1000*(r<0.000001)", .value = ggov1_kimw_lim},
     .state = "s7",
     .init_state = ggov1_zero},
    // acceleration limiter (FSRA)
    {.id = "acc",
     .kernel = Kernel::washout,
     .params = ggov1_acc,
     .state = "acc"},
    {.id = "fsrp",
     .kernel = Kernel::lag,
     .params = ggov1_fsrp,
     .state = "fsrp"},
    {.id = "sum_a", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "g_a", .kernel = Kernel::gain, .params = ggov1_ga},
    {.id = "fsra", .kernel = Kernel::sum, .signs = "++"},
    // LV gate
    {.id = "min1", .kernel = Kernel::min_gate},
    {.id = "min2", .kernel = Kernel::min_gate},
    {.id = "vlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "fsr"},
    // valve (windup integrator, clipped output: as OpenIPSL)
    {.id = "vs_err", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "valve",
     .kernel = Kernel::rate_integrator,
     .params = ggov1_valve,
     .limit = LimitKind::nonwindup,
     .lim_min = ggov1_off_lo,
     .lim_max = ggov1_off_hi,
     .state = "valve"},
    {.id = "stroke",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "vstroke"},
    // turbine
    {.id = "g_flag", .kernel = Kernel::gain, .params = ggov1_gflag},
    {.id = "wflag", .kernel = Kernel::sum, .signs = "++"},
    {.id = "wf", .kernel = Kernel::product},
    {.id = "wfn", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "kt", .kernel = Kernel::gain, .params = ggov1_kt},
    {.id = "tctb",
     .kernel = Kernel::lead_lag,
     .params = ggov1_tctb,
     .state = "tctb"},
    {.id = "omega", .kernel = Kernel::sum, .signs = "++"},
    {.id = "g_dm", .kernel = Kernel::gain, .params = ggov1_gdm},
    {.id = "pmech", .kernel = Kernel::sum, .state = "pm", .signs = "+-"},
    // exhaust temperature and the load limiter (FSRT)
    {.id = "wft", .kernel = Kernel::product},
    {.id = "tsab",
     .kernel = Kernel::lead_lag,
     .params = ggov1_tsab,
     .state = "tsab"},
    {.id = "tfl", .kernel = Kernel::lag, .params = ggov1_tfl, .state = "texm"},
    {.id = "g_ld", .kernel = Kernel::gain, .params = ggov1_gld},
    {.id = "ll_err", .kernel = Kernel::sum, .signs = "++-"},
    {.id = "ll",
     .kernel = Kernel::pi,
     .params = ggov1_ll,
     .limit = LimitKind::nonwindup,
     .lim_min = ggov1_off_lo,
     .lim_max = {.text = "=1000-999*load_limiter",
                 .value = [](const Ggov1& p)
                 { return ggov1_nonwindup(p) ? 1.0 : k_ggov1_off; }},
     .state = "ll",
     .init_from = "vlim"},
    {.id = "fsrt",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = ggov1_off_lo,
     .lim_max = ggov1_one,
     .state = "fsrt"},
}};
constexpr std::array<EdgeDecl, 72> ggov1_edges {{
    {.from = "mbase", .to = "g_mb.in"},
    {.from = "trate_c", .to = "tbase.in"},
    {.from = "g_mb.out", .to = "tbase.in2"},
    {.from = "mbase", .to = "ratio.in"},
    {.from = "tbase.out", .to = "ratio.in2"},
    {.from = "pe", .to = "pe_t.in"},
    {.from = "ratio.out", .to = "pe_t.in2"},
    {.from = "pe_t.out", .to = "pe_f.in"},
    {.from = "pe_f.out", .to = "g_pe.in"},
    {.from = "vlim.out", .to = "g_fsr.in"},
    {.from = "stroke.out", .to = "g_vs.in"},
    {.from = "pref", .to = "err.in"},
    {.from = "dw", .to = "err.in2"},
    {.from = "g_pe.out", .to = "err.in3"},
    {.from = "g_fsr.out", .to = "err.in4"},
    {.from = "g_vs.out", .to = "err.in5"},
    {.from = "s7.out", .to = "err.in6"},
    {.from = "pe_f.out", .to = "pmw.in"},
    {.from = "pmw.out", .to = "mw_err.in"},
    {.from = "pe_f.out", .to = "mw_err.in2"},
    {.from = "mw_err.out", .to = "s7.in"},
    {.from = "elim.out", .to = "deriv.in"},
    {.from = "gov.out", .to = "fsrn.in"},
    {.from = "deriv.out", .to = "fsrn.in2"},
    {.from = "err.out", .to = "db.in"},
    {.from = "db.out", .to = "elim.in"},
    {.from = "elim.out", .to = "gov.in"},
    {.from = "dw", .to = "acc.in"},
    {.from = "vlim.out", .to = "fsrp.in"},
    {.from = "aset_c", .to = "sum_a.in"},
    {.from = "acc.out", .to = "sum_a.in2"},
    {.from = "sum_a.out", .to = "g_a.in"},
    {.from = "fsrp.out", .to = "fsra.in"},
    {.from = "g_a.out", .to = "fsra.in2"},
    {.from = "fsrn.out", .to = "min1.in"},
    {.from = "fsrt.out", .to = "min1.in2"},
    {.from = "min1.out", .to = "min2.in"},
    {.from = "fsra.out", .to = "min2.in2"},
    {.from = "min2.out", .to = "vlim.in"},
    {.from = "vlim.out", .to = "vs_err.in"},
    {.from = "stroke.out", .to = "vs_err.in2"},
    {.from = "vs_err.out", .to = "valve.in"},
    {.from = "valve.out", .to = "stroke.in"},
    {.from = "dw", .to = "g_flag.in"},
    {.from = "one", .to = "wflag.in"},
    {.from = "g_flag.out", .to = "wflag.in2"},
    {.from = "stroke.out", .to = "wf.in"},
    {.from = "wflag.out", .to = "wf.in2"},
    {.from = "wf.out", .to = "wfn.in"},
    {.from = "wfnl_c", .to = "wfn.in2"},
    {.from = "wfn.out", .to = "kt.in"},
    {.from = "kt.out", .to = "tctb.in"},
    {.from = "one", .to = "omega.in"},
    {.from = "dw", .to = "omega.in2"},
    {.from = "omega.out", .to = "g_dm.in"},
    {.from = "tctb.out", .to = "tc_m.in"},
    {.from = "ratio.out", .to = "tc_m.in2"},
    {.from = "g_dm.out", .to = "dm_m.in"},
    {.from = "ratio.out", .to = "dm_m.in2"},
    {.from = "tc_m.out", .to = "pmech.in"},
    {.from = "dm_m.out", .to = "pmech.in2"},
    {.from = "pmech.out", .to = "pm"},
    {.from = "wf.out", .to = "wft.in"},
    {.from = "omega.out", .to = "wft.in2"},
    {.from = "wft.out", .to = "tsab.in"},
    {.from = "tsab.out", .to = "tfl.in"},
    {.from = "ldref_c", .to = "g_ld.in"},
    {.from = "wfnl_c", .to = "ll_err.in"},
    {.from = "g_ld.out", .to = "ll_err.in2"},
    {.from = "tfl.out", .to = "ll_err.in3"},
    {.from = "ll_err.out", .to = "ll.in"},
    {.from = "ll.out", .to = "fsrt.in"},
}};
constexpr GraphDecl<Ggov1> ggov1_graph {
    .model = "ggov1",
    .reference =
        "PSS/E GGOV1; IEEE PES TR, Dynamic Models for Turbine-Governors in "
        "Power System Studies (2013), §4.1 (OpenIPSL PSSE.TG.GGOV1, PSS/E "
        "verified)",
    .fields = ggov1_fields,
    .inputs = ggov1_in,
    .outputs = ggov1_out,
    .blocks = ggov1_blocks,
    .edges = ggov1_edges,
};
static_assert(graph_ok(ggov1_graph));

// ---- PIDGOV (PSS/E PIDGOV hydro turbine-governor) -------------------------
//
// Rperm·(Pref − Pe or gate) through 1/(1 + s Treg), minus Δω → PI (Kp,
// Ki) and Kd s/(1 + s Ta) → 1/(1 + s Ta) lags → gate servo: (x − gate)/Tb
// rate-limited [Velmin, Velmax], gate non-windup [Gmin, Gmax] → the
// three-segment gate-power curve (G0, 0), (G1, P1), (G2, P2), (1, P3) →
// water column (1 − s Tz)/(1 + s Tz/2), Tz = Atw·Tw → Pm − Dturb·Δω
// (PowerSimulationsDynamics.jl PIDGOV).  PSD returns the torque Pm/ω;
// gtopt-dynamics's machines take the power Pm.

/// a limit that never binds (finite: a forced mode stays well scaled)
constexpr double k_pidgov_off = 1e3;

constexpr std::array<FieldDecl<Pidgov>, 21> pidgov_fields {{
    {.name = "rperm", .get = [](const Pidgov& p) { return p.rperm; }},
    {.name = "treg", .get = [](const Pidgov& p) { return p.treg; }},
    {.name = "kp", .get = [](const Pidgov& p) { return p.kp; }},
    {.name = "ki", .get = [](const Pidgov& p) { return p.ki; }},
    {.name = "kd", .get = [](const Pidgov& p) { return p.kd; }},
    {.name = "ta", .get = [](const Pidgov& p) { return p.ta; }},
    {.name = "tb", .get = [](const Pidgov& p) { return p.tb; }},
    {.name = "dturb", .get = [](const Pidgov& p) { return p.dturb; }},
    {.name = "g0", .get = [](const Pidgov& p) { return p.g0; }},
    {.name = "g1", .get = [](const Pidgov& p) { return p.g1; }},
    {.name = "p1", .get = [](const Pidgov& p) { return p.p1; }},
    {.name = "g2", .get = [](const Pidgov& p) { return p.g2; }},
    {.name = "p2", .get = [](const Pidgov& p) { return p.p2; }},
    {.name = "p3", .get = [](const Pidgov& p) { return p.p3; }},
    {.name = "gmax", .get = [](const Pidgov& p) { return p.gmax; }},
    {.name = "gmin", .get = [](const Pidgov& p) { return p.gmin; }},
    {.name = "atw", .get = [](const Pidgov& p) { return p.atw; }},
    {.name = "tw", .get = [](const Pidgov& p) { return p.tw; }},
    {.name = "velmax", .get = [](const Pidgov& p) { return p.velmax; }},
    {.name = "velmin", .get = [](const Pidgov& p) { return p.velmin; }},
    {.name = "feedback_flag",
     .get = [](const Pidgov& p)
     { return static_cast<double>(p.feedback_flag.value_or(1)); }},
}};
constexpr std::array<SignalDecl, 3> pidgov_in {{
    {.id = "pref", .label = "Pref", .unit = "p.u.", .endpoint = "init"},
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
    {.id = "pe", .label = "Pelec", .unit = "p.u.", .endpoint = "machine.pe"},
}};
constexpr std::array<SignalDecl, 1> pidgov_out {{
    {.id = "pm", .label = "PMECH", .unit = "p.u.", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Pidgov>, 1> pidgov_gpe {{
    {.name = "k",
     .text = "=1-feedback_flag",
     .value = [](const Pidgov& p)
     { return 1.0 - static_cast<double>(p.feedback_flag.value_or(1)); }},
}};
constexpr std::array<ParamDecl<Pidgov>, 1> pidgov_ggt {{
    {.name = "k", .text = "feedback_flag"},
}};
constexpr std::array<ParamDecl<Pidgov>, 2> pidgov_reg {{
    {.name = "k", .text = "rperm"},
    {.name = "t", .text = "treg"},
}};
constexpr std::array<ParamDecl<Pidgov>, 2> pidgov_pi {{
    {.name = "kp", .text = "kp"},
    {.name = "ki", .text = "ki"},
}};
constexpr std::array<ParamDecl<Pidgov>, 2> pidgov_ta {{
    {.name = "k", .text = "=1", .value = [](const Pidgov&) { return 1.0; }},
    {.name = "t", .text = "ta"},
}};
constexpr std::array<ParamDecl<Pidgov>, 2> pidgov_d {{
    {.name = "k", .text = "kd"},
    {.name = "t", .text = "ta"},
}};
constexpr std::array<ParamDecl<Pidgov>, 4> pidgov_servo {{
    {.name = "k",
     .text = "=1/tb",
     .value = [](const Pidgov& p) { return 1.0 / p.tb; }},
    {.name = "t", .text = "=1", .value = [](const Pidgov&) { return 1.0; }},
    {.name = "rmin", .text = "velmin"},
    {.name = "rmax", .text = "velmax"},
}};
constexpr std::array<ParamDecl<Pidgov>, 8> pidgov_curve {{
    {.name = "x1", .text = "g0"},
    {.name = "y1", .text = "=0", .value = [](const Pidgov&) { return 0.0; }},
    {.name = "x2", .text = "g1"},
    {.name = "y2", .text = "p1"},
    {.name = "x3", .text = "g2"},
    {.name = "y3", .text = "p2"},
    {.name = "x4", .text = "=1", .value = [](const Pidgov&) { return 1.0; }},
    {.name = "y4", .text = "p3"},
}};
constexpr std::array<ParamDecl<Pidgov>, 2> pidgov_water {{
    {.name = "t1",
     .text = "=-atw*tw",
     .value = [](const Pidgov& p) { return -p.atw * p.tw; }},
    {.name = "t2",
     .text = "=atw*tw/2",
     .value = [](const Pidgov& p) { return p.atw * p.tw / 2.0; }},
}};
constexpr std::array<ParamDecl<Pidgov>, 1> pidgov_dt {{
    {.name = "k", .text = "dturb"},
}};

constexpr std::array<BlockDecl<Pidgov>, 16> pidgov_blocks {{
    {.id = "g_pe", .kernel = Kernel::gain, .params = pidgov_gpe},
    {.id = "g_gt", .kernel = Kernel::gain, .params = pidgov_ggt},
    {.id = "xin", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "reg", .kernel = Kernel::lag, .params = pidgov_reg, .state = "xg1"},
    {.id = "pid_in", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "pi",
     .kernel = Kernel::pi,
     .params = pidgov_pi,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "=-1000",
                 .value = [](const Pidgov&) { return -k_pidgov_off; }},
     .lim_max = {.text = "=1000",
                 .value = [](const Pidgov&) { return k_pidgov_off; }},
     .state = "xg2"},
    {.id = "lag3", .kernel = Kernel::lag, .params = pidgov_ta, .state = "xg3"},
    {.id = "pd", .kernel = Kernel::washout, .params = pidgov_d, .state = "xg4"},
    {.id = "s5", .kernel = Kernel::sum, .signs = "++"},
    {.id = "lag5", .kernel = Kernel::lag, .params = pidgov_ta, .state = "xg5"},
    {.id = "serr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "gate",
     .kernel = Kernel::rate_integrator,
     .params = pidgov_servo,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "gmin"},
     .lim_max = {.text = "gmax"},
     .state = "gate"},
    {.id = "curve", .kernel = Kernel::table, .params = pidgov_curve},
    {.id = "water",
     .kernel = Kernel::lead_lag,
     .params = pidgov_water,
     .state = "xg7"},
    {.id = "g_dt", .kernel = Kernel::gain, .params = pidgov_dt},
    {.id = "pmech", .kernel = Kernel::sum, .state = "pm", .signs = "+-"},
}};
constexpr std::array<EdgeDecl, 23> pidgov_edges {{
    {.from = "pe", .to = "g_pe.in"},
    {.from = "gate.out", .to = "g_gt.in"},
    {.from = "pref", .to = "xin.in"},
    {.from = "g_pe.out", .to = "xin.in2"},
    {.from = "g_gt.out", .to = "xin.in3"},
    {.from = "xin.out", .to = "reg.in"},
    {.from = "reg.out", .to = "pid_in.in"},
    {.from = "dw", .to = "pid_in.in2"},
    {.from = "pid_in.out", .to = "pi.in"},
    {.from = "pid_in.out", .to = "pd.in"},
    {.from = "pi.out", .to = "lag3.in"},
    {.from = "lag3.out", .to = "s5.in"},
    {.from = "pd.out", .to = "s5.in2"},
    {.from = "s5.out", .to = "lag5.in"},
    {.from = "lag5.out", .to = "serr.in"},
    {.from = "gate.out", .to = "serr.in2"},
    {.from = "serr.out", .to = "gate.in"},
    {.from = "gate.out", .to = "curve.in"},
    {.from = "curve.out", .to = "water.in"},
    {.from = "dw", .to = "g_dt.in"},
    {.from = "water.out", .to = "pmech.in"},
    {.from = "g_dt.out", .to = "pmech.in2"},
    {.from = "pmech.out", .to = "pm"},
}};
constexpr GraphDecl<Pidgov> pidgov_graph {
    .model = "pidgov",
    .reference =
        "PSS/E PIDGOV; PowerSimulationsDynamics.jl PIDGOV (its PSS/E "
        "comparison has no published results)",
    .fields = pidgov_fields,
    .inputs = pidgov_in,
    .outputs = pidgov_out,
    .blocks = pidgov_blocks,
    .edges = pidgov_edges,
};
static_assert(graph_ok(pidgov_graph));

// ---- IEEEG1 (IEEE type 1 steam turbine-governor) --------------------------
//
// The equations of the hand-written Ieeeg1Dae (options.ieeeg1_engine =
// "graph"): the same unknowns in the same order (ll, x, y4..y7, pm) and
// the same floating-point expressions, so that both give the same
// trajectories (test_ieeeg1.cpp).  ll is always an unknown here (with
// T1 = 0 an algebraic ll = Δω; Ieeeg1Dae drops it).

/// lead-lag K (1 + T2 s)/(1 + T1 s): ratio T2/T1, 1 (out = Δω) at T1 = 0
constexpr double ieeeg1_ratio(double t1, double t2) noexcept
{
  return t1 > 0.0 ? t2 / t1 : 1.0;
}

constexpr std::array<FieldDecl<Ieeeg1>, 16> ieeeg1_fields {{
    {.name = "k", .get = [](const Ieeeg1& p) { return p.k; }},
    {.name = "t1", .get = [](const Ieeeg1& p) { return p.t1; }},
    {.name = "t2", .get = [](const Ieeeg1& p) { return p.t2; }},
    {.name = "t3", .get = [](const Ieeeg1& p) { return p.t3; }},
    {.name = "uo", .get = [](const Ieeeg1& p) { return p.uo; }},
    {.name = "uc", .get = [](const Ieeeg1& p) { return p.uc; }},
    {.name = "pmax", .get = [](const Ieeeg1& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Ieeeg1& p) { return p.pmin; }},
    {.name = "t4", .get = [](const Ieeeg1& p) { return p.t4; }},
    {.name = "k1", .get = [](const Ieeeg1& p) { return p.k1; }},
    {.name = "t5", .get = [](const Ieeeg1& p) { return p.t5.value_or(0.0); }},
    {.name = "k3", .get = [](const Ieeeg1& p) { return p.k3.value_or(0.0); }},
    {.name = "t6", .get = [](const Ieeeg1& p) { return p.t6.value_or(0.0); }},
    {.name = "k5", .get = [](const Ieeeg1& p) { return p.k5.value_or(0.0); }},
    {.name = "t7", .get = [](const Ieeeg1& p) { return p.t7.value_or(0.0); }},
    {.name = "k7", .get = [](const Ieeeg1& p) { return p.k7.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 2> ieeeg1_in {{
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
    {.id = "pref", .label = "Pref", .unit = "p.u.", .endpoint = "init"},
}};
constexpr std::array<SignalDecl, 1> ieeeg1_out {{
    {.id = "pm", .label = "PMECH", .unit = "p.u.", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ieeeg1>, 3> ieeeg1_ll {{
    {.name = "t1", .text = "t2"},
    {.name = "t2", .text = "t1"},
    {.name = "ratio",
     .text = "=t2/t1",
     .value = [](const Ieeeg1& p) { return ieeeg1_ratio(p.t1, p.t2); }},
}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_k {{
    {.name = "k", .text = "k"},
}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_t3 {{
    {.name = "den", .text = "t3"},
}};
constexpr std::array<ParamDecl<Ieeeg1>, 4> ieeeg1_servo {{
    {.name = "k", .text = "=1", .value = [](const Ieeeg1&) { return 1.0; }},
    {.name = "t", .text = "=1", .value = [](const Ieeeg1&) { return 1.0; }},
    {.name = "rmin", .text = "uc"},
    {.name = "rmax", .text = "uo"},
}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_t4 {
    {{.name = "t", .text = "t4"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_t5 {
    {{.name = "t", .text = "t5"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_t6 {
    {{.name = "t", .text = "t6"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_t7 {
    {{.name = "t", .text = "t7"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_k1 {
    {{.name = "k", .text = "k1"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_k3 {
    {{.name = "k", .text = "k3"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_k5 {
    {{.name = "k", .text = "k5"}}};
constexpr std::array<ParamDecl<Ieeeg1>, 1> ieeeg1_k7 {
    {{.name = "k", .text = "k7"}}};
constexpr std::array<BlockDecl<Ieeeg1>, 14> ieeeg1_blocks {{
    {.id = "lead",
     .kernel = Kernel::lead_lag,
     .params = ieeeg1_ll,
     .state = "ll"},
    {.id = "g_k", .kernel = Kernel::gain, .params = ieeeg1_k},
    {.id = "err", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "g_t3", .kernel = Kernel::gain_inv, .params = ieeeg1_t3},
    {.id = "valve",
     .kernel = Kernel::rate_integrator,
     .params = ieeeg1_servo,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "pmin"},
     .lim_max = {.text = "pmax"},
     .state = "x"},
    {.id = "lag4", .kernel = Kernel::lag, .params = ieeeg1_t4, .state = "y4"},
    {.id = "lag5", .kernel = Kernel::lag, .params = ieeeg1_t5, .state = "y5"},
    {.id = "lag6", .kernel = Kernel::lag, .params = ieeeg1_t6, .state = "y6"},
    {.id = "lag7", .kernel = Kernel::lag, .params = ieeeg1_t7, .state = "y7"},
    {.id = "g1", .kernel = Kernel::gain, .params = ieeeg1_k1},
    {.id = "g3", .kernel = Kernel::gain, .params = ieeeg1_k3},
    {.id = "g5", .kernel = Kernel::gain, .params = ieeeg1_k5},
    {.id = "g7", .kernel = Kernel::gain, .params = ieeeg1_k7},
    {.id = "pmech", .kernel = Kernel::sum, .state = "pm", .signs = "++++"},
}};
constexpr std::array<EdgeDecl, 20> ieeeg1_edges {{
    {.from = "dw", .to = "lead.in"},
    {.from = "lead.out", .to = "g_k.in"},
    {.from = "pref", .to = "err.in"},
    {.from = "g_k.out", .to = "err.in2"},
    {.from = "valve.out", .to = "err.in3"},
    {.from = "err.out", .to = "g_t3.in"},
    {.from = "g_t3.out", .to = "valve.in"},
    {.from = "valve.out", .to = "lag4.in"},
    {.from = "lag4.out", .to = "lag5.in"},
    {.from = "lag5.out", .to = "lag6.in"},
    {.from = "lag6.out", .to = "lag7.in"},
    {.from = "lag4.out", .to = "g1.in"},
    {.from = "lag5.out", .to = "g3.in"},
    {.from = "lag6.out", .to = "g5.in"},
    {.from = "lag7.out", .to = "g7.in"},
    {.from = "g1.out", .to = "pmech.in"},
    {.from = "g3.out", .to = "pmech.in2"},
    {.from = "g5.out", .to = "pmech.in3"},
    {.from = "g7.out", .to = "pmech.in4"},
    {.from = "pmech.out", .to = "pm"},
}};
constexpr GraphDecl<Ieeeg1> ieeeg1_graph {
    .model = "ieeeg1",
    .reference =
        "IEEE type 1 speed-governing model (PSS/E IEEEG1); IEEE "
        "PES-TR1 (2013) Fig. 2-2",
    .fields = ieeeg1_fields,
    .inputs = ieeeg1_in,
    .outputs = ieeeg1_out,
    .blocks = ieeeg1_blocks,
    .edges = ieeeg1_edges,
};
static_assert(graph_ok(ieeeg1_graph));

// ---- TGOV5 (steam turbine-governor, boiler, coordinated control) ----------
//
// IEEE PES-TR1 (2013) Fig. 2-10 (PSS/E TGOV5).  ms = the T4 lag of the
// valve flow x·PT; PT = PD − ms²·(C1 − K9·PD); the e^(−sTD) of the fuel
// path is the Padé 2/2 (1 − sTD/2 + s²TD²/12)/(1 + sTD/2 + s²TD²/12)
// (exactly 1 at TD = 0); the pressure controller is
// KI(1 + sTI)(1 + sTR)/(s(1 + sTR1)) = [(1 + sTR)/(1 + sTR1)] then the
// non-windup PI KI·TI + KI/s in [CMIN, CMAX].  The steady state closes
// through the boiler (PT0 = PSP0) and is solved by the steady-state
// Newton of BlockDiagramDae.

constexpr std::array<FieldDecl<Tgov5>, 44> tgov5_fields {{
    {.name = "k", .get = [](const Tgov5& p) { return p.k; }},
    {.name = "t1", .get = [](const Tgov5& p) { return p.t1; }},
    {.name = "t2", .get = [](const Tgov5& p) { return p.t2; }},
    {.name = "t3", .get = [](const Tgov5& p) { return p.t3; }},
    {.name = "uo", .get = [](const Tgov5& p) { return p.uo; }},
    {.name = "uc", .get = [](const Tgov5& p) { return p.uc; }},
    {.name = "vmax", .get = [](const Tgov5& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Tgov5& p) { return p.vmin; }},
    {.name = "t4", .get = [](const Tgov5& p) { return p.t4; }},
    {.name = "k1", .get = [](const Tgov5& p) { return p.k1; }},
    {.name = "t5", .get = [](const Tgov5& p) { return p.t5.value_or(0.0); }},
    {.name = "k3", .get = [](const Tgov5& p) { return p.k3.value_or(0.0); }},
    {.name = "t6", .get = [](const Tgov5& p) { return p.t6.value_or(0.0); }},
    {.name = "k5", .get = [](const Tgov5& p) { return p.k5.value_or(0.0); }},
    {.name = "t7", .get = [](const Tgov5& p) { return p.t7.value_or(0.0); }},
    {.name = "k7", .get = [](const Tgov5& p) { return p.k7.value_or(0.0); }},
    {.name = "k9", .get = [](const Tgov5& p) { return p.k9; }},
    {.name = "k10", .get = [](const Tgov5& p) { return p.k10; }},
    {.name = "k11", .get = [](const Tgov5& p) { return p.k11; }},
    {.name = "k12", .get = [](const Tgov5& p) { return p.k12; }},
    {.name = "k13", .get = [](const Tgov5& p) { return p.k13; }},
    {.name = "k14", .get = [](const Tgov5& p) { return p.k14; }},
    {.name = "rmax", .get = [](const Tgov5& p) { return p.rmax; }},
    {.name = "rmin", .get = [](const Tgov5& p) { return p.rmin; }},
    {.name = "lmax", .get = [](const Tgov5& p) { return p.lmax; }},
    {.name = "lmin", .get = [](const Tgov5& p) { return p.lmin; }},
    {.name = "c1", .get = [](const Tgov5& p) { return p.c1; }},
    {.name = "c2", .get = [](const Tgov5& p) { return p.c2; }},
    {.name = "c3", .get = [](const Tgov5& p) { return p.c3; }},
    {.name = "b", .get = [](const Tgov5& p) { return p.b; }},
    {.name = "cb", .get = [](const Tgov5& p) { return p.cb; }},
    {.name = "ki", .get = [](const Tgov5& p) { return p.ki; }},
    {.name = "ti", .get = [](const Tgov5& p) { return p.ti; }},
    {.name = "tr", .get = [](const Tgov5& p) { return p.tr; }},
    {.name = "tr1", .get = [](const Tgov5& p) { return p.tr1; }},
    {.name = "cmax", .get = [](const Tgov5& p) { return p.cmax; }},
    {.name = "cmin", .get = [](const Tgov5& p) { return p.cmin; }},
    {.name = "td", .get = [](const Tgov5& p) { return p.td; }},
    {.name = "tf", .get = [](const Tgov5& p) { return p.tf; }},
    {.name = "tw", .get = [](const Tgov5& p) { return p.tw; }},
    {.name = "tmw", .get = [](const Tgov5& p) { return p.tmw; }},
    {.name = "kl", .get = [](const Tgov5& p) { return p.kl; }},
    {.name = "kmw", .get = [](const Tgov5& p) { return p.kmw; }},
    {.name = "dpe", .get = [](const Tgov5& p) { return p.dpe; }},
}};
constexpr std::array<SignalDecl, 6> tgov5_in {{
    {.id = "dw", .label = "Δω", .unit = "p.u.", .endpoint = "machine.dw"},
    {.id = "pe", .label = "PELEC", .unit = "p.u.", .endpoint = "machine.pe"},
    {.id = "pref", .label = "MW demand", .unit = "p.u.", .endpoint = "init"},
    {.id = "c1",
     .label = "C1",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "c1"},
    {.id = "c2",
     .label = "C2",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "c2"},
    {.id = "c3",
     .label = "C3",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "c3"},
}};
constexpr std::array<SignalDecl, 1> tgov5_out {{
    {.id = "pm", .label = "PMECH", .unit = "p.u.", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Tgov5>, 3> tgov5_ll {{
    {.name = "t1", .text = "t2"},
    {.name = "t2", .text = "t1"},
    {.name = "ratio",
     .text = "=t2/t1",
     .value = [](const Tgov5& p) { return ieeeg1_ratio(p.t1, p.t2); }},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k {{
    {.name = "k", .text = "k"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k1 {{
    {.name = "k", .text = "k1"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k3 {{
    {.name = "k", .text = "k3"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k5 {{
    {.name = "k", .text = "k5"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k7 {{
    {.name = "k", .text = "k7"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k9 {{
    {.name = "k", .text = "k9"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k10 {{
    {.name = "k", .text = "k10"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k11 {{
    {.name = "k", .text = "k11"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k12 {{
    {.name = "k", .text = "k12"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_k13 {{
    {.name = "k", .text = "k13"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_b {{
    {.name = "k", .text = "b"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_g_kl {{
    {.name = "k", .text = "kl"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_t3 {{
    {.name = "den", .text = "t3"},
}};
constexpr std::array<ParamDecl<Tgov5>, 4> tgov5_servo {{
    {.name = "k", .text = "=1", .value = [](const Tgov5&) { return 1.0; }},
    {.name = "t", .text = "=1", .value = [](const Tgov5&) { return 1.0; }},
    {.name = "rmin", .text = "uc"},
    {.name = "rmax", .text = "uo"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_t4 {{
    {.name = "t", .text = "t4"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_t5 {{
    {.name = "t", .text = "t5"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_t6 {{
    {.name = "t", .text = "t6"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_t7 {{
    {.name = "t", .text = "t7"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_tf {{
    {.name = "t", .text = "tf"},
}};
constexpr std::array<ParamDecl<Tgov5>, 1> tgov5_lag_tw {{
    {.name = "t", .text = "tw"},
}};
constexpr std::array<ParamDecl<Tgov5>, 2> tgov5_pef {{
    {.name = "k", .text = "kmw"},
    {.name = "t", .text = "tmw"},
}};
constexpr std::array<ParamDecl<Tgov5>, 4> tgov5_load {{
    {.name = "k", .text = "k14"},
    {.name = "t", .text = "=1", .value = [](const Tgov5&) { return 1.0; }},
    {.name = "rmin", .text = "rmin"},
    {.name = "rmax", .text = "rmax"},
}};
constexpr std::array<ParamDecl<Tgov5>, 2> tgov5_db {{
    {.name = "lo",
     .text = "=-dpe",
     .value = [](const Tgov5& p) { return -p.dpe; }},
    {.name = "hi", .text = "dpe"},
}};
constexpr std::array<ParamDecl<Tgov5>, 3> tgov5_ctl_ll {{
    {.name = "t1", .text = "tr"},
    {.name = "t2", .text = "tr1"},
    {.name = "ratio",
     .text = "=tr/tr1",
     .value = [](const Tgov5& p) { return ieeeg1_ratio(p.tr1, p.tr); }},
}};
constexpr std::array<ParamDecl<Tgov5>, 2> tgov5_ctl {{
    {.name = "kp",
     .text = "=ki*ti",
     .value = [](const Tgov5& p) { return p.ki * p.ti; }},
    {.name = "ki", .text = "ki"},
}};
constexpr std::array<ParamDecl<Tgov5>, 4> tgov5_delay {{
    {.name = "b1",
     .text = "=-td/2",
     .value = [](const Tgov5& p) { return -p.td / 2.0; }},
    {.name = "b2",
     .text = "=td*td/12",
     .value = [](const Tgov5& p) { return p.td * p.td / 12.0; }},
    {.name = "a1",
     .text = "=td/2",
     .value = [](const Tgov5& p) { return p.td / 2.0; }},
    {.name = "a2",
     .text = "=td*td/12",
     .value = [](const Tgov5& p) { return p.td * p.td / 12.0; }},
}};
constexpr std::array<ParamDecl<Tgov5>, 2> tgov5_drum {{
    {.name = "k", .text = "=1", .value = [](const Tgov5&) { return 1.0; }},
    {.name = "t", .text = "cb"},
}};
constexpr std::array<BlockDecl<Tgov5>, 45> tgov5_blocks {{
    {.id = "lead",
     .kernel = Kernel::lead_lag,
     .params = tgov5_ll,
     .state = "ll"},
    {.id = "g_k", .kernel = Kernel::gain, .params = tgov5_g_k},
    {.id = "err", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "g_t3", .kernel = Kernel::gain_inv, .params = tgov5_t3},
    {.id = "valve",
     .kernel = Kernel::rate_integrator,
     .params = tgov5_servo,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "x"},
    {.id = "flow", .kernel = Kernel::product},
    {.id = "lag4",
     .kernel = Kernel::lag,
     .params = tgov5_lag_t4,
     .state = "ms"},
    {.id = "lag5",
     .kernel = Kernel::lag,
     .params = tgov5_lag_t5,
     .state = "y5"},
    {.id = "lag6",
     .kernel = Kernel::lag,
     .params = tgov5_lag_t6,
     .state = "y6"},
    {.id = "lag7",
     .kernel = Kernel::lag,
     .params = tgov5_lag_t7,
     .state = "y7"},
    {.id = "g1", .kernel = Kernel::gain, .params = tgov5_g_k1},
    {.id = "g3", .kernel = Kernel::gain, .params = tgov5_g_k3},
    {.id = "g5", .kernel = Kernel::gain, .params = tgov5_g_k5},
    {.id = "g7", .kernel = Kernel::gain, .params = tgov5_g_k7},
    {.id = "pmech", .kernel = Kernel::sum, .state = "pm", .signs = "++++"},
    {.id = "g_b", .kernel = Kernel::gain, .params = tgov5_g_b},
    {.id = "dmw", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "psp_po", .kernel = Kernel::product},
    {.id = "g_k12", .kernel = Kernel::gain, .params = tgov5_g_k12},
    {.id = "c2s", .kernel = Kernel::sum, .signs = "++"},
    {.id = "corr", .kernel = Kernel::product},
    {.id = "s1", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "pe_f", .kernel = Kernel::lag, .params = tgov5_pef, .state = "pef"},
    {.id = "g_kl", .kernel = Kernel::gain, .params = tgov5_g_kl},
    {.id = "s2", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "load",
     .kernel = Kernel::rate_integrator,
     .params = tgov5_load,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "lmin"},
     .lim_max = {.text = "lmax"},
     .state = "po"},
    {.id = "g_k13", .kernel = Kernel::gain, .params = tgov5_g_k13},
    {.id = "psp", .kernel = Kernel::sum, .signs = "++"},
    {.id = "perr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "db", .kernel = Kernel::deadband, .params = tgov5_db},
    {.id = "ctl_ll",
     .kernel = Kernel::lead_lag,
     .params = tgov5_ctl_ll,
     .state = "xr"},
    {.id = "ctl",
     .kernel = Kernel::pi,
     .params = tgov5_ctl,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "cmin"},
     .lim_max = {.text = "cmax"},
     .state = "c"},
    {.id = "g_k11", .kernel = Kernel::gain, .params = tgov5_g_k11},
    {.id = "g_k10", .kernel = Kernel::gain, .params = tgov5_g_k10},
    {.id = "fuel_in", .kernel = Kernel::sum, .signs = "+++"},
    {.id = "delay",
     .kernel = Kernel::lead_lag2,
     .params = tgov5_delay,
     .state = "xd"},
    {.id = "lag_f",
     .kernel = Kernel::lag,
     .params = tgov5_lag_tf,
     .state = "xf"},
    {.id = "lag_w",
     .kernel = Kernel::lag,
     .params = tgov5_lag_tw,
     .state = "fuel"},
    {.id = "drum_in", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "drum",
     .kernel = Kernel::integrator,
     .params = tgov5_drum,
     .state = "pd"},
    {.id = "g_k9", .kernel = Kernel::gain, .params = tgov5_g_k9},
    {.id = "lossc", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "ms2", .kernel = Kernel::product},
    {.id = "loss", .kernel = Kernel::product},
    {.id = "pt", .kernel = Kernel::sum, .signs = "+-"},
}};
constexpr std::array<EdgeDecl, 68> tgov5_edges {{
    {.from = "dw", .to = "lead.in"},
    {.from = "lead.out", .to = "g_k.in"},
    {.from = "load.out", .to = "err.in"},
    {.from = "g_k.out", .to = "err.in2"},
    {.from = "valve.out", .to = "err.in3"},
    {.from = "err.out", .to = "g_t3.in"},
    {.from = "g_t3.out", .to = "valve.in"},
    {.from = "valve.out", .to = "flow.in"},
    {.from = "pt.out", .to = "flow.in2"},
    {.from = "flow.out", .to = "lag4.in"},
    {.from = "lag4.out", .to = "lag5.in"},
    {.from = "lag5.out", .to = "lag6.in"},
    {.from = "lag6.out", .to = "lag7.in"},
    {.from = "lag4.out", .to = "g1.in"},
    {.from = "lag5.out", .to = "g3.in"},
    {.from = "lag6.out", .to = "g5.in"},
    {.from = "lag7.out", .to = "g7.in"},
    {.from = "g1.out", .to = "pmech.in"},
    {.from = "g3.out", .to = "pmech.in2"},
    {.from = "g5.out", .to = "pmech.in3"},
    {.from = "g7.out", .to = "pmech.in4"},
    {.from = "pmech.out", .to = "pm"},
    {.from = "dw", .to = "g_b.in"},
    {.from = "pref", .to = "dmw.in"},
    {.from = "g_b.out", .to = "dmw.in2"},
    {.from = "psp.out", .to = "psp_po.in"},
    {.from = "load.out", .to = "psp_po.in2"},
    {.from = "psp_po.out", .to = "g_k12.in"},
    {.from = "c2", .to = "c2s.in"},
    {.from = "g_k12.out", .to = "c2s.in2"},
    {.from = "c2s.out", .to = "corr.in"},
    {.from = "db.out", .to = "corr.in2"},
    {.from = "dmw.out", .to = "s1.in"},
    {.from = "corr.out", .to = "s1.in2"},
    {.from = "pe", .to = "pe_f.in"},
    {.from = "load.out", .to = "g_kl.in"},
    {.from = "s1.out", .to = "s2.in"},
    {.from = "pe_f.out", .to = "s2.in2"},
    {.from = "g_kl.out", .to = "s2.in3"},
    {.from = "s2.out", .to = "load.in"},
    {.from = "pref", .to = "g_k13.in"},
    {.from = "g_k13.out", .to = "psp.in"},
    {.from = "c3", .to = "psp.in2"},
    {.from = "psp.out", .to = "perr.in"},
    {.from = "pt.out", .to = "perr.in2"},
    {.from = "perr.out", .to = "db.in"},
    {.from = "perr.out", .to = "ctl_ll.in"},
    {.from = "ctl_ll.out", .to = "ctl.in"},
    {.from = "dmw.out", .to = "g_k11.in"},
    {.from = "lag4.out", .to = "g_k10.in"},
    {.from = "ctl.out", .to = "fuel_in.in"},
    {.from = "g_k11.out", .to = "fuel_in.in2"},
    {.from = "g_k10.out", .to = "fuel_in.in3"},
    {.from = "fuel_in.out", .to = "delay.in"},
    {.from = "delay.out", .to = "lag_f.in"},
    {.from = "lag_f.out", .to = "lag_w.in"},
    {.from = "lag_w.out", .to = "drum_in.in"},
    {.from = "lag4.out", .to = "drum_in.in2"},
    {.from = "drum_in.out", .to = "drum.in"},
    {.from = "drum.out", .to = "g_k9.in"},
    {.from = "c1", .to = "lossc.in"},
    {.from = "g_k9.out", .to = "lossc.in2"},
    {.from = "lag4.out", .to = "ms2.in"},
    {.from = "lag4.out", .to = "ms2.in2"},
    {.from = "ms2.out", .to = "loss.in"},
    {.from = "lossc.out", .to = "loss.in2"},
    {.from = "drum.out", .to = "pt.in"},
    {.from = "loss.out", .to = "pt.in2"},
}};
constexpr GraphDecl<Tgov5> tgov5_graph {
    .model = "tgov5",
    .reference =
        "PSS/E TGOV5; IEEE PES-TR1 (2013) Fig. 2-10 (the fuel "
        "delay as a Padé 2/2)",
    .fields = tgov5_fields,
    .inputs = tgov5_in,
    .outputs = tgov5_out,
    .blocks = tgov5_blocks,
    .edges = tgov5_edges,
};
static_assert(graph_ok(tgov5_graph));

// ---- REEC_A (WECC electrical control, PSS/E REECA1) -----------------------
//
// OpenIPSL REECA1 wiring (Electrical.Renewables.PSSE.ElectricalController, 52
// blocks), PSS/E choices where they differ (docs/model-blocks.md, "REEC_A"):
//   dip = Vt < Vdip or Vt > Vup (unfiltered Vt);
//   Iqinj = dip ? clip(Kqv·db(Vref0 − Vf), Iql1, Iqh1) : 0, Vref0 = 0 → V0
//   (the initial Vf, held by an integrator of gain 0, added through a gain
//   (Vref0 == 0) fixed at graph construction);
//   PFsel = pfflag ? Pe_f·tan(pfaref) : Qext;
//   PIQ (Kqp, Kqi, [Vmin, Vmax]) of clip(PFsel, Qmin, Qmax) − Qe;
//   Vsel = vflag ? PIQ : Vref1 + PFsel;
//   PIV (Kvp, Kvi, [Iqmin, Iqmax]) of clip(Vsel, Vmin, Vmax) − Vf;
//   Qsel = qflag ? PIV : lag Tiq of PFsel / max(Vf, 0.01);
//   Iqcmd = clip(Qsel + Iqinj, Iqmin, Iqmax);
//   Pord = lag Tpord [Pmin, Pmax] of the rate-limited Pref (dPmin, dPmax);
//   Ipcmd = clip(Pord / max(Vf, 0.01), 0, Ipmax);
//   current limit: Q priority Iqmax = min(VDL1, Imax), Ipmax =
//   min(√(Imax² − Iqcmd²), VDL2); P priority Ipmax = min(VDL2, Imax),
//   Iqmax = min(√(Imax² − Ipcmd²), VDL1); Iqmin = −Iqmax.
// The PIs, the Tiq lag and Pord hold their states during the dip.  The
// flags are constants: a PI that the flags do not select has its input
// gated to 0 (a gain by the flag, as ANDES), so it stays at its initial
// state (PIQ: V0, PIV: Iqcmd0).  Iqcmd / Ipcmd are algebraic states (the
// current limit reads the commands).
constexpr std::array<FieldDecl<Reeca>, 49> reeca_fields {{
    {.name = "vdip", .get = [](const Reeca& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reeca& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reeca& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reeca& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reeca& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reeca& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reeca& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reeca& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reeca& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reeca& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reeca& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reeca& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reeca& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reeca& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reeca& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reeca& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reeca& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reeca& p) { return p.kvi; }},
    {.name = "vref1", .get = [](const Reeca& p) { return p.vref1; }},
    {.name = "tiq", .get = [](const Reeca& p) { return p.tiq; }},
    {.name = "dpmax", .get = [](const Reeca& p) { return p.dpmax; }},
    {.name = "dpmin", .get = [](const Reeca& p) { return p.dpmin; }},
    {.name = "pmax", .get = [](const Reeca& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reeca& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reeca& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reeca& p) { return p.tpord; }},
    {.name = "vq1", .get = [](const Reeca& p) { return p.vq1; }},
    {.name = "iq1", .get = [](const Reeca& p) { return p.iq1; }},
    {.name = "vq2", .get = [](const Reeca& p) { return p.vq2; }},
    {.name = "iq2", .get = [](const Reeca& p) { return p.iq2; }},
    {.name = "vq3", .get = [](const Reeca& p) { return p.vq3; }},
    {.name = "iq3", .get = [](const Reeca& p) { return p.iq3; }},
    {.name = "vq4", .get = [](const Reeca& p) { return p.vq4; }},
    {.name = "iq4", .get = [](const Reeca& p) { return p.iq4; }},
    {.name = "vp1", .get = [](const Reeca& p) { return p.vp1; }},
    {.name = "ip1", .get = [](const Reeca& p) { return p.ip1; }},
    {.name = "vp2", .get = [](const Reeca& p) { return p.vp2; }},
    {.name = "ip2", .get = [](const Reeca& p) { return p.ip2; }},
    {.name = "vp3", .get = [](const Reeca& p) { return p.vp3; }},
    {.name = "ip3", .get = [](const Reeca& p) { return p.ip3; }},
    {.name = "vp4", .get = [](const Reeca& p) { return p.vp4; }},
    {.name = "ip4", .get = [](const Reeca& p) { return p.ip4; }},
    {.name = "pfflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reeca& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reeca& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reeca& p) { return p.exit_hyst.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 18> reeca_in {{
    {.id = "vt", .label = "Vt", .unit = "p.u.", .endpoint = "converter.vt"},
    {.id = "pe", .label = "Pe", .unit = "p.u.", .endpoint = "converter.pe"},
    {.id = "qe", .label = "Qgen", .unit = "p.u.", .endpoint = "converter.qe"},
    {.id = "pref",
     .label = "Pref",
     .unit = "p.u.",
     .endpoint = "slot.plant_control.pref",
     .init_fallback = true},
    {.id = "qext",
     .label = "Qext",
     .unit = "p.u.",
     .endpoint = "slot.plant_control.qext",
     .init_fallback = true},
    {.id = "tanpf", .label = "tan(pfaref)", .unit = "p.u.", .endpoint = "init"},
    {.id = "zero", .endpoint = "const"},
    {.id = "c_vref0", .label = "Vref0", .endpoint = "const", .param = "vref0"},
    {.id = "c_vdip", .label = "Vdip", .endpoint = "const", .param = "vdip"},
    {.id = "c_vup", .label = "Vup", .endpoint = "const", .param = "vup"},
    {.id = "c_vmin", .label = "Vmin", .endpoint = "const", .param = "vmin"},
    {.id = "c_vmax", .label = "Vmax", .endpoint = "const", .param = "vmax"},
    {.id = "c_vref1", .label = "Vref1", .endpoint = "const", .param = "vref1"},
    {.id = "c_imax", .label = "Imax", .endpoint = "const", .param = "imax"},
    {.id = "f_pf", .label = "PFFLAG", .endpoint = "const", .param = "pfflag"},
    {.id = "f_v", .label = "VFLAG", .endpoint = "const", .param = "vflag"},
    {.id = "f_q", .label = "QFLAG", .endpoint = "const", .param = "qflag"},
    {.id = "f_pq", .label = "PQFLAG", .endpoint = "const", .param = "pqflag"},
}};
constexpr std::array<SignalDecl, 2> reeca_out {{
    {.id = "iqcmd",
     .label = "Iqcmd",
     .unit = "p.u.",
     .endpoint = "converter.iqcmd"},
    {.id = "ipcmd",
     .label = "Ipcmd",
     .unit = "p.u.",
     .endpoint = "converter.ipcmd"},
}};
constexpr std::array<ParamDecl<Reeca>, 2> reeca_trv {{
    {.name = "k", .text = "=1", .value = [](const Reeca&) { return 1.0; }},
    {.name = "t", .text = "trv"},
}};
constexpr std::array<ParamDecl<Reeca>, 2> reeca_tp {{
    {.name = "k", .text = "=1", .value = [](const Reeca&) { return 1.0; }},
    {.name = "t", .text = "tp"},
}};
constexpr std::array<ParamDecl<Reeca>, 2> reeca_hold {{
    {.name = "k", .text = "=0", .value = [](const Reeca&) { return 0.0; }},
    {.name = "t", .text = "=1", .value = [](const Reeca&) { return 1.0; }},
}};
constexpr ParamDecl<Reeca> reeca_zero {
    .text = "=0", .value = [](const Reeca&) { return 0.0; }};
// the circle limit √(Imax² − I²): held at 0 until the argument exceeds
// 1e-12 p.u.² (the priority command on Imax leaves rounding noise there)
constexpr std::array<ParamDecl<Reeca>, 1> reeca_sqrt {
    {{.name = "eps",
      .text = "=1e-12",
      .value = [](const Reeca&) { return 1e-12; }}}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_half {
    {{.name = "thr",
      .text = "=0.5",
      .value = [](const Reeca&) { return 0.5; }}}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_thr0 {
    {{.name = "thr", .text = "=0", .value = [](const Reeca&) { return 0.0; }}}};
// Vref0 = 0: the initial Vf (static gate, Vref0 is a constant)
constexpr std::array<ParamDecl<Reeca>, 1> reeca_v0gate {
    {{.name = "k",
      .text = "=1 - (vref0 > 0) - (vref0 < 0)",
      .value = [](const Reeca& p) { return p.vref0 == 0.0 ? 1.0 : 0.0; }}}};
constexpr std::array<ParamDecl<Reeca>, 2> reeca_db {{
    {.name = "lo", .text = "dbd1"},
    {.name = "hi", .text = "dbd2"},
}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_kqv {
    {{.name = "k", .text = "kqv"}}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_gate_v {
    {{.name = "k", .text = "vflag"}}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_gate_q {
    {{.name = "k", .text = "qflag"}}};
constexpr std::array<ParamDecl<Reeca>, 1> reeca_neg {
    {{.name = "k", .text = "=-1", .value = [](const Reeca&) { return -1.0; }}}};
constexpr std::array<ParamDecl<Reeca>, 5> reeca_piq {{
    {.name = "kp", .text = "kqp"},
    {.name = "ki", .text = "kqi"},
    {.name = "thr", .text = "=0", .value = [](const Reeca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Reeca>, 5> reeca_piv {{
    {.name = "kp", .text = "kvp"},
    {.name = "ki", .text = "kvi"},
    {.name = "thr", .text = "=0", .value = [](const Reeca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Reeca>, 3> reeca_tiq {{
    {.name = "k", .text = "=1", .value = [](const Reeca&) { return 1.0; }},
    {.name = "t", .text = "tiq"},
    {.name = "thr", .text = "=0", .value = [](const Reeca&) { return 0.0; }},
}};
constexpr std::array<ParamDecl<Reeca>, 3> reeca_tpord {{
    {.name = "k", .text = "=1", .value = [](const Reeca&) { return 1.0; }},
    {.name = "t", .text = "tpord"},
    {.name = "thr", .text = "=0", .value = [](const Reeca&) { return 0.0; }},
}};
// dPmin / dPmax: dPref/dt (wecc) or tpfilt·dPref/dt (andes, LagRate)
constexpr double reeca_rate_scale(const Reeca& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}
constexpr std::array<ParamDecl<Reeca>, 3> reeca_rate {{
    {.name = "t", .text = "tpfilt"},
    {.name = "rmin",
     .text = "dpmin",
     .value = [](const Reeca& p) { return p.dpmin * reeca_rate_scale(p); }},
    {.name = "rmax",
     .text = "dpmax",
     .value = [](const Reeca& p) { return p.dpmax * reeca_rate_scale(p); }},
}};
constexpr std::array<ParamDecl<Reeca>, 8> reeca_vdl1 {{
    {.name = "x1", .text = "vq1"},
    {.name = "y1", .text = "iq1"},
    {.name = "x2", .text = "vq2"},
    {.name = "y2", .text = "iq2"},
    {.name = "x3", .text = "vq3"},
    {.name = "y3", .text = "iq3"},
    {.name = "x4", .text = "vq4"},
    {.name = "y4", .text = "iq4"},
}};
constexpr std::array<ParamDecl<Reeca>, 8> reeca_vdl2 {{
    {.name = "x1", .text = "vp1"},
    {.name = "y1", .text = "ip1"},
    {.name = "x2", .text = "vp2"},
    {.name = "y2", .text = "ip2"},
    {.name = "x3", .text = "vp3"},
    {.name = "y3", .text = "ip3"},
    {.name = "x4", .text = "vp4"},
    {.name = "y4", .text = "ip4"},
}};
constexpr std::array<BlockDecl<Reeca>, 53> reeca_blocks {{
    {.id = "vf", .kernel = Kernel::lag, .params = reeca_trv, .state = "vf"},
    {.id = "v0",
     .kernel = Kernel::integrator,
     .params = reeca_hold,
     .state = "v0",
     .init_state = reeca_zero,
     .init_from = "vf"},
    {.id = "gv0", .kernel = Kernel::gain, .params = reeca_v0gate},
    {.id = "vr0", .kernel = Kernel::sum, .signs = "++"},
    {.id = "verr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "db", .kernel = Kernel::deadband, .params = reeca_db},
    {.id = "kqv", .kernel = Kernel::gain, .params = reeca_kqv},
    {.id = "iqlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "iql1"},
     .lim_max = {.text = "iqh1"},
     .state = "iqinj_lim"},
    {.id = "dlo", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "dhi", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "dip", .kernel = Kernel::max_gate},
    {.id = "iqinj", .kernel = Kernel::select_switch, .params = reeca_thr0},
    {.id = "pef", .kernel = Kernel::lag, .params = reeca_tp, .state = "pe_f"},
    {.id = "qpf", .kernel = Kernel::product},
    {.id = "pfsel", .kernel = Kernel::select_switch, .params = reeca_half},
    {.id = "qlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "qmin"},
     .lim_max = {.text = "qmax"},
     .state = "q_lim"},
    {.id = "qerr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "qgate", .kernel = Kernel::gain, .params = reeca_gate_v},
    {.id = "piq",
     .kernel = Kernel::pi_vl,
     .params = reeca_piq,
     .state = "piq",
     .init_state = reeca_zero,
     .init_from = "vf"},
    {.id = "vsel0", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vsel", .kernel = Kernel::select_switch, .params = reeca_half},
    {.id = "vlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "v_lim"},
    {.id = "verr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "vgate", .kernel = Kernel::gain, .params = reeca_gate_q},
    {.id = "piv",
     .kernel = Kernel::pi_vl,
     .params = reeca_piv,
     .state = "piv",
     .init_state = reeca_zero,
     .init_from = "iqc"},
    {.id = "vfc",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "=0.01", .value = [](const Reeca&) { return 0.01; }},
     .lim_max = {.text = "=1e9", .value = [](const Reeca&) { return 1e9; }},
     .state = "vf_c"},
    {.id = "qdiv", .kernel = Kernel::divide},
    {.id = "tiq",
     .kernel = Kernel::lag_freeze,
     .params = reeca_tiq,
     .state = "tiq"},
    {.id = "qsel", .kernel = Kernel::select_switch, .params = reeca_half},
    {.id = "iqsum", .kernel = Kernel::sum, .signs = "++"},
    {.id = "iqc", .kernel = Kernel::var_clamp},
    {.id = "iqo", .kernel = Kernel::sum, .state = "iqcmd", .signs = "+"},
    {.id = "prate",
     .kernel = Kernel::rate_limiter,
     .params = reeca_rate,
     .state = "pref_r"},
    {.id = "pord",
     .kernel = Kernel::lag_freeze,
     .params = reeca_tpord,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "pmin"},
     .lim_max = {.text = "pmax"},
     .state = "pord"},
    {.id = "pdiv", .kernel = Kernel::divide},
    {.id = "ipc", .kernel = Kernel::var_clamp},
    {.id = "ipo", .kernel = Kernel::sum, .state = "ipcmd", .signs = "+"},
    {.id = "vdl1", .kernel = Kernel::table, .params = reeca_vdl1},
    {.id = "vdl2", .kernel = Kernel::table, .params = reeca_vdl2},
    {.id = "iqmq", .kernel = Kernel::min_gate},
    {.id = "imax2", .kernel = Kernel::product},
    {.id = "iq2", .kernel = Kernel::product},
    {.id = "ipr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "iprq", .kernel = Kernel::sqrt, .params = reeca_sqrt},
    {.id = "ipmq", .kernel = Kernel::min_gate},
    {.id = "ipmp", .kernel = Kernel::min_gate},
    {.id = "ip2", .kernel = Kernel::product},
    {.id = "iqr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "iqrp", .kernel = Kernel::sqrt, .params = reeca_sqrt},
    {.id = "iqmp", .kernel = Kernel::min_gate},
    {.id = "iqmax", .kernel = Kernel::select_switch, .params = reeca_half},
    {.id = "ipmax", .kernel = Kernel::select_switch, .params = reeca_half},
    {.id = "iqmin", .kernel = Kernel::gain, .params = reeca_neg},
}};
constexpr std::array<EdgeDecl, 100> reeca_edges {{
    {.from = "vt", .to = "vf.in"},
    {.from = "zero", .to = "v0.in"},
    {.from = "c_vref0", .to = "vr0.in"},
    {.from = "v0.out", .to = "gv0.in"},
    {.from = "gv0.out", .to = "vr0.in2"},
    {.from = "vr0.out", .to = "verr.in"},
    {.from = "vf.out", .to = "verr.in2"},
    {.from = "verr.out", .to = "db.in"},
    {.from = "db.out", .to = "kqv.in"},
    {.from = "kqv.out", .to = "iqlim.in"},
    {.from = "c_vdip", .to = "dlo.in"},
    {.from = "vt", .to = "dlo.in2"},
    {.from = "vt", .to = "dhi.in"},
    {.from = "c_vup", .to = "dhi.in2"},
    {.from = "dlo.out", .to = "dip.in"},
    {.from = "dhi.out", .to = "dip.in2"},
    {.from = "iqlim.out", .to = "iqinj.in"},
    {.from = "zero", .to = "iqinj.in2"},
    {.from = "dip.out", .to = "iqinj.in3"},
    {.from = "pe", .to = "pef.in"},
    {.from = "pef.out", .to = "qpf.in"},
    {.from = "tanpf", .to = "qpf.in2"},
    {.from = "qpf.out", .to = "pfsel.in"},
    {.from = "qext", .to = "pfsel.in2"},
    {.from = "f_pf", .to = "pfsel.in3"},
    {.from = "pfsel.out", .to = "qlim.in"},
    {.from = "qlim.out", .to = "qerr.in"},
    {.from = "qe", .to = "qerr.in2"},
    {.from = "qerr.out", .to = "qgate.in"},
    {.from = "qgate.out", .to = "piq.in"},
    {.from = "c_vmin", .to = "piq.in2"},
    {.from = "c_vmax", .to = "piq.in3"},
    {.from = "dip.out", .to = "piq.in4"},
    {.from = "c_vref1", .to = "vsel0.in"},
    {.from = "pfsel.out", .to = "vsel0.in2"},
    {.from = "piq.out", .to = "vsel.in"},
    {.from = "vsel0.out", .to = "vsel.in2"},
    {.from = "f_v", .to = "vsel.in3"},
    {.from = "vsel.out", .to = "vlim.in"},
    {.from = "vlim.out", .to = "verr2.in"},
    {.from = "vf.out", .to = "verr2.in2"},
    {.from = "verr2.out", .to = "vgate.in"},
    {.from = "vgate.out", .to = "piv.in"},
    {.from = "iqmin.out", .to = "piv.in2"},
    {.from = "iqmax.out", .to = "piv.in3"},
    {.from = "dip.out", .to = "piv.in4"},
    {.from = "vf.out", .to = "vfc.in"},
    {.from = "pfsel.out", .to = "qdiv.in"},
    {.from = "vfc.out", .to = "qdiv.in2"},
    {.from = "qdiv.out", .to = "tiq.in"},
    {.from = "dip.out", .to = "tiq.in2"},
    {.from = "piv.out", .to = "qsel.in"},
    {.from = "tiq.out", .to = "qsel.in2"},
    {.from = "f_q", .to = "qsel.in3"},
    {.from = "iqinj.out", .to = "iqsum.in"},
    {.from = "qsel.out", .to = "iqsum.in2"},
    {.from = "iqsum.out", .to = "iqc.in"},
    {.from = "iqmin.out", .to = "iqc.in2"},
    {.from = "iqmax.out", .to = "iqc.in3"},
    {.from = "iqc.out", .to = "iqo.in"},
    {.from = "iqo.out", .to = "iqcmd"},
    {.from = "pref", .to = "prate.in"},
    {.from = "prate.out", .to = "pord.in"},
    {.from = "dip.out", .to = "pord.in2"},
    {.from = "pord.out", .to = "pdiv.in"},
    {.from = "vfc.out", .to = "pdiv.in2"},
    {.from = "pdiv.out", .to = "ipc.in"},
    {.from = "zero", .to = "ipc.in2"},
    {.from = "ipmax.out", .to = "ipc.in3"},
    {.from = "ipc.out", .to = "ipo.in"},
    {.from = "ipo.out", .to = "ipcmd"},
    {.from = "vf.out", .to = "vdl1.in"},
    {.from = "vf.out", .to = "vdl2.in"},
    {.from = "vdl1.out", .to = "iqmq.in"},
    {.from = "c_imax", .to = "iqmq.in2"},
    {.from = "iqo.out", .to = "iq2.in"},
    {.from = "iqo.out", .to = "iq2.in2"},
    {.from = "imax2.out", .to = "ipr2.in"},
    {.from = "iq2.out", .to = "ipr2.in2"},
    {.from = "ipr2.out", .to = "iprq.in"},
    {.from = "iprq.out", .to = "ipmq.in"},
    {.from = "vdl2.out", .to = "ipmq.in2"},
    {.from = "vdl2.out", .to = "ipmp.in"},
    {.from = "c_imax", .to = "ipmp.in2"},
    {.from = "ipo.out", .to = "ip2.in"},
    {.from = "ipo.out", .to = "ip2.in2"},
    {.from = "imax2.out", .to = "iqr2.in"},
    {.from = "c_imax", .to = "imax2.in"},
    {.from = "c_imax", .to = "imax2.in2"},
    {.from = "ip2.out", .to = "iqr2.in2"},
    {.from = "iqr2.out", .to = "iqrp.in"},
    {.from = "iqrp.out", .to = "iqmp.in"},
    {.from = "vdl1.out", .to = "iqmp.in2"},
    {.from = "iqmp.out", .to = "iqmax.in"},
    {.from = "iqmq.out", .to = "iqmax.in2"},
    {.from = "f_pq", .to = "iqmax.in3"},
    {.from = "ipmp.out", .to = "ipmax.in"},
    {.from = "ipmq.out", .to = "ipmax.in2"},
    {.from = "f_pq", .to = "ipmax.in3"},
    {.from = "iqmax.out", .to = "iqmin.in"},
}};
constexpr GraphDecl<Reeca> reeca_graph {
    .model = "reeca",
    .reference =
        "WECC REMTF (2014) REEC_A; PSS/E REECA1; OpenIPSL REECA1 "
        "(46b137b1) wiring",
    .target = "converter",
    .fields = reeca_fields,
    .inputs = reeca_in,
    .outputs = reeca_out,
    .blocks = reeca_blocks,
    .edges = reeca_edges,
};
static_assert(graph_ok(reeca_graph));

// ---- REEC_B (WECC electrical control, PSS/E REECB1) -----------------------
//
// The REEC_A graph (above) with the REEC_B differences (WECC REMTF 2014;
// PSS/E REECB1; the REECB1 of OpenIPSL, ANDES and PowerSimulationsDynamics):
//   no VDL1/VDL2: Q priority Iqmax = Imax, Ipmax = √(Imax² − Iqcmd²); P
//   priority Ipmax = Imax, Iqmax = √(Imax² − Ipcmd²) (sqrt eps 1e-12);
//   no Vref1: Vsel = vflag ? PIQ : PFsel;
//   Iqinj = clip(Kqv·db(Vref0 − Vf), Iql1, Iqh1) always added (no dip
//   switch, no Thld);
//   no pflag (no speed multiplication).
// The dip (Vt < Vdip or Vt > Vup) still freezes PIQ, PIV, the Tiq lag and
// Pord.
constexpr std::array<FieldDecl<Reecb>, 32> reecb_fields {{
    {.name = "vdip", .get = [](const Reecb& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reecb& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reecb& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reecb& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reecb& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reecb& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reecb& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reecb& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reecb& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reecb& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reecb& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reecb& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reecb& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reecb& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reecb& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reecb& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reecb& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reecb& p) { return p.kvi; }},
    {.name = "tiq", .get = [](const Reecb& p) { return p.tiq; }},
    {.name = "dpmax", .get = [](const Reecb& p) { return p.dpmax; }},
    {.name = "dpmin", .get = [](const Reecb& p) { return p.dpmin; }},
    {.name = "pmax", .get = [](const Reecb& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reecb& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reecb& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reecb& p) { return p.tpord; }},
    {.name = "pfflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reecb& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reecb& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reecb& p) { return p.exit_hyst.value_or(0.0); }},
}};
constexpr std::array<SignalDecl, 17> reecb_in {{
    {.id = "vt", .label = "Vt", .unit = "p.u.", .endpoint = "converter.vt"},
    {.id = "pe", .label = "Pe", .unit = "p.u.", .endpoint = "converter.pe"},
    {.id = "qe", .label = "Qgen", .unit = "p.u.", .endpoint = "converter.qe"},
    {.id = "pref",
     .label = "Pref",
     .unit = "p.u.",
     .endpoint = "slot.plant_control.pref",
     .init_fallback = true},
    {.id = "qext",
     .label = "Qext",
     .unit = "p.u.",
     .endpoint = "slot.plant_control.qext",
     .init_fallback = true},
    {.id = "tanpf", .label = "tan(pfaref)", .unit = "p.u.", .endpoint = "init"},
    {.id = "zero", .endpoint = "const"},
    {.id = "c_vref0", .label = "Vref0", .endpoint = "const", .param = "vref0"},
    {.id = "c_vdip", .label = "Vdip", .endpoint = "const", .param = "vdip"},
    {.id = "c_vup", .label = "Vup", .endpoint = "const", .param = "vup"},
    {.id = "c_vmin", .label = "Vmin", .endpoint = "const", .param = "vmin"},
    {.id = "c_vmax", .label = "Vmax", .endpoint = "const", .param = "vmax"},
    {.id = "c_imax", .label = "Imax", .endpoint = "const", .param = "imax"},
    {.id = "f_pf", .label = "PFFLAG", .endpoint = "const", .param = "pfflag"},
    {.id = "f_v", .label = "VFLAG", .endpoint = "const", .param = "vflag"},
    {.id = "f_q", .label = "QFLAG", .endpoint = "const", .param = "qflag"},
    {.id = "f_pq", .label = "PQFLAG", .endpoint = "const", .param = "pqflag"},
}};
constexpr std::array<SignalDecl, 2> reecb_out {{
    {.id = "iqcmd",
     .label = "Iqcmd",
     .unit = "p.u.",
     .endpoint = "converter.iqcmd"},
    {.id = "ipcmd",
     .label = "Ipcmd",
     .unit = "p.u.",
     .endpoint = "converter.ipcmd"},
}};
constexpr std::array<ParamDecl<Reecb>, 2> reecb_trv {{
    {.name = "k", .text = "=1", .value = [](const Reecb&) { return 1.0; }},
    {.name = "t", .text = "trv"},
}};
constexpr std::array<ParamDecl<Reecb>, 2> reecb_tp {{
    {.name = "k", .text = "=1", .value = [](const Reecb&) { return 1.0; }},
    {.name = "t", .text = "tp"},
}};
constexpr std::array<ParamDecl<Reecb>, 2> reecb_hold {{
    {.name = "k", .text = "=0", .value = [](const Reecb&) { return 0.0; }},
    {.name = "t", .text = "=1", .value = [](const Reecb&) { return 1.0; }},
}};
constexpr ParamDecl<Reecb> reecb_zero {
    .text = "=0", .value = [](const Reecb&) { return 0.0; }};
// the circle limit √(Imax² − I²): held at 0 until the argument exceeds
// 1e-12 p.u.² (the priority command on Imax leaves rounding noise there)
constexpr std::array<ParamDecl<Reecb>, 1> reecb_sqrt {
    {{.name = "eps",
      .text = "=1e-12",
      .value = [](const Reecb&) { return 1e-12; }}}};
constexpr std::array<ParamDecl<Reecb>, 1> reecb_half {
    {{.name = "thr",
      .text = "=0.5",
      .value = [](const Reecb&) { return 0.5; }}}};
// Vref0 = 0: the initial Vf (static gate, Vref0 is a constant)
constexpr std::array<ParamDecl<Reecb>, 1> reecb_v0gate {
    {{.name = "k",
      .text = "=1 - (vref0 > 0) - (vref0 < 0)",
      .value = [](const Reecb& p) { return p.vref0 == 0.0 ? 1.0 : 0.0; }}}};
constexpr std::array<ParamDecl<Reecb>, 2> reecb_db {{
    {.name = "lo", .text = "dbd1"},
    {.name = "hi", .text = "dbd2"},
}};
constexpr std::array<ParamDecl<Reecb>, 1> reecb_kqv {
    {{.name = "k", .text = "kqv"}}};
constexpr std::array<ParamDecl<Reecb>, 1> reecb_gate_v {
    {{.name = "k", .text = "vflag"}}};
constexpr std::array<ParamDecl<Reecb>, 1> reecb_gate_q {
    {{.name = "k", .text = "qflag"}}};
constexpr std::array<ParamDecl<Reecb>, 1> reecb_neg {
    {{.name = "k", .text = "=-1", .value = [](const Reecb&) { return -1.0; }}}};
constexpr std::array<ParamDecl<Reecb>, 5> reecb_piq {{
    {.name = "kp", .text = "kqp"},
    {.name = "ki", .text = "kqi"},
    {.name = "thr", .text = "=0", .value = [](const Reecb&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Reecb>, 5> reecb_piv {{
    {.name = "kp", .text = "kvp"},
    {.name = "ki", .text = "kvi"},
    {.name = "thr", .text = "=0", .value = [](const Reecb&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Reecb>, 3> reecb_tiq {{
    {.name = "k", .text = "=1", .value = [](const Reecb&) { return 1.0; }},
    {.name = "t", .text = "tiq"},
    {.name = "thr", .text = "=0", .value = [](const Reecb&) { return 0.0; }},
}};
constexpr std::array<ParamDecl<Reecb>, 3> reecb_tpord {{
    {.name = "k", .text = "=1", .value = [](const Reecb&) { return 1.0; }},
    {.name = "t", .text = "tpord"},
    {.name = "thr", .text = "=0", .value = [](const Reecb&) { return 0.0; }},
}};
// dPmin / dPmax: dPref/dt (wecc) or tpfilt·dPref/dt (andes, LagRate)
constexpr double reecb_rate_scale(const Reecb& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}
constexpr std::array<ParamDecl<Reecb>, 3> reecb_rate {{
    {.name = "t", .text = "tpfilt"},
    {.name = "rmin",
     .text = "dpmin",
     .value = [](const Reecb& p) { return p.dpmin * reecb_rate_scale(p); }},
    {.name = "rmax",
     .text = "dpmax",
     .value = [](const Reecb& p) { return p.dpmax * reecb_rate_scale(p); }},
}};
constexpr std::array<BlockDecl<Reecb>, 45> reecb_blocks {{
    {.id = "vf", .kernel = Kernel::lag, .params = reecb_trv, .state = "vf"},
    {.id = "v0",
     .kernel = Kernel::integrator,
     .params = reecb_hold,
     .state = "v0",
     .init_state = reecb_zero,
     .init_from = "vf"},
    {.id = "gv0", .kernel = Kernel::gain, .params = reecb_v0gate},
    {.id = "vr0", .kernel = Kernel::sum, .signs = "++"},
    {.id = "verr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "db", .kernel = Kernel::deadband, .params = reecb_db},
    {.id = "kqv", .kernel = Kernel::gain, .params = reecb_kqv},
    {.id = "iqlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "iql1"},
     .lim_max = {.text = "iqh1"},
     .state = "iqinj_lim"},
    {.id = "dlo", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "dhi", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "dip", .kernel = Kernel::max_gate},
    {.id = "pef", .kernel = Kernel::lag, .params = reecb_tp, .state = "pe_f"},
    {.id = "qpf", .kernel = Kernel::product},
    {.id = "pfsel", .kernel = Kernel::select_switch, .params = reecb_half},
    {.id = "qlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "qmin"},
     .lim_max = {.text = "qmax"},
     .state = "q_lim"},
    {.id = "qerr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "qgate", .kernel = Kernel::gain, .params = reecb_gate_v},
    {.id = "piq",
     .kernel = Kernel::pi_vl,
     .params = reecb_piq,
     .state = "piq",
     .init_state = reecb_zero,
     .init_from = "vf"},
    {.id = "vsel", .kernel = Kernel::select_switch, .params = reecb_half},
    {.id = "vlim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "vmin"},
     .lim_max = {.text = "vmax"},
     .state = "v_lim"},
    {.id = "verr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "vgate", .kernel = Kernel::gain, .params = reecb_gate_q},
    {.id = "piv",
     .kernel = Kernel::pi_vl,
     .params = reecb_piv,
     .state = "piv",
     .init_state = reecb_zero,
     .init_from = "iqc"},
    {.id = "vfc",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "=0.01", .value = [](const Reecb&) { return 0.01; }},
     .lim_max = {.text = "=1e9", .value = [](const Reecb&) { return 1e9; }},
     .state = "vf_c"},
    {.id = "qdiv", .kernel = Kernel::divide},
    {.id = "tiq",
     .kernel = Kernel::lag_freeze,
     .params = reecb_tiq,
     .state = "tiq"},
    {.id = "qsel", .kernel = Kernel::select_switch, .params = reecb_half},
    {.id = "iqsum", .kernel = Kernel::sum, .signs = "++"},
    {.id = "iqc", .kernel = Kernel::var_clamp},
    {.id = "iqo", .kernel = Kernel::sum, .state = "iqcmd", .signs = "+"},
    {.id = "prate",
     .kernel = Kernel::rate_limiter,
     .params = reecb_rate,
     .state = "pref_r"},
    {.id = "pord",
     .kernel = Kernel::lag_freeze,
     .params = reecb_tpord,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "pmin"},
     .lim_max = {.text = "pmax"},
     .state = "pord"},
    {.id = "pdiv", .kernel = Kernel::divide},
    {.id = "ipc", .kernel = Kernel::var_clamp},
    {.id = "ipo", .kernel = Kernel::sum, .state = "ipcmd", .signs = "+"},
    {.id = "imax2", .kernel = Kernel::product},
    {.id = "iq2", .kernel = Kernel::product},
    {.id = "ipr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "iprq", .kernel = Kernel::sqrt, .params = reecb_sqrt},
    {.id = "ip2", .kernel = Kernel::product},
    {.id = "iqr2", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "iqrp", .kernel = Kernel::sqrt, .params = reecb_sqrt},
    {.id = "iqmax", .kernel = Kernel::select_switch, .params = reecb_half},
    {.id = "ipmax", .kernel = Kernel::select_switch, .params = reecb_half},
    {.id = "iqmin", .kernel = Kernel::gain, .params = reecb_neg},
}};
constexpr std::array<EdgeDecl, 85> reecb_edges {{
    {.from = "vt", .to = "vf.in"},
    {.from = "zero", .to = "v0.in"},
    {.from = "c_vref0", .to = "vr0.in"},
    {.from = "v0.out", .to = "gv0.in"},
    {.from = "gv0.out", .to = "vr0.in2"},
    {.from = "vr0.out", .to = "verr.in"},
    {.from = "vf.out", .to = "verr.in2"},
    {.from = "verr.out", .to = "db.in"},
    {.from = "db.out", .to = "kqv.in"},
    {.from = "kqv.out", .to = "iqlim.in"},
    {.from = "c_vdip", .to = "dlo.in"},
    {.from = "vt", .to = "dlo.in2"},
    {.from = "vt", .to = "dhi.in"},
    {.from = "c_vup", .to = "dhi.in2"},
    {.from = "dlo.out", .to = "dip.in"},
    {.from = "dhi.out", .to = "dip.in2"},
    {.from = "pe", .to = "pef.in"},
    {.from = "pef.out", .to = "qpf.in"},
    {.from = "tanpf", .to = "qpf.in2"},
    {.from = "qpf.out", .to = "pfsel.in"},
    {.from = "qext", .to = "pfsel.in2"},
    {.from = "f_pf", .to = "pfsel.in3"},
    {.from = "pfsel.out", .to = "qlim.in"},
    {.from = "qlim.out", .to = "qerr.in"},
    {.from = "qe", .to = "qerr.in2"},
    {.from = "qerr.out", .to = "qgate.in"},
    {.from = "qgate.out", .to = "piq.in"},
    {.from = "c_vmin", .to = "piq.in2"},
    {.from = "c_vmax", .to = "piq.in3"},
    {.from = "dip.out", .to = "piq.in4"},
    {.from = "piq.out", .to = "vsel.in"},
    {.from = "f_v", .to = "vsel.in3"},
    {.from = "vsel.out", .to = "vlim.in"},
    {.from = "vlim.out", .to = "verr2.in"},
    {.from = "vf.out", .to = "verr2.in2"},
    {.from = "verr2.out", .to = "vgate.in"},
    {.from = "vgate.out", .to = "piv.in"},
    {.from = "iqmin.out", .to = "piv.in2"},
    {.from = "iqmax.out", .to = "piv.in3"},
    {.from = "dip.out", .to = "piv.in4"},
    {.from = "vf.out", .to = "vfc.in"},
    {.from = "pfsel.out", .to = "qdiv.in"},
    {.from = "vfc.out", .to = "qdiv.in2"},
    {.from = "qdiv.out", .to = "tiq.in"},
    {.from = "dip.out", .to = "tiq.in2"},
    {.from = "piv.out", .to = "qsel.in"},
    {.from = "tiq.out", .to = "qsel.in2"},
    {.from = "f_q", .to = "qsel.in3"},
    {.from = "qsel.out", .to = "iqsum.in2"},
    {.from = "iqsum.out", .to = "iqc.in"},
    {.from = "iqmin.out", .to = "iqc.in2"},
    {.from = "iqmax.out", .to = "iqc.in3"},
    {.from = "iqc.out", .to = "iqo.in"},
    {.from = "iqo.out", .to = "iqcmd"},
    {.from = "pref", .to = "prate.in"},
    {.from = "prate.out", .to = "pord.in"},
    {.from = "dip.out", .to = "pord.in2"},
    {.from = "pord.out", .to = "pdiv.in"},
    {.from = "vfc.out", .to = "pdiv.in2"},
    {.from = "pdiv.out", .to = "ipc.in"},
    {.from = "zero", .to = "ipc.in2"},
    {.from = "ipmax.out", .to = "ipc.in3"},
    {.from = "ipc.out", .to = "ipo.in"},
    {.from = "ipo.out", .to = "ipcmd"},
    {.from = "iqo.out", .to = "iq2.in"},
    {.from = "iqo.out", .to = "iq2.in2"},
    {.from = "imax2.out", .to = "ipr2.in"},
    {.from = "iq2.out", .to = "ipr2.in2"},
    {.from = "ipr2.out", .to = "iprq.in"},
    {.from = "ipo.out", .to = "ip2.in"},
    {.from = "ipo.out", .to = "ip2.in2"},
    {.from = "imax2.out", .to = "iqr2.in"},
    {.from = "c_imax", .to = "imax2.in"},
    {.from = "c_imax", .to = "imax2.in2"},
    {.from = "ip2.out", .to = "iqr2.in2"},
    {.from = "iqr2.out", .to = "iqrp.in"},
    {.from = "f_pq", .to = "iqmax.in3"},
    {.from = "f_pq", .to = "ipmax.in3"},
    {.from = "iqmax.out", .to = "iqmin.in"},
    {.from = "iqlim.out", .to = "iqsum.in"},
    {.from = "pfsel.out", .to = "vsel.in2"},
    {.from = "iqrp.out", .to = "iqmax.in"},
    {.from = "c_imax", .to = "iqmax.in2"},
    {.from = "c_imax", .to = "ipmax.in"},
    {.from = "iprq.out", .to = "ipmax.in2"},
}};
constexpr GraphDecl<Reecb> reecb_graph {
    .model = "reecb",
    .reference =
        "WECC REMTF (2014) REEC_B; PSS/E REECB1; the REEC_A graph without "
        "VDL1/VDL2, Vref1 and the dip switch on Iqinj",
    .target = "converter",
    .fields = reecb_fields,
    .inputs = reecb_in,
    .outputs = reecb_out,
    .blocks = reecb_blocks,
    .edges = reecb_edges,
};
static_assert(graph_ok(reecb_graph));

// ---- REPC_A (WECC plant controller, PSS/E REPCA1) -------------------------
//
// OpenIPSL REPCA1 (Electrical.Renewables.PSSE.PlantController, 46b137b1)
// wiring, PSS/E choices where they differ (docs/model-blocks.md, "REPC_A"):
//   k = SBASE / MBASE: the measurements (system base) on the unit's base;
//   Vcomp = |V − (Rc + jXc)·I| (vcflag 1) or V + Kc·Q (vcflag 0), V the
//   regulated bus `busr`, P, Q, I into the line `line` at `line_end`;
//   error = Vref − lag Tfltr of Vcomp (refflag 1) or Qref − lag Tfltr of
//   Q (refflag 0), one reference `ref` solved at initialisation;
//   Qext = lead-lag (Tft, Tfv) of PI (Kp, Ki, [Qmin, Qmax], frozen while
//   V < Vfrz) of clip(db(error, dbd1, dbd2), emin, emax);
//   droop = Ddn·min(db(1 − f), 0) + Dup·max(db(1 − f), 0), f of `busr`;
//   Pref = lag Tg of PI (Kpg, Kig, [Pmin, Pmax]) of clip(Plant_pref − lag
//   Tp of P + droop, femin, femax) (fflag 1), or Plant_pref (fflag 0:
//   OpenIPSL's p0, the P PI's input gated to 0, as REEC_A gates its PIs).
// The PIs are pi_vl (PSS/E non-windup; OpenIPSL's T_aw taper, ANDES
// PITrackAW).  A nonzero Vref is checked against the solved one at the
// end of the initialisation (repca_finish).
constexpr std::array<FieldDecl<Repca>, 37> repca_fields {{
    {.name = "vcflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.vcflag.value_or(1)); }},
    {.name = "refflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.refflag.value_or(1)); }},
    {.name = "fflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.fflag.value_or(1)); }},
    {.name = "tfltr", .get = [](const Repca& p) { return p.tfltr; }},
    {.name = "kp", .get = [](const Repca& p) { return p.kp; }},
    {.name = "ki", .get = [](const Repca& p) { return p.ki; }},
    {.name = "tft", .get = [](const Repca& p) { return p.tft; }},
    {.name = "tfv", .get = [](const Repca& p) { return p.tfv; }},
    {.name = "vfrz", .get = [](const Repca& p) { return p.vfrz; }},
    {.name = "rc", .get = [](const Repca& p) { return p.rc; }},
    {.name = "xc", .get = [](const Repca& p) { return p.xc; }},
    {.name = "kc", .get = [](const Repca& p) { return p.kc; }},
    {.name = "emax", .get = [](const Repca& p) { return p.emax; }},
    {.name = "emin", .get = [](const Repca& p) { return p.emin; }},
    {.name = "dbd1", .get = [](const Repca& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Repca& p) { return p.dbd2; }},
    {.name = "qmax", .get = [](const Repca& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Repca& p) { return p.qmin; }},
    {.name = "kpg", .get = [](const Repca& p) { return p.kpg; }},
    {.name = "kig", .get = [](const Repca& p) { return p.kig; }},
    {.name = "tp", .get = [](const Repca& p) { return p.tp; }},
    {.name = "fdbd1", .get = [](const Repca& p) { return p.fdbd1; }},
    {.name = "fdbd2", .get = [](const Repca& p) { return p.fdbd2; }},
    {.name = "femax", .get = [](const Repca& p) { return p.femax; }},
    {.name = "femin", .get = [](const Repca& p) { return p.femin; }},
    {.name = "pmax", .get = [](const Repca& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Repca& p) { return p.pmin; }},
    {.name = "tg", .get = [](const Repca& p) { return p.tg; }},
    {.name = "ddn", .get = [](const Repca& p) { return p.ddn; }},
    {.name = "dup", .get = [](const Repca& p) { return p.dup; }},
    {.name = "vref", .get = [](const Repca& p) { return p.vref; }},
    {.name = "tf_meter",
     .get = [](const Repca& p) { return p.tf_meter.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Repca& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Repca& p) { return p.exit_hyst.value_or(0.0); }},
    {.name = "busr",
     .get = [](const Repca& p)
     { return static_cast<double>(p.busr.value_or(0)); }},
    {.name = "line",
     .get = [](const Repca& p) { return static_cast<double>(p.line); }},
    {.name = "line_end",
     .get = [](const Repca& p)
     { return static_cast<double>(p.line_end.value_or(0)); }},
}};
constexpr std::array<SignalDecl, 22> repca_in {{
    {.id = "ref", .label = "Vref / Qref", .unit = "p.u.", .endpoint = "init"},
    {.id = "plant_pref",
     .label = "Plant_pref",
     .unit = "p.u.",
     .endpoint = "init"},
    {.id = "vr",
     .label = "Vreg_r",
     .unit = "p.u.",
     .endpoint = "bus.vr",
     .bus = "busr"},
    {.id = "vi",
     .label = "Vreg_i",
     .unit = "p.u.",
     .endpoint = "bus.vi",
     .bus = "busr"},
    {.id = "vreg",
     .label = "|Vreg|",
     .unit = "p.u.",
     .endpoint = "bus.v",
     .bus = "busr"},
    {.id = "freq",
     .label = "Freq",
     .unit = "p.u.",
     .endpoint = "bus.f",
     .param = "tf_meter",
     .bus = "busr"},
    {.id = "ir",
     .label = "Ibranch_r",
     .unit = "p.u.",
     .endpoint = "branch.ir",
     .bus = "line_end",
     .branch = "line"},
    {.id = "ii",
     .label = "Ibranch_i",
     .unit = "p.u.",
     .endpoint = "branch.ii",
     .bus = "line_end",
     .branch = "line"},
    {.id = "pbr",
     .label = "Pbranch",
     .unit = "p.u.",
     .endpoint = "branch.p",
     .bus = "line_end",
     .branch = "line"},
    {.id = "qbr",
     .label = "Qbranch",
     .unit = "p.u.",
     .endpoint = "branch.q",
     .bus = "line_end",
     .branch = "line"},
    {.id = "sbase",
     .label = "SBASE",
     .unit = "MVA",
     .endpoint = "system.sbase"},
    {.id = "mbase",
     .label = "MBASE",
     .unit = "MVA",
     .endpoint = "converter.mbase"},
    {.id = "zero", .label = "0", .endpoint = "const"},
    {.id = "one",
     .label = "Freq_ref",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "1"},
    {.id = "c_vfrz", .label = "Vfrz", .endpoint = "const", .param = "vfrz"},
    {.id = "c_qmin", .label = "Qmin", .endpoint = "const", .param = "qmin"},
    {.id = "c_qmax", .label = "Qmax", .endpoint = "const", .param = "qmax"},
    {.id = "c_pmin", .label = "Pmin", .endpoint = "const", .param = "pmin"},
    {.id = "c_pmax", .label = "Pmax", .endpoint = "const", .param = "pmax"},
    {.id = "f_vc", .label = "VCFLAG", .endpoint = "const", .param = "vcflag"},
    {.id = "f_ref",
     .label = "REFFLAG",
     .endpoint = "const",
     .param = "refflag"},
    {.id = "f_f", .label = "FFLAG", .endpoint = "const", .param = "fflag"},
}};
constexpr std::array<SignalDecl, 2> repca_out {{
    {.id = "pref",
     .label = "Pref",
     .unit = "p.u.",
     .endpoint = "slot.converter_control.pref"},
    {.id = "qext",
     .label = "Qext",
     .unit = "p.u.",
     .endpoint = "slot.converter_control.qext"},
}};
constexpr std::array<ParamDecl<Repca>, 1> repca_rc {
    {{.name = "k", .text = "rc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_xc {
    {{.name = "k", .text = "xc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_kc {
    {{.name = "k", .text = "kc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_ddn {
    {{.name = "k", .text = "ddn"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_dup {
    {{.name = "k", .text = "dup"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_gate_f {
    {{.name = "k", .text = "fflag"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_sqrt {
    {{.name = "eps", .text = "=0", .value = [](const Repca&) { return 0.0; }}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_half {
    {{.name = "thr",
      .text = "=0.5",
      .value = [](const Repca&) { return 0.5; }}}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tfltr {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tfltr"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tp {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tp"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tg {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tg"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_db {{
    {.name = "lo", .text = "dbd1"},
    {.name = "hi", .text = "dbd2"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_fdb {{
    {.name = "lo", .text = "fdbd1"},
    {.name = "hi", .text = "fdbd2"},
}};
constexpr std::array<ParamDecl<Repca>, 5> repca_piq {{
    {.name = "kp", .text = "kp"},
    {.name = "ki", .text = "ki"},
    {.name = "thr", .text = "=0", .value = [](const Repca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Repca>, 5> repca_pip {{
    {.name = "kp", .text = "kpg"},
    {.name = "ki", .text = "kig"},
    {.name = "thr", .text = "=0", .value = [](const Repca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_ll {{
    {.name = "t1", .text = "tft"},
    {.name = "t2", .text = "tfv"},
}};
constexpr ParamDecl<Repca> repca_zero {
    .text = "=0", .value = [](const Repca&) { return 0.0; }};
constexpr std::array<BlockDecl<Repca>, 44> repca_blocks {{
    {.id = "kb", .kernel = Kernel::divide},
    {.id = "pm", .kernel = Kernel::product},
    {.id = "qm", .kernel = Kernel::product},
    {.id = "irm", .kernel = Kernel::product},
    {.id = "iim", .kernel = Kernel::product},
    {.id = "rcr", .kernel = Kernel::gain, .params = repca_rc},
    {.id = "xci", .kernel = Kernel::gain, .params = repca_xc},
    {.id = "xcr", .kernel = Kernel::gain, .params = repca_xc},
    {.id = "rci", .kernel = Kernel::gain, .params = repca_rc},
    {.id = "vcr", .kernel = Kernel::sum, .signs = "+-+"},
    {.id = "vci", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "vcr2", .kernel = Kernel::product},
    {.id = "vci2", .kernel = Kernel::product},
    {.id = "vc2", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vcomp", .kernel = Kernel::sqrt, .params = repca_sqrt},
    {.id = "kcq", .kernel = Kernel::gain, .params = repca_kc},
    {.id = "vdroop", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vsel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "vf", .kernel = Kernel::lag, .params = repca_tfltr, .state = "vf"},
    {.id = "qf", .kernel = Kernel::lag, .params = repca_tfltr, .state = "qf"},
    {.id = "verr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "qerr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "rsel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "db", .kernel = Kernel::deadband, .params = repca_db},
    {.id = "elim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "emin"},
     .lim_max = {.text = "emax"},
     .state = "e_lim"},
    {.id = "frz", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "piq", .kernel = Kernel::pi_vl, .params = repca_piq, .state = "s2"},
    {.id = "ll", .kernel = Kernel::lead_lag, .params = repca_ll, .state = "s3"},
    {.id = "qo", .kernel = Kernel::sum, .state = "qext", .signs = "+"},
    {.id = "pf", .kernel = Kernel::lag, .params = repca_tp, .state = "pf"},
    {.id = "ferr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "fdb", .kernel = Kernel::deadband, .params = repca_fdb},
    {.id = "gdn", .kernel = Kernel::gain, .params = repca_ddn},
    {.id = "gup", .kernel = Kernel::gain, .params = repca_dup},
    {.id = "dn", .kernel = Kernel::min_gate},
    {.id = "up", .kernel = Kernel::max_gate},
    {.id = "ppl", .kernel = Kernel::sum, .signs = "+"},
    {.id = "perr", .kernel = Kernel::sum, .signs = "+-++"},
    {.id = "felim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "femin"},
     .lim_max = {.text = "femax"},
     .state = "fe_lim"},
    {.id = "fgate", .kernel = Kernel::gain, .params = repca_gate_f},
    {.id = "pip",
     .kernel = Kernel::pi_vl,
     .params = repca_pip,
     .state = "s5",
     .init_state = repca_zero,
     .init_from = "ppl"},
    {.id = "pg", .kernel = Kernel::lag, .params = repca_tg, .state = "pg"},
    {.id = "psel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "po", .kernel = Kernel::sum, .state = "pref", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 80> repca_edges {{
    {.from = "sbase", .to = "kb.in"},
    {.from = "mbase", .to = "kb.in2"},
    {.from = "pbr", .to = "pm.in"},
    {.from = "kb.out", .to = "pm.in2"},
    {.from = "qbr", .to = "qm.in"},
    {.from = "kb.out", .to = "qm.in2"},
    {.from = "ir", .to = "irm.in"},
    {.from = "kb.out", .to = "irm.in2"},
    {.from = "ii", .to = "iim.in"},
    {.from = "kb.out", .to = "iim.in2"},
    {.from = "irm.out", .to = "rcr.in"},
    {.from = "iim.out", .to = "xci.in"},
    {.from = "irm.out", .to = "xcr.in"},
    {.from = "iim.out", .to = "rci.in"},
    {.from = "vr", .to = "vcr.in"},
    {.from = "rcr.out", .to = "vcr.in2"},
    {.from = "xci.out", .to = "vcr.in3"},
    {.from = "vi", .to = "vci.in"},
    {.from = "xcr.out", .to = "vci.in2"},
    {.from = "rci.out", .to = "vci.in3"},
    {.from = "vcr.out", .to = "vcr2.in"},
    {.from = "vcr.out", .to = "vcr2.in2"},
    {.from = "vci.out", .to = "vci2.in"},
    {.from = "vci.out", .to = "vci2.in2"},
    {.from = "vcr2.out", .to = "vc2.in"},
    {.from = "vci2.out", .to = "vc2.in2"},
    {.from = "vc2.out", .to = "vcomp.in"},
    {.from = "qm.out", .to = "kcq.in"},
    {.from = "vreg", .to = "vdroop.in"},
    {.from = "kcq.out", .to = "vdroop.in2"},
    {.from = "vcomp.out", .to = "vsel.in"},
    {.from = "vdroop.out", .to = "vsel.in2"},
    {.from = "f_vc", .to = "vsel.in3"},
    {.from = "vsel.out", .to = "vf.in"},
    {.from = "qm.out", .to = "qf.in"},
    {.from = "ref", .to = "verr.in"},
    {.from = "vf.out", .to = "verr.in2"},
    {.from = "ref", .to = "qerr.in"},
    {.from = "qf.out", .to = "qerr.in2"},
    {.from = "verr.out", .to = "rsel.in"},
    {.from = "qerr.out", .to = "rsel.in2"},
    {.from = "f_ref", .to = "rsel.in3"},
    {.from = "rsel.out", .to = "db.in"},
    {.from = "db.out", .to = "elim.in"},
    {.from = "c_vfrz", .to = "frz.in"},
    {.from = "vreg", .to = "frz.in2"},
    {.from = "elim.out", .to = "piq.in"},
    {.from = "c_qmin", .to = "piq.in2"},
    {.from = "c_qmax", .to = "piq.in3"},
    {.from = "frz.out", .to = "piq.in4"},
    {.from = "piq.out", .to = "ll.in"},
    {.from = "ll.out", .to = "qo.in"},
    {.from = "qo.out", .to = "qext"},
    {.from = "pm.out", .to = "pf.in"},
    {.from = "one", .to = "ferr.in"},
    {.from = "freq", .to = "ferr.in2"},
    {.from = "ferr.out", .to = "fdb.in"},
    {.from = "fdb.out", .to = "gdn.in"},
    {.from = "fdb.out", .to = "gup.in"},
    {.from = "gdn.out", .to = "dn.in"},
    {.from = "zero", .to = "dn.in2"},
    {.from = "gup.out", .to = "up.in"},
    {.from = "zero", .to = "up.in2"},
    {.from = "plant_pref", .to = "ppl.in"},
    {.from = "ppl.out", .to = "perr.in"},
    {.from = "pf.out", .to = "perr.in2"},
    {.from = "dn.out", .to = "perr.in3"},
    {.from = "up.out", .to = "perr.in4"},
    {.from = "perr.out", .to = "felim.in"},
    {.from = "felim.out", .to = "fgate.in"},
    {.from = "fgate.out", .to = "pip.in"},
    {.from = "c_pmin", .to = "pip.in2"},
    {.from = "c_pmax", .to = "pip.in3"},
    {.from = "zero", .to = "pip.in4"},
    {.from = "pip.out", .to = "pg.in"},
    {.from = "pg.out", .to = "psel.in"},
    {.from = "ppl.out", .to = "psel.in2"},
    {.from = "f_f", .to = "psel.in3"},
    {.from = "psel.out", .to = "po.in"},
    {.from = "po.out", .to = "pref"},
}};
// a nonzero Vref (refflag 1): within the deadband of the solved Vcomp0
// it replaces the solved reference (the PI input stays 0); else an error
std::expected<void, std::string> repca_finish(const Repca& p, GraphInitView& v)
{
  if (p.refflag.value_or(1) != 1 || p.vref == 0.0) {
    return {};
  }
  const double vc0 = v.block_output("vf");
  const double dev = p.vref - vc0;
  constexpr double k_tol = 1e-12;
  if (dev < p.dbd1 - k_tol || dev > p.dbd2 + k_tol) {
    return std::unexpected(std::format(
        "vref = {:.6f} p.u. differs from the initial compensated voltage "
        "Vcomp0 = {:.6f} p.u. by {:+.6f} p.u., outside the deadband "
        "[dbd1, dbd2] = [{}, {}] p.u.: no steady state (vref = 0 solves "
        "Vref at initialisation; a step is a reference_change on 'ref')",
        p.vref,
        vc0,
        dev,
        p.dbd1,
        p.dbd2));
  }
  (void)v.set_init_input("ref", p.vref);
  return {};
}
constexpr GraphDecl<Repca> repca_graph {
    .model = "repca",
    .reference =
        "WECC REMTF (2014) REPC_A; PSS/E REPCA1; OpenIPSL REPCA1 "
        "(46b137b1) wiring",
    .target = "converter",
    .fields = repca_fields,
    .inputs = repca_in,
    .outputs = repca_out,
    .blocks = repca_blocks,
    .edges = repca_edges,
    .fanout =
        [](const Repca& p)
    {
      return GraphFanOut {.targets = p.reec,
                          .share_init = p.share.value_or("equal") == "init"};
    },
    .init_finish = repca_finish,
};
static_assert(graph_ok(repca_graph));

#define GTOPT_STAB_GRAPH_MODEL(NAME, ROLE, DESC, VALIDATION, GRAPH) \
  ModelKind \
  { \
    .name = #NAME, .array = #NAME "_array", .role = (ROLE), \
    .description = (DESC), .validation = (VALIDATION), \
    .schema = []() -> std::optional<SchemaBlockGraph> \
    { return describe_graph(GRAPH); }, \
    .graph_problems = []() { return problems_of(GRAPH); }, \
    .field_names = []() { return fields_of(GRAPH); }, \
    .build = [](const DynamicSystem& dyn, ControllerBuild& cb) \
    { return build_graph_devices(GRAPH, (ROLE), dyn.NAME##_array, cb); }, \
  }

// NOLINTBEGIN(cppcoreguidelines-macro-usage)
constexpr std::array<ModelKind, 27> k_registry {{
    {.name = "gencls",
     .array = "gencls_array",
     .role = ModelRole::machine,
     .description = "classical machine: constant |E'| behind X'd",
     .validation = "pss_e-verified"},
    {.name = "genrou",
     .array = "genrou_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENROU round rotor, quadratic saturation",
     .validation = "pss_e-verified"},
    {.name = "gensal",
     .array = "gensal_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENSAL salient pole, quadratic saturation"},
    {.name = "sixth",
     .array = "sixth_array",
     .role = ModelRole::machine,
     .description = "sixth-order subtransient machine (Anderson-Fouad)"},
    {.name = "regca",
     .array = "regca_array",
     .role = ModelRole::converter,
     .description = "WECC REGC_A renewable generator/converter interface "
                    "(controlled current source)",
     .validation = "andes"},
    {.name = "csvgn1",
     .array = "csvgn1_array",
     .role = ModelRole::facts,
     .description = "PSS/E CSVGN1 static var compensator (capacitor bank "
                    "and thyristor-controlled reactor)",
     .validation = "pss_e-verified"},
    // controllers: this order is the device (and unknown) order
    GTOPT_STAB_GRAPH_MODEL(sexs,
                           ModelRole::exciter,
                           "PSS/E SEXS simplified excitation system",
                           "pss_e-verified",
                           sexs_graph),
    GTOPT_STAB_GRAPH_MODEL(ieeet1,
                           ModelRole::exciter,
                           "IEEE type 1 exciter (PSS/E IEEET1)",
                           "",
                           ieeet1_graph),
    GTOPT_STAB_GRAPH_MODEL(tgov1,
                           ModelRole::governor,
                           "PSS/E TGOV1 steam turbine-governor",
                           "",
                           tgov1_graph),
    GTOPT_STAB_GRAPH_MODEL(stab1,
                           ModelRole::pss,
                           "PSS/E STAB1 power system stabiliser (speed input)",
                           "",
                           stab1_graph),
    // contracts without a graph yet (F5); HYGOV is a hand-written device
    {.name = "esst1a",
     .array = "esst1a_array",
     .role = ModelRole::exciter,
     .description = "IEEE 421.5 ST1A static exciter (PSS/E ESST1A)",
     .contract_records = [](const DynamicSystem& d) -> std::size_t
     { return d.esst1a_array.size(); }},
    GTOPT_STAB_GRAPH_MODEL(esst4b,
                           ModelRole::exciter,
                           "IEEE 421.5 ST4B static exciter (PSS/E ESST4B)",
                           "openipsl-verified",
                           esst4b_graph),
    GTOPT_STAB_GRAPH_MODEL(esac7b,
                           ModelRole::exciter,
                           "IEEE 421.5 AC7B rotating exciter (PSS/E ESAC7B)",
                           "openipsl-unverified",
                           esac7b_graph),
    {.name = "hygov",
     .array = "hygov_array",
     .role = ModelRole::governor,
     .description = "PSS/E HYGOV hydro turbine governor",
     .validation = "pss_e-verified",
     .build = [](const DynamicSystem& dyn, ControllerBuild& cb)
     { return build_native_devices<HygovDae>(dyn.hygov_array, cb); }},
    // IEEEG1: the hand-written Ieeeg1Dae, or its block graph with
    // options.ieeeg1_engine = "graph" (the schema always shows the graph)
    {.name = "ieeeg1",
     .array = "ieeeg1_array",
     .role = ModelRole::governor,
     .description = "IEEE type 1 steam turbine governor (PSS/E IEEEG1)",
     .validation = "andes",
     .schema = [] -> std::optional<SchemaBlockGraph>
     { return describe_graph(ieeeg1_graph); },
     .graph_problems = [] { return problems_of(ieeeg1_graph); },
     .field_names = [] { return fields_of(ieeeg1_graph); },
     .build =
         [](const DynamicSystem& dyn, ControllerBuild& cb)
     {
       if (dyn.options.ieeeg1_engine.value_or("native") == "graph") {
         return build_graph_devices(
             ieeeg1_graph, ModelRole::governor, dyn.ieeeg1_array, cb);
       }
       return build_native_devices<Ieeeg1Dae>(dyn.ieeeg1_array, cb);
     }},
    GTOPT_STAB_GRAPH_MODEL(
        tgov5,
        ModelRole::governor,
        "PSS/E TGOV5 steam turbine-governor with boiler and coordinated "
        "control",
        "reduction-only",
        tgov5_graph),
    GTOPT_STAB_GRAPH_MODEL(ggov1,
                           ModelRole::governor,
                           "PSS/E GGOV1 general governor-turbine (GE)",
                           "openipsl-verified",
                           ggov1_graph),
    GTOPT_STAB_GRAPH_MODEL(pidgov,
                           ModelRole::governor,
                           "PSS/E PIDGOV hydro turbine-governor (PID)",
                           "psd-only",
                           pidgov_graph),
    GTOPT_STAB_GRAPH_MODEL(ieeest,
                           ModelRole::pss,
                           "PSS/E IEEEST power system stabilizer",
                           "pss_e-verified",
                           ieeest_graph),
    {.name = "pss1a",
     .array = "pss1a_array",
     .role = ModelRole::pss,
     .description = "IEEE 421.5 PSS1A single-input stabilizer",
     .contract_records = [](const DynamicSystem& d) -> std::size_t
     { return d.pss1a_array.size(); }},
    GTOPT_STAB_GRAPH_MODEL(
        pss2a,
        ModelRole::pss,
        "IEEE 421.5 PSS2A dual-input stabilizer (PSS2B options)",
        "pss_e-verified",
        pss2a_graph),
    GTOPT_STAB_GRAPH_MODEL(reeca,
                           ModelRole::converter_control,
                           "WECC REEC_A electrical control of a REGC_A "
                           "converter (PSS/E REECA1)",
                           "openipsl-unverified",
                           reeca_graph),
    GTOPT_STAB_GRAPH_MODEL(reecb,
                           ModelRole::converter_control,
                           "WECC REEC_B electrical control of a REGC_A "
                           "converter (PSS/E REECB1)",
                           "openipsl-unverified",
                           reecb_graph),
    // after the REECs: its consumers initialise first
    GTOPT_STAB_GRAPH_MODEL(repca,
                           ModelRole::plant_control,
                           "WECC REPC_A plant controller of REEC_A / REEC_B "
                           "units (PSS/E REPCA1)",
                           "openipsl-unverified",
                           repca_graph),
    {.name = "zip_load",
     .array = "zip_load_array",
     .role = ModelRole::load,
     .description = "ZIP load shares of the demand's P and Q"},
    {.name = "exp_load",
     .array = "exp_load_array",
     .role = ModelRole::load,
     .description = "exponential, frequency-dependent load of a demand",
     .validation = "andes"},
    {.name = "cim5",
     .array = "cim5_array",
     .role = ModelRole::load,
     .description = "PSS/E CIM5 induction motor taking a demand's P",
     .validation = "andes"},
}};
// NOLINTEND(cppcoreguidelines-macro-usage)
#undef GTOPT_STAB_GRAPH_MODEL

}  // namespace

std::span<const ModelKind> model_registry() noexcept
{
  return k_registry;
}

const ModelKind* find_model_kind(std::string_view name) noexcept
{
  for (const auto& k : k_registry) {
    if (k.name == name) {
      return &k;
    }
  }
  return nullptr;
}

std::vector<const ModelKind*> contract_only_models()
{
  std::vector<const ModelKind*> out;
  for (const auto& k : k_registry) {
    if (k.contract_records != nullptr) {
      out.push_back(&k);
    }
  }
  return out;
}

std::vector<std::string> contract_only_errors(const DynamicSystem& dyn)
{
  std::vector<std::string> out;
  for (const auto* k : contract_only_models()) {
    if (const auto n = k->contract_records(dyn); n > 0) {
      out.push_back(std::format(
          "model {} is not implemented (schema contract only, no DAE): "
          "{} record(s) in {}",
          cg_upper(k->name),
          n,
          k->array));
    }
  }
  return out;
}

std::expected<void, std::string> build_controllers(const DynamicSystem& dyn,
                                                   ControllerBuild& cb)
{
  for (const auto& k : k_registry) {
    if (k.build != nullptr) {
      if (auto r = k.build(dyn, cb); !r) {
        return r;
      }
    }
  }
  return {};
}

std::expected<void, std::string> link_controllers(ControllerBuild& cb)
{
  // slot signals: an output with sink "slot.<role>.<sig>" of a device
  // feeds the input with source "slot.<producer role>.<sig>" of every
  // device of that role on the same generator, or of the records the
  // producer names (GraphDecl::fanout: a plant controller's units).  An
  // init_fallback input (REEC Pref / Qext) takes one producer, which then
  // initialises to the value it solves.
  std::vector<std::pair<std::pair<const BlockDiagramDae*, std::string_view>,
                        const BlockDiagramDae*>>
      driver;
  for (const auto& prod : cb.built) {
    prod.device->set_share_init(prod.share_init);
    for (const Uid t : prod.targets) {
      const bool found = std::ranges::any_of(
          cb.built, [&](const BuiltController& c) { return c.uid == t; });
      if (!found) {
        return std::unexpected(
            std::format("{} '{}': no controller with uid {} to drive",
                        cg_upper(prod.device->graph().model),
                        prod.device->name(),
                        t));
      }
    }
  }
  for (const auto& prod : cb.built) {
    const auto& g = prod.device->graph();
    for (const auto& out : g.outputs) {
      if (!out.endpoint.starts_with("slot.")) {
        continue;
      }
      const auto rest = out.endpoint.substr(5);
      const auto dot = rest.find('.');
      const auto role = rest.substr(0, dot);
      const auto sig = rest.substr(dot + 1);
      const std::string want =
          std::format("slot.{}.{}", to_string(prod.role), sig);
      const MaybeVar mvar = prod.device->output_var(out.id);
      if (!mvar) {
        return std::unexpected(std::format("{} '{}': output '{}' has no state",
                                           cg_upper(g.model),
                                           prod.device->name(),
                                           out.id));
      }
      const VarIdx var = mvar.value();
      bool linked = false;
      for (const auto& cons : cb.built) {
        const bool chosen = prod.targets.empty()
            ? cons.generator == prod.generator
            : std::ranges::find(prod.targets, cons.uid) != prod.targets.end();
        if (!chosen || to_string(cons.role) != role) {
          continue;
        }
        for (const auto& in : cons.device->graph().inputs) {
          if (in.endpoint != want) {
            continue;
          }
          if (in.init_fallback) {
            const auto key = std::pair {
                static_cast<const BlockDiagramDae*>(cons.device), in.id};
            const auto it = std::ranges::find(
                driver, key, [](const auto& d) { return d.first; });
            if (it != driver.end()) {
              return std::unexpected(std::format(
                  "{} '{}': input '{}' is driven by both {} '{}' and {} '{}'",
                  cg_upper(cons.device->graph().model),
                  cons.device->name(),
                  in.id,
                  cg_upper(it->second->graph().model),
                  it->second->name(),
                  cg_upper(g.model),
                  prod.device->name()));
            }
            driver.emplace_back(key, prod.device);
            prod.device->add_consumer(out.id, *cons.device, in.id);
          }
          linked = cons.device->connect_input(in.id, var) || linked;
        }
      }
      if (!linked) {
        return std::unexpected(std::format("{} '{}': its generator has no {}",
                                           cg_upper(g.model),
                                           prod.device->name(),
                                           role));
      }
    }
  }
  return {};
}

}  // namespace gtopt::stab
