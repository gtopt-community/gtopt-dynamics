// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      runtime_graph_check.hpp
 * @brief     visit_runtime_graph_problems: the runtime mirror of
 *            visit_graph_problems (block_graph.hpp)
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A models.json declaration is checked at load with the same rules the
 * shipped tables get from `static_assert(graph_ok(...))`.  This is a
 * deliberate port, section by section, of `visit_graph_problems`: it
 * reports the SAME messages, and it reuses the non-template helpers of
 * block_graph.hpp (kernel_info, port_index, split_port, the endpoint
 * tables).  What it cannot check is deferred, not dropped: whether a CON
 * name exists is per record, so it is verified at compile time against
 * the ParamResolver (compile_runtime_graph, model_loader.hpp).
 *
 * When a rule of visit_graph_problems changes, change it here in the
 * same commit (the two are one contract, compile-time and runtime).
 */

#pragma once

#include <array>
#include <cstddef>
#include <string_view>

#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/runtime_graph.hpp>

namespace gtopt::stab
{

/// Visit every problem of a runtime declaration: `report(what, where)`.
/// Same rules and messages as `visit_graph_problems` (block_graph.hpp).
template<class F>
constexpr void visit_runtime_graph_problems(const RuntimeGraph& g, F&& report)
{
  using namespace graph_detail;
  constexpr std::size_t k_max_blocks = k_graph_max_blocks;
  constexpr std::size_t k_max_ports = 8;
  constexpr std::size_t k_max_signals = k_model_max_signals;
  const auto arity_of = [](const RuntimeBlock& b)
  {
    const int a = kernel_info(b.kernel).arity;
    return a > 0 ? a : static_cast<int>(b.signs.size());
  };
  const auto output_unknown = [](const RuntimeBlock& b)
  {
    const auto info = kernel_info(b.kernel);
    return !info.feedthrough || (b.kernel == Kernel::sum && !b.state.empty());
  };
  const auto signal_at = [&g](bool input, std::string_view id) -> int
  {
    const auto& signals = input ? g.inputs : g.outputs;
    for (std::size_t i = 0; i < signals.size(); ++i) {
      if (signals[i].id == id) {
        return static_cast<int>(i);
      }
    }
    return -1;
  };
  const auto block_at = [&g](std::string_view id) -> int
  {
    for (std::size_t b = 0; b < g.blocks.size(); ++b) {
      if (g.blocks[b].id == id) {
        return static_cast<int>(b);
      }
    }
    return -1;
  };
  if (g.blocks.size() > k_max_blocks) {
    report("too many blocks (96 max)", g.model);
    return;
  }
  // ids
  for (std::size_t b = 0; b < g.blocks.size(); ++b) {
    const auto& bd = g.blocks[b];
    if (bd.id.empty() || bd.id.find('.') != std::string::npos) {
      report("block id empty or with '.'", bd.id);
    }
    for (std::size_t c = 0; c < b; ++c) {
      if (g.blocks[c].id == bd.id) {
        report("duplicate block id", bd.id);
      }
    }
    if (signal_at(true, bd.id) >= 0 || signal_at(false, bd.id) >= 0) {
      report("block id equals a signal id", bd.id);
    }
    const auto info = kernel_info(bd.kernel);
    if (static_cast<std::size_t>(arity_of(bd)) > k_max_ports
        || arity_of(bd) < 1)
    {
      report("bad arity (sum needs signs)", bd.id);
    }
    for (const char s : bd.signs) {
      if (s != '+' && s != '-') {
        report("sum signs must be '+' or '-'", bd.id);
      }
    }
    if (bd.kernel != Kernel::sum && !bd.signs.empty()) {
      report("signs on a block that is not a sum", bd.id);
    }
    if (info.state && !info.state_optional && bd.state.empty()) {
      report("block needs a state name", bd.id);
    }
    if (!info.state && !bd.state.empty()) {
      report("block cannot carry a state", bd.id);
    }
    for (std::size_t c = 0; c < b; ++c) {
      if (!bd.state.empty() && g.blocks[c].state == bd.state) {
        report("duplicate state name", bd.state);
      }
    }
    if (bd.limit != LimitKind::none && bd.limit != info.limit) {
      report("limit kind not supported by this kernel", bd.id);
    }
    if (info.limit == LimitKind::output && bd.limit != LimitKind::output) {
      report("limiter needs output limits", bd.id);
    }
    if (bd.limit != LimitKind::none && (!bd.lim_min || !bd.lim_max)) {
      report("limit min/max must be given", bd.id);
    }
    if (!bd.init_from.empty() && block_at(bd.init_from) < 0) {
      report("init_from names no block", bd.id);
    }
    if (bd.init_state || !bd.init_from.empty()) {
      if (bd.kernel != Kernel::integrator && bd.kernel != Kernel::pi
          && bd.kernel != Kernel::pi_vl && bd.kernel != Kernel::rate_integrator
          && bd.kernel != Kernel::freeze_integrator)
      {
        report(
            "init_state only on integrator / pi / pi_vl / rate_integrator / "
            "freeze_integrator",
            bd.id);
      }
    }
    for (const auto& [name, binding] : bd.params) {
      if (kernel_param_index(bd.kernel, name) < 0) {
        report("unknown kernel parameter", name);
      }
      (void)binding;  // a CON name is resolved per record at compile
    }
  }
  for (std::size_t i = 0; i < g.inputs.size(); ++i) {
    const auto& in = g.inputs[i];
    if (signal_at(true, in.id) != static_cast<int>(i)
        || signal_at(false, in.id) >= 0)
    {
      report("duplicate signal id", in.id);
    }
    bool uses_f = in.endpoint == "bus.f" || in.endpoint == "bus.df";
    if (in.endpoint == "select") {
      if (in.select.empty()) {
        report("select needs an integer field of the model", in.id);
      }
      bool any = false;
      for (const auto& c : in.choices) {
        if (c == "select" || (!c.empty() && !is_source_endpoint(c))) {
          report("select choice is not a source endpoint", in.id);
        } else if (const auto sc = device_scope(c);
                   !sc.empty() && sc != g.target)
        {
          report("select choice of another device than the graph target",
                 in.id);
        }
        any = any || !c.empty();
        uses_f = uses_f || c == "bus.f" || c == "bus.df";
      }
      if (!any) {
        report("select without choices", in.id);
      }
    } else if (!is_source_endpoint(in.endpoint)) {
      report("unknown source endpoint", in.id);
    } else if (const auto sc = device_scope(in.endpoint);
               !sc.empty() && sc != g.target)
    {
      report("source endpoint of another device than the graph target", in.id);
    } else if (!in.select.empty() || !in.choices.empty()) {
      report("select / choices on an input that is not a select", in.id);
    }
    bool branch_ep = in.endpoint.starts_with("branch.");
    for (const auto& c : in.choices) {
      branch_ep = branch_ep || c.starts_with("branch.");
    }
    if (branch_ep != !in.branch.empty()) {
      report("branch.* needs a branch field (and only branch.* has one)",
             in.id);
    }
    if (!in.bus.empty()) {
      bool bus_ep = in.endpoint.starts_with("bus.") || branch_ep;
      for (const auto& c : in.choices) {
        bus_ep = bus_ep || c.starts_with("bus.");
      }
      if (!bus_ep) {
        report("bus on an input that does not read a bus.* endpoint", in.id);
      }
    }
    if (in.init_fallback && !in.endpoint.starts_with("slot.")) {
      report("init_fallback on an input that is not a slot", in.id);
    }
    const bool is_const = in.endpoint == "const"
        || (in.optional && in.endpoint.starts_with("slot."));
    if (!is_const && uses_f != in.has_param) {
      report(
          "bus.f / bus.df need param = the filter time constant (field "
          "or number); const and an optional slot take an optional "
          "param = its value (the slot's while it is empty)",
          in.id);
    }
  }
  for (std::size_t i = 0; i < g.outputs.size(); ++i) {
    if (signal_at(false, g.outputs[i].id) != static_cast<int>(i)) {
      report("duplicate signal id", g.outputs[i].id);
    }
    if (!is_sink_endpoint(g.outputs[i].endpoint)) {
      report("unknown sink endpoint", g.outputs[i].id);
    } else if (const auto sc = device_scope(g.outputs[i].endpoint);
               !sc.empty() && sc != g.target)
    {
      report("sink endpoint of another device than the graph target",
             g.outputs[i].id);
    }
  }
  // edges: every endpoint resolves; every port / output wired once
  std::array<std::array<int, k_max_ports>, k_max_blocks> wired {};
  std::array<int, k_max_blocks> out_wired {};
  std::array<bool, k_max_blocks * k_max_blocks> feeds {};  // b -> c
  std::array<int, k_max_signals> input_used {};
  std::array<int, k_max_signals> output_wired {};
  for (const auto& e : g.edges) {
    int from_block = -1;
    if (const int s = signal_at(true, e.from); s >= 0) {
      if (static_cast<std::size_t>(s) < input_used.size()) {
        ++input_used[static_cast<std::size_t>(s)];
      }
    } else {
      const auto p = split_port(e.from);
      from_block = block_at(p.block);
      if (from_block < 0 || p.port != "out") {
        report("edge source is neither an input nor <block>.out", e.from);
        continue;
      }
      ++out_wired[static_cast<std::size_t>(from_block)];
    }
    if (const int o = signal_at(false, e.to); o >= 0) {
      if (from_block < 0) {
        report("an input wired straight to an output", e.to);
      } else if (!device_scope(g.outputs[static_cast<std::size_t>(o)].endpoint)
                      .empty()
                 && !output_unknown(
                     g.blocks[static_cast<std::size_t>(from_block)]))
      {
        report(
            "a device-bound output must come from a block whose output "
            "is an unknown (a state, or a sum with a state)",
            e.to);
      }
      if (static_cast<std::size_t>(o) < output_wired.size()) {
        ++output_wired[static_cast<std::size_t>(o)];
      }
      continue;
    }
    const auto p = split_port(e.to);
    const int to_block = block_at(p.block);
    const int k = port_index(p.port);
    if (to_block < 0 || k < 0
        || k >= arity_of(g.blocks[static_cast<std::size_t>(to_block)]))
    {
      report("edge target is neither an output nor <block>.in<k>", e.to);
      continue;
    }
    ++wired[static_cast<std::size_t>(to_block)][static_cast<std::size_t>(k)];
    if (from_block >= 0) {
      feeds[(static_cast<std::size_t>(from_block) * k_max_blocks)
            + static_cast<std::size_t>(to_block)] = true;
    }
  }
  for (std::size_t b = 0; b < g.blocks.size(); ++b) {
    for (int k = 0; k < arity_of(g.blocks[b]); ++k) {
      if (wired[b][static_cast<std::size_t>(k)] != 1) {
        report("input port not wired exactly once", g.blocks[b].id);
      }
    }
    // a block read only as the initial value of a state (init_from) is
    // used too (the compile-time twin, block_graph.hpp, agrees)
    if (out_wired[b] == 0
        && std::ranges::none_of(g.blocks,
                                [&](const auto& o)
                                { return o.init_from == g.blocks[b].id; }))
    {
      report("block output not used", g.blocks[b].id);
    }
  }
  for (std::size_t i = 0; i < g.inputs.size() && i < input_used.size(); ++i) {
    if (input_used[i] == 0) {
      report("input signal not used", g.inputs[i].id);
    }
  }
  for (std::size_t i = 0; i < g.outputs.size() && i < output_wired.size(); ++i)
  {
    if (output_wired[i] != 1) {
      report("output signal not wired exactly once", g.outputs[i].id);
    }
  }
  // algebraic loops: a cycle through feedthrough blocks only (a block
  // whose output is an unknown breaks it)
  const std::size_t n = g.blocks.size();
  std::array<int, k_max_blocks> color {};  // 0 new, 1 on stack, 2 done
  std::array<std::size_t, k_max_blocks> stack {};
  std::array<std::size_t, k_max_blocks> next {};
  for (std::size_t s = 0; s < n; ++s) {
    if (color[s] != 0 || output_unknown(g.blocks[s])) {
      continue;
    }
    std::size_t top = 0;
    stack[0] = s;
    next[0] = 0;
    color[s] = 1;
    while (true) {
      const std::size_t b = stack[top];
      std::size_t& c = next[top];
      bool pushed = false;
      for (; c < n; ++c) {
        if (!feeds[(b * k_max_blocks) + c] || output_unknown(g.blocks[c])) {
          continue;
        }
        if (color[c] == 1) {
          report("algebraic loop (no state on the cycle)", g.blocks[c].id);
          continue;
        }
        if (color[c] == 0) {
          color[c] = 1;
          ++top;
          stack[top] = c;
          next[top] = 0;
          ++c;
          pushed = true;
          break;
        }
      }
      if (pushed) {
        continue;
      }
      color[b] = 2;
      if (top == 0) {
        break;
      }
      --top;
    }
  }
}

/// No problem at all (for the loader's accept/reject step).
[[nodiscard]] inline bool runtime_graph_ok(const RuntimeGraph& g)
{
  int n = 0;
  visit_runtime_graph_problems(
      g, [&n](std::string_view, std::string_view) { ++n; });
  return n == 0;
}

}  // namespace gtopt::stab
