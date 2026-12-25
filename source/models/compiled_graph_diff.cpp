// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      compiled_graph_diff.cpp
 * @brief     compiled_graph_diff: the bit-level parity gate between two
 *            CompiledGraph (block_diagram_dae.hpp)
 * @date      2026-12-14
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <bit>
#include <cstddef>
#include <cstdint>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include <gtopt_stability/models/block_diagram_dae.hpp>

namespace gtopt::stab
{

namespace
{

bool cgd_same_bits(double a, double b) noexcept
{
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

/// Signal param texts: equal, or both numbers of the same value (the
/// runtime form renders a literal with std::format).
bool cgd_same_param_text(std::string_view a, std::string_view b)
{
  if (a == b) {
    return true;
  }
  if (!graph_detail::is_number(a) || !graph_detail::is_number(b)) {
    return false;
  }
  return cgd_same_bits(graph_detail::parse_number(a),
                       graph_detail::parse_number(b));
}

void cgd_signals(std::string_view side,
                 std::span<const SignalDecl> a,
                 std::span<const SignalDecl> b,
                 std::vector<std::string>& out)
{
  if (a.size() != b.size()) {
    out.push_back(
        std::format("{}: {} vs {} signals", side, a.size(), b.size()));
    return;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    const auto& x = a[i];
    const auto& y = b[i];
    const auto field = [&](std::string_view name, bool same)
    {
      if (!same) {
        out.push_back(std::format("{} '{}': {} differs", side, x.id, name));
      }
    };
    field("id", x.id == y.id);
    field("label", x.label == y.label);
    field("unit", x.unit == y.unit);
    field("endpoint", x.endpoint == y.endpoint);
    field("optional", x.optional == y.optional);
    field("param", cgd_same_param_text(x.param, y.param));
    field("select", x.select == y.select);
    bool same_choices = x.choices.size() == y.choices.size();
    for (std::size_t k = 0; same_choices && k < x.choices.size(); ++k) {
      same_choices = x.choices[k] == y.choices[k];
    }
    field("choices", same_choices);
    field("bus", x.bus == y.bus);
    field("branch", x.branch == y.branch);
    field("init_fallback", x.init_fallback == y.init_fallback);
  }
}

template<class T>
void cgd_vector(std::string_view name,
                const std::vector<T>& a,
                const std::vector<T>& b,
                std::vector<std::string>& out)
{
  if (a.size() != b.size()) {
    out.push_back(std::format("{}: size {} vs {}", name, a.size(), b.size()));
    return;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    bool same = false;
    if constexpr (std::is_same_v<T, double>) {
      same = cgd_same_bits(a[i], b[i]);
    } else {
      same = a[i] == b[i];
    }
    if (!same) {
      out.push_back(std::format("{}[{}] differs", name, i));
    }
  }
}

void cgd_block(const CompiledBlock& x,
               const CompiledBlock& y,
               std::vector<std::string>& out)
{
  const auto field = [&](std::string_view name, bool same)
  {
    if (!same) {
      out.push_back(std::format("block '{}': {} differs", x.id, name));
    }
  };
  field("id", x.id == y.id);
  field("kernel", x.kernel == y.kernel);
  for (std::size_t k = 0; k < x.par.size(); ++k) {
    if (!cgd_same_bits(x.par[k], y.par[k])) {
      out.push_back(std::format("block '{}': parameter {} differs ({} vs {})",
                                x.id,
                                k,
                                x.par[k],
                                y.par[k]));
    }
  }
  field("nin", x.nin == y.nin);
  for (std::size_t k = 0; k < x.in.size(); ++k) {
    field(std::format("input {}", k),
          x.in[k].kind == y.in[k].kind && x.in[k].index == y.in[k].index);
  }
  field("signs", x.signs == y.signs);
  field("state", x.state == y.state);
  field("limit kind", x.limit == y.limit);
  field("vmin", cgd_same_bits(x.vmin, y.vmin));
  field("vmax", cgd_same_bits(x.vmax, y.vmax));
  field("x0", cgd_same_bits(x.x0, y.x0));
  field("x0_from", x.x0_from == y.x0_from);
}

}  // namespace

std::vector<std::string> compiled_graph_diff(const CompiledGraph& a,
                                             const CompiledGraph& b)
{
  std::vector<std::string> out;
  if (a.model != b.model) {
    out.push_back(std::format("model: '{}' vs '{}'", a.model, b.model));
  }
  cgd_signals("input", a.inputs, b.inputs, out);
  cgd_signals("output", a.outputs, b.outputs, out);
  cgd_vector("input_endpoint", a.input_endpoint, b.input_endpoint, out);
  cgd_vector("input_param", a.input_param, b.input_param, out);
  cgd_vector("input_bus_uid", a.input_bus_uid, b.input_bus_uid, out);
  cgd_vector("input_bus", a.input_bus, b.input_bus, out);
  cgd_vector("input_branch_uid", a.input_branch_uid, b.input_branch_uid, out);
  cgd_vector("input_branch", a.input_branch, b.input_branch, out);
  cgd_vector(
      "input_branch_from", a.input_branch_from, b.input_branch_from, out);
  if (a.blocks.size() != b.blocks.size()) {
    out.push_back(
        std::format("blocks: {} vs {}", a.blocks.size(), b.blocks.size()));
  } else {
    for (std::size_t k = 0; k < a.blocks.size(); ++k) {
      cgd_block(a.blocks[k], b.blocks[k], out);
    }
  }
  cgd_vector("output_block", a.output_block, b.output_block, out);
  cgd_vector("topo", a.topo, b.topo, out);
  if (static_cast<bool>(a.init_finish) != static_cast<bool>(b.init_finish)) {
    out.emplace_back("init_finish: bound in one graph only");
  }
  return out;
}

}  // namespace gtopt::stab
