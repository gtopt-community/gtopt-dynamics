// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trajectory_output.cpp
 * @brief     Trajectory output: signal selection and file format
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <unordered_map>
#include <utility>

#include <arrow/api.h>
#include <gtopt/file_io.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <parquet/arrow/writer.h>

namespace gtopt::stab
{

std::optional<TrajectoryFormat> parse_trajectory_format(
    std::string_view s) noexcept
{
  if (s == "csv") {
    return TrajectoryFormat::csv;
  }
  if (s == "parquet") {
    return TrajectoryFormat::parquet;
  }
  return std::nullopt;
}

std::expected<SignalSelection, std::string> parse_signal_selection(
    std::string_view s)
{
  if (s == "all") {
    return SignalSelection {};
  }
  if (s == "standard") {
    return SignalSelection {.kind = SignalSelection::Kind::standard};
  }
  SignalSelection sel {.kind = SignalSelection::Kind::list};
  for (const auto part : std::views::split(s, ',')) {
    const std::string_view name(part.begin(), part.end());
    if (name.empty()) {
      return std::unexpected(
          std::format("--out-signals '{}': an empty signal name", s));
    }
    sel.names.emplace_back(name);
  }
  return sel;
}

namespace
{

/// One derived signal: its value at a sample (every unknown).
using SignalFn = std::function<double(std::span<const double>)>;

/// The derived signals of @p sim by name (`<bus>.vm`, `<bus>.va`,
/// `<machine>.pe`, `<machine>.qe`).
std::unordered_map<std::string, SignalFn> derived_signals(const Simulation& sim)
{
  std::unordered_map<std::string, SignalFn> out;
  const auto& vars = sim.problem().vars();
  for (std::size_t b = 0; b < sim.bus_uids().size(); ++b) {
    const auto [vr, vi] = sim.bus_vars(static_cast<int>(b));
    std::string_view name = vars[vr.pos()].name;
    name.remove_suffix(std::string_view {".vr"}.size());
    out.emplace(std::format("{}.vm", name),
                [vr, vi](std::span<const double> z)
                { return std::hypot(at(z, vr), at(z, vi)); });
    out.emplace(std::format("{}.va", name),
                [vr, vi](std::span<const double> z)
                {
                  return std::atan2(at(z, vi), at(z, vr)) * 180.0
                      / std::numbers::pi;
                });
  }
  for (const auto& d : sim.problem().devices()) {
    const auto* m = dynamic_cast<const MachineDae*>(d.get());
    if (m == nullptr) {
      continue;
    }
    for (const std::string_view sig : {"pe", "qe"}) {
      const int id = m->find_signal(sig);
      out.emplace(
          std::format("{}.{}", m->name(), sig),
          [m, id](std::span<const double> z)
          {
            const auto v = m->signal_value(id, z, /*initializing=*/false);
            return v ? v->value : std::numeric_limits<double>::quiet_NaN();
          });
    }
  }
  return out;
}

}  // namespace

std::vector<std::string> standard_signals(const Simulation& sim)
{
  std::vector<std::string> out;
  const auto& vars = sim.problem().vars();
  for (std::size_t b = 0; b < sim.bus_uids().size(); ++b) {
    std::string_view name =
        vars[sim.bus_vars(static_cast<int>(b)).first.pos()].name;
    name.remove_suffix(std::string_view {".vr"}.size());
    out.push_back(std::format("{}.vm", name));
    out.push_back(std::format("{}.va", name));
  }
  for (const auto& d : sim.problem().devices()) {
    if (const auto* m = dynamic_cast<const MachineDae*>(d.get())) {
      for (const std::string_view sig : {"delta", "dw", "pe", "qe"}) {
        out.push_back(std::format("{}.{}", m->name(), sig));
      }
    }
  }
  // controller outputs: a graph's output unknowns; a native controller's
  // efd / pm / vs unknown
  const auto has_var = [&](const std::string& n)
  { return sim.var_index(n) >= 0; };
  for (const auto& [gen, d] : sim.controllers()) {
    if (const auto* g = dynamic_cast<const BlockDiagramDae*>(d)) {
      for (const auto& o : g->graph().outputs) {
        if (const auto v = g->output_var(o.id); v.has_value()) {
          out.push_back(vars[v.value().pos()].name);
        }
      }
      continue;
    }
    for (const std::string_view sig : {"efd", "pm", "vs"}) {
      if (auto n = std::format("{}.{}", d->name(), sig); has_var(n)) {
        out.push_back(std::move(n));
      }
    }
  }
  return out;
}

std::expected<Trajectory, std::string> select_signals(
    const Simulation& sim,
    const Trajectory& traj,
    std::span<const std::string> names)
{
  std::unordered_map<std::string_view, std::size_t> col;
  col.reserve(traj.names.size());
  for (std::size_t i = 0; i < traj.names.size(); ++i) {
    col.emplace(traj.names[i], i);
  }
  std::unordered_map<std::string, SignalFn> derived;
  std::vector<std::size_t> copy(names.size(), 0);
  std::vector<const SignalFn*> fn(names.size(), nullptr);
  for (std::size_t j = 0; j < names.size(); ++j) {
    if (const auto it = col.find(names[j]); it != col.end()) {
      copy[j] = it->second;
      continue;
    }
    if (derived.empty()) {
      derived = derived_signals(sim);
    }
    const auto it = derived.find(names[j]);
    if (it == derived.end()) {
      return std::unexpected(std::format("no signal '{}'", names[j]));
    }
    fn[j] = &it->second;
  }
  Trajectory out;
  out.names.assign(names.begin(), names.end());
  out.t = traj.t;
  out.z.reserve(traj.z.size());
  for (const auto& z : traj.z) {
    auto& row = out.z.emplace_back(names.size());
    for (std::size_t j = 0; j < names.size(); ++j) {
      row[j] = fn[j] != nullptr ? (*fn[j])(z) : z[copy[j]];
    }
  }
  return out;
}

namespace
{

std::expected<void, std::string> write_trajectory_parquet(
    const Trajectory& traj, const std::filesystem::path& path)
{
  const auto column =
      [&](auto value) -> arrow::Result<std::shared_ptr<arrow::Array>>
  {
    arrow::DoubleBuilder b;
    ARROW_RETURN_NOT_OK(b.Reserve(static_cast<std::int64_t>(traj.t.size())));
    for (std::size_t s = 0; s < traj.t.size(); ++s) {
      b.UnsafeAppend(value(s));
    }
    return b.Finish();
  };
  arrow::FieldVector fields;
  arrow::ArrayVector arrays;
  fields.reserve(traj.names.size() + 1);
  arrays.reserve(traj.names.size() + 1);
  fields.push_back(arrow::field("t", arrow::float64(), false));
  auto t = column([&](std::size_t s) { return traj.t[s]; });
  if (!t.ok()) {
    return std::unexpected(t.status().ToString());
  }
  arrays.push_back(*std::move(t));
  for (std::size_t k = 0; k < traj.names.size(); ++k) {
    fields.push_back(arrow::field(traj.names[k], arrow::float64(), false));
    auto a = column([&](std::size_t s) { return traj.z[s][k]; });
    if (!a.ok()) {
      return std::unexpected(a.status().ToString());
    }
    arrays.push_back(*std::move(a));
  }
  const auto table =
      arrow::Table::Make(arrow::schema(std::move(fields)), arrays);
  // zstd, no dictionaries (real-valued samples never repeat enough)
  parquet::WriterProperties::Builder props;
  props.compression(parquet::Compression::ZSTD);
  props.disable_dictionary();
  if (auto w = fio::write_parquet_atomic(
          path, *table, props.build(), nullptr, fio::FileClass::bulk);
      !w)
  {
    return std::unexpected(w.error().message());
  }
  return {};
}

}  // namespace

std::expected<void, std::string> write_trajectory(
    const Trajectory& traj,
    const std::filesystem::path& path,
    TrajectoryFormat format)
{
  if (format == TrajectoryFormat::parquet) {
    return write_trajectory_parquet(traj, path);
  }
  return traj.write_csv(path);
}

}  // namespace gtopt::stab
