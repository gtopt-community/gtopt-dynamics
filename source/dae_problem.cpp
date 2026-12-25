// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dae_problem.cpp
 * @brief     Pattern, ordering and assembly of the residual DAE
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtlu/sparse_lu.hpp>
#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

namespace
{

/// The env-switch of the entry-sequence check (GTOPT_JAC_SEQUENCE_CHECK).
[[nodiscard]] bool jacobian_sequence_check() noexcept
{
  static const bool on = []
  {
    const char* const v = std::getenv("GTOPT_JAC_SEQUENCE_CHECK");
    return v != nullptr && *v == '1';
  }();
  return on;
}

}  // namespace

/// Bounds guard of the split scatter (a model bug or a slot-table bug
/// would write out of the S/K arrays; fail loudly, name everything).
void JacobianSink::guard_slot(Index slot,
                              std::size_t size,
                              const char* array,
                              std::size_t k,
                              const char* what) const
{
  if (std::cmp_less(slot, 0) || std::cmp_greater_equal(slot, size)) {
    throw std::logic_error(std::format(
        "DaeProblem::assemble: {} of device '{}' entry {} scatters {} "
        "into {} of size {} (out of range)",
        what,
        m_device_,
        k,
        slot,
        array,
        size));
  }
}

/// Value-mode guard of the sequence check: entry k must be the recorded
/// (row, col) of the same index (the count check of `assemble_impl` only
/// sees the totals; a device that emits another sequence with the same
/// count would scatter into the wrong slots).  Throws naming the device.
void JacobianSink::check_sequence(std::size_t k,
                                  Index row,
                                  Index col,
                                  const char* what) const
{
  if (m_check_.empty() || k >= m_check_.size()) {
    return;
  }
  const auto& e = m_check_[k];
  if (e.row != row || e.col != col) {
    throw std::logic_error(std::format(
        "DaeProblem::assemble: {} '{}' entry {} is ({}, {}), recorded "
        "({}, {}) at finalize (a device's jacobian() must emit the same "
        "(row, col) sequence on every call; set "
        "GTOPT_JAC_SEQUENCE_CHECK=1 to catch it at the first mismatch)",
        what,
        m_device_,
        k,
        row,
        col,
        e.row,
        e.col));
  }
}

void JacobianSink::add_unsymmetric_traced(EqIdx row, VarIdx col, double value)
{
  if (m_record_) {
    m_entries_.push_back({.row = row.value_of(), .col = col.value_of()});
    m_kinds_.push_back(k_unsymmetric);
    ++m_k_;
    return;
  }
  const auto k = m_k_++;
  if (k < m_slot_.size()) {
    check_sequence(k, row.value_of(), col.value_of(), "add_unsymmetric");
  }
  if (k >= m_slot_.size()) {
    return;  // more entries than recorded: `DaeProblem::assemble` throws
  }
  if (!m_skip_row_.empty() && m_skip_row_[row.pos()] != 0) {
    return;
  }
  m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
  if (m_svalues_.empty()) {
    return;
  }
  // the split: one half to each of S's pair; the unsymmetric half of K's
  const auto k2 = 2 * static_cast<std::size_t>(k);
  const double half = 0.5 * value;
  const Index ss = m_sslot_[k2];
  const Index st = m_sslot_[k2 + 1];
  guard_slot(ss, m_svalues_.size(), "S", k, "add_unsymmetric");
  guard_slot(st, m_svalues_.size(), "S", k, "add_unsymmetric");
  m_svalues_[static_cast<std::size_t>(ss)] += half;
  m_svalues_[static_cast<std::size_t>(st)] += half;
  if (row.value_of() == col.value_of()) {
    return;  // K's diagonal is 0
  }
  const Index ks = m_kslot_[k2];
  const Index kt = m_kslot_[k2 + 1];
  guard_slot(ks, m_kvalues_.size(), "K", k, "add_unsymmetric");
  guard_slot(kt, m_kvalues_.size(), "K", k, "add_unsymmetric");
  m_kvalues_[static_cast<std::size_t>(ks)] += half;
  m_kvalues_[static_cast<std::size_t>(kt)] -= half;
}

void JacobianSink::add_symmetric_traced(EqIdx row, VarIdx col, double value)
{
  const auto r = row.value_of();
  const auto c = col.value_of();
  if (m_record_) {
    m_entries_.push_back({.row = r, .col = c});
    m_kinds_.push_back(k_symmetric);
    ++m_k_;
    if (r != c) {
      m_entries_.push_back({.row = c, .col = r});
      m_kinds_.push_back(k_symmetric_mirror);
      ++m_k_;
    }
    return;
  }
  const auto k1 = m_k_++;
  const bool diag = (r == c);
  if (!diag) {
    ++m_k_;  // the mirror half of the pair
  }
  if (k1 < m_slot_.size()) {
    check_sequence(k1, r, c, "add_symmetric");
    if (!diag) {
      check_sequence(k1 + 1, c, r, "add_symmetric mirror");
    }
  }
  const bool row_ok = m_skip_row_.empty() || m_skip_row_[row.pos()] == 0;
  const bool mirror_ok =
      diag || m_skip_row_.empty() || m_skip_row_[col.pos()] == 0;
  if (!diag && row_ok != mirror_ok) {
    // one-sided masking (a frozen / override row): the surviving half is
    // an unpaired entry; the assembled K cannot see its skew pair
    m_skew_dirty_ = true;
  }
  if (row_ok && k1 < m_slot_.size()) {
    m_values_[static_cast<std::size_t>(m_slot_[k1])] += value;
  }
  if (!diag && mirror_ok && k1 + 1 < m_slot_.size()) {
    // the mirror half: (col, row), gated by ITS row (col)
    m_values_[static_cast<std::size_t>(m_slot_[k1 + 1])] += value;
  }
  if (!m_svalues_.empty() && (row_ok || mirror_ok)) {
    // S's pair: each unmasked half of the pair contributes one half;
    // both unmasked, the halves add to the full value at each side
    const auto k2 = 2 * static_cast<std::size_t>(k1);
    const double half = 0.5 * value;
    const double s_side = (row_ok && mirror_ok) ? value : half;
    const Index ss = m_sslot_[k2];
    guard_slot(ss, m_svalues_.size(), "S", k1, "add_symmetric");
    m_svalues_[static_cast<std::size_t>(ss)] += s_side;
    if (!diag) {
      // the diagonal's two slots alias one element (a single +value)
      const Index st = m_sslot_[k2 + 1];
      guard_slot(st, m_svalues_.size(), "S", k1, "add_symmetric");
      m_svalues_[static_cast<std::size_t>(st)] += s_side;
    }
  }
}

void JacobianSink::add_override(EqIdx row, VarIdx col, double value)
{
  if (m_record_) {
    m_entries_.push_back({.row = row.value_of(), .col = col.value_of()});
    m_kinds_.push_back(k_override);
    ++m_k_;
    return;
  }
  const auto k = m_k_++;
  if (k < m_slot_.size()) {
    check_sequence(k, row.value_of(), col.value_of(), "add_override");
  }
  if (k >= m_slot_.size()) {
    return;  // more entries than recorded: `DaeProblem::assemble` throws
  }
  m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
  if (m_svalues_.empty()) {
    return;
  }
  // diagonal identity rows: S's diagonal is J's (K's diagonal is 0)
  m_svalues_[static_cast<std::size_t>(
      m_sslot_[2 * static_cast<std::size_t>(k)])] += value;
}

VarIdx DaeProblem::add_var(std::string name, VarKind kind, double mass)
{
  const VarIdx i {size()};
  m_vars_.push_back({
      .name = std::move(name),
      .kind = kind,
  });
  m_mass_.push_back(kind == VarKind::differential ? mass : 0.0);
  m_override_row_.push_back(0);
  return i;
}

void DaeProblem::declare_pivot_pair(VarIdx a, VarIdx b)
{
  if (a.pos() >= m_vars_.size() || b.pos() >= m_vars_.size() || a == b) {
    throw std::invalid_argument(
        std::format("declare_pivot_pair: unknowns {} and {} of {}",
                    a.value_of(),
                    b.value_of(),
                    m_vars_.size()));
  }
  m_pivot_pairs_.emplace_back(a, b);
}

std::string_view var_scaling_name(VarScaling s) noexcept
{
  switch (s) {
    case VarScaling::none:
      return "none";
    case VarScaling::nominal:
      return "nominal";
  }
  return "";
}

std::optional<VarScaling> parse_var_scaling(std::string_view name) noexcept
{
  for (const auto s : {VarScaling::none, VarScaling::nominal}) {
    if (var_scaling_name(s) == name) {
      return s;
    }
  }
  return std::nullopt;
}

double scale_pow2(double s) noexcept
{
  if (!(s > 0.0) || !std::isfinite(s)) {
    return 1.0;
  }
  // s = m·2^e, m in [0.5, 1): 2^(e−1) <= s, the power of two at or
  // below s (a scale is never looser than its own estimate)
  int e = 0;
  (void)std::frexp(s, &e);
  const double p = std::ldexp(1.0, e - 1);
  return std::clamp(p, k_scale_min, k_scale_max);
}

void DaeProblem::set_var_scale(VarIdx v, double s)
{
  auto& info = m_vars_[v.pos()];
  info.scale = scale_pow2(s);
  info.declared_scale = info.scale;
}

void DaeProblem::raise_var_scales(std::span<const double> z0)
{
  for (std::size_t i = 0; i < m_vars_.size() && i < z0.size(); ++i) {
    const double a = std::abs(z0[i]);
    if (!std::isfinite(a)) {
      continue;
    }
    auto& info = m_vars_[i];
    info.declared_scale = scale_pow2(std::max(info.declared_scale, a));
    info.scale = info.declared_scale;
  }
}

void DaeProblem::var_scales_lu(std::span<double> out) const
{
  for (std::size_t i = 0; i < m_vars_.size() && i < m_lu_of_var_.size(); ++i) {
    out[static_cast<std::size_t>(m_lu_of_var_[i])] = m_vars_[i].scale;
  }
}

std::expected<void, std::string> DaeProblem::apply_var_scale_overrides(
    std::span<const VarScaleOverride> overrides)
{
  // the unknowns each override sets, checked before any is applied
  std::vector<std::vector<std::size_t>> hits(overrides.size());
  for (std::size_t k = 0; k < overrides.size(); ++k) {
    const auto& o = overrides[k];
    if (!(o.scale > 0.0) || !std::isfinite(o.scale)) {
      return std::unexpected(std::format(
          "--var-scale {}={}: the scale must be positive and finite",
          o.key,
          o.scale));
    }
    // by name: every unknown, the network's ("<bus>.vr") included, not
    // only the devices'
    for (std::size_t i = 0; i < m_vars_.size(); ++i) {
      if (m_vars_[i].name == o.key) {
        hits[k].push_back(i);
      }
    }
    for (std::size_t d = 0; d < m_devices_.size(); ++d) {
      const auto& dev = *m_devices_[d];
      const auto [first, last] = m_device_vars_[d];
      for (auto i = first.pos(); i < last.pos(); ++i) {
        const auto& name = m_vars_[i].name;
        if (name == o.key) {
          continue;  // already taken by name
        }
        // "<model>.<state>": the unknown "<device>.<state>" of a device
        // of that model
        const std::string_view dn = dev.name();
        if (name.size() > dn.size() + 1 && name.starts_with(dn)
            && name[dn.size()] == '.')
        {
          const std::string_view state =
              std::string_view {name}.substr(dn.size() + 1);
          const std::string_view model = dev.model();
          if (o.key.size() == model.size() + 1 + state.size()
              && o.key.starts_with(model) && o.key[model.size()] == '.'
              && std::string_view {o.key}.substr(model.size() + 1) == state)
          {
            hits[k].push_back(i);
          }
        }
      }
    }
    if (hits[k].empty()) {
      return std::unexpected(std::format(
          "--var-scale {}: no unknown named so and no '<model>.<state>' of "
          "a device matches it",
          o.key));
    }
  }
  for (auto& v : m_vars_) {
    v.scale = v.declared_scale;
  }
  for (std::size_t k = 0; k < overrides.size(); ++k) {
    for (const auto i : hits[k]) {
      m_vars_[i].scale = scale_pow2(overrides[k].scale);
    }
  }
  return {};
}

DaeDevice& DaeProblem::add_device(std::unique_ptr<DaeDevice> device)
{
  const VarIdx first {size()};
  device->declare(*this);
  m_device_vars_.emplace_back(first, VarIdx {size()});
  m_devices_.push_back(std::move(device));
  return *m_devices_.back();
}

void DaeProblem::set_device_active(DeviceIdx d,
                                   bool on,
                                   std::span<const double> z)
{
  if (m_device_on_.empty()) {
    if (on) {
      return;
    }
    m_device_on_.assign(m_devices_.size(), 1);
  }
  if ((m_device_on_[d.pos()] != 0) == on) {
    return;
  }
  m_device_on_[d.pos()] = on ? 1 : 0;
  ++m_mask_revision_;
  const auto [first, last] = m_device_vars_[d.pos()];
  for (Index i = first.value_of(); i < last.value_of(); ++i) {
    const VarIdx v {i};
    if (on) {
      thaw_var(v);
    } else {
      freeze_var(v, at(z, v));
    }
  }
  m_any_off_ =
      std::ranges::any_of(m_device_on_, [](std::uint8_t a) { return a == 0; });
}

namespace
{

/// `row` in or out of the ascending list `rows`.
void set_listed(std::vector<Index>& rows, Index row, bool on)
{
  const auto it = std::ranges::lower_bound(rows, row);
  const bool listed = it != rows.end() && *it == row;
  if (on && !listed) {
    rows.insert(it, row);
  } else if (!on && listed) {
    rows.erase(it);
  }
}

}  // namespace

void DaeProblem::freeze_var(VarIdx v, double value)
{
  if (m_frozen_row_.empty()) {
    m_frozen_row_.assign(m_vars_.size(), 0);
    m_frozen_value_.assign(m_vars_.size(), 0.0);
  }
  m_frozen_row_[v.pos()] = 1;
  m_frozen_value_[v.pos()] = value;
  set_listed(m_frozen_rows_, v.value_of(), /*on=*/true);
  update_row_masks(v.pos());
}

void DaeProblem::thaw_var(VarIdx v)
{
  if (m_frozen_row_.empty()) {
    return;
  }
  m_frozen_row_[v.pos()] = 0;
  set_listed(m_frozen_rows_, v.value_of(), /*on=*/false);
  update_row_masks(v.pos());
}

void DaeProblem::set_override_row(EqIdx row, bool on)
{
  m_override_row_[row.pos()] = on ? 1 : 0;
  set_listed(m_override_rows_, row.value_of(), on);
  update_row_masks(row.pos());
}

void DaeProblem::update_row_masks(std::size_t i)
{
  ++m_mask_revision_;
  if (m_differential_row_.size() != m_vars_.size()) {
    return;  // before `finalize`, which builds them
  }
  const bool held = m_override_row_[i] != 0
      || (!m_frozen_row_.empty() && m_frozen_row_[i] != 0);
  m_skip_step_[i] = held ? 1 : 0;
  m_skip_reinit_[i] = (held || m_differential_row_[i] != 0) ? 1 : 0;
}

void DaeProblem::update_masks()
{
  for (std::size_t i = 0; i < m_vars_.size(); ++i) {
    update_row_masks(i);
  }
}

std::vector<int> min_degree_order(
    const std::vector<std::vector<int>>& adjacency)
{
  // the symmetric pattern of the graph (with its diagonal), ordered by
  // gtopt-lu's AMD
  const auto n = adjacency.size();
  sparse_lu::RawPatternBuilder pb(static_cast<Index>(n));
  for (std::size_t i = 0; i < n; ++i) {
    const auto ii = static_cast<Index>(i);
    pb.add(ii, ii);
    for (const int j : adjacency[i]) {
      if (std::cmp_not_equal(j, i) && j >= 0 && std::cmp_less(j, n)) {
        pb.add(ii, static_cast<Index>(j));
        pb.add(static_cast<Index>(j), ii);
      }
    }
  }
  IndexVector<Index> slot;
  const auto pattern = pb.finish(slot);
  auto perm = gtlu::amd_order(pattern);
  std::vector<int> order;
  order.reserve(n);
  if (perm) {
    for (const Index v : *perm) {
      order.push_back(static_cast<int>(v));
    }
  } else {
    // a malformed graph cannot come from the builder above; keep the
    // natural order rather than fail the problem set-up
    for (std::size_t i = 0; i < n; ++i) {
      order.push_back(static_cast<int>(i));
    }
  }
  return order;
}

void DaeProblem::run_jacobian(JacobianSink& sink,
                              double t,
                              std::span<const double> z,
                              std::size_t first,
                              std::size_t last) const
{
  for (std::size_t d = first; d < last; ++d) {
    if (!device_active(DeviceIdx {static_cast<Index>(d)})) {
      sink.m_k_ = m_entry_offset_[d + 1];
      continue;
    }
    const auto& dev = *m_devices_[d];
    sink.m_device_ = dev.name().c_str();
    dev.jacobian(t, z, sink);
    if (sink.m_k_ != m_entry_offset_[d + 1]) {
      // another (row, col) sequence than at `finalize`: the scatter map no
      // longer matches (a model bug, never data)
      throw std::logic_error(std::format(
          "DaeProblem::assemble: {} '{}' emitted {} Jacobian entries, {} "
          "were recorded at finalize (a device's jacobian() must emit the "
          "same sequence on every call)",
          dev.model(),
          dev.name(),
          sink.m_k_ - m_entry_offset_[d],
          m_entry_offset_[d + 1] - m_entry_offset_[d]));
    }
  }
  sink.m_device_ = "?";
}

bool DaeProblem::load_constant_part(AssemblyMode mode,
                                    JacobianSink& sink,
                                    double t,
                                    std::span<const double> z) const
{
  const auto revision = m_devices_.empty()
      ? std::nullopt
      : m_devices_.front()->constant_jacobian_revision();
  if (!revision) {
    return false;
  }
  const auto values = sink.m_values_;
  auto& kept = m_constant_[static_cast<std::size_t>(mode)];
  if (!kept.valid || kept.revision != *revision
      || kept.masks != m_mask_revision_)
  {
    kept.valid = false;  // stays so if the device throws
    kept.values.assign(values.size(), 0.0);
    sink.m_values_ = kept.values;
    run_jacobian(sink, t, z, 0, 1);
    sink.m_values_ = values;
    kept.revision = *revision;
    kept.masks = m_mask_revision_;
    kept.valid = true;
  }
  std::ranges::copy(kept.values, values.begin());
  sink.m_k_ = m_entry_offset_[1];
  return true;
}

std::expected<void, std::string> DaeProblem::finalize(
    std::span<const BusVars> bus_vars,
    const std::vector<std::vector<int>>& bus_adjacency)
{
  const auto n = static_cast<std::size_t>(size());
  if (n == 0) {
    return std::unexpected(std::string {"DAE problem without unknowns"});
  }
  m_differential_row_.assign(n, 0);
  m_differential_.clear();
  for (std::size_t i = 0; i < n; ++i) {
    if (m_vars_[i].kind == VarKind::differential) {
      m_differential_row_[i] = 1;
      m_differential_.push_back(static_cast<Index>(i));
    }
  }
  // step: override and frozen rows; reinit: the differential rows too
  // (replaced by the identity)
  m_skip_step_.assign(n, 0);
  m_skip_reinit_.assign(n, 0);
  update_masks();

  // roots
  m_root_offset_.clear();
  m_num_roots_ = 0;
  m_root_device_.clear();
  for (std::size_t d = 0; d < m_devices_.size(); ++d) {
    m_root_offset_.push_back(m_num_roots_);
    m_num_roots_ += m_devices_[d]->num_roots();
    // the owner of every root of d (none for a device without roots)
    m_root_device_.resize(static_cast<std::size_t>(m_num_roots_),
                          static_cast<std::uint32_t>(d));
  }
  m_root_generation_.assign(static_cast<std::size_t>(m_num_roots_), 0);

  // 1. record the device entry sequence
  JacobianSink rec;
  rec.m_record_ = true;
  const std::vector<double> z0(n, 0.0);
  m_entry_offset_.assign(1, 0);
  for (const auto& d : m_devices_) {
    d->jacobian(0.0, z0, rec);
    m_entry_offset_.push_back(rec.m_entries_.size());
  }
  for (const auto& e : rec.m_entries_) {
    if (e.row < 0 || std::cmp_greater_equal(e.row, n) || e.col < 0
        || std::cmp_greater_equal(e.col, n))
    {
      return std::unexpected(std::format(
          "Jacobian entry ({}, {}) outside the {} unknowns", e.row, e.col, n));
    }
  }
  m_num_device_entries_ = rec.m_entries_.size();
  m_recorded_ = rec.m_entries_;
  m_recorded_kinds_ = rec.m_kinds_;

  // 2. LU order: device unknowns first (declaration order), then the
  //    buses in minimum-degree order, Vr before Vi.
  std::vector<std::uint8_t> is_bus(n, 0);
  for (const auto& b : bus_vars) {
    is_bus[b.vr.pos()] = 1;
    is_bus[b.vi.pos()] = 1;
  }
  m_var_of_lu_.clear();
  m_var_of_lu_.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (is_bus[i] == 0) {
      m_var_of_lu_.push_back(static_cast<int>(i));
    }
  }
  m_block_pivot_starts_.clear();
  for (const int b : min_degree_order(bus_adjacency)) {
    const auto& bv = bus_vars[static_cast<std::size_t>(b)];
    // (Vr, Vi) of a bus: a 2x2 pivot pair of the gtopt-lu
    m_block_pivot_starts_.push_back(static_cast<Index>(m_var_of_lu_.size()));
    m_var_of_lu_.push_back(bv.vr.value_of());
    m_var_of_lu_.push_back(bv.vi.value_of());
  }
  if (m_var_of_lu_.size() != n) {
    return std::unexpected(
        std::string {"bus adjacency does not match the bus unknowns"});
  }
  m_lu_of_var_.assign(n, -1);
  for (std::size_t p = 0; p < n; ++p) {
    m_lu_of_var_[static_cast<std::size_t>(m_var_of_lu_[p])] =
        static_cast<int>(p);
  }
  // declared device pairs that are adjacent in the order (a before b);
  // the starts stay increasing and disjoint (a later overlapping pair is
  // dropped)
  for (const auto& [a, b] : m_pivot_pairs_) {
    const int pa = m_lu_of_var_[a.pos()];
    if (m_lu_of_var_[b.pos()] == pa + 1) {
      m_block_pivot_starts_.push_back(static_cast<Index>(pa));
    }
  }
  std::ranges::sort(m_block_pivot_starts_);
  {
    std::vector<Index> kept;
    kept.reserve(m_block_pivot_starts_.size());
    for (const Index k : m_block_pivot_starts_) {
      if (kept.empty() || k >= kept.back() + 2) {
        kept.push_back(k);
      }
    }
    m_block_pivot_starts_ = std::move(kept);
  }

  // 3. CSC pattern + scatter (device entries, then one diagonal per row)
  sparse_lu::RawPatternBuilder pb(static_cast<Index>(n));
  for (const auto& e : rec.m_entries_) {
    pb.add(m_lu_of_var_[static_cast<std::size_t>(e.row)],
           m_lu_of_var_[static_cast<std::size_t>(e.col)]);
  }
  for (std::size_t i = 0; i < n; ++i) {
    const int p = m_lu_of_var_[i];
    pb.add(p, p);
  }
  m_pattern_ = pb.finish(m_slot_);
  if (m_pattern_.col_ptr.empty()) {
    return std::unexpected(std::string {"invalid Jacobian pattern"});
  }
  m_diag_slot_.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    m_diag_slot_[i] = m_slot_[static_cast<Index>(m_num_device_entries_ + i)];
  }

  // 4. the S/K split scatter: the symmetrised closure of the recorded
  //    entries (S) and of the unsymmetric off-diagonal ones (K), one slot
  //    pair (self, mirror) per recorded entry.  The values accumulate by
  //    the per-entry halves of JacobianSink's writers, so
  //    S = 0.5·(J + Jᵀ) and K = 0.5·(J − Jᵀ) come out of the same pass
  //    with S exactly symmetric and K exactly skew (see the header).
  {
    sparse_lu::RawPatternBuilder spb(static_cast<Index>(n));
    sparse_lu::RawPatternBuilder kpb(static_cast<Index>(n));
    for (const auto& e : rec.m_entries_) {
      const Index r = m_lu_of_var_[static_cast<std::size_t>(e.row)];
      const Index c = m_lu_of_var_[static_cast<std::size_t>(e.col)];
      spb.add(r, c);
      spb.add(c, r);
    }
    for (std::size_t i = 0; i < n; ++i) {
      spb.add(m_lu_of_var_[i], m_lu_of_var_[i]);
    }
    // the pair of recorded entry k: self(k) and self(k) + 1
    const auto self = [](std::size_t k) { return static_cast<Index>(2 * k); };
    const Index pairs = self(rec.m_entries_.size());
    m_sslot_.resize(pairs);
    m_kslot_.assign(pairs, static_cast<Index>(-1));
    Index kslot_next = 0;
    std::vector<Index> k_owner;  // by K slot: its place in m_kslot_
    for (std::size_t k = 0; k < rec.m_entries_.size(); ++k) {
      const auto& e = rec.m_entries_[k];
      const Index r = m_lu_of_var_[static_cast<std::size_t>(e.row)];
      const Index c = m_lu_of_var_[static_cast<std::size_t>(e.col)];
      if (rec.m_kinds_[k] == JacobianSink::k_unsymmetric && r != c) {
        kpb.add(r, c);
        kpb.add(c, r);
        for (const Index at : {self(k), self(k) + 1}) {
          k_owner.push_back(at);
          m_kslot_[at] = kslot_next++;
        }
      }
    }
    IndexVector<Index> s_slot;
    m_spattern_ = spb.finish(s_slot);
    if (m_spattern_.col_ptr.empty()) {
      return std::unexpected(std::string {"invalid split S pattern"});
    }
    // one slot per add: the pair of recorded entry k is (2k, 2k+1), the
    // diagonal lands after every pair
    for (std::size_t k = 0; k < rec.m_entries_.size(); ++k) {
      m_sslot_[self(k)] = s_slot[self(k)];
      m_sslot_[self(k) + 1] = s_slot[self(k) + 1];
    }
    m_sdiag_slot_.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
      m_sdiag_slot_[i] = s_slot[pairs + static_cast<Index>(i)];
    }
    if (kslot_next > 0) {
      // the K slots come from the builder: finish_pattern dedups, so a
      // slot is the CSC position of the entry, not its add ordinal
      // (two unsymmetric entries can share one)
      IndexVector<Index> k_slot;
      m_kpattern_ = kpb.finish(k_slot);
      if (m_kpattern_.col_ptr.empty()) {
        return std::unexpected(std::string {"invalid split K pattern"});
      }
      for (Index q = 0; q < kslot_next; ++q) {
        m_kslot_[k_owner[static_cast<std::size_t>(q)]] = k_slot[q];
      }
    }
  }
  for (auto& c : m_constant_) {
    c.valid = false;
    c.values.reserve(static_cast<std::size_t>(m_pattern_.nnz()));
  }
  m_finalized_ = true;
  return {};
}

void DaeProblem::phi_devices(double t,
                             std::span<const double> z,
                             std::span<double> out) const
{
  std::ranges::fill(out, 0.0);
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if (!m_any_off_ || m_device_on_[k] != 0) {
      m_devices_[k]->residual(t, z, out);
    }
  }
}

void DaeProblem::phi(double t,
                     std::span<const double> z,
                     std::span<double> out) const
{
  phi_devices(t, z, out);
  for (const Index i : m_override_rows_) {
    out[static_cast<std::size_t>(i)] = 0.0;
  }
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if (!m_any_off_ || m_device_on_[k] != 0) {
      m_devices_[k]->override_residual(t, z, out);
    }
  }
  for (const Index row : m_frozen_rows_) {
    const auto i = static_cast<std::size_t>(row);
    out[i] = m_differential_row_[i] != 0 ? 0.0 : z[i] - m_frozen_value_[i];
  }
}

void DaeProblem::residual(double t,
                          std::span<const double> z,
                          std::span<const double> zdot,
                          std::span<double> out) const
{
  phi(t, z, out);
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] += m_mass_[i] * zdot[i];
  }
}

void DaeProblem::derivatives(double t,
                             std::span<const double> z,
                             std::span<double> zdot) const
{
  phi(t, z, zdot);
  for (std::size_t i = 0; i < zdot.size(); ++i) {
    zdot[i] = m_mass_[i] > 0.0 ? -zdot[i] / m_mass_[i] : 0.0;
  }
}

void DaeProblem::assemble(AssemblyMode mode,
                          double t,
                          std::span<const double> z,
                          double alpha,
                          std::span<double> values) const
{
  assemble_impl(mode, t, z, alpha, values, {}, {});
}

void DaeProblem::assemble_split(AssemblyMode mode,
                                double t,
                                std::span<const double> z,
                                double alpha,
                                std::span<double> values,
                                std::span<double> s_values,
                                std::span<double> k_values) const
{
  if (s_values.empty() != k_values.empty()) {
    throw std::invalid_argument(
        "DaeProblem::assemble_split: S and K values come together");
  }
  if (!s_values.empty()
      && (s_values.size()
              != static_cast<std::size_t>(m_spattern_.col_ptr[size()])
          || m_kpattern_.col_ptr.empty()
          || k_values.size()
              != static_cast<std::size_t>(m_kpattern_.col_ptr[size()])))
  {
    throw std::invalid_argument(
        "DaeProblem::assemble_split: S/K value sizes do not match the "
        "split patterns");
  }
  assemble_impl(mode, t, z, alpha, values, s_values, k_values);
}

void DaeProblem::assemble_impl(AssemblyMode mode,
                               double t,
                               std::span<const double> z,
                               double alpha,
                               std::span<double> values,
                               std::span<double> s_values,
                               std::span<double> k_values) const
{
  const bool with_s = !s_values.empty();
  const bool traced = jacobian_sequence_check();
  auto& sink = m_sink_;
  sink.m_record_ = false;
  sink.m_direct_ = !with_s && !traced;
  sink.m_slot_ = std::span<const Index> {m_slot_.data(), m_num_device_entries_};
  sink.m_values_ = values;
  sink.m_sslot_ = with_s
      ? std::span<const Index> {m_sslot_.data(),
                                static_cast<std::size_t>(m_sslot_.size())}
      : std::span<const Index> {};
  sink.m_kslot_ = with_s
      ? std::span<const Index> {m_kslot_.data(),
                                static_cast<std::size_t>(m_kslot_.size())}
      : std::span<const Index> {};
  sink.m_svalues_ = s_values;
  sink.m_kvalues_ = k_values;
  // skip mask: override and frozen rows; differential rows too in reinit
  // mode
  sink.m_skip_row_ = mode == AssemblyMode::algebraic_reinit
      ? std::span<const std::uint8_t> {m_skip_reinit_}
      : std::span<const std::uint8_t> {m_skip_step_};
  sink.m_k_ = 0;
  sink.m_skew_dirty_ = false;
  sink.m_check_ = traced
      ? std::span<const sparse_lu::detail::RawEntry> {m_recorded_.data(),
                                                      m_recorded_.size()}
      : std::span<const sparse_lu::detail::RawEntry> {};
  std::size_t first = 0;
  if (sink.m_direct_ && load_constant_part(mode, sink, t, z)) {
    first = 1;
  } else {
    std::ranges::fill(values, 0.0);
  }
  run_jacobian(sink, t, z, first, m_devices_.size());
  sink.m_check_ = {};
  sink.m_skip_row_ = {};

  // the diagonal terms, the same ones in J and in S
  const auto add_diagonal = [&](Index v, double d)
  {
    const auto i = static_cast<std::size_t>(v);
    values[static_cast<std::size_t>(m_diag_slot_[i])] += d;
    if (with_s) {
      s_values[static_cast<std::size_t>(m_sdiag_slot_[i])] += d;
    }
  };
  for (const Index v : m_differential_) {
    add_diagonal(v,
                 mode == AssemblyMode::step
                     ? alpha * m_mass_[static_cast<std::size_t>(v)]
                     : 1.0);
  }
  for (const Index v : m_frozen_rows_) {
    if (m_differential_row_[static_cast<std::size_t>(v)] == 0) {
      add_diagonal(v, 1.0);  // z_i − v_i = 0
    }
  }
  if (with_s) {
    m_skew_dirty_ = sink.m_skew_dirty_;
  }
}

void DaeProblem::jacobian_phi(double t,
                              std::span<const double> z,
                              std::span<double> values) const
{
  assemble(AssemblyMode::step, t, z, 0.0, values);
}

void DaeProblem::combine(std::span<const double> jphi,
                         double alpha,
                         std::span<double> values) const
{
  std::ranges::copy(jphi, values.begin());
  for (const Index v : m_differential_) {
    const auto i = static_cast<std::size_t>(v);
    values[static_cast<std::size_t>(m_diag_slot_[i])] += alpha * m_mass_[i];
  }
}

void DaeProblem::to_lu(std::span<const double> v, std::span<double> lu) const
{
  for (std::size_t i = 0; i < v.size(); ++i) {
    lu[static_cast<std::size_t>(m_lu_of_var_[i])] = v[i];
  }
}

void DaeProblem::from_lu(std::span<const double> lu, std::span<double> v) const
{
  for (std::size_t i = 0; i < v.size(); ++i) {
    v[i] = lu[static_cast<std::size_t>(m_lu_of_var_[i])];
  }
}

void DaeProblem::device_roots(std::size_t d,
                              double t,
                              std::span<const double> z,
                              std::span<double> g) const
{
  const auto nr = m_devices_[d]->num_roots();
  if (nr == 0) {
    return;
  }
  const auto gd = g.subspan(static_cast<std::size_t>(m_root_offset_[d]),
                            static_cast<std::size_t>(nr));
  if (m_any_off_ && m_device_on_[d] == 0) {
    std::ranges::fill(gd, 1.0);  // switched out: never crosses
  } else {
    m_devices_[d]->roots(t, z, gd);
  }
}

void DaeProblem::roots(double t,
                       std::span<const double> z,
                       std::span<double> g) const
{
  for (std::size_t d = 0; d < m_devices_.size(); ++d) {
    device_roots(d, t, z, g);
  }
}

void DaeProblem::roots_of_owner(RootIdx k,
                                double t,
                                std::span<const double> z,
                                std::span<double> g) const
{
  if (const auto d = root_device(k)) {
    device_roots(*d, t, z, g);
  }
}

std::optional<std::size_t> DaeProblem::root_device(RootIdx k) const
{
  const int kv = k.value_of();
  if (kv < 0 || kv >= m_num_roots_) {
    return std::nullopt;
  }
  return m_root_device_[k.pos()];
}

std::pair<const DaeDevice*, int> DaeProblem::root_owner(RootIdx k) const
{
  const auto d = root_device(k);
  if (!d) {
    return {nullptr, -1};
  }
  return {m_devices_[*d].get(), k.value_of() - m_root_offset_[*d]};
}

bool DaeProblem::on_root(RootIdx k, double t, std::span<double> z)
{
  const auto d = root_device(k);
  if (!d || (m_any_off_ && m_device_on_[*d] == 0)) {
    return false;
  }
  const bool changed =
      m_devices_[*d]->on_root(k.value_of() - m_root_offset_[*d], t, z);
  if (changed) {
    bump_root_generation(*d);
  }
  return changed;
}

bool DaeProblem::root_is_logic(RootIdx k) const
{
  const auto d = root_device(k);
  return d && m_devices_[*d]->root_is_logic(k.value_of() - m_root_offset_[*d]);
}

void DaeProblem::bump_root_generation(std::size_t device)
{
  const auto& dev = *m_devices_[device];
  const auto off = static_cast<std::size_t>(m_root_offset_[device]);
  for (int j = 0; j < dev.num_roots(); ++j) {
    if (!dev.root_continuous(j)) {
      ++m_root_generation_[off + static_cast<std::size_t>(j)];
    }
  }
}

std::uint32_t DaeProblem::root_generation(RootIdx k) const
{
  const auto i = static_cast<std::size_t>(k.value_of());
  return i < m_root_generation_.size() ? m_root_generation_[i] : 0U;
}

double DaeProblem::root_scale(RootIdx k) const
{
  const auto [d, local] = root_owner(k);
  return d == nullptr ? 1.0 : d->root_scale(local);
}

bool DaeProblem::root_continuous(RootIdx k) const
{
  const auto [d, local] = root_owner(k);
  return d != nullptr && d->root_continuous(local);
}

int DaeProblem::root_hold_sign(RootIdx k) const
{
  const auto d = root_device(k);
  if (!d || (m_any_off_ && m_device_on_[*d] == 0)) {
    return 0;
  }
  const int s =
      m_devices_[*d]->root_hold_sign(k.value_of() - m_root_offset_[*d]);
  if (s > 0) {
    return 1;
  }
  return s < 0 ? -1 : 0;
}

RootPolicy DaeProblem::root_policy(RootIdx k) const
{
  const auto [d, local] = root_owner(k);
  return d == nullptr ? RootPolicy {} : d->root_policy(local);
}

std::vector<std::string> DaeProblem::undeclared_root_policies() const
{
  std::vector<std::string> out;
  for (const auto& d : m_devices_) {
    for (int k = 0; k < d->num_roots(); ++k) {
      if (!d->root_policy(k).declared()) {
        out.push_back(std::format("{} '{}' root {}", d->model(), d->name(), k));
      }
    }
  }
  return out;
}

std::vector<std::string> DaeProblem::undeclared_root_models() const
{
  struct Seen
  {
    int roots {0};
    std::string first {};
  };
  std::map<std::string, Seen, std::less<>> by_model;
  for (const auto& d : m_devices_) {
    for (int k = 0; k < d->num_roots(); ++k) {
      if (d->root_policy(k).declared()) {
        continue;
      }
      auto& s = by_model[std::string {d->model()}];
      if (s.roots++ == 0) {
        s.first = std::format("'{}' root {}", d->name(), k);
      }
    }
  }
  std::vector<std::string> out;
  out.reserve(by_model.size());
  for (const auto& [model, s] : by_model) {
    out.push_back(
        std::format("{}: {} roots, e.g. {}", model, s.roots, s.first));
  }
  return out;
}

bool DaeProblem::settled() const
{
  for (std::size_t d = 0; d < m_devices_.size(); ++d) {
    if ((!m_any_off_ || m_device_on_[d] != 0) && !m_devices_[d]->settled()) {
      return false;
    }
  }
  return true;
}

DaeProblem::SwitchState DaeProblem::switch_state() const
{
  SwitchState s;
  save_switch_state(s);
  return s;
}

void DaeProblem::save_switch_state(SwitchState& s) const
{
  s.device_on = m_device_on_;
  s.frozen_row = m_frozen_row_;
  s.frozen_value = m_frozen_value_;
  s.root_generation = m_root_generation_;
}

void DaeProblem::restore_switch_state(const SwitchState& s)
{
  m_device_on_ = s.device_on;
  m_frozen_row_ = s.frozen_row;
  m_frozen_value_ = s.frozen_value;
  m_root_generation_ = s.root_generation;
  m_any_off_ =
      std::ranges::any_of(m_device_on_, [](std::uint8_t a) { return a == 0; });
  m_frozen_rows_.clear();
  for (std::size_t i = 0; i < m_frozen_row_.size(); ++i) {
    if (m_frozen_row_[i] != 0) {
      m_frozen_rows_.push_back(static_cast<Index>(i));
    }
  }
  update_masks();
}

bool DaeProblem::observes_steps() const noexcept
{
  return std::ranges::any_of(m_devices_,
                             [](const auto& d) { return d->observes_steps(); });
}

void DaeProblem::step_accepted(double t,
                               std::span<const double> z,
                               std::span<const double> zdot)
{
  for (const auto& d : m_devices_) {
    if (d->observes_steps()) {
      d->on_step_accepted(t, z, zdot);
    }
  }
}

double DaeProblem::max_step() const noexcept
{
  double h = std::numeric_limits<double>::infinity();
  for (const auto& d : m_devices_) {
    h = std::min(h, d->max_step());
  }
  return h;
}

bool DaeProblem::update_modes(double t, std::span<const double> z)
{
  bool changed = false;
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if ((!m_any_off_ || m_device_on_[k] != 0)
        && m_devices_[k]->update_modes(t, z))
    {
      bump_root_generation(k);
      changed = true;
    }
  }
  return changed;
}

void DaeProblem::set_mode_hold_tol(double rel) noexcept
{
  for (const auto& d : m_devices_) {
    d->set_mode_hold_tol(rel);
  }
}

void DaeProblem::set_roundoff_factor(double c) noexcept
{
  for (const auto& d : m_devices_) {
    d->set_roundoff_factor(c);
  }
}

void DaeProblem::set_release_floor(bool on) noexcept
{
  for (const auto& d : m_devices_) {
    d->set_release_floor(on);
  }
}

std::expected<void, std::string> DaeProblem::initialize(std::span<double> z)
{
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if (!device_active(DeviceIdx {static_cast<Index>(k)})) {
      continue;  // not at this operating point: its unknowns stay frozen
    }
    const auto& d = m_devices_[k];
    if (auto r = d->initialize(z); !r) {
      return std::unexpected(
          std::format("{} '{}': {}", d->model(), d->name(), r.error()));
    }
  }
  return {};
}

void DaeProblem::error_weights(std::span<const double> z,
                               double rtol,
                               double atol,
                               std::span<double> w)
{
  for (std::size_t i = 0; i < z.size(); ++i) {
    w[i] = 1.0 / ((rtol * std::abs(z[i])) + atol);
  }
}

void DaeProblem::error_weights(std::span<const double> z,
                               double rtol,
                               double atol,
                               VarScaling scaling,
                               std::span<double> w) const
{
  if (scaling == VarScaling::none || m_vars_.size() != z.size()) {
    error_weights(z, rtol, atol, w);
    return;
  }
  // |dz̃_i| (rtol |z̃_i| + atol)^-1 = |dz_i| (rtol |z_i| + atol s_i)^-1,
  // exact for s_i a power of two
  for (std::size_t i = 0; i < z.size(); ++i) {
    w[i] = 1.0 / ((rtol * std::abs(z[i])) + (atol * m_vars_[i].scale));
  }
}

}  // namespace gtopt::stab
