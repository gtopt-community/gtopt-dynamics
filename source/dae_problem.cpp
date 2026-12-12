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
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

void JacobianSink::add(EqIdx row, VarIdx col, double value)
{
  if (m_record_) {
    m_entries_.push_back({.row = row.value_of(), .col = col.value_of()});
    ++m_k_;
    return;
  }
  const auto k = m_k_++;
  if (k >= m_slot_.size()) {
    return;  // more entries than recorded: `DaeProblem::assemble` throws
  }
  if (m_mute_) {
    return;
  }
  if (!m_skip_row_.empty() && m_skip_row_[row.pos()] != 0) {
    return;
  }
  m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
}

void JacobianSink::add_override(EqIdx row, VarIdx col, double value)
{
  if (m_record_) {
    m_entries_.push_back({.row = row.value_of(), .col = col.value_of()});
    ++m_k_;
    return;
  }
  const auto k = m_k_++;
  if (k >= m_slot_.size()) {
    return;  // more entries than recorded: `DaeProblem::assemble` throws
  }
  if (m_mute_) {
    return;
  }
  m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
}

VarIdx DaeProblem::add_var(std::string name, VarKind kind, double mass)
{
  const VarIdx i {size()};
  m_vars_.push_back({
      .name = std::move(name),
      .kind = kind,
      .mass = kind == VarKind::differential ? mass : 0.0,
  });
  m_override_row_.push_back(0);
  return i;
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

void DaeProblem::freeze_var(VarIdx v, double value)
{
  if (m_frozen_row_.empty()) {
    m_frozen_row_.assign(m_vars_.size(), 0);
    m_frozen_value_.assign(m_vars_.size(), 0.0);
  }
  m_frozen_row_[v.pos()] = 1;
  m_frozen_value_[v.pos()] = value;
  update_masks();
}

void DaeProblem::thaw_var(VarIdx v)
{
  if (m_frozen_row_.empty()) {
    return;
  }
  m_frozen_row_[v.pos()] = 0;
  update_masks();
}

void DaeProblem::update_masks()
{
  const auto n = m_vars_.size();
  if (m_differential_row_.size() != n) {
    return;  // before `finalize`, which builds them
  }
  m_any_frozen_ =
      std::ranges::any_of(m_frozen_row_, [](std::uint8_t a) { return a != 0; });
  m_skip_step_.assign(m_override_row_.begin(), m_override_row_.end());
  for (std::size_t i = 0; i < n; ++i) {
    const bool fr = m_any_frozen_ && m_frozen_row_[i] != 0;
    const bool ov = m_override_row_[i] != 0;
    m_skip_step_[i] = (ov || fr) ? 1 : 0;
    m_skip_reinit_[i] = (ov || m_differential_row_[i] != 0 || fr) ? 1 : 0;
  }
}

void DaeProblem::mark_override_row(EqIdx row)
{
  m_override_row_[row.pos()] = 1;
}

std::vector<int> min_degree_order(
    const std::vector<std::vector<int>>& adjacency)
{
  const auto n = adjacency.size();
  std::vector<std::set<int>> g(n);
  for (std::size_t i = 0; i < n; ++i) {
    for (const int j : adjacency[i]) {
      if (std::cmp_not_equal(j, i) && j >= 0 && std::cmp_less(j, n)) {
        g[i].insert(j);
        g[static_cast<std::size_t>(j)].insert(static_cast<int>(i));
      }
    }
  }
  // (degree, node) of every node not yet eliminated: the first entry is
  // the next pick, ties to the lowest index (was a linear scan per
  // pick, O(n^2) over the elimination)
  std::set<std::pair<std::size_t, int>> queue;
  for (std::size_t i = 0; i < n; ++i) {
    queue.emplace(g[i].size(), static_cast<int>(i));
  }
  std::vector<int> order;
  order.reserve(n);
  std::vector<int> nb;
  while (!queue.empty()) {
    const int best = queue.begin()->second;
    queue.erase(queue.begin());
    order.push_back(best);
    const auto ub = static_cast<std::size_t>(best);
    nb.assign(g[ub].begin(), g[ub].end());
    for (const int a : nb) {
      auto& ga = g[static_cast<std::size_t>(a)];
      queue.erase({ga.size(), a});
      ga.erase(best);
      for (const int b : nb) {
        if (a != b) {
          ga.insert(b);
        }
      }
      queue.emplace(ga.size(), a);
    }
    g[ub].clear();
  }
  return order;
}

void DaeProblem::run_jacobian(JacobianSink& sink,
                              double t,
                              std::span<const double> z) const
{
  if (!m_any_off_) {
    for (const auto& d : m_devices_) {
      d->jacobian(t, z, sink);
    }
    return;
  }
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    sink.m_mute_ = m_device_on_[k] == 0;
    m_devices_[k]->jacobian(t, z, sink);
  }
  sink.m_mute_ = false;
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
  m_skip_reinit_.assign(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    m_differential_row_[i] = m_vars_[i].kind == VarKind::differential ? 1 : 0;
    // reinit: override rows always masked, differential rows replaced by
    // the identity
    m_skip_reinit_[i] =
        static_cast<std::uint8_t>(m_override_row_[i] | m_differential_row_[i]);
  }

  update_masks();  // step mask, and the frozen rows of an earlier freeze

  // roots
  m_root_offset_.clear();
  m_num_roots_ = 0;
  for (const auto& d : m_devices_) {
    m_root_offset_.push_back(m_num_roots_);
    m_num_roots_ += d->num_roots();
  }
  m_root_generation_.assign(static_cast<std::size_t>(m_num_roots_), 0);

  // 1. record the device entry sequence
  JacobianSink rec;
  rec.m_record_ = true;
  const std::vector<double> z0(n, 0.0);
  run_jacobian(rec, 0.0, z0);
  for (const auto& e : rec.m_entries_) {
    if (e.row < 0 || std::cmp_greater_equal(e.row, n) || e.col < 0
        || std::cmp_greater_equal(e.col, n))
    {
      return std::unexpected(std::format(
          "Jacobian entry ({}, {}) outside the {} unknowns", e.row, e.col, n));
    }
  }
  m_num_device_entries_ = rec.m_entries_.size();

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
  for (const int b : min_degree_order(bus_adjacency)) {
    const auto& bv = bus_vars[static_cast<std::size_t>(b)];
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
  m_finalized_ = true;
  return {};
}

void DaeProblem::phi(double t,
                     std::span<const double> z,
                     std::span<double> out) const
{
  std::ranges::fill(out, 0.0);
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if (!m_any_off_ || m_device_on_[k] != 0) {
      m_devices_[k]->residual(t, z, out);
    }
  }
  for (std::size_t i = 0; i < out.size(); ++i) {
    if (m_override_row_[i] != 0) {
      out[i] = 0.0;
    }
  }
  for (std::size_t k = 0; k < m_devices_.size(); ++k) {
    if (!m_any_off_ || m_device_on_[k] != 0) {
      m_devices_[k]->override_residual(t, z, out);
    }
  }
  if (m_any_frozen_) {
    for (std::size_t i = 0; i < out.size(); ++i) {
      if (m_frozen_row_[i] != 0) {
        out[i] = m_differential_row_[i] != 0 ? 0.0 : z[i] - m_frozen_value_[i];
      }
    }
  }
}

void DaeProblem::residual(double t,
                          std::span<const double> z,
                          std::span<const double> zdot,
                          std::span<double> out) const
{
  phi(t, z, out);
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] += m_vars_[i].mass * zdot[i];
  }
}

void DaeProblem::derivatives(double t,
                             std::span<const double> z,
                             std::span<double> zdot) const
{
  phi(t, z, zdot);
  for (std::size_t i = 0; i < zdot.size(); ++i) {
    zdot[i] = m_vars_[i].mass > 0.0 ? -zdot[i] / m_vars_[i].mass : 0.0;
  }
}

void DaeProblem::assemble(AssemblyMode mode,
                          double t,
                          std::span<const double> z,
                          double alpha,
                          std::span<double> values) const
{
  std::ranges::fill(values, 0.0);
  // skip mask (built in `finalize`): override rows always; differential
  // rows too in reinit mode
  auto& sink = m_sink_;
  sink.m_record_ = false;
  sink.m_slot_ = std::span<const Index> {m_slot_.data(), m_num_device_entries_};
  sink.m_values_ = values;
  sink.m_skip_row_ = mode == AssemblyMode::algebraic_reinit
      ? std::span<const std::uint8_t> {m_skip_reinit_}
      : std::span<const std::uint8_t> {m_skip_step_};
  sink.m_k_ = 0;
  run_jacobian(sink, t, z);
  sink.m_skip_row_ = {};
  if (sink.m_k_ != m_num_device_entries_) {
    // a device emitted another (row, col) sequence than at `finalize`:
    // the scatter map no longer matches (a model bug, never data)
    throw std::logic_error(std::format(
        "DaeProblem::assemble: the devices emitted {} Jacobian entries, "
        "{} were recorded at finalize (a device's jacobian() must emit "
        "the same sequence on every call)",
        sink.m_k_,
        m_num_device_entries_));
  }
  for (std::size_t i = 0; i < m_vars_.size(); ++i) {
    const auto s = static_cast<std::size_t>(m_diag_slot_[i]);
    if (mode == AssemblyMode::step) {
      values[s] += alpha * m_vars_[i].mass;
    } else if (m_differential_row_[i] != 0) {
      values[s] += 1.0;
    }
    if (m_any_frozen_ && m_frozen_row_[i] != 0 && m_differential_row_[i] == 0) {
      values[s] += 1.0;  // z_i − v_i = 0
    }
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
  for (std::size_t i = 0; i < m_vars_.size(); ++i) {
    values[static_cast<std::size_t>(m_diag_slot_[i])] +=
        alpha * m_vars_[i].mass;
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

void DaeProblem::roots(double t,
                       std::span<const double> z,
                       std::span<double> g) const
{
  for (std::size_t d = 0; d < m_devices_.size(); ++d) {
    const auto nr = m_devices_[d]->num_roots();
    if (nr > 0) {
      const auto gd = g.subspan(static_cast<std::size_t>(m_root_offset_[d]),
                                static_cast<std::size_t>(nr));
      if (m_any_off_ && m_device_on_[d] == 0) {
        std::ranges::fill(gd, 1.0);  // switched out: never crosses
      } else {
        m_devices_[d]->roots(t, z, gd);
      }
    }
  }
}

std::optional<std::size_t> DaeProblem::root_device(RootIdx k) const
{
  const int kv = k.value_of();
  if (kv < 0 || kv >= m_num_roots_) {
    return std::nullopt;
  }
  // last device whose offset is <= k; devices without roots share the
  // next one's offset, so step back over them to the owner
  const auto it = std::ranges::upper_bound(m_root_offset_, kv);
  auto d = static_cast<std::size_t>(it - m_root_offset_.begin()) - 1;
  while (m_devices_[d]->num_roots() == 0
         || kv >= m_root_offset_[d] + m_devices_[d]->num_roots())
  {
    --d;
  }
  return d;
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
  return {
      .device_on = m_device_on_,
      .frozen_row = m_frozen_row_,
      .frozen_value = m_frozen_value_,
      .root_generation = m_root_generation_,
  };
}

void DaeProblem::restore_switch_state(const SwitchState& s)
{
  m_device_on_ = s.device_on;
  m_frozen_row_ = s.frozen_row;
  m_frozen_value_ = s.frozen_value;
  m_root_generation_ = s.root_generation;
  m_any_off_ =
      std::ranges::any_of(m_device_on_, [](std::uint8_t a) { return a == 0; });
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

std::expected<void, std::string> DaeProblem::initialize(std::span<double> z)
{
  for (const auto& d : m_devices_) {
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

}  // namespace gtopt::stab
