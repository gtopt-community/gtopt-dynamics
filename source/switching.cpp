// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      switching.cpp
 * @brief     Dynamic topology during a simulation
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <numeric>
#include <utility>

#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/switching.hpp>

namespace gtopt::stab
{

namespace
{

/// Union-find root with path halving.
int sw_find(std::vector<int>& parent, int a)
{
  while (parent[static_cast<std::size_t>(a)] != a) {
    auto& p = parent[static_cast<std::size_t>(a)];
    p = parent[static_cast<std::size_t>(p)];
    a = p;
  }
  return a;
}

std::string_view sw_kind_name(SwitchAction::Kind k)
{
  switch (k) {
    case SwitchAction::Kind::open_branch:
      return "open_branch";
    case SwitchAction::Kind::close_branch:
      return "close_branch";
    case SwitchAction::Kind::trip_generator:
      return "trip_generator";
    case SwitchAction::Kind::reduce_generation:
      return "reduce_generation";
    case SwitchAction::Kind::shed_load:
      return "shed_load";
    case SwitchAction::Kind::reconnect_load:
      return "reconnect_load";
    case SwitchAction::Kind::block_reclose:
      return "block_reclose";
  }
  return "unknown";
}

}  // namespace

TopologyManager::TopologyManager(DaeProblem& problem,
                                 NetworkDae& network,
                                 const DaeContext& ctx,
                                 int num_buses)
    : m_problem_(&problem)
    , m_network_(&network)
    , m_ctx_(&ctx)
    , m_num_buses_(num_buses)
    , m_bus_island_(static_cast<std::size_t>(num_buses), 0)
    , m_bus_live_(static_cast<std::size_t>(num_buses), 1)
{
}

void TopologyManager::add_generator(std::string name,
                                    int bus,
                                    MaybeIdx<DeviceTag> device,
                                    MachineDae* machine,
                                    bool infinite,
                                    bool converter)
{
  m_gens_.push_back(Gen {
      .name = std::move(name),
      .bus = bus,
      .device = device,
      .machine = machine,
      .infinite = infinite,
      .converter = converter,
  });
}

void TopologyManager::add_demand(std::string name,
                                 int bus,
                                 DeviceIdx device,
                                 LoadDevice* load)
{
  m_loads_.push_back(Load {
      .name = std::move(name),
      .bus = bus,
      .device = device,
      .load = load,
  });
}

void TopologyManager::set_generator_infinite(int g, bool on)
{
  m_gens_[static_cast<std::size_t>(g)].infinite = on;
}

void TopologyManager::set_injection_present(int g,
                                            bool on,
                                            std::span<const double> z)
{
  auto& gen = m_gens_[static_cast<std::size_t>(g)];
  if (gen.present != on) {
    gen.present = on;
    m_problem_->set_device_active(gen.device.value(), on, z);
  }
}

void TopologyManager::set_demand_present(int d,
                                         bool on,
                                         std::span<const double> z)
{
  auto& l = m_loads_[static_cast<std::size_t>(d)];
  if (l.present != on) {
    l.present = on;
    m_problem_->set_device_active(l.device, on, z);
  }
}

void TopologyManager::add_bus_device(
    DeviceIdx device,
    int bus,
    std::function<void(std::span<double>)> on_energise)
{
  m_bus_devices_.push_back(BusDevice {
      .device = device,
      .bus = bus,
      .on_energise = std::move(on_energise),
  });
}

void TopologyManager::set_branch_names(std::vector<std::string> names)
{
  m_branch_names_ = std::move(names);
}

std::string TopologyManager::branch_name(int k) const
{
  const auto u = static_cast<std::size_t>(k);
  return u < m_branch_names_.size() ? m_branch_names_[u]
                                    : std::format("branch {}", k);
}

double TopologyManager::demand_scale(int d) const
{
  return m_loads_[static_cast<std::size_t>(d)].load->scale();
}

double TopologyManager::demand_p0_mw(int d) const
{
  return m_loads_[static_cast<std::size_t>(d)].load->s0().real()
      * m_ctx_->s_base;
}

double TopologyManager::load_p_mw(const Load& l,
                                  std::span<const double> z) const
{
  if (!l.present) {
    return 0.0;
  }
  const Complex v = DaeContext::voltage(z, m_ctx_->bus_vars(l.bus));
  const Complex i = l.load->current(z);
  return (v * std::conj(i)).real() * m_ctx_->s_base;
}

std::vector<int> TopologyManager::partition() const
{
  std::vector<int> out;
  std::vector<int> parent;
  std::vector<int> root_label;
  partition_into(out, parent, root_label);
  return out;
}

void TopologyManager::partition_into(std::vector<int>& out,
                                     std::vector<int>& parent,
                                     std::vector<int>& root_label) const
{
  const auto nb = static_cast<std::size_t>(m_num_buses_);
  parent.resize(nb);
  std::ranges::iota(parent, 0);
  for (std::size_t k = 0; k < m_network_->num_branches(); ++k) {
    const auto& br = m_network_->branch(static_cast<int>(k));
    if (!br.active) {
      continue;
    }
    const int a = sw_find(parent, br.from);
    const int b = sw_find(parent, br.to);
    if (a != b) {
      parent[static_cast<std::size_t>(std::max(a, b))] = std::min(a, b);
    }
  }
  // labels 0..k-1 in order of each island's first bus
  root_label.assign(nb, -1);
  out.assign(nb, 0);
  int next = 0;
  for (std::size_t b = 0; b < nb; ++b) {
    const auto r =
        static_cast<std::size_t>(sw_find(parent, static_cast<int>(b)));
    if (root_label[r] < 0) {
      root_label[r] = next++;
    }
    out[b] = root_label[r];
  }
}

void TopologyManager::recycle_islands()
{
  for (auto& isl : m_islands_) {
    isl.buses.clear();
    m_bus_list_pool_.push_back(std::move(isl.buses));
  }
  m_islands_.clear();
}

std::expected<bool, std::string> TopologyManager::apply_one(
    const SwitchAction& a, double t, std::span<double> z)
{
  SwitchingEvent ev {
      .t = t,
      .device = a.source,
      .stage = a.stage,
      .action = std::string {sw_kind_name(a.kind)},
  };
  bool rows = false;
  switch (a.kind) {
    case SwitchAction::Kind::open_branch:
    case SwitchAction::Kind::close_branch: {
      if (a.target < 0
          || std::cmp_greater_equal(a.target, m_network_->num_branches()))
      {
        return std::unexpected(
            std::format("{}: unknown branch index {}", a.source, a.target));
      }
      const bool on = a.kind == SwitchAction::Kind::close_branch;
      ev.target = branch_name(a.target);
      if (on && close_blocked(a.target) && !m_network_->branch(a.target).active)
      {
        ev.action = "close_blocked";
        ev.detail = "reclose blocked by a special protection scheme";
      } else if (m_network_->branch(a.target).active == on) {
        ev.detail = on ? "already closed" : "already open";
      } else {
        const Complex i = m_network_->from_current(a.target, z);
        const auto& br = m_network_->branch(a.target);
        const Complex v = DaeContext::voltage(z, m_ctx_->bus_vars(br.from));
        ev.amount_mw = (v * std::conj(i)).real() * m_ctx_->s_base;
        m_network_->set_branch_active(a.target, on);
      }
      break;
    }
    case SwitchAction::Kind::trip_generator:
    case SwitchAction::Kind::reduce_generation: {
      if (a.target < 0 || std::cmp_greater_equal(a.target, m_gens_.size())) {
        return std::unexpected(
            std::format("{}: unknown generator index {}", a.source, a.target));
      }
      auto& g = m_gens_[static_cast<std::size_t>(a.target)];
      ev.target = g.name;
      if (g.infinite) {
        return std::unexpected(std::format(
            "{}: generator '{}' is an ideal source and cannot be switched",
            a.source,
            g.name));
      }
      if (!g.connected) {
        ev.detail = "already disconnected";
        break;
      }
      if (a.kind == SwitchAction::Kind::reduce_generation) {
        if (g.machine == nullptr) {
          return std::unexpected(std::format(
              "{}: generator '{}' has no machine model (no mechanical "
              "power to reduce)",
              a.source,
              g.name));
        }
        const double pm_mw = g.machine->pm(z) * g.machine->mbase();
        const double f = std::clamp(a.fraction, 0.0, 1.0);
        g.machine->set_pm_scale(g.machine->pm_scale() * (1.0 - f));
        ev.amount_mw = pm_mw * f;
        break;
      }
      if (g.converter && !g.device.has_value()) {
        return std::unexpected(std::format(
            "{}: generator '{}' is an HVDC converter terminal (no own "
            "device): switch its HVDC link",
            a.source,
            g.name));
      }
      if (g.machine != nullptr) {
        ev.amount_mw = g.machine->stator(z).pe * g.machine->mbase();
      } else {
        ev.detail = g.converter ? "converter" : "fixed injection";
      }
      if (g.device.has_value()) {
        m_problem_->set_device_active(g.device.value(), /*on=*/false, z);
        rows = true;
      }
      g.connected = false;
      break;
    }
    case SwitchAction::Kind::block_reclose: {
      if (a.target < 0
          || std::cmp_greater_equal(a.target, m_network_->num_branches()))
      {
        return std::unexpected(
            std::format("{}: unknown branch index {}", a.source, a.target));
      }
      if (m_close_blocked_.size() < m_network_->num_branches()) {
        m_close_blocked_.resize(m_network_->num_branches(), 0);
      }
      m_close_blocked_[static_cast<std::size_t>(a.target)] = 1;
      ev.target = branch_name(a.target);
      break;
    }
    case SwitchAction::Kind::shed_load:
    case SwitchAction::Kind::reconnect_load: {
      if (a.target < 0 || std::cmp_greater_equal(a.target, m_loads_.size())) {
        return std::unexpected(
            std::format("{}: unknown demand index {}", a.source, a.target));
      }
      const auto& l = m_loads_[static_cast<std::size_t>(a.target)];
      ev.target = l.name;
      if (l.load->s0() == Complex {}) {
        ev.detail = "zero demand";
        break;
      }
      const double p0 = demand_p0_mw(a.target);
      const double old = l.load->scale();
      const double s = a.kind == SwitchAction::Kind::reconnect_load
          ? 1.0
          : std::max(0.0, old - std::clamp(a.fraction, 0.0, 1.0));
      l.load->set_scale(s);
      ev.amount_mw = (old - s) * p0;
      m_shed_mw_ += ev.amount_mw;  // negative when reconnected
      if (l.dead) {
        ev.detail = "de-energised island";
      }
      break;
    }
  }
  m_log_.push_back(std::move(ev));
  return rows;
}

std::expected<bool, std::string> TopologyManager::apply(double t,
                                                        std::span<double> z)
{
  bool rows = false;
  const auto pending = std::move(m_pending_);
  m_pending_.clear();
  for (const auto& a : pending) {
    auto r = apply_one(a, t, z);
    if (!r) {
      return std::unexpected(r.error());
    }
    rows = *r || rows;
  }
  return refresh_islands(t, z) || rows;
}

namespace
{

std::string_view island_action(bool energised, bool was_live)
{
  if (!energised) {
    return "island_deenergised";
  }
  return was_live ? "island" : "island_energised";
}

}  // namespace

bool TopologyManager::refresh_islands(double t, std::span<double> z)
{
  const auto nb = static_cast<std::size_t>(m_num_buses_);
  partition_into(m_sc_label_, m_sc_parent_, m_sc_root_label_);
  const auto& label = m_sc_label_;
  const int n_isl = nb == 0 ? 0 : *std::ranges::max_element(label) + 1;
  const auto n_old =
      static_cast<int>(m_islands_.empty() ? 1 : m_islands_.size());
  auto& sources = m_sc_sources_;
  sources.assign(static_cast<std::size_t>(n_isl), 0);
  for (const auto& g : m_gens_) {
    if (g.connected && (g.machine != nullptr || g.infinite)) {
      ++sources[static_cast<std::size_t>(
          label[static_cast<std::size_t>(g.bus)])];
    }
  }
  auto& live = m_sc_live_;
  live.assign(nb, 0);
  for (std::size_t b = 0; b < nb; ++b) {
    live[b] = sources[static_cast<std::size_t>(label[b])] > 0 ? 1 : 0;
  }
  bool rows = false;
  const auto& ctx = *m_ctx_;

  // islands of the new partition (logged when the partition changed)
  auto& islands = m_sc_islands_;
  islands.clear();
  for (int i = 0; i < n_isl; ++i) {
    auto& isl = islands.emplace_back();
    if (!m_bus_list_pool_.empty()) {
      isl.buses = std::move(m_bus_list_pool_.back());
      m_bus_list_pool_.pop_back();
    }
    isl.id = i;
    isl.machines = sources[static_cast<std::size_t>(i)];
    isl.energised = isl.machines > 0;
  }
  for (std::size_t b = 0; b < nb; ++b) {
    islands[static_cast<std::size_t>(label[b])].buses.push_back(
        static_cast<int>(b));
  }
  for (const auto& g : m_gens_) {
    if (g.connected && g.machine != nullptr) {
      islands[static_cast<std::size_t>(label[static_cast<std::size_t>(g.bus)])]
          .p_mech_mw += g.machine->pm(z) * g.machine->mbase();
    }
  }
  for (const auto& l : m_loads_) {
    if (!l.dead) {
      islands[static_cast<std::size_t>(label[static_cast<std::size_t>(l.bus)])]
          .p_load_mw += load_p_mw(l, z);
    }
  }

  // buses that die: loads lost, devices out, V frozen at 0
  for (std::size_t b = 0; b < nb; ++b) {
    if (m_bus_live_[b] != 0 && live[b] == 0) {
      const auto& bv = ctx.bus_vars(static_cast<int>(b));
      at(z, bv.vr) = 0.0;
      at(z, bv.vi) = 0.0;
      m_problem_->freeze_var(bv.vr, 0.0);
      m_problem_->freeze_var(bv.vi, 0.0);
      rows = true;
    }
  }
  for (auto& l : m_loads_) {
    const auto b = static_cast<std::size_t>(l.bus);
    if (!l.dead && live[b] == 0) {
      l.dead = true;
      m_lost_mw_ += l.load->scale() * l.load->s0().real() * ctx.s_base;
      if (l.present) {
        m_problem_->set_device_active(l.device, /*on=*/false, z);
      }
    }
  }
  for (const auto& g : m_gens_) {
    const auto b = static_cast<std::size_t>(g.bus);
    if (g.connected && g.machine == nullptr && !g.infinite && !g.converter
        && g.device.has_value() && live[b] == 0)
    {
      m_problem_->set_device_active(g.device.value(), /*on=*/false, z);
    }
  }
  for (const auto& d : m_bus_devices_) {
    if (live[static_cast<std::size_t>(d.bus)] == 0
        && m_problem_->device_active(d.device))
    {
      m_problem_->set_device_active(d.device, /*on=*/false, z);
    }
  }

  // buses that come back: thaw from the voltage of a live neighbour
  auto& fresh = m_sc_fresh_;
  fresh.assign(nb, 0);
  for (std::size_t b = 0; b < nb; ++b) {
    if (m_bus_live_[b] == 0 && live[b] != 0) {
      fresh[b] = 1;
      rows = true;
    }
  }
  for (bool progress = true; progress;) {
    progress = false;
    for (std::size_t k = 0; k < m_network_->num_branches(); ++k) {
      const auto& br = m_network_->branch(static_cast<int>(k));
      if (!br.active) {
        continue;
      }
      for (const auto& [x, y] :
           {std::pair {br.from, br.to}, std::pair {br.to, br.from}})
      {
        const auto ux = static_cast<std::size_t>(x);
        const auto uy = static_cast<std::size_t>(y);
        if (fresh[ux] != 0 && fresh[uy] == 0 && live[uy] != 0) {
          const auto& bx = ctx.bus_vars(x);
          const auto& by = ctx.bus_vars(y);
          m_problem_->thaw_var(bx.vr);
          m_problem_->thaw_var(bx.vi);
          at(z, bx.vr) = at(z, by.vr);
          at(z, bx.vi) = at(z, by.vi);
          fresh[ux] = 0;
          progress = true;
        }
      }
    }
  }
  for (std::size_t b = 0; b < nb; ++b) {
    if (fresh[b] != 0) {
      // re-energised by a source on the bus itself (no live neighbour)
      const auto& bv = ctx.bus_vars(static_cast<int>(b));
      m_problem_->thaw_var(bv.vr);
      m_problem_->thaw_var(bv.vi);
      at(z, bv.vr) = std::abs(ctx.v0[b]);
      at(z, bv.vi) = 0.0;
    }
  }
  for (auto& l : m_loads_) {
    const auto b = static_cast<std::size_t>(l.bus);
    if (l.dead && live[b] != 0) {
      l.dead = false;
      if (l.present) {
        m_problem_->set_device_active(l.device, /*on=*/true, z);
      }
    }
  }
  for (const auto& g : m_gens_) {
    const auto b = static_cast<std::size_t>(g.bus);
    if (g.connected && g.machine == nullptr && !g.infinite && !g.converter
        && g.device.has_value() && g.present && live[b] != 0
        && !m_problem_->device_active(g.device.value()))
    {
      m_problem_->set_device_active(g.device.value(), /*on=*/true, z);
    }
  }
  for (const auto& d : m_bus_devices_) {
    if (live[static_cast<std::size_t>(d.bus)] != 0
        && !m_problem_->device_active(d.device))
    {
      m_problem_->set_device_active(d.device, /*on=*/true, z);
      if (d.on_energise) {
        d.on_energise(z);
      }
    }
  }

  // log a changed partition (every island), or the islands whose
  // energisation changed without a branch switching (a source tripped)
  const bool changed = n_isl != n_old || label != m_bus_island_;
  if (m_initialised_) {
    for (const auto& isl : islands) {
      const bool flipped = std::ranges::any_of(
          isl.buses,
          [&](int b)
          {
            const auto ub = static_cast<std::size_t>(b);
            return (m_bus_live_[ub] != 0) != (live[ub] != 0);
          });
      if (!changed && !flipped) {
        continue;
      }
      double lost = 0.0;
      for (const auto& l : m_loads_) {
        if (std::cmp_equal(label[static_cast<std::size_t>(l.bus)], isl.id)
            && live[static_cast<std::size_t>(l.bus)] == 0)
        {
          lost += l.load->scale() * l.load->s0().real() * ctx.s_base;
        }
      }
      const bool was_live = std::ranges::all_of(
          isl.buses,
          [&](int b) { return m_bus_live_[static_cast<std::size_t>(b)] != 0; });
      SwitchingEvent ev {
          .t = t,
          .device = "topology",
          .action = std::string {island_action(isl.energised, was_live)},
          .target = std::format("island {}", isl.id),
          .amount_mw = isl.energised ? isl.p_mech_mw - isl.p_load_mw : lost,
          .detail = std::format(
              "{} buses, {} sources, Pm = {:.3f} MW, Pload = {:.3f} MW",
              isl.buses.size(),
              isl.machines,
              isl.p_mech_mw,
              isl.p_load_mw),
      };
      m_log_.push_back(std::move(ev));
    }
  }
  std::swap(m_bus_island_, m_sc_label_);
  std::swap(m_bus_live_, m_sc_live_);
  recycle_islands();
  std::swap(m_islands_, m_sc_islands_);
  m_initialised_ = true;
  return rows;
}

TopologyManager::State TopologyManager::state() const
{
  State s {
      .pending = m_pending_,
      .log = m_log_,
      .islands = m_islands_,
      .bus_island = m_bus_island_,
      .bus_live = m_bus_live_,
      .close_blocked = m_close_blocked_,
      .shed_mw = m_shed_mw_,
      .lost_mw = m_lost_mw_,
      .initialised = m_initialised_,
  };
  for (const auto& g : m_gens_) {
    s.gen_connected.push_back(g.connected ? 1 : 0);
    s.pm_scale.push_back(g.machine != nullptr ? g.machine->pm_scale() : 1.0);
  }
  for (const auto& l : m_loads_) {
    s.load_dead.push_back(l.dead ? 1 : 0);
    s.load_scale.push_back(l.load->scale());
  }
  return s;
}

void TopologyManager::restore(const State& s)
{
  for (std::size_t g = 0; g < m_gens_.size(); ++g) {
    m_gens_[g].connected = s.gen_connected[g] != 0;
    if (m_gens_[g].machine != nullptr) {
      m_gens_[g].machine->set_pm_scale(s.pm_scale[g]);
    }
  }
  for (std::size_t d = 0; d < m_loads_.size(); ++d) {
    m_loads_[d].dead = s.load_dead[d] != 0;
    m_loads_[d].load->set_scale(s.load_scale[d]);
  }
  m_pending_ = s.pending;
  m_log_ = s.log;
  recycle_islands();
  m_islands_ = s.islands;
  m_bus_island_ = s.bus_island;
  m_bus_live_ = s.bus_live;
  m_close_blocked_ = s.close_blocked;
  m_shed_mw_ = s.shed_mw;
  m_lost_mw_ = s.lost_mw;
  m_initialised_ = s.initialised;
}

bool TopologyManager::initialize(std::span<double> z)
{
  return refresh_islands(0.0, z);
}

}  // namespace gtopt::stab
