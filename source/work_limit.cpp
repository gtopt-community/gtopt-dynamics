// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <algorithm>
#include <cmath>
#include <format>

#include <gtopt_stability/work_limit.hpp>

namespace gtopt::stab
{

std::string_view work_kind_name(WorkKind k) noexcept
{
  switch (k) {
    case WorkKind::steps:
      return "steps";
    case WorkKind::roots:
      return "roots";
    case WorkKind::restarts:
      return "restarts";
    case WorkKind::root_repeats:
      return "root_repeats";
    case WorkKind::run_roots:
      return "run_roots";
  }
  return "steps";
}

std::string WorkLimitHit::message() const
{
  std::string_view what = "accepted steps";
  switch (kind) {
    case WorkKind::steps:
      break;
    case WorkKind::roots:
    case WorkKind::run_roots:
      what = "root crossings";
      break;
    case WorkKind::restarts:
      what = "restarts";
      break;
    case WorkKind::root_repeats:
      what = "crossings of one root";
      break;
  }
  auto msg = std::format(
      "{} at t = {:.9f} s: {} {} {} (bound {})",
      k_not_evaluated,
      t,
      count,
      what,
      window > 0.0 ? std::format("within {} s of simulated time", window)
                   : std::string {"in the run"},
      bound);
  if (root >= 0) {
    msg += std::format(
        "; the device that switches most is {} '{}', root {} "
        "({} crossings)",
        model,
        device,
        root,
        root_count);
  }
  return msg;
}

WorkMeter::WorkMeter(const WorkLimit& limit,
                     std::size_t num_roots,
                     double h_cap,
                     double t_end)
    : m_limit_(limit)
    , m_max_steps_(limit.max_steps
                   + static_cast<long>(
                       std::ceil(2.0 * limit.window / std::max(h_cap, 1e-12))))
    , m_max_run_roots_(static_cast<long>(std::max(10000.0, 1000.0 * t_end)))
    , m_count_(num_roots, 0)
    , m_in_window_(num_roots, -1)
{
}

void WorkMeter::enter(double t) noexcept
{
  const auto index = static_cast<long>(std::floor(t / m_limit_.window));
  if (index != m_index_) {
    m_index_ = index;
    m_steps_ = 0;
    m_roots_ = 0;
    m_restarts_ = 0;
  }
}

void WorkMeter::check(WorkKind kind, double t, long count, long bound) noexcept
{
  if (count <= bound || m_hit_) {
    return;
  }
  m_hit_ = WorkLimitHit {
      .kind = kind,
      .t = t,
      .count = count,
      .bound = bound,
      .window = kind == WorkKind::run_roots ? 0.0 : m_limit_.window,
  };
}

void WorkMeter::step(double t) noexcept
{
  if (!m_limit_.on) {
    return;
  }
  enter(t);
  check(WorkKind::steps, t, ++m_steps_, m_max_steps_);
}

void WorkMeter::restart(double t) noexcept
{
  if (!m_limit_.on) {
    return;
  }
  enter(t);
  check(WorkKind::restarts, t, ++m_restarts_, m_limit_.max_restarts);
}

void WorkMeter::root(double t, std::size_t k)
{
  enter(t);
  if (m_in_window_.at(k) != m_index_) {
    m_in_window_[k] = m_index_;
    m_count_[k] = 0;
  }
  ++m_count_[k];
  if (m_limit_.on) {
    check(WorkKind::root_repeats, t, m_count_[k], m_limit_.max_root_repeats);
    check(WorkKind::roots, t, ++m_roots_, m_limit_.max_roots);
  }
  check(WorkKind::run_roots, t, ++m_run_roots_, m_max_run_roots_);
}

std::optional<std::size_t> WorkMeter::busiest_root() const
{
  std::optional<std::size_t> best;
  long most = 0;
  for (std::size_t k = 0; k < m_count_.size(); ++k) {
    if (m_in_window_[k] == m_index_ && m_count_[k] > most) {
      most = m_count_[k];
      best = k;
    }
  }
  return best;
}

}  // namespace gtopt::stab
