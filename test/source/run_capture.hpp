// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_capture.hpp
 * @brief     A run and everything two bit-identical runs have in common
 */

#pragma once

#include <algorithm>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"

namespace gtopt::stab::test
{

struct RunCapture
{
  Trajectory traj {};
  std::vector<SwitchingEvent> events {};
  long steps {0};
  long newton_iters {0};
  int mode_events {0};
};

inline RunCapture env_run(Simulation& sim,
                          double t_end,
                          SimulationOptions opts = {})
{
  opts.t_end = t_end;
  opts.output_dt = 0.01;
  RunCapture c;
  auto rep = sim.run(opts, c.traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  c.events = sim.topology().events();
  c.steps = rep->stats.steps;
  c.newton_iters = rep->stats.newton_iters;
  c.mode_events = rep->mode_events;
  return c;
}

/// Bit-identical: every sample, every event, the same step sequence.
inline bool same_run(const RunCapture& a, const RunCapture& b)
{
  const auto same_event = [](const SwitchingEvent& x, const SwitchingEvent& y)
  {
    return x.t == y.t && x.device == y.device && x.stage == y.stage
        && x.action == y.action && x.target == y.target
        && x.amount_mw == y.amount_mw;
  };
  return a.traj.t == b.traj.t && a.traj.z == b.traj.z
      && std::ranges::equal(a.events, b.events, same_event)
      && a.steps == b.steps && a.newton_iters == b.newton_iters
      && a.mode_events == b.mode_events;
}

}  // namespace gtopt::stab::test
