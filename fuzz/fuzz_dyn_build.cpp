// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_dyn_build.cpp
 * @brief     libFuzzer target: a fuzzed `*.dyn.json` (models, controllers,
 *            events) on the fixed three-bus network, through validation,
 *            the build and a short run
 *
 * What tier-1 validation accepts must build and integrate without a
 * crash, an exception or UB (a rejected or failing run is fine: it must
 * fail with a message).  The run is 20 ms so the target stays fast.
 */

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <string>

#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

namespace
{
const gtopt::stab::NetworkCase& fuzz_network()
{
  static const auto net = []
  {
    auto n = gtopt::stab::load_network_case(std::string {GTOPT_DYN_CASES_DIR}
                                            + "/psd_three_bus/three_bus.json");
    if (!n) {
      std::abort();
    }
    return *n;
  }();
  return net;
}
}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
  std::string text {reinterpret_cast<const char*>(data), size};
  auto dyn = gtopt::stab::parse_dynamic_system(std::move(text));
  if (!dyn) {
    return 0;
  }
  const auto& net = fuzz_network();
  if (!gtopt::stab::validate_case(net, *dyn, {.t_end = 0.02}).ok()) {
    return 0;
  }
  // accepted input: build + run must not crash (exceptions are bugs here)
  auto sim = gtopt::stab::Simulation::build(net, *dyn);
  if (!sim) {
    return 0;
  }
  gtopt::stab::SimulationOptions opts;
  opts.t_end = 0.02;
  opts.output_dt = 0.01;
  opts.dae.linear_solver = "gtopt-lu";
  gtopt::stab::Trajectory traj;
  [[maybe_unused]] const auto res = (*sim)->run(opts, traj);
  return 0;
}
