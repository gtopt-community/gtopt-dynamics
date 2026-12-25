// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_ieee39_tr18.cpp
 * @brief     IEEE 39-bus system of the IEEE PES TR-18 small-signal
 *            benchmark (MATLAB base case, Hiskens 2013): --check and the
 *            electromechanical modes
 *
 * cases/ieee39_tr18 (README.md there) maps the report's two-axis machines,
 * static AVR, two-stage PSS and constant impedance loads to sixth-order
 * machines (T'' = 1e-5 s), ESST1A and PSS1A.  The nine electromechanical
 * modes below are the report's eigenvalues (Aeig of the task force's
 * MATLAB files, which are not in this repository), each tagged with the
 * unit of largest rotor participation.  gtopt-dynamics reproduces them
 * within 0.005 % in frequency and 0.006 percentage points in damping
 * (compare.py); the test pins 0.1 % and 0.1 points, the acceptance of the
 * validation is 1 % and 1 point.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <numbers>
#include <set>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/validation/report.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

constexpr auto k_net = "ieee39_tr18/ieee39_tr18.net.json";
constexpr auto k_dyn = "ieee39_tr18/ieee39_tr18.dyn.json";
constexpr auto k_fault = "ieee39_tr18/ieee39_tr18_fault.dyn.json";

struct RefMode
{
  const char* machine;  ///< largest rotor (delta + omega) participation
  double re;  ///< [1/s]
  double im;  ///< [rad/s]
};

// TR-18 MATLAB base case, Aeig indices 27, 29, 33, 31, 35, 37, 39, 41
// (the report's Table 10 without its index 57, an exciter-PSS mode) and
// 49 (unit 1 against the rest; not in Table 10)
constexpr std::array k_ref {
    RefMode {.machine = "G08", .re = -2.553037373, .im = 10.565987788},
    RefMode {.machine = "G04", .re = -1.849439905, .im = 10.028454776},
    RefMode {.machine = "G07", .re = -2.563322933, .im = 8.670568436},
    RefMode {.machine = "G03", .re = -1.581724660, .im = 8.550288161},
    RefMode {.machine = "G10", .re = -1.862580711, .im = 7.438834597},
    RefMode {.machine = "G02", .re = -1.311759347, .im = 7.108085444},
    RefMode {.machine = "G09", .re = -1.843665906, .im = 7.081191377},
    RefMode {.machine = "G05", .re = -1.523038840, .im = 6.318049437},
    RefMode {.machine = "G01", .re = -0.498524914, .im = 3.682175460},
};

/// Rotor participation (|p| of delta and omega) of @p machine in @p m,
/// relative to the largest machine's.
double machine_share(const SmallSignalResult& r,
                     const Mode& m,
                     const std::string& machine)
{
  std::vector<std::pair<std::string, double>> by_machine;
  for (std::size_t k = 0; k < r.states.size(); ++k) {
    if (r.states[k].role == StateRole::other) {
      continue;
    }
    // the machine of a rotor state "G08.delta" / "G08.dw"
    const auto& name = r.states[k].name;
    const auto machine_name = name.substr(0, name.find('.'));
    const auto it = std::ranges::find(
        by_machine, machine_name, &std::pair<std::string, double>::first);
    const double p = std::abs(m.participation[k]);
    if (it == by_machine.end()) {
      by_machine.emplace_back(machine_name, p);
    } else {
      it->second += p;
    }
  }
  double pmax = 0.0;
  double mine = 0.0;
  for (const auto& [mname, p] : by_machine) {
    pmax = std::max(pmax, p);
    if (mname == machine) {
      mine = p;
    }
  }
  return pmax > 0.0 ? mine / pmax : 0.0;
}

}  // namespace

TEST_CASE("IEEE 39 TR-18: gtopt_dyn --check is clean")  // NOLINT
{
  for (const auto* dyn : {k_dyn, k_fault}) {
    CAPTURE(dyn);
    const auto c = load_case(k_net, dyn);
    const auto r = check_case(c.net, c.dyn);
    CHECK(r.ok());
    const auto rep = gtopt::make_validation_report(r);
    CHECK(rep.num_errors == 0);
    CHECK(rep.diagnostics.empty());  // no warning either
  }
}

TEST_CASE(
    "IEEE 39 TR-18: the electromechanical modes of the MATLAB base "
    "case")  // NOLINT
{
  auto c = load_case(k_net, k_dyn);
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
  auto r = small_signal((*sim)->problem(),
                        0.0,
                        (*sim)->initial_state(),
                        {.method = EigenMethod::dense});
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  SmallSignalOptions sel;
  sel.electromechanical_only = true;
  const auto em = select_modes(*r, sel);
  // ten machines: nine electromechanical modes
  REQUIRE(em.size() == k_ref.size());
  std::set<std::size_t> used;
  for (const auto& ref : k_ref) {
    const std::complex<double> lr {ref.re, ref.im};
    const double fr = ref.im / (2.0 * std::numbers::pi);
    const double zr = -ref.re / std::abs(lr);
    // nearest gtopt EM mode, then its shape: the same unit leads it
    const auto best =
        std::ranges::min(em,
                         [&](std::size_t a, std::size_t b)
                         {
                           return std::abs(r->modes[a].lambda - lr)
                               < std::abs(r->modes[b].lambda - lr);
                         });
    const auto& m = r->modes[best];
    INFO(std::format("{} ref {:.4f} Hz {:.2f} %, gtopt {:.4f} Hz {:.2f} %",
                     ref.machine,
                     fr,
                     100.0 * zr,
                     m.freq_hz,
                     100.0 * m.damping));
    CHECK(used.insert(best).second);  // one to one
    CHECK(machine_share(*r, m, ref.machine) > 0.5);
    CHECK(std::abs((m.freq_hz / fr) - 1.0) < 1e-3);  // 0.1 %
    CHECK(std::abs(m.damping - zr) < 1e-3);  // 0.1 percentage point
  }

  SUBCASE("the exciter-PSS mode of Table 10 (index 57)")
  {
    const std::complex<double> l57 {-2.956252816, 2.507637509};
    const bool found = std::ranges::any_of(
        r->modes,
        [&](const Mode& m) { return std::abs(m.lambda - l57) < 1e-2; });
    CHECK(found);
  }
}
