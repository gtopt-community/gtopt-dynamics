// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_oracle_plugin.cpp
 * @brief     The oracle's C table (docs/stability-env.md §6), in process:
 *            every status code, the call-order state machine, no
 *            exception across the boundary, the C result = the C++
 *            `StabilityEnv` result bit for bit, contingency lists and
 *            early stop, determinism across histories and threads,
 *            gradients, critical clearing time, and no allocation growth
 *            over repeated solves
 */
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <new>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/oracle_plugin.hpp>
#include <gtopt_stability/stability_env.hpp>

#include "alloc_counter.hpp"
#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;

namespace
{

const gtopt_oracle_ops& ops()
{
  return *oracle_ops_table();
}

/// Kundur two-area (EDAC relays); the contingencies are the only events.
struct KundurFiles
{
  std::string net {case_path("kundur_k2a/k2a.json").string()};
  std::string dyn {case_path("kundur_edac/k2a_edac.dyn.json").string()};
  std::array<const char*, 2> files {net.c_str(), dyn.c_str()};
};

/// An env of the C table (destroyed at scope end).
class CEnv
{
public:
  /// The Kundur EDAC env (KundurFiles).
  explicit CEnv(const gtopt_oracle_options* o = nullptr)
  {
    const KundurFiles kf;
    create(kf.files, o);
  }
  /// An env of `paths` (the network file first, then the dynamic files,
  /// merged by uid).
  explicit CEnv(std::span<const std::string> paths,
                const gtopt_oracle_options* o = nullptr)
  {
    std::vector<const char*> files;
    files.reserve(paths.size());
    for (const auto& p : paths) {
      files.push_back(p.c_str());
    }
    create(files, o);
  }
  CEnv(const CEnv&) = delete;
  CEnv& operator=(const CEnv&) = delete;
  CEnv(CEnv&&) = delete;
  CEnv& operator=(CEnv&&) = delete;
  ~CEnv() { ops().destroy(m_env_); }

  [[nodiscard]] void* get() const noexcept { return m_env_; }
  [[nodiscard]] gtopt_oracle_status status() const noexcept
  {
    return m_status_;
  }
  [[nodiscard]] const std::string& last_error() const noexcept
  {
    return m_error_;
  }

private:
  void create(std::span<const char* const> files, const gtopt_oracle_options* o)
  {
    gtopt_oracle_options d {};
    gtopt_oracle_options_init(&d);
    std::array<char, 512> err {};
    m_status_ = ops().create(files.data(),
                             files.size(),
                             o != nullptr ? o : &d,
                             &m_env_,
                             err.data(),
                             err.size());
    m_error_ = err.data();
  }

  void* m_env_ {nullptr};
  gtopt_oracle_status m_status_ {GTOPT_ORACLE_E_INTERNAL};
  std::string m_error_ {};
};

gtopt_oracle_event c_event(gtopt_oracle_event_type type, double t, int64_t uid)
{
  return gtopt_oracle_event {
      .type = type, .t = t, .uid = uid, .fraction = 0.0, .r = 0.0, .x = 0.0};
}

/// The Kundur list of test_stability_env.cpp, as C events: a bolted
/// fault at bus 8 cleared by L8-9 (uid 5), a G1 trip, a line trip.
struct KundurList
{
  std::array<gtopt_oracle_event, 3> fault {
      c_event(GTOPT_ORACLE_EV_BUS_FAULT, 1.0, 8),
      c_event(GTOPT_ORACLE_EV_CLEAR_FAULT, 1.1, 8),
      c_event(GTOPT_ORACLE_EV_LINE_TRIP, 1.1, 5),
  };
  std::array<gtopt_oracle_event, 1> trip {
      c_event(GTOPT_ORACLE_EV_GENERATOR_TRIP, 1.0, 1),
  };
  std::array<gtopt_oracle_event, 1> line {
      c_event(GTOPT_ORACLE_EV_LINE_TRIP, 1.0, 3),
  };
  std::array<gtopt_oracle_contingency, 3> list {
      gtopt_oracle_contingency {.events = fault.data(), .n_events = 3},
      gtopt_oracle_contingency {.events = trip.data(), .n_events = 1},
      gtopt_oracle_contingency {.events = line.data(), .n_events = 1},
  };
};

/// The same list for StabilityEnv (the C conversion's events).
std::vector<Contingency> kundur_cpp_list()
{
  const auto ev = [](const char* type, double t)
  {
    Event e;
    e.type = type;
    e.name = type;
    e.time = t;
    return e;
  };
  auto fault = ev("bus_fault", 1.0);
  fault.bus = 8;
  auto clear = ev("clear_fault", 1.1);
  clear.bus = 8;
  auto open = ev("line_trip", 1.1);
  open.line = 5;
  auto trip = ev("generator_trip", 1.0);
  trip.generator = 1;
  auto line = ev("line_trip", 1.0);
  line.line = 3;
  return {{fault, clear, open}, {trip}, {line}};
}

gtopt_oracle_solve_options solve_options(double t_end = 8.0)
{
  gtopt_oracle_solve_options o {};
  gtopt_oracle_solve_options_init(&o);
  o.t_end = t_end;
  return o;
}

struct Solved
{
  gtopt_oracle_status status {GTOPT_ORACLE_E_INTERNAL};
  gtopt_oracle_result result {};
  std::string error {};
};

Solved c_solve(void* env,
               std::span<const gtopt_oracle_contingency> list,
               const gtopt_oracle_solve_options& o)
{
  Solved s;
  std::array<char, 512> err {};
  s.status = ops().solve(
      env, list.data(), list.size(), &o, &s.result, err.data(), err.size());
  s.error = err.data();
  return s;
}

/// bit-for-bit equality of two doubles
bool same_bits(double a, double b)
{
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

bool same_c_margin(const gtopt_oracle_margin& a, const gtopt_oracle_margin& b)
{
  return same_bits(a.value, b.value) && a.contingency == b.contingency
      && a.uid_a == b.uid_a && a.uid_b == b.uid_b && same_bits(a.t, b.t);
}

bool same_c_result(const gtopt_oracle_result& a, const gtopt_oracle_result& b)
{
  return a.stable == b.stable && same_c_margin(a.angle, b.angle)
      && same_c_margin(a.nadir, b.nadir) && same_c_margin(a.rocof, b.rocof)
      && same_c_margin(a.voltage, b.voltage) && a.has_cct == b.has_cct
      && (a.has_cct == 0 || same_c_margin(a.cct, b.cct))
      && a.shed_mw == b.shed_mw && a.tripped_mw == b.tripped_mw
      && a.steps == b.steps && a.newton == b.newton
      && a.factorizations == b.factorizations;
}

bool same_margin_cpp(const Margin& m, const gtopt_oracle_margin& c)
{
  return same_bits(m.value, c.value) && m.contingency == c.contingency
      && static_cast<std::int64_t>(m.where[0]) == c.uid_a
      && static_cast<std::int64_t>(m.where[1]) == c.uid_b && m.t == c.t;
}

std::int32_t c_lookup(void* env, gtopt_oracle_kind kind, std::int64_t uid)
{
  std::int32_t i = -7;
  REQUIRE(ops().lookup(env, kind, uid, &i) == GTOPT_ORACLE_OK);
  return i;
}

}  // namespace

TEST_CASE("oracle C table: identity and version")  // NOLINT
{
  CHECK(ops().abi == GTOPT_ORACLE_ABI);
  CHECK(std::string_view {ops().name} == "stability");
  CHECK(std::string_view {ops().version()}.contains("oracle"));
  for (const auto* fn : {reinterpret_cast<const void*>(ops().create),  // NOLINT
                         reinterpret_cast<const void*>(ops().solve)})  // NOLINT
  {
    CHECK(fn != nullptr);
  }
  // status values = EnvStatus values (one enum, two spellings)
  CHECK(to_oracle_status(EnvStatus::ok) == GTOPT_ORACLE_OK);
  CHECK(to_oracle_status(EnvStatus::abi) == GTOPT_ORACLE_E_ABI);
  CHECK(to_oracle_status(EnvStatus::state) == GTOPT_ORACLE_E_STATE);
  CHECK(to_oracle_status(EnvStatus::internal) == GTOPT_ORACLE_E_INTERNAL);
}

TEST_CASE("oracle C table: every status code is reachable")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto o = solve_options(3.0);

  SUBCASE("E_ABI: create and solve options of another ABI")
  {
    gtopt_oracle_options co {};
    gtopt_oracle_options_init(&co);
    co.abi = GTOPT_ORACLE_ABI + 1;
    const CEnv bad {&co};
    CHECK(bad.status() == GTOPT_ORACLE_E_ABI);
    CHECK(bad.get() == nullptr);
    CHECK(bad.last_error().contains("ABI"));
    co.abi = GTOPT_ORACLE_ABI;
    co.struct_size = 4;  // an older, shorter struct
    CHECK(CEnv {&co}.status() == GTOPT_ORACLE_E_ABI);
    auto so = o;
    so.abi = 0;
    CHECK(c_solve(env.get(), kl.list, so).status == GTOPT_ORACLE_E_ABI);
  }
  SUBCASE("E_INPUT: files, NULLs, options, event types")
  {
    gtopt_oracle_options co {};
    gtopt_oracle_options_init(&co);
    void* e = nullptr;
    std::array<char, 256> err {};
    const std::array<const char*, 2> missing {"/nonexistent/net.json",
                                              "/nonexistent/dyn.json"};
    CHECK(ops().create(missing.data(), 2, &co, &e, err.data(), err.size())
          == GTOPT_ORACLE_E_INPUT);
    CHECK(e == nullptr);
    CHECK(std::string_view {err.data()}.size() > 0);
    co.n_network_files = 2;  // no dynamic file
    const KundurFiles kf;
    CHECK(ops().create(kf.files.data(), 2, &co, &e, err.data(), err.size())
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().create(nullptr, 0, &co, &e, err.data(), err.size())
          == GTOPT_ORACLE_E_INPUT);
    co.n_network_files = 1;
    co.load_flow_start = 9;
    CHECK(ops().create(kf.files.data(), 2, &co, &e, err.data(), err.size())
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().create(kf.files.data(), 2, &co, nullptr, err.data(), 0)
          == GTOPT_ORACLE_E_INPUT);
    // NULL env / out / list
    std::int32_t i = 0;
    CHECK(ops().lookup(nullptr, GTOPT_ORACLE_BUS, 1, &i)
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().lookup(env.get(), GTOPT_ORACLE_BUS, 1, nullptr)
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().lookup(env.get(), static_cast<gtopt_oracle_kind>(9), 1, &i)
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().set_generators(env.get(), nullptr, nullptr, nullptr, nullptr, 1)
          == GTOPT_ORACLE_E_INPUT);
    gtopt_oracle_result r {};
    CHECK(ops().solve(env.get(), nullptr, 1, &o, &r, nullptr, 0)
          == GTOPT_ORACLE_E_INPUT);
    CHECK(ops().solve(env.get(), kl.list.data(), 1, &o, nullptr, nullptr, 0)
          == GTOPT_ORACLE_E_INPUT);
    // invalid solve options, an unknown event type, a missing target
    auto so = o;
    so.t_end = -1.0;
    CHECK(c_solve(env.get(), kl.list, so).status == GTOPT_ORACLE_E_INPUT);
    so = o;
    so.solver = 7;
    CHECK(c_solve(env.get(), kl.list, so).status == GTOPT_ORACLE_E_INPUT);
    const std::array bad_type {gtopt_oracle_event {
        .type = 99,
        .t = 1.0,
        .uid = 1,
        .fraction = 0.0,
        .r = 0.0,
        .x = 0.0,
    }};
    const std::array bad_list {
        gtopt_oracle_contingency {.events = bad_type.data(), .n_events = 1}};
    const auto s = c_solve(env.get(), bad_list, o);
    CHECK(s.status == GTOPT_ORACLE_E_INPUT);
    CHECK(s.error.contains("type 99"));
    // gradients on with a result of another length
    so = o;
    so.gradients = 1;
    gtopt_oracle_result rg {};
    rg.n_grad = 3;
    CHECK(ops().solve(env.get(), kl.list.data(), 1, &so, &rg, nullptr, 0)
          == GTOPT_ORACLE_E_INPUT);
  }
  SUBCASE("E_LOOKUP: an unknown uid, in lookup and in a contingency")
  {
    std::int32_t i = 0;
    CHECK(ops().lookup(env.get(), GTOPT_ORACLE_BUS, 999, &i)
          == GTOPT_ORACLE_E_LOOKUP);
    CHECK(i == -1);
    CHECK(ops().lookup(env.get(), GTOPT_ORACLE_GENERATOR, 9, &i)
          == GTOPT_ORACLE_E_LOOKUP);
    CHECK(c_lookup(env.get(), GTOPT_ORACLE_BRANCH, 5) == 4);
    CHECK(c_lookup(env.get(), GTOPT_ORACLE_DEMAND, 2) == 1);
    const std::array ghost {
        c_event(GTOPT_ORACLE_EV_LINE_TRIP, 1.0, 77),
    };
    const std::array list {
        gtopt_oracle_contingency {.events = ghost.data(), .n_events = 1}};
    const auto s = c_solve(env.get(), list, o);
    CHECK(s.status == GTOPT_ORACLE_E_LOOKUP);
    CHECK(s.error.contains("77"));
  }
  SUBCASE("E_INDEX: setters and gradient generators out of range")
  {
    const std::array<std::int32_t, 1> bad {17};
    const std::array<double, 1> one {0.5};
    CHECK(ops().set_generators(
              env.get(), bad.data(), one.data(), one.data(), nullptr, 1)
          == GTOPT_ORACLE_E_INDEX);
    CHECK(ops().set_demands(
              env.get(), bad.data(), one.data(), one.data(), nullptr, 1)
          == GTOPT_ORACLE_E_INDEX);
    CHECK(
        ops().set_bus_voltages(env.get(), bad.data(), one.data(), one.data(), 1)
        == GTOPT_ORACLE_E_INDEX);
    const std::array<std::int32_t, 1> on {1};
    CHECK(ops().set_branch_status(env.get(), bad.data(), on.data(), 1)
          == GTOPT_ORACLE_E_INDEX);
    CHECK(ops().set_gradient_generators(env.get(), bad.data(), 1)
          == GTOPT_ORACLE_E_INDEX);
    // a refused setter leaves the point (and the state) as it was
    CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  }
  SUBCASE("E_LOAD_FLOW: a point the load flow cannot reach")
  {
    const std::array<std::int32_t, 2> d {0, 1};
    const std::array<double, 2> p {60.0, 60.0};  // 54 GW on 2.8 GW of units
    const std::array<double, 2> q {0.0, 0.0};
    REQUIRE(
        ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 2)
        == GTOPT_ORACLE_OK);
    std::array<char, 512> err {};
    CHECK(ops().initialize(env.get(), err.data(), err.size())
          == GTOPT_ORACLE_E_LOAD_FLOW);
    CHECK(std::string_view {err.data()}.contains("load flow"));
    // failed: solve and snapshot refused until a setter / restore
    CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_E_STATE);
    CHECK(ops().snapshot(env.get()) == GTOPT_ORACLE_E_STATE);
  }
  SUBCASE("E_INIT: a unit beyond its governor's valve limit")
  {
    // G1 at 1.05 x its 900 MVA base (945 MW; the slack G3 drops to
    // ~490 MW, the load flow holds): beyond TGOV1 VMAX = 1
    const std::array<std::int32_t, 1> g {0};
    const std::array<double, 1> p {1.05};
    const std::array<double, 1> q {0.0};
    REQUIRE(ops().set_generators(
                env.get(), g.data(), p.data(), q.data(), nullptr, 1)
            == GTOPT_ORACLE_OK);
    std::array<char, 512> err {};
    CHECK_MESSAGE(ops().initialize(env.get(), err.data(), err.size())
                      == GTOPT_ORACLE_E_INIT,
                  std::string {err.data()});
    CHECK_MESSAGE(std::string_view {err.data()}.contains("VMAX"),
                  std::string {err.data()});
  }
  SUBCASE("E_SOLVE: the integrator cannot advance")
  {
    auto so = o;
    so.rtol = 1e-300;  // no step meets it: below h_min
    so.atol = 1e-300;
    const auto s = c_solve(env.get(), kl.list, so);
    CHECK(s.status == GTOPT_ORACLE_E_SOLVE);
    CHECK_FALSE(s.error.empty());
    // the env stays usable
    CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  }
  SUBCASE("E_STATE: the call order")
  {
    CHECK(ops().restore(env.get()) == GTOPT_ORACLE_E_STATE);  // no snapshot
    const std::array<std::int32_t, 1> d {0};
    const std::array<double, 1> p {1.0};
    const std::array<double, 1> q {0.1};
    REQUIRE(
        ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 1)
        == GTOPT_ORACLE_OK);
    const auto s = c_solve(env.get(), kl.list, o);
    CHECK(s.status == GTOPT_ORACLE_E_STATE);
    CHECK(s.error.contains("initialize"));
    CHECK(ops().snapshot(env.get()) == GTOPT_ORACLE_E_STATE);
    REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
    CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  }
  SUBCASE("E_MEMORY: an allocation that cannot succeed")
  {
    const std::array<std::int32_t, 1> g {0};
    // reserved before any index is read: never a read past the array
    CHECK(ops().set_gradient_generators(
              env.get(), g.data(), std::numeric_limits<std::size_t>::max() / 8)
          == GTOPT_ORACLE_E_MEMORY);
  }
  SUBCASE("E_MEMORY / E_INTERNAL: exceptions never cross the boundary")
  {
    std::array<char, 64> err {};
    CHECK(detail::oracle_guard(err.data(),
                               err.size(),
                               []() -> gtopt_oracle_status
                               { throw std::bad_alloc {}; })
          == GTOPT_ORACLE_E_MEMORY);
    CHECK(detail::oracle_guard(err.data(),
                               err.size(),
                               []() -> gtopt_oracle_status
                               { throw std::runtime_error {"boom"}; })
          == GTOPT_ORACLE_E_INTERNAL);
    CHECK(std::string_view {err.data()} == "boom");
    CHECK(detail::oracle_guard(
              err.data(),
              err.size(),
              []() -> gtopt_oracle_status
              {
                throw 3;  // NOLINT(bugprone-std-exception-baseclass)
              })
          == GTOPT_ORACLE_E_INTERNAL);
    CHECK(std::string_view {err.data()} == "unknown exception");
    // a long message is truncated, NUL-terminated
    std::array<char, 4> small {'x', 'x', 'x', 'x'};
    detail::oracle_write_error(small.data(), small.size(), "abcdef");
    CHECK(std::string_view {small.data()} == "abc");
    detail::oracle_write_error(nullptr, 0, "ignored");
  }
}

TEST_CASE("oracle C table: state machine and snapshot / restore")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto o = solve_options(5.0);
  // create leaves the env ready at the case's point
  const auto a = c_solve(env.get(), kl.list, o);
  REQUIRE_MESSAGE(a.status == GTOPT_ORACLE_OK, a.error);
  REQUIRE(ops().snapshot(env.get()) == GTOPT_ORACLE_OK);
  // another point: dirty -> initialize -> ready, other margins
  const std::array<std::int32_t, 1> d {1};
  const std::array<double, 1> p {1800.0 / 900.0};
  const std::array<double, 1> q {100.0 / 900.0};
  REQUIRE(ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 1)
          == GTOPT_ORACLE_OK);
  REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
  const auto b = c_solve(env.get(), kl.list, o);
  REQUIRE_MESSAGE(b.status == GTOPT_ORACLE_OK, b.error);
  CHECK_FALSE(same_c_result(a.result, b.result));
  // restore from any state: back to the snapshot, bit for bit
  REQUIRE(ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 1)
          == GTOPT_ORACLE_OK);
  REQUIRE(ops().restore(env.get()) == GTOPT_ORACLE_OK);
  const auto c = c_solve(env.get(), kl.list, o);
  REQUIRE(c.status == GTOPT_ORACLE_OK);
  CHECK(same_c_result(a.result, c.result));
  // a second snapshot replaces the first (one slot in C)
  REQUIRE(ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 1)
          == GTOPT_ORACLE_OK);
  REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
  REQUIRE(ops().snapshot(env.get()) == GTOPT_ORACLE_OK);
  REQUIRE(ops().restore(env.get()) == GTOPT_ORACLE_OK);
  CHECK(same_c_result(b.result, c_solve(env.get(), kl.list, o).result));
  // branch status and bus voltages are setters like the others
  const std::array<std::int32_t, 1> br {
      c_lookup(env.get(), GTOPT_ORACLE_BRANCH, 4)};
  const std::array<std::int32_t, 1> off {0};
  REQUIRE(ops().set_branch_status(env.get(), br.data(), off.data(), 1)
          == GTOPT_ORACLE_OK);
  CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_E_STATE);
  REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
  CHECK(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  CHECK(ops().workspace_bytes(env.get()) > 0);
  CHECK(ops().workspace_bytes(nullptr) == 0);
  ops().destroy(nullptr);  // allowed
}

TEST_CASE("oracle C table = StabilityEnv, bit for bit")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  auto o = solve_options(8.0);
  const auto c = c_solve(env.get(), kl.list, o);
  REQUIRE_MESSAGE(c.status == GTOPT_ORACLE_OK, c.error);

  auto lc = gtopt::stab::test::load_case("kundur_k2a/k2a.json",
                                         "kundur_edac/k2a_edac.dyn.json");
  lc.dyn.event_array.clear();
  auto cpp_env = StabilityEnv::build(lc.net, lc.dyn);
  REQUIRE_MESSAGE(cpp_env.has_value(), gtopt::stab::test::error_of(cpp_env));
  OracleOptions co;
  co.t_end = 8.0;
  const auto list = kundur_cpp_list();
  const auto r = (*cpp_env)->solve(list, co);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  CHECK((r->stable ? 1 : 0) == c.result.stable);
  CHECK(same_margin_cpp(r->angle, c.result.angle));
  CHECK(same_margin_cpp(r->nadir, c.result.nadir));
  CHECK(same_margin_cpp(r->rocof, c.result.rocof));
  CHECK(same_margin_cpp(r->voltage, c.result.voltage));
  CHECK(r->shed_mw == c.result.shed_mw);
  CHECK(r->tripped_mw == c.result.tripped_mw);
  CHECK(r->stats.steps == c.result.steps);
  CHECK(c.result.numeric_bytes == r->stats.numeric_bytes);
  CHECK(c.result.numeric_bytes > 0);
  // the G1 trip sets the nadir; the fault the angle margin
  CHECK(c.result.nadir.contingency == 1);
  CHECK(c.result.has_cct == 0);
}

TEST_CASE(
    "oracle: contingency list, per-contingency margins, early stop")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto o = solve_options(8.0);
  const auto all = c_solve(env.get(), kl.list, o);
  REQUIRE_MESSAGE(all.status == GTOPT_ORACLE_OK, all.error);
  // each margin is the minimum over the contingencies, and the one that
  // sets it gives it alone (same value, same time)
  std::array<gtopt_oracle_result, 3> one {};
  for (std::size_t k = 0; k < kl.list.size(); ++k) {
    const auto s = c_solve(env.get(), std::span {kl.list}.subspan(k, 1), o);
    REQUIRE(s.status == GTOPT_ORACLE_OK);
    one.at(k) = s.result;
  }
  const auto check_min = [&](auto field)
  {
    const auto& m = all.result.*field;
    double lo = std::numeric_limits<double>::infinity();
    for (const auto& r : one) {
      lo = std::min(lo, (r.*field).value);
    }
    CHECK(m.value == lo);
    REQUIRE(m.contingency >= 0);
    const auto& alone = one.at(static_cast<std::size_t>(m.contingency)).*field;
    CHECK(alone.value == m.value);
    CHECK(alone.t == m.t);
    CHECK(alone.contingency == 0);  // index in its own one-element list
  };
  check_min(&gtopt_oracle_result::angle);
  check_min(&gtopt_oracle_result::nadir);
  check_min(&gtopt_oracle_result::rocof);
  check_min(&gtopt_oracle_result::voltage);
  // an empty list: no event, the flat case (every margin positive)
  const auto flat = c_solve(env.get(), {}, solve_options(3.0));
  REQUIRE(flat.status == GTOPT_ORACLE_OK);
  CHECK(flat.result.stable == 1);
  CHECK(flat.result.tripped_mw == 0.0);
  // early stop: the same verdict and margins as the full run
  auto full_o = o;
  full_o.early_stop = 0;
  const auto full = c_solve(env.get(), kl.list, full_o);
  REQUIRE(full.status == GTOPT_ORACLE_OK);
  CHECK(full.result.stable == all.result.stable);
  CHECK(full.result.angle.value
        == doctest::Approx(all.result.angle.value).epsilon(1e-9));
  CHECK(full.result.nadir.value
        == doctest::Approx(all.result.nadir.value).epsilon(1e-9));
  CHECK(full.result.rocof.value
        == doctest::Approx(all.result.rocof.value).epsilon(1e-9));
  CHECK(full.result.voltage.value
        == doctest::Approx(all.result.voltage.value).epsilon(1e-6));
  CHECK(full.result.steps >= all.result.steps);
  MESSAGE(std::format("early stop: steps {} vs {} (full)",
                      all.result.steps,
                      full.result.steps));
}

TEST_CASE("oracle: determinism across histories and threads")  // NOLINT
{
  const KundurList kl;
  const auto o = solve_options(5.0);
  gtopt_oracle_result ref {};
  {
    CEnv fresh;
    REQUIRE(fresh.status() == GTOPT_ORACLE_OK);
    const auto s = c_solve(fresh.get(), kl.list, o);
    REQUIRE(s.status == GTOPT_ORACLE_OK);
    ref = s.result;
  }
  SUBCASE("an env after ten other points and branch states")
  {
    CEnv env;
    REQUIRE(env.status() == GTOPT_ORACLE_OK);
    const std::array<std::int32_t, 2> d {0, 1};
    const std::array<std::int32_t, 1> br {
        c_lookup(env.get(), GTOPT_ORACLE_BRANCH, 4)};
    for (int k = 0; k < 10; ++k) {
      const double s = 0.97 + (0.006 * k);
      const std::array<double, 2> p {s * 967.0 / 900.0, s * 1767.0 / 900.0};
      const std::array<double, 2> q {100.0 / 900.0, 100.0 / 900.0};
      REQUIRE(
          ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 2)
          == GTOPT_ORACLE_OK);
      const std::array<std::int32_t, 1> st {k % 2};
      REQUIRE(ops().set_branch_status(env.get(), br.data(), st.data(), 1)
              == GTOPT_ORACLE_OK);
      REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
      REQUIRE(c_solve(env.get(), std::span {kl.list}.first(1), o).status
              == GTOPT_ORACLE_OK);
    }
    // back to the case's point
    const std::array<double, 2> p {967.0 / 900.0, 1767.0 / 900.0};
    const std::array<double, 2> q {100.0 / 900.0, 100.0 / 900.0};
    REQUIRE(
        ops().set_demands(env.get(), d.data(), p.data(), q.data(), nullptr, 2)
        == GTOPT_ORACLE_OK);
    const std::array<std::int32_t, 1> on {1};
    REQUIRE(ops().set_branch_status(env.get(), br.data(), on.data(), 1)
            == GTOPT_ORACLE_OK);
    REQUIRE(ops().initialize(env.get(), nullptr, 0) == GTOPT_ORACLE_OK);
    const auto s = c_solve(env.get(), kl.list, o);
    REQUIRE(s.status == GTOPT_ORACLE_OK);
    // p / 900 * 900 may round in the last bit: identical to round-off
    CHECK(s.result.stable == ref.stable);
    CHECK(s.result.nadir.value == doctest::Approx(ref.nadir.value));
    CHECK(s.result.angle.value == doctest::Approx(ref.angle.value));
  }
  SUBCASE("the same query on 1, 2 and 4 threads: bit for bit")
  {
    for (const int n_threads : {1, 2, 4}) {
      CAPTURE(n_threads);
      std::vector<gtopt_oracle_result> got(static_cast<std::size_t>(n_threads));
      std::vector<int> ok(got.size(), 0);
      {
        std::vector<std::jthread> workers;
        workers.reserve(got.size());
        for (std::size_t t = 0; t < got.size(); ++t) {
          workers.emplace_back(
              [&, t]
              {
                CEnv env;  // one env per worker (§5)
                if (env.status() != GTOPT_ORACLE_OK) {
                  return;
                }
                // a history of its own before the query
                (void)c_solve(
                    env.get(), std::span {kl.list}.last((t % 3) + 1), o);
                const auto s = c_solve(env.get(), kl.list, o);
                ok[t] = s.status == GTOPT_ORACLE_OK ? 1 : 0;
                got[t] = s.result;
              });
        }
      }
      for (std::size_t t = 0; t < got.size(); ++t) {
        CHECK(ok[t] == 1);
        CHECK(same_c_result(ref, got[t]));
      }
    }
  }
}

TEST_CASE("oracle C table: a point is what the caller lists")  // NOLINT
{
  // the contract of repeated queries (docs/stability-env.md §2): a setter
  // changes the elements it lists and nothing else, also not the service
  // state when `in_service` is NULL; so the host sends whole vectors with
  // explicit zeros and explicit states
  const KundurList kl;
  const auto trip = std::span {kl.list}.subspan(1, 1);
  const auto o = solve_options(8.0);
  const std::array<double, 2> pd {0.7 * 967.0 / 900.0, 0.7 * 1767.0 / 900.0};
  const std::array<double, 2> qd {0.7 * 100.0 / 900.0, 0.7 * 100.0 / 900.0};
  const auto solve_point =
      [&](CEnv& env, double p2, const std::array<std::int32_t, 4>* on)
  {
    std::array<std::int32_t, 2> d {};
    std::array<std::int32_t, 4> g {};
    for (std::size_t k = 0; k < d.size(); ++k) {
      d.at(k) = c_lookup(
          env.get(), GTOPT_ORACLE_DEMAND, static_cast<std::int64_t>(k) + 1);
    }
    for (std::size_t k = 0; k < g.size(); ++k) {
      g.at(k) = c_lookup(
          env.get(), GTOPT_ORACLE_GENERATOR, static_cast<std::int64_t>(k) + 1);
    }
    REQUIRE(ops().set_demands(
                env.get(), d.data(), pd.data(), qd.data(), nullptr, d.size())
            == GTOPT_ORACLE_OK);
    const std::array<double, 4> p {0.5, p2, 0.0, 750.0 / 900.0};
    const std::array<double, 4> q {};
    REQUIRE(ops().set_generators(env.get(),
                                 g.data(),
                                 p.data(),
                                 q.data(),
                                 on != nullptr ? on->data() : nullptr,
                                 g.size())
            == GTOPT_ORACLE_OK);
    std::array<char, 512> err {};
    REQUIRE_MESSAGE(
        ops().initialize(env.get(), err.data(), err.size()) == GTOPT_ORACLE_OK,
        std::string {err.data()});
    const auto s = c_solve(env.get(), trip, o);
    REQUIRE_MESSAGE(s.status == GTOPT_ORACLE_OK, s.error);
    return s.result;
  };
  const std::array<std::int32_t, 4> all {1, 1, 1, 1};
  const std::array<std::int32_t, 4> g2_out {1, 0, 1, 1};
  const auto fresh = [&](double p2, const std::array<std::int32_t, 4>& on)
  {
    CEnv env;
    REQUIRE(env.status() == GTOPT_ORACLE_OK);
    return solve_point(env, p2, &on);
  };
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const auto on = solve_point(env, 0.5, &all);
  const auto zero = solve_point(env, 0.0, &all);
  const auto out = solve_point(env, 0.0, &g2_out);
  CHECK(same_c_result(on, fresh(0.5, all)));
  CHECK(same_c_result(zero, fresh(0.0, all)));
  CHECK(same_c_result(out, fresh(0.0, g2_out)));
  // 0 MW in service and out of service are two systems, here with
  // opposite verdicts
  CHECK(zero.stable != out.stable);
  // NULL is "unchanged": 450 MW listed for a unit the last point left out
  // of service is still that outage
  const auto stale = solve_point(env, 0.5, nullptr);
  CHECK(same_c_margin(stale.angle, out.angle));
  CHECK_FALSE(same_c_margin(stale.angle, on.angle));
  CHECK(same_c_result(solve_point(env, 0.5, &all), on));
}

TEST_CASE("oracle: gradients by finite differences")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  // the G1 trip alone: its nadir margin grows when G1 produces less
  const KundurList kl;
  const auto trip = std::span {kl.list}.subspan(1, 1);
  const std::array<std::int32_t, 2> gens {
      c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 1),
      c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 2)};
  // a point that survives G1 or G2 out of service (the state
  // perturbation of each gradient generator): the slack G3 alone takes
  // the lost output, so every single-unit outage of the case's own point
  // (2734 MW of load) fails (G2 / G4: no load flow; G1: G3's EFD 3.9
  // beyond EMAX 3), and so does G1 out at loads x0.8 with G1 = G4 =
  // 675 MW, G2 = 180 MW (no load flow).  Loads at 0.7 (1914 MW), G1 =
  // G2 = 450 MW, G4 = 750 MW: the point, G1 +/- 45 MW, G1 out and G2
  // out all pass gtopt_dyn --check (load flow and initialisation).
  {
    const std::array<std::int32_t, 2> d {
        c_lookup(env.get(), GTOPT_ORACLE_DEMAND, 1),
        c_lookup(env.get(), GTOPT_ORACLE_DEMAND, 2)};
    const std::array<double, 2> pd {0.7 * 967.0 / 900.0, 0.7 * 1767.0 / 900.0};
    const std::array<double, 2> qd {0.7 * 100.0 / 900.0, 0.7 * 100.0 / 900.0};
    REQUIRE(
        ops().set_demands(env.get(), d.data(), pd.data(), qd.data(), nullptr, 2)
        == GTOPT_ORACLE_OK);
    const std::array<std::int32_t, 3> g {
        gens[0], gens[1], c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 4)};
    const std::array<double, 3> pg {
        450.0 / 900.0, 450.0 / 900.0, 750.0 / 900.0};
    const std::array<double, 3> qg {0.0, 0.0, 0.0};
    REQUIRE(ops().set_generators(
                env.get(), g.data(), pg.data(), qg.data(), nullptr, 3)
            == GTOPT_ORACLE_OK);
    std::array<char, 512> err {};
    REQUIRE_MESSAGE(
        ops().initialize(env.get(), err.data(), err.size()) == GTOPT_ORACLE_OK,
        std::string {err.data()});
  }
  REQUIRE(ops().set_gradient_generators(env.get(), gens.data(), 2)
          == GTOPT_ORACLE_OK);
  const auto grads = [&](double dp)
  {
    // tight tolerances: the nadir is the minimum over the accepted
    // steps, so its step-size noise must stay well below dp's effect
    auto o = solve_options(8.0);
    o.rtol = 1e-6;
    o.atol = 1e-8;
    o.gradients = 1;
    o.gradient_dp = dp;
    std::array<double, 2> angle {};
    std::array<double, 2> nadir {};
    std::array<double, 2> nadir_st {};
    std::array<double, 2> voltage_st {};
    gtopt_oracle_result r {};
    r.n_grad = 2;
    r.d_angle_dp = angle.data();
    r.d_nadir_dp = nadir.data();
    r.d_nadir_dst = nadir_st.data();
    r.d_voltage_dst = voltage_st.data();
    std::array<char, 256> err {};
    const auto s =
        ops().solve(env.get(), trip.data(), 1, &o, &r, err.data(), err.size());
    REQUIRE_MESSAGE(s == GTOPT_ORACLE_OK, std::string {err.data()});
    return std::tuple {r, nadir, nadir_st, voltage_st};
  };
  // ±0.05 p.u. = ±45 MW of G1 (900 MVA base)
  const auto [r1, n1, st1, vst1] = grads(5e-2);
  const auto [r2, n2, st2, vst2] = grads(-5e-2);
  // central difference with the forward / backward pair
  const double central = 0.5 * (n1[0] + n2[0]);
  MESSAGE(
      std::format("d nadir / d p_G1: forward {:.4f} backward {:.4f} "
                  "Hz/p.u.; d nadir / d state_G2 {:.4f} Hz; d voltage / d "
                  "state_G2 {:.4f} p.u.",
                  n1[0],
                  n2[0],
                  st1[1],
                  vst1[1]));
  CHECK(n1[0] < 0.0);  // more G1 output, a deeper nadir when it trips
  CHECK(n2[0] < 0.0);
  CHECK(n1[0] == doctest::Approx(central).epsilon(0.25));
  // the env is back at its point: the same answer without gradients
  // (the same tolerances as the gradient runs)
  auto po = solve_options(8.0);
  po.rtol = 1e-6;
  po.atol = 1e-8;
  const auto plain = c_solve(env.get(), trip, po);
  REQUIRE(plain.status == GTOPT_ORACLE_OK);
  CHECK(same_c_margin(plain.result.nadir, r1.nadir));
  CHECK(same_c_margin(plain.result.angle, r1.angle));
  // the state gradient is margin(G2 out of service) - margin(in
  // service), G1 tripping at 1 s.  G2 out: the load flow moves its
  // 450 MW to the slack G3 (294 -> 763 MW; G4 750 MW), G2 is tripped at
  // t = 0 with 0 MW, and after the G1 trip area 1 has no unit left to
  // hold its voltages.  The loads are constant impedance (the default
  // ZIP), so they fall with V^2: at the nadir B7 is at 0.84 p.u. (1.05
  // before) and B9 at 0.93 (1.02); L1 + L2 drop by ~430 MW of the 450 MW
  // lost and the governors pick up only ~58 MW.  With G2 in, G2 holds
  // area 1 (B7 1.01, B9 1.00 at the nadir): the loads drop ~120 MW and
  // G2 + G3 + G4 pick up ~360 MW (R = 0.05, TGOV1 T1 0.5 s, T2/T3
  // 1/2 s, H 6.5 / 6.5 / 6.175 / 6.175 s on 900 MVA).  COI nadir (no
  // EDAC stage operates in either run): 49.48 Hz with G2 in, 49.86 Hz
  // with G2 out, so the nadir margin GROWS by +0.38 Hz: d nadir /
  // d state_G2 > 0.  The idea behind an earlier "< 0" (less inertia
  // and governor response, a deeper nadir) is wrong for this case: it
  // ignores the voltage-dependent load.  The price shows in the voltage
  // margin, which falls (min |V| after the 1 s recovery: 0.95 -> 0.83
  // p.u.): d voltage / d state_G2 < 0.
  REQUIRE(std::isfinite(st1[1]));
  CHECK(st1[1] > 0.0);
  CHECK(vst1[1] < 0.0);
  {
    const std::array<std::int32_t, 1> g2 {gens[1]};
    const std::array<double, 1> p2 {450.0 / 900.0};
    const std::array<double, 1> q2 {0.0};
    const auto set_g2 = [&](std::int32_t in_service)
    {
      const std::array<std::int32_t, 1> on {in_service};
      REQUIRE(ops().set_generators(
                  env.get(), g2.data(), p2.data(), q2.data(), on.data(), 1)
              == GTOPT_ORACLE_OK);
      std::array<char, 512> err {};
      REQUIRE_MESSAGE(ops().initialize(env.get(), err.data(), err.size())
                          == GTOPT_ORACLE_OK,
                      std::string {err.data()});
    };
    set_g2(0);
    const auto out = c_solve(env.get(), trip, po);
    REQUIRE_MESSAGE(out.status == GTOPT_ORACLE_OK, out.error);
    set_g2(1);
    CHECK(st1[1]
          == doctest::Approx(out.result.nadir.value - plain.result.nadir.value)
                 .epsilon(1e-6));
    CHECK(st2[1] == doctest::Approx(st1[1]).epsilon(1e-6));
    CHECK(vst2[1] == doctest::Approx(vst1[1]).epsilon(1e-6));
  }
}

TEST_CASE(
    "oracle: constant-power loads give the textbook state gradient")  // NOLINT
{
  // The twin of "gradients by finite differences" with constant-power
  // loads (ZIP pp = qp = 1, zip_constant_power.dyn.json): it pins the
  // load-model dependence of d nadir / d state_G2.  UFLS is off
  // (k2a_trip.dyn.json = k2a_edac.dyn.json without protection_files; a
  // dyn overlay cannot remove an array entry), so the nadir is the
  // governor / inertia response, not capped by shedding.  The point of
  // the constant-impedance test (loads x0.7) does not work here: with G2
  // out and G1 tripped, area 1 has no unit, B7 falls to 0.33 p.u. and
  // below vlow = 0.7 the constant-power share becomes constant
  // impedance (PSS/E PQBRAK), so the load drops and the nadir rises
  // (+0.23 Hz).  A lighter point: loads x0.5 (1367 MW), G1 = G2 = G4 =
  // 350 MW, G3 the slack (337 MW; 696 MW with G2 out).  gtopt_dyn,
  // rtol 1e-6, t_end 8 s, G1 trip at 1 s (both load flows pass --check):
  //
  //                     G2 in               G2 out
  //   COI nadir         49.484 Hz @ 2.88 s  49.221 Hz @ 4.62 s
  //   nadir margin      0.684 Hz            0.421 Hz
  //   min |V| (>= 2 s)  0.957 (B4)          0.454 (B7 @ 2.00 s)
  //   V B7 / B9 nadir   1.00 / 1.00         0.65 / 0.94
  //   governors at the  G2 350->466, G3     G3 696->841, G4
  //   nadir [MW]        337->446, G4        350->520
  //                     350->460
  //   UFLS              off (none)          off (none)
  //
  // d nadir / d state_G2 = -0.263 Hz < 0: less inertia and governor
  // response, a deeper nadir.  It is mostly but not purely that physics:
  // with G2 out B7 still dips to 0.45 p.u. at 2.0 s and stays below
  // vlow (0.65 at the nadir, 0.62 at 8 s), so L1 (484 MW) runs as
  // constant impedance and gives back ~70 MW at the nadir; L2 (B9
  // 0.94) stays constant power.  The voltage margin falls too.
  const std::vector<std::string> files {
      case_path("kundur_k2a/k2a.json").string(),
      case_path("kundur_edac/k2a_trip.dyn.json").string(),
      case_path("kundur_edac/zip_constant_power.dyn.json").string(),
  };
  CEnv env {files};
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto trip = std::span {kl.list}.subspan(1, 1);
  const std::int32_t g2 = c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 2);
  {
    const std::array<std::int32_t, 2> d {
        c_lookup(env.get(), GTOPT_ORACLE_DEMAND, 1),
        c_lookup(env.get(), GTOPT_ORACLE_DEMAND, 2),
    };
    const std::array<double, 2> pd {
        0.5 * 967.0 / 900.0,
        0.5 * 1767.0 / 900.0,
    };
    const std::array<double, 2> qd {
        0.5 * 100.0 / 900.0,
        0.5 * 100.0 / 900.0,
    };
    REQUIRE(
        ops().set_demands(env.get(), d.data(), pd.data(), qd.data(), nullptr, 2)
        == GTOPT_ORACLE_OK);
    const std::array<std::int32_t, 3> g {
        c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 1),
        g2,
        c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 4),
    };
    const std::array<double, 3> pg {
        350.0 / 900.0,
        350.0 / 900.0,
        350.0 / 900.0,
    };
    const std::array<double, 3> qg {0.0, 0.0, 0.0};
    REQUIRE(ops().set_generators(
                env.get(), g.data(), pg.data(), qg.data(), nullptr, 3)
            == GTOPT_ORACLE_OK);
    std::array<char, 512> err {};
    REQUIRE_MESSAGE(
        ops().initialize(env.get(), err.data(), err.size()) == GTOPT_ORACLE_OK,
        std::string {err.data()});
  }
  const std::array<std::int32_t, 1> gens {g2};
  REQUIRE(ops().set_gradient_generators(env.get(), gens.data(), 1)
          == GTOPT_ORACLE_OK);
  auto po = solve_options(8.0);
  po.rtol = 1e-6;
  po.atol = 1e-8;
  auto o = po;
  o.gradients = 1;
  std::array<double, 1> nadir {};
  std::array<double, 1> nadir_st {};
  std::array<double, 1> voltage_st {};
  gtopt_oracle_result r {};
  r.n_grad = 1;
  r.d_nadir_dp = nadir.data();
  r.d_nadir_dst = nadir_st.data();
  r.d_voltage_dst = voltage_st.data();
  std::array<char, 256> err {};
  const auto s =
      ops().solve(env.get(), trip.data(), 1, &o, &r, err.data(), err.size());
  REQUIRE_MESSAGE(s == GTOPT_ORACLE_OK, std::string {err.data()});
  MESSAGE(
      std::format("constant power: d nadir / d state_G2 {:.4f} Hz; "
                  "d voltage / d state_G2 {:.4f} p.u.",
                  nadir_st[0],
                  voltage_st[0]));
  REQUIRE(std::isfinite(nadir_st[0]));
  CHECK(nadir_st[0] < 0.0);
  CHECK(voltage_st[0] < 0.0);
  CHECK(r.shed_mw == doctest::Approx(0.0));
  // the gradient is the difference of two plain solves (G2 in / out)
  const auto plain = c_solve(env.get(), trip, po);
  REQUIRE_MESSAGE(plain.status == GTOPT_ORACLE_OK, plain.error);
  CHECK(same_c_margin(plain.result.nadir, r.nadir));
  const std::array<double, 1> p2 {350.0 / 900.0};
  const std::array<double, 1> q2 {0.0};
  const auto set_g2 = [&](std::int32_t in_service)
  {
    const std::array<std::int32_t, 1> on {in_service};
    REQUIRE(ops().set_generators(
                env.get(), gens.data(), p2.data(), q2.data(), on.data(), 1)
            == GTOPT_ORACLE_OK);
    std::array<char, 512> e {};
    REQUIRE_MESSAGE(
        ops().initialize(env.get(), e.data(), e.size()) == GTOPT_ORACLE_OK,
        std::string {e.data()});
  };
  set_g2(0);
  const auto out = c_solve(env.get(), trip, po);
  REQUIRE_MESSAGE(out.status == GTOPT_ORACLE_OK, out.error);
  set_g2(1);
  CHECK(nadir_st[0]
        == doctest::Approx(out.result.nadir.value - plain.result.nadir.value)
               .epsilon(1e-6));
  CHECK(
      voltage_st[0]
      == doctest::Approx(out.result.voltage.value - plain.result.voltage.value)
             .epsilon(1e-6));
  CHECK(out.result.nadir.value < plain.result.nadir.value);
}

TEST_CASE("oracle: a gradient point the load flow cannot reach")  // NOLINT
{
  // the case's own point: G2 out of service leaves 700 MW to the slack
  // G3 and the load flow fails.  The solve says so (E_LOAD_FLOW, naming
  // the generator and the perturbation), never OK with NaN gradients and
  // never an exception; the env stays usable at its point.
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto trip = std::span {kl.list}.subspan(1, 1);
  const auto o0 = solve_options(8.0);
  const auto before = c_solve(env.get(), trip, o0);
  REQUIRE(before.status == GTOPT_ORACLE_OK);
  const std::array<std::int32_t, 1> gens {
      c_lookup(env.get(), GTOPT_ORACLE_GENERATOR, 2)};
  REQUIRE(ops().set_gradient_generators(env.get(), gens.data(), 1)
          == GTOPT_ORACLE_OK);
  auto o = solve_options(8.0);
  o.gradients = 1;
  std::array<double, 1> nadir {};
  std::array<double, 1> nadir_st {};
  gtopt_oracle_result r {};
  r.n_grad = 1;
  r.d_nadir_dp = nadir.data();
  r.d_nadir_dst = nadir_st.data();
  std::array<char, 512> err {};
  const auto s =
      ops().solve(env.get(), trip.data(), 1, &o, &r, err.data(), err.size());
  CHECK_MESSAGE(s == GTOPT_ORACLE_E_LOAD_FLOW, std::string {err.data()});
  const std::string_view msg {err.data()};
  CHECK_MESSAGE(msg.contains("generator uid 2 out of service"),
                std::string {msg});
  CHECK_MESSAGE(msg.contains("load flow"), std::string {msg});
  // back at its point: the same answer as before the gradient request
  const auto after = c_solve(env.get(), trip, o0);
  REQUIRE(after.status == GTOPT_ORACLE_OK);
  CHECK(same_c_result(before.result, after.result));
  // the outage is only computed for whom asks for it: with the state
  // arrays NULL the injection gradient of the same unit is answered
  r.d_nadir_dst = nullptr;
  nadir[0] = std::numeric_limits<double>::quiet_NaN();
  const auto dp_only =
      ops().solve(env.get(), trip.data(), 1, &o, &r, err.data(), err.size());
  REQUIRE_MESSAGE(dp_only == GTOPT_ORACLE_OK, std::string {err.data()});
  CHECK(std::isfinite(nadir[0]));
}

TEST_CASE("oracle: generation_reduce, fraction 0 is the whole unit")  // NOLINT
{
  // the ABI's own convention (oracle_plugin.h), not a missing value
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const auto run = [&](double fraction)
  {
    std::array ev {c_event(GTOPT_ORACLE_EV_GENERATION_REDUCE, 1.0, 1)};
    ev[0].fraction = fraction;
    const std::array one {
        gtopt_oracle_contingency {.events = ev.data(), .n_events = 1},
    };
    return c_solve(env.get(), one, solve_options(3.0));
  };
  const auto whole = run(0.0);
  const auto same = run(1.0);
  REQUIRE_MESSAGE(whole.status == GTOPT_ORACLE_OK, whole.error);
  REQUIRE_MESSAGE(same.status == GTOPT_ORACLE_OK, same.error);
  CHECK(same_c_result(whole.result, same.result));
}

TEST_CASE("oracle: critical clearing time and the verdict across it")  // NOLINT
{
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  auto o = solve_options(6.0);
  o.cct = 1;
  o.cct_max_s = 1.0;
  o.cct_tol_s = 2e-3;
  SUBCASE("the tie-line fault at bus 8 holds up to the search limit")
  {
    // a bolted fault at the middle of the tie cleared by L8-9: each
    // area keeps its own load, stable through cct_max_s
    const auto fault = std::span {kl.list}.first(1);
    const auto s = c_solve(env.get(), fault, o);
    REQUIRE_MESSAGE(s.status == GTOPT_ORACLE_OK, s.error);
    REQUIRE(s.result.has_cct == 1);
    MESSAGE(
        std::format("Kundur fault at bus 8 cleared by L8-9: CCT {:.3f} s "
                    "(search limit {:.3f} s)",
                    s.result.cct.t,
                    o.cct_max_s));
    CHECK(s.result.cct.value == doctest::Approx(s.result.cct.t - 0.1));
    CHECK(s.result.cct.uid_a == 8);
    CHECK(s.result.cct.t <= o.cct_max_s);
  }
  SUBCASE("a fault at G1's terminal bus: the verdict flips at the CCT")
  {
    // bolted fault at bus 5 (G1's step-up HV side) cleared after 50 ms,
    // no line opened
    std::array g1_fault {
        c_event(GTOPT_ORACLE_EV_BUS_FAULT, 1.0, 5),
        c_event(GTOPT_ORACLE_EV_CLEAR_FAULT, 1.05, 5),
    };
    const std::array one {
        gtopt_oracle_contingency {.events = g1_fault.data(), .n_events = 2},
    };
    const auto s = c_solve(env.get(), one, o);
    REQUIRE_MESSAGE(s.status == GTOPT_ORACLE_OK, s.error);
    REQUIRE(s.result.has_cct == 1);
    const double cct = s.result.cct.t;
    MESSAGE(std::format("Kundur fault at bus 5: CCT {:.3f} s, margin {:.3f} s",
                        cct,
                        s.result.cct.value));
    CHECK(s.result.cct.value == doctest::Approx(cct - 0.05));
    CHECK(s.result.cct.uid_a == 5);
    REQUIRE(cct < o.cct_max_s);
    // the verdict flips across the CCT (clearing at CCT -/+ 2 tol)
    for (const auto& [d, stable] :
         {std::pair {cct - 4e-3, true}, std::pair {cct + 4e-3, false}})
    {
      auto ev = g1_fault;
      ev[1].t = 1.0 + d;
      const std::array c {
          gtopt_oracle_contingency {.events = ev.data(), .n_events = 2},
      };
      const auto r = c_solve(env.get(), c, solve_options(6.0));
      REQUIRE(r.status == GTOPT_ORACLE_OK);
      CAPTURE(d);
      CHECK((r.result.angle.value >= 0.0) == stable);
    }
  }
  SUBCASE("contingencies without a fault have no CCT")
  {
    const auto none = c_solve(env.get(), std::span {kl.list}.subspan(1, 2), o);
    REQUIRE(none.status == GTOPT_ORACLE_OK);
    CHECK(none.result.has_cct == 0);
  }
}

TEST_CASE("oracle: no allocation growth over repeated solves")  // NOLINT
{
  // per solve after a warm-up: the same number of allocations every
  // time, and nothing retained (every byte allocated is freed); the
  // workspace size is fixed
  CEnv env;
  REQUIRE_MESSAGE(env.status() == GTOPT_ORACLE_OK, env.last_error());
  const KundurList kl;
  const auto o = solve_options(5.0);
  for (int k = 0; k < 2; ++k) {  // warm-up
    REQUIRE(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  }
  const auto ws = ops().workspace_bytes(env.get());
  std::vector<gtopt::stab::test::AllocCounts> counts;
  gtopt_oracle_result r {};
  for (int k = 0; k < 6; ++k) {
    gtopt::stab::test::alloc_counter_start();
    const auto st = ops().solve(
        env.get(), kl.list.data(), kl.list.size(), &o, &r, nullptr, 0);
    counts.push_back(gtopt::stab::test::alloc_counter_stop());
    REQUIRE(st == GTOPT_ORACLE_OK);
    CHECK(ops().workspace_bytes(env.get()) == ws);
  }
  for (const auto& c : counts) {
    CHECK(c.calls == counts.front().calls);
    CHECK(c.bytes == counts.front().bytes);
    CHECK(c.live_bytes == 0);  // nothing kept from one solve to the next
  }
  MESSAGE(
      std::format("ORACLE_ALLOC per solve of {} contingencies: {} "
                  "allocations / {} B (all freed); workspace {} B",
                  kl.list.size(),
                  counts.front().calls,
                  counts.front().bytes,
                  ws));
  // the memory the process holds does not grow either, on any thread:
  // every operator new block of every thread, exactly.  glibc's
  // mallinfo2 is not the measure: its in-use bytes include the chunks
  // the per-thread cache (tcache) keeps after a free; at -O2 it rose
  // from 488 to 495 KB over 12 solves with nothing retained, and the
  // old check passed with GLIBC_TUNABLES=glibc.malloc.tcache_count=0
  const auto live0 = gtopt::stab::test::process_live_bytes();
  for (int k = 0; k < 4; ++k) {
    REQUIRE(c_solve(env.get(), kl.list, o).status == GTOPT_ORACLE_OK);
  }
  CHECK(gtopt::stab::test::process_live_bytes() <= live0);
}
