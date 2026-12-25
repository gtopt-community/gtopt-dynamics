// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_oracle_load.cpp
 * @brief     libgtopt_oracle_stability.so loaded by gtopt's loader
 *            (gtopt/oracle_plugin.hpp: PluginLoader<StabilityOracleKind>)
 *
 * The plugin is built into <build>/plugins, gtopt's own plugin
 * directory of this build tree (the test binary is in <build>/test).
 * Checks: it loads under the default (error) integrity policy (build tag
 * and build-id manifest), its table is the in-process table's ABI, a
 * table of another ABI is refused, a copy outside the tree is ignored
 * unless external plugins are allowed (closed by default), and one
 * contingency solves through the loaded table exactly as in process.
 */
#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/oracle_plugin.hpp>
#include <gtopt/platform/platform.hpp>
#include <gtopt/platform/process.hpp>
#include <gtopt/process_util.hpp>
#include <gtopt_stability/oracle_plugin.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

namespace
{

namespace fs = std::filesystem;

/// Sets an environment variable for a scope (restores the old value),
/// through gtopt's platform::set_env / unset_env (POSIX and Windows).
class LoadEnvVar
{
public:
  LoadEnvVar(std::string name, const std::string& value)
      : m_name_(std::move(name))
  {
    // NOLINTNEXTLINE(concurrency-mt-unsafe)
    if (const char* old = std::getenv(m_name_.c_str()); old != nullptr) {
      m_old_ = old;
    }
    std::ignore = gtopt::platform::set_env(m_name_, value);
  }
  LoadEnvVar(const LoadEnvVar&) = delete;
  LoadEnvVar& operator=(const LoadEnvVar&) = delete;
  LoadEnvVar(LoadEnvVar&&) = delete;
  LoadEnvVar& operator=(LoadEnvVar&&) = delete;
  ~LoadEnvVar()
  {
    if (m_old_) {
      std::ignore = gtopt::platform::set_env(m_name_, *m_old_);
    } else {
      std::ignore = gtopt::platform::unset_env(m_name_);
    }
  }

private:
  std::string m_name_;
  std::optional<std::string> m_old_ {};
};

[[nodiscard]] fs::path built_plugin()
{
  return gtopt::executable_directory() / ".." / "plugins"
      / std::format("libgtopt_oracle_stability{}",
                    gtopt::platform::shared_library_suffix);
}

/// The loaded table's table must be another ABI's to be refused: a
/// kind of this binary that pins ABI + 1.
struct NextAbiKind : gtopt::StabilityOracleKind
{
  [[nodiscard]] static bool accepts(const gtopt_oracle_ops& t) noexcept
  {
    return t.abi == GTOPT_ORACLE_ABI + 1;
  }
};

}  // namespace

TEST_CASE("libgtopt_oracle_stability.so through gtopt's loader")  // NOLINT
{
  if (!fs::exists(built_plugin())) {
    MESSAGE("oracle plugin not built here: skipped");
    return;
  }
  const auto loaded = gtopt::load_oracle_plugin("stability");
  REQUIRE_MESSAGE(loaded.has_value(), gtopt::stab::test::error_of(loaded));
  const auto* ops = loaded->ops;
  CHECK(fs::equivalent(loaded->path, built_plugin()));
  CHECK(ops->abi == GTOPT_ORACLE_ABI);
  CHECK(std::string_view {ops->name} == "stability");
  CHECK(std::string_view {ops->version()}
        == std::string_view {gtopt::stab::oracle_ops_table()->version()});
  // its own copy of the code (RTLD_LOCAL, hidden symbols), not this
  // binary's table
  CHECK(ops != gtopt::stab::oracle_ops_table());

  SUBCASE("another ABI is refused")
  {
    const auto t = gtopt::PluginLoader<NextAbiKind>::load(
        loaded->path, gtopt::plugin_check_policy());
    REQUIRE_FALSE(t.has_value());
    CHECK(t.error().stage == gtopt::PluginLoadStage::abi_mismatch);
  }
  SUBCASE("closed by default: a copy outside the tree")
  {
    const auto outside = fs::temp_directory_path()
        / std::format("oracle_ext_{}", gtopt::platform::current_pid());
    fs::create_directories(outside);
    fs::permissions(outside, fs::perms::owner_all);
    const auto copy = outside
        / std::format("libgtopt_oracle_stabext{}",
                      gtopt::platform::shared_library_suffix);
    fs::copy_file(loaded->path, copy, fs::copy_options::overwrite_existing);
    fs::copy_file(fs::path {loaded->path.string() + ".build-id"},
                  fs::path {copy.string() + ".build-id"},
                  fs::copy_options::overwrite_existing);
    const LoadEnvVar dir {"GTOPT_PLUGIN_DIR", outside.string()};
    {
      const LoadEnvVar closed {"GTOPT_ALLOW_EXTERNAL_PLUGINS", "0"};
      const auto p = gtopt::load_oracle_plugin("stabext");
      REQUIRE_FALSE(p.has_value());
      CHECK(p.error().message.contains("not found"));
      CHECK(std::ranges::none_of(p.error().searched,
                                 [&](const fs::path& d)
                                 {
                                   return fs::weakly_canonical(d)
                                       == fs::weakly_canonical(outside);
                                 }));
    }
    {
      const LoadEnvVar open {"GTOPT_ALLOW_EXTERNAL_PLUGINS", "1"};
      const auto p = gtopt::load_oracle_plugin("stabext");
      REQUIRE_MESSAGE(p.has_value(), gtopt::stab::test::error_of(p));
      CHECK(p->ops->abi == GTOPT_ORACLE_ABI);
    }
    fs::remove_all(outside);
  }
  SUBCASE("one contingency through the loaded table")
  {
    const auto net = gtopt::stab::test::case_path("kundur_k2a/k2a.json");
    const auto dyn =
        gtopt::stab::test::case_path("kundur_edac/k2a_edac.dyn.json");
    // the C API takes narrow paths (wide native strings on Windows)
    const auto net_s = net.string();
    const auto dyn_s = dyn.string();
    const std::array files {net_s.c_str(), dyn_s.c_str()};
    gtopt_oracle_options co {};
    gtopt_oracle_options_init(&co);
    gtopt_oracle_solve_options so {};
    gtopt_oracle_solve_options_init(&so);
    so.t_end = 5.0;
    const std::array trip {gtopt_oracle_event {
        .type = GTOPT_ORACLE_EV_GENERATOR_TRIP,
        .t = 1.0,
        .uid = 1,
        .fraction = 0.0,
        .r = 0.0,
        .x = 0.0,
    }};
    const gtopt_oracle_contingency c {.events = trip.data(), .n_events = 1};
    std::array<gtopt_oracle_result, 2> res {};
    for (std::size_t k = 0; k < 2; ++k) {
      // the loaded table, then this binary's: the same answer
      const auto* t = k == 0 ? ops : gtopt::stab::oracle_ops_table();
      void* env = nullptr;
      std::array<char, 512> err {};
      REQUIRE_MESSAGE(
          t->create(files.data(), 2, &co, &env, err.data(), err.size())
              == GTOPT_ORACLE_OK,
          err.data());
      CHECK(t->solve(env, &c, 1, &so, &res.at(k), err.data(), err.size())
            == GTOPT_ORACLE_OK);
      t->destroy(env);
    }
    CHECK(std::bit_cast<std::uint64_t>(res[0].nadir.value)
          == std::bit_cast<std::uint64_t>(res[1].nadir.value));
    CHECK(res[0].nadir.contingency == 0);
    CHECK(res[0].tripped_mw == res[1].tripped_mw);
    CHECK(res[0].steps == res[1].steps);
    CHECK(res[0].tripped_mw > 0.0);
  }
}
