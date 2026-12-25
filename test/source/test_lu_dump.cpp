// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_lu_dump.cpp
 * @brief     The opt-in LU dump and the factor/solve timers
 *            (`GTOPT_LU_DUMP_DIR`, `DaeOptions::lu_profile`)
 *
 *  - with `GTOPT_LU_DUMP_DIR` naming a directory, `DaeLinearSolver::
 *    factor` writes the four files of one dump (raw and scaled values
 *    in MatrixMarket coordinate form, the row and column scales);
 *    without the variable nothing is written;
 *  - `LuConditioning::profile` folds the backend's factor and solve
 *    seconds into `LuTally::ms_factor` / `ms_solve`.
 */

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <ranges>
#include <sstream>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;
using gtopt::Index;

namespace
{

namespace lu = gtopt::sparse_lu;

constexpr std::size_t ux(Index i) noexcept
{
  return static_cast<std::size_t>(i);
}

/// [[4, 1, 0], [1, 3, 1], [0, 1, 2]] as the solver takes it (CSC).
struct Mat
{
  lu::Pattern pattern {};
  std::vector<double> values {};
};

Mat diag_dominant()
{
  Mat m;
  m.pattern.n = 3;
  m.pattern.col_ptr = {0, 2, 5, 7};
  m.pattern.row_idx = {0, 1, 0, 1, 2, 1, 2};
  m.values = {4.0, 1.0, 1.0, 3.0, 1.0, 1.0, 2.0};
  return m;
}

/// The coordinate lines "i j v" of a MatrixMarket file, as "i j".
std::vector<std::pair<int, int>> coords_of(const std::filesystem::path& f)
{
  std::ifstream in(f);
  REQUIRE(in);
  std::string line;
  REQUIRE(std::getline(in, line));
  REQUIRE(line == "%%MatrixMarket matrix coordinate real general");
  REQUIRE(std::getline(in, line));  // "n n nnz"
  std::vector<std::pair<int, int>> out;
  int i = 0;
  int j = 0;
  double v = 0.0;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    const bool ok = static_cast<bool>(ss >> i >> j >> v);
    REQUIRE(ok);
    out.emplace_back(i, j);
  }
  return out;
}

}  // namespace

TEST_CASE("LU dump: four files per factor, nothing without the env")  // NOLINT
{
  const auto m = diag_dominant();
  DaeLinearSolver s;
  REQUIRE(s.setup(m.pattern, "builtin"));

  const auto dir = std::filesystem::temp_directory_path()
      / std::format("gtopt_lu_dump_test_{}", ::getpid());
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const auto restore = std::getenv("GTOPT_LU_DUMP_DIR");
  const std::string old = restore != nullptr ? restore : "";

  SUBCASE("with GTOPT_LU_DUMP_DIR")
  {
    ::setenv("GTOPT_LU_DUMP_DIR", dir.c_str(), 1);
    REQUIRE(s.factor(m.values, "unit_test_matrix"));
    auto match = [&](std::string_view suffix) -> std::vector<std::string>
    {
      std::vector<std::string> found;
      for (const auto& e : std::filesystem::directory_iterator(dir)) {
        const auto name = e.path().filename().string();
        if (name.ends_with(std::string(suffix))
            && name.contains("unit_test_matrix"))
        {
          found.push_back(e.path().string());
        }
      }
      return found;
    };
    REQUIRE(match(".raw.mtx").size() == 1);
    REQUIRE(match(".scaled.mtx").size() == 1);
    REQUIRE(match(".dr.txt").size() == 1);
    REQUIRE(match(".dc.txt").size() == 1);

    // no scaling on: raw == scaled, the coordinate structure exact
    const auto crd = coords_of(match(".raw.mtx").front());
    CHECK(crd == coords_of(match(".scaled.mtx").front()));
    CHECK(crd.size() == m.values.size());
    for (const auto& [i, j] : crd) {
      CHECK(i >= 1);
      CHECK(j >= 1);
      CHECK(i <= 3);
      CHECK(j <= 3);
    }
  }
  SUBCASE("without GTOPT_LU_DUMP_DIR")
  {
    ::unsetenv("GTOPT_LU_DUMP_DIR");
    REQUIRE(s.factor(m.values, "unit_test_matrix"));
    CHECK(std::filesystem::is_empty(dir));
  }

  if (restore != nullptr) {
    ::setenv("GTOPT_LU_DUMP_DIR", old.c_str(), 1);
  } else {
    ::unsetenv("GTOPT_LU_DUMP_DIR");
  }
  std::filesystem::remove_all(dir);
}

TEST_CASE("lu_profile: the backend's ms fold into the tally")  // NOLINT
{
  const auto m = diag_dominant();
  DaeLinearSolver s;
  LuConditioning c;
  c.profile = true;
  s.set_conditioning(c);
  REQUIRE(s.setup(m.pattern, "builtin"));
  LuTally t;
  s.set_tally(&t);
  REQUIRE(s.factor(m.values));
  std::vector<double> x {1.0, 2.0, 3.0};
  REQUIRE(s.solve(x));
  CHECK(t.factors == 1);
  CHECK(t.ms_factor >= 0.0);
  CHECK(t.ms_solve >= 0.0);
}
