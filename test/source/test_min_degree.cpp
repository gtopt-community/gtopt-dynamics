// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * min_degree_order (the bus order of DaeProblem::finalize): the priority
 * set version gives exactly the order of the previous linear scan
 * (reference copy below) on grids, rings, stars and random graphs, and
 * handles self loops, duplicates and out-of-range neighbours.
 */
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>

using namespace gtopt::stab;

namespace
{

using Graph = std::vector<std::vector<int>>;

/// The O(n^2) scan of 94b7568 (the reference order).
std::vector<int> reference_order(const Graph& adjacency)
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
  std::vector<int> order;
  std::vector<std::uint8_t> done(n, 0);
  for (std::size_t step = 0; step < n; ++step) {
    std::size_t best = n;
    std::size_t best_deg = std::numeric_limits<std::size_t>::max();
    for (std::size_t i = 0; i < n; ++i) {
      if (done[i] == 0 && g[i].size() < best_deg) {
        best = i;
        best_deg = g[i].size();
      }
    }
    done[best] = 1;
    order.push_back(static_cast<int>(best));
    const std::vector<int> nb(g[best].begin(), g[best].end());
    for (const int a : nb) {
      auto& ga = g[static_cast<std::size_t>(a)];
      ga.erase(static_cast<int>(best));
      for (const int b : nb) {
        if (a != b) {
          ga.insert(b);
        }
      }
    }
    g[best].clear();
  }
  return order;
}

Graph grid(int rows, int cols)
{
  Graph g(static_cast<std::size_t>(rows * cols));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int i = (r * cols) + c;
      if (c + 1 < cols) {
        g[static_cast<std::size_t>(i)].push_back(i + 1);
      }
      if (r + 1 < rows) {
        g[static_cast<std::size_t>(i)].push_back(i + cols);
      }
    }
  }
  return g;
}

Graph random_graph(int n, double p, unsigned seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Graph g(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (u(rng) < p) {
        g[static_cast<std::size_t>(i)].push_back(j);
      }
    }
  }
  return g;
}

}  // namespace

TEST_CASE("min_degree_order equals the reference scan")  // NOLINT
{
  SUBCASE("empty and single node")
  {
    CHECK(min_degree_order({}).empty());
    CHECK(min_degree_order({{}}) == std::vector<int> {0});
  }
  SUBCASE("grids")
  {
    for (const auto& [r, c] : {std::pair {1, 7}, {3, 3}, {6, 9}, {12, 12}}) {
      const auto g = grid(r, c);
      CAPTURE(r);
      CAPTURE(c);
      CHECK(min_degree_order(g) == reference_order(g));
    }
  }
  SUBCASE("ring and star")
  {
    Graph ring(10);
    for (int i = 0; i < 10; ++i) {
      ring[static_cast<std::size_t>(i)].push_back((i + 1) % 10);
    }
    CHECK(min_degree_order(ring) == reference_order(ring));
    Graph star(8);
    for (int i = 1; i < 8; ++i) {
      star[0].push_back(i);
    }
    CHECK(min_degree_order(star) == reference_order(star));
  }
  SUBCASE("random graphs")
  {
    for (const unsigned seed : {1U, 2U, 3U, 4U, 5U}) {
      for (const double p : {0.02, 0.1, 0.3}) {
        const auto g = random_graph(120, p, seed);
        CAPTURE(seed);
        CAPTURE(p);
        CHECK(min_degree_order(g) == reference_order(g));
      }
    }
  }
  SUBCASE("self loops, duplicates and out-of-range neighbours are ignored")
  {
    const Graph g {{0, 1, 1, 7, -2}, {2, 2}, {0}, {}};
    CHECK(min_degree_order(g) == reference_order(g));
    CHECK(min_degree_order(g) == std::vector<int> {3, 0, 1, 2});
  }
}
