// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * min_degree_order (the bus order of DaeProblem::finalize), now gtopt-lu's
 * approximate minimum degree: a permutation, no fill on a star, a path
 * or a tree, and on grids, rings and random graphs a fill within 25 % of
 * the exact greedy minimum degree of before (reference copy below);
 * self loops, duplicates and out-of-range neighbours are ignored.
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

/// The O(n^2) scan (the reference order).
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

namespace
{

/// The fill (new edges) of eliminating `g` in `order`.
std::size_t fill_of(const Graph& adjacency, const std::vector<int>& order)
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
  std::size_t fill = 0;
  std::vector<std::uint8_t> done(n, 0);
  for (const int v : order) {
    const auto uv = static_cast<std::size_t>(v);
    done[uv] = 1;
    std::vector<int> nb;
    for (const int a : g[uv]) {
      if (done[static_cast<std::size_t>(a)] == 0) {
        nb.push_back(a);
      }
    }
    for (const int a : nb) {
      for (const int b : nb) {
        if (a < b && g[static_cast<std::size_t>(a)].insert(b).second) {
          g[static_cast<std::size_t>(b)].insert(a);
          ++fill;
        }
      }
    }
  }
  return fill;
}

bool is_permutation_of(const std::vector<int>& order, std::size_t n)
{
  if (order.size() != n) {
    return false;
  }
  std::vector<std::uint8_t> seen(n, 0);
  for (const int v : order) {
    if (v < 0 || std::cmp_greater_equal(v, n)
        || seen[static_cast<std::size_t>(v)] != 0)
    {
      return false;
    }
    seen[static_cast<std::size_t>(v)] = 1;
  }
  return true;
}

void check_against_reference(const Graph& g)
{
  const auto order = min_degree_order(g);
  REQUIRE(is_permutation_of(order, g.size()));
  const auto ref = fill_of(g, reference_order(g));
  CHECK(fill_of(g, order) <= ref + (ref / 4) + 2);
}

}  // namespace

TEST_CASE("min_degree_order: gtopt-lu AMD, fill near the exact MD")  // NOLINT
{
  SUBCASE("empty and single node")
  {
    CHECK(min_degree_order({}).empty());
    CHECK(min_degree_order({{}}) == std::vector<int> {0});
  }
  SUBCASE("grids")
  {
    for (const auto& [r, c] : {std::pair {1, 7}, {3, 3}, {6, 9}, {12, 12}}) {
      CAPTURE(r);
      CAPTURE(c);
      check_against_reference(grid(r, c));
    }
  }
  SUBCASE("ring, star, path: little or no fill")
  {
    Graph ring(10);
    for (int i = 0; i < 10; ++i) {
      ring[static_cast<std::size_t>(i)].push_back((i + 1) % 10);
    }
    check_against_reference(ring);
    Graph star(8);
    for (int i = 1; i < 8; ++i) {
      star[0].push_back(i);
    }
    CHECK(fill_of(star, min_degree_order(star)) == 0);
    Graph path(9);
    for (int i = 0; i + 1 < 9; ++i) {
      path[static_cast<std::size_t>(i)].push_back(i + 1);
    }
    CHECK(fill_of(path, min_degree_order(path)) == 0);
  }
  SUBCASE("random graphs")
  {
    for (const unsigned seed : {1U, 2U, 3U, 4U, 5U}) {
      for (const double p : {0.02, 0.1, 0.3}) {
        CAPTURE(seed);
        CAPTURE(p);
        check_against_reference(random_graph(120, p, seed));
      }
    }
  }
  SUBCASE("self loops, duplicates and out-of-range neighbours are ignored")
  {
    const Graph g {{0, 1, 1, 7, -2}, {2, 2}, {0}, {}};
    const Graph clean {{1}, {2}, {0}, {}};
    CHECK(is_permutation_of(min_degree_order(g), 4));
    CHECK(min_degree_order(g) == min_degree_order(clean));
  }
}
