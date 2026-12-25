// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <cmath>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dsl/tape.hpp>

using namespace gtopt::stab::dsl;

namespace
{

/// Central finite difference of node `out` over column `c`.
double tape_fd(const Tape& t, std::vector<double> cols, NodeId out, int c)
{
  const double h = 1e-6 * std::max(1.0, std::abs(cols[c]));
  std::vector<double> val;
  cols[c] += h;
  t.eval(Tape::Env {.cols = cols, .live = true}, val);
  const double fp = val[out.pos()];
  cols[c] -= 2.0 * h;
  t.eval(Tape::Env {.cols = cols, .live = true}, val);
  const double fm = val[out.pos()];
  return (fp - fm) / (2.0 * h);
}

void check_ad(const Tape& t, const std::vector<double>& cols, NodeId out)
{
  std::vector<double> val;
  std::vector<double> adj;
  std::vector<double> grad(cols.size(), 0.0);
  const Tape::Env env {.cols = cols, .live = true};
  t.eval(env, val);
  t.gradient(env, val, out, 1.0, adj, grad);
  for (int c = 0; c < static_cast<int>(cols.size()); ++c) {
    CAPTURE(c);
    CHECK(grad[c] == doctest::Approx(tape_fd(t, cols, out, c)).epsilon(1e-6));
  }
}

}  // namespace

TEST_CASE("DSL tape: AD matches finite differences per function")  // NOLINT
{
  const std::vector<double> cols {0.7, 1.3};
  for (const auto op : {TOp::sqr,  TOp::sqrt,  TOp::exp,  TOp::ln,
                        TOp::log10, TOp::sin,  TOp::cos,  TOp::tan,
                        TOp::asin, TOp::acos,  TOp::atan, TOp::sinh,
                        TOp::cosh, TOp::tanh,  TOp::abs,  TOp::neg,})
  {
    CAPTURE(to_string(op));
    Tape t;
    const auto x = t.col(0);
    const auto y = t.col(1);
    // f(x, y) = op(x) * y
    const auto f = t.binary(TOp::mul, t.unary(op, x), y);
    check_ad(t, cols, f);
  }
  for (const auto op : {TOp::add, TOp::sub, TOp::mul, TOp::div, TOp::pow,
                        TOp::atan2, TOp::min, TOp::max,})
  {
    CAPTURE(to_string(op));
    Tape t;
    const auto f = t.binary(op, t.col(0), t.col(1));
    check_ad(t, cols, f);
  }
}

TEST_CASE("DSL tape: discrete operators follow the active branch")  // NOLINT
{
  Tape t;
  const auto x = t.col(0);
  const auto lo = t.konst(-1.0);
  const auto hi = t.konst(1.0);
  const auto l = t.ternary(TOp::lim, t.binary(TOp::mul, x, t.konst(2.0)), lo,
                           hi);
  const auto c = t.binary(TOp::gt, x, t.konst(0.0));
  const auto s = t.ternary(TOp::select, c, t.unary(TOp::sqr, x), x);

  SUBCASE("live: inside and beyond the limits")
  {
    check_ad(t, {0.3}, l);
    check_ad(t, {0.8}, l);  // clamped: zero slope
    check_ad(t, {0.3}, s);
    check_ad(t, {-0.3}, s);
    std::vector<double> val;
    t.eval(Tape::Env {.cols = std::vector {0.8}, .live = true}, val);
    CHECK(val[l.pos()] == doctest::Approx(1.0));
  }
  SUBCASE("frozen modes override the values")
  {
    std::vector<std::uint8_t> bits(static_cast<std::size_t>(t.size().value_of()),
                                   0);
    std::vector<Clamp> clamps(bits.size(), Clamp::free);
    clamps[l.pos()] = Clamp::high;
    const std::vector cols {0.3};
    std::vector<double> val;
    const Tape::Env env {.cols = cols, .bits = bits, .clamps = clamps};
    t.eval(env, val);
    CHECK(val[l.pos()] == doctest::Approx(1.0));  // clamp mode held
    CHECK(val[s.pos()] == doctest::Approx(0.3));  // condition bit 0
  }
}

TEST_CASE("DSL tape: lapprox, folding and support")  // NOLINT
{
  Tape t;
  const int k = t.add_table(Table {.x = {0.0, 1.0, 2.0}, .y = {0.0, 2.0, 3.0}});
  const auto f = t.add(TNode {.op = TOp::lapprox, .a = t.col(0), .aux = k});
  check_ad(t, {0.5}, f);
  check_ad(t, {1.5}, f);
  CHECK(table_eval(t.tables()[0], 1.5).first == doctest::Approx(2.5));
  CHECK(table_eval(t.tables()[0], 9.0).first == doctest::Approx(3.0));

  const auto two = t.binary(TOp::add, t.konst(1.0), t.konst(1.0));
  CHECK(t.is_const(two));
  CHECK(t.node(two).k == doctest::Approx(2.0));
  const auto g = t.binary(TOp::mul, t.col(3), t.col(1));
  CHECK(t.support(g) == std::vector {1, 3});
}
