// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      tape.cpp
 * @brief     Expression DAG evaluation and reverse-mode derivatives
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>

#include <gtopt_stability/dsl/tape.hpp>

namespace gtopt::stab::dsl
{

std::string_view to_string(TOp op) noexcept
{
  switch (op) {
    case TOp::konst:
      return "const";
    case TOp::time:
      return "time";
    case TOp::col:
      return "col";
    case TOp::slot:
      return "slot";
    case TOp::add:
      return "+";
    case TOp::sub:
      return "-";
    case TOp::mul:
      return "*";
    case TOp::div:
      return "/";
    case TOp::neg:
      return "neg";
    case TOp::pow:
      return "pow";
    case TOp::sqr:
      return "sqr";
    case TOp::sqrt:
      return "sqrt";
    case TOp::exp:
      return "exp";
    case TOp::ln:
      return "ln";
    case TOp::log10:
      return "log";
    case TOp::sin:
      return "sin";
    case TOp::cos:
      return "cos";
    case TOp::tan:
      return "tan";
    case TOp::asin:
      return "asin";
    case TOp::acos:
      return "acos";
    case TOp::atan:
      return "atan";
    case TOp::atan2:
      return "atan2";
    case TOp::sinh:
      return "sinh";
    case TOp::cosh:
      return "cosh";
    case TOp::tanh:
      return "tanh";
    case TOp::abs:
      return "abs";
    case TOp::min:
      return "min";
    case TOp::max:
      return "max";
    case TOp::sgn:
      return "sgn";
    case TOp::trunc:
      return "trunc";
    case TOp::frac:
      return "frac";
    case TOp::round:
      return "round";
    case TOp::modulo:
      return "modulo";
    case TOp::lt:
      return "<";
    case TOp::le:
      return "<=";
    case TOp::gt:
      return ">";
    case TOp::ge:
      return ">=";
    case TOp::eq:
      return "=";
    case TOp::ne:
      return "<>";
    case TOp::land:
      return ".and.";
    case TOp::lor:
      return ".or.";
    case TOp::lnot:
      return ".not.";
    case TOp::truth:
      return "truth";
    case TOp::select:
      return "select";
    case TOp::lim:
      return "lim";
    case TOp::lapprox:
      return "lapprox";
  }
  return "?";
}

std::pair<double, double> table_eval(const Table& t, double x)
{
  const auto n = t.x.size();
  if (n == 0) {
    return {0.0, 0.0};
  }
  if (n == 1 || x <= t.x.front()) {
    return {t.y.front(), 0.0};
  }
  if (x >= t.x.back()) {
    return {t.y.back(), 0.0};
  }
  const auto it = std::upper_bound(t.x.begin(), t.x.end(), x);
  const auto i = static_cast<std::size_t>(it - t.x.begin());
  const double x0 = t.x[i - 1];
  const double x1 = t.x[i];
  const double s = x1 > x0 ? (t.y[i] - t.y[i - 1]) / (x1 - x0) : 0.0;
  return {t.y[i - 1] + (s * (x - x0)), s};
}

namespace
{

/// Value of a non-leaf, non-discrete operator.
[[nodiscard]] double tape_apply(TOp op, double a, double b) noexcept
{
  switch (op) {
    case TOp::add:
      return a + b;
    case TOp::sub:
      return a - b;
    case TOp::mul:
      return a * b;
    case TOp::div:
      return a / b;
    case TOp::neg:
      return -a;
    case TOp::pow:
      return std::pow(a, b);
    case TOp::sqr:
      return a * a;
    case TOp::sqrt:
      return std::sqrt(a);
    case TOp::exp:
      return std::exp(a);
    case TOp::ln:
      return std::log(a);
    case TOp::log10:
      return std::log10(a);
    case TOp::sin:
      return std::sin(a);
    case TOp::cos:
      return std::cos(a);
    case TOp::tan:
      return std::tan(a);
    case TOp::asin:
      return std::asin(a);
    case TOp::acos:
      return std::acos(a);
    case TOp::atan:
      return std::atan(a);
    case TOp::atan2:
      return std::atan2(a, b);
    case TOp::sinh:
      return std::sinh(a);
    case TOp::cosh:
      return std::cosh(a);
    case TOp::tanh:
      return std::tanh(a);
    case TOp::abs:
      return std::abs(a);
    case TOp::min:
      return std::min(a, b);
    case TOp::max:
      return std::max(a, b);
    case TOp::sgn:
      return a > 0.0 ? 1.0 : (a < 0.0 ? -1.0 : 0.0);
    case TOp::trunc:
      return std::trunc(a);
    case TOp::frac:
      return a - std::trunc(a);
    case TOp::round:
      return std::round(a);
    case TOp::modulo:
      return b != 0.0 ? std::fmod(a, b) : 0.0;
    case TOp::lt:
      return a < b ? 1.0 : 0.0;
    case TOp::le:
      return a <= b ? 1.0 : 0.0;
    case TOp::gt:
      return a > b ? 1.0 : 0.0;
    case TOp::ge:
      return a >= b ? 1.0 : 0.0;
    case TOp::eq:
      return std::abs(a - b) < 1e-12 ? 1.0 : 0.0;
    case TOp::ne:
      return std::abs(a - b) < 1e-12 ? 0.0 : 1.0;
    case TOp::land:
      return (Tape::truthy(a) && Tape::truthy(b)) ? 1.0 : 0.0;
    case TOp::lor:
      return (Tape::truthy(a) || Tape::truthy(b)) ? 1.0 : 0.0;
    case TOp::lnot:
      return Tape::truthy(a) ? 0.0 : 1.0;
    case TOp::truth:
      return Tape::truthy(a) ? 1.0 : 0.0;
    default:
      return 0.0;
  }
}

}  // namespace

NodeId Tape::add(TNode n)
{
  return m_n_.push_back(n);
}

NodeId Tape::konst(double v)
{
  return add(TNode {.op = TOp::konst, .k = v});
}

NodeId Tape::col(int c)
{
  return add(TNode {.op = TOp::col, .aux = c});
}

NodeId Tape::slot(int s)
{
  return add(TNode {.op = TOp::slot, .aux = s});
}

NodeId Tape::unary(TOp op, NodeId a)
{
  if (is_const(a)) {
    return konst(tape_apply(op, m_n_[a].k, 0.0));
  }
  return add(TNode {.op = op, .a = a});
}

NodeId Tape::binary(TOp op, NodeId a, NodeId b)
{
  if (is_const(a) && is_const(b)) {
    return konst(tape_apply(op, m_n_[a].k, m_n_[b].k));
  }
  // light algebraic simplifications (exact)
  if (op == TOp::mul && ((is_const(a) && m_n_[a].k == 0.0)
                         || (is_const(b) && m_n_[b].k == 0.0)))
  {
    return konst(0.0);
  }
  if (op == TOp::mul && is_const(a) && m_n_[a].k == 1.0) {
    return b;
  }
  if ((op == TOp::mul || op == TOp::div) && is_const(b) && m_n_[b].k == 1.0)
  {
    return a;
  }
  if ((op == TOp::add || op == TOp::sub) && is_const(b) && m_n_[b].k == 0.0)
  {
    return a;
  }
  if (op == TOp::add && is_const(a) && m_n_[a].k == 0.0) {
    return b;
  }
  if (op == TOp::land || op == TOp::lor) {  // short-circuit on constants
    for (const auto& [x, y] : {std::pair {a, b}, std::pair {b, a}}) {
      if (is_const(x)) {
        const bool tx = truthy(m_n_[x].k);
        if (op == TOp::land) {
          return tx ? y : konst(0.0);
        }
        return tx ? konst(1.0) : y;
      }
    }
  }
  return add(TNode {.op = op, .a = a, .b = b});
}

NodeId Tape::ternary(TOp op, NodeId a, NodeId b, NodeId c)
{
  if (op == TOp::select && is_const(a)) {
    return truthy(m_n_[a].k) ? b : c;
  }
  if (op == TOp::select && b == c) {
    return b;
  }
  if (op == TOp::lim && is_const(a) && is_const(b) && is_const(c)) {
    return konst(std::clamp(m_n_[a].k, m_n_[b].k, std::max(m_n_[b].k, m_n_[c].k)));
  }
  return add(TNode {.op = op, .a = a, .b = b, .c = c});
}

int Tape::add_table(Table t)
{
  m_tables_.push_back(std::move(t));
  return static_cast<int>(m_tables_.size()) - 1;
}

void Tape::eval(const Env& env, std::vector<double>& val) const
{
  val.resize(static_cast<std::size_t>(m_n_.size().value_of()));
  auto v = [&](MaybeNode m) { return val[m.value().pos()]; };
  for (NodeId i {0}; i < m_n_.size(); ++i) {
    const auto& n = m_n_[i];
    double r = 0.0;
    switch (n.op) {
      case TOp::konst:
        r = n.k;
        break;
      case TOp::time:
        r = env.t;
        break;
      case TOp::col:
        r = env.cols[static_cast<std::size_t>(n.aux)];
        break;
      case TOp::slot:
        r = env.slots[static_cast<std::size_t>(n.aux)];
        break;
      case TOp::lt:
      case TOp::le:
      case TOp::gt:
      case TOp::ge:
        r = env.live ? tape_apply(n.op, v(n.a), v(n.b))
                     : static_cast<double>(env.bits[i.pos()]);
        break;
      case TOp::truth:
        r = env.live ? tape_apply(n.op, v(n.a), 0.0)
                     : static_cast<double>(env.bits[i.pos()]);
        break;
      case TOp::select:
        r = truthy(v(n.a)) ? v(n.b) : v(n.c);
        break;
      case TOp::lim: {
        const double x = v(n.a);
        const double lo = v(n.b);
        const double hi = v(n.c);
        if (env.live) {
          r = x < lo ? lo : (x > hi ? hi : x);
        } else {
          const auto m = env.clamps[i.pos()];
          r = m == Clamp::low ? lo : (m == Clamp::high ? hi : x);
        }
        break;
      }
      case TOp::lapprox:
        r = table_eval(m_tables_[static_cast<std::size_t>(n.aux)], v(n.a))
                .first;
        break;
      default:
        r = tape_apply(n.op,
                       v(n.a),
                       n.b.has_value() ? v(n.b) : 0.0);
        break;
    }
    val[i.pos()] = r;
  }
}

void Tape::gradient(const Env& env,
                    std::span<const double> val,
                    NodeId out,
                    double w,
                    std::vector<double>& adj,
                    std::span<double> grad) const
{
  adj.assign(out.pos() + 1, 0.0);
  adj[out.pos()] = w;
  auto v = [&](MaybeNode m) { return val[m.value().pos()]; };
  auto push = [&](MaybeNode m, double d)
  {
    if (d != 0.0) {
      adj[m.value().pos()] += d;
    }
  };
  for (Index k = out.value_of(); k >= 0; --k) {
    const NodeId i {k};
    const double g = adj[i.pos()];
    if (g == 0.0) {
      continue;
    }
    const auto& n = m_n_[i];
    switch (n.op) {
      case TOp::col:
        grad[static_cast<std::size_t>(n.aux)] += g;
        break;
      case TOp::add:
        push(n.a, g);
        push(n.b, g);
        break;
      case TOp::sub:
        push(n.a, g);
        push(n.b, -g);
        break;
      case TOp::mul:
        push(n.a, g * v(n.b));
        push(n.b, g * v(n.a));
        break;
      case TOp::div: {
        const double b = v(n.b);
        push(n.a, g / b);
        push(n.b, -g * v(n.a) / (b * b));
        break;
      }
      case TOp::neg:
        push(n.a, -g);
        break;
      case TOp::pow: {
        const double a = v(n.a);
        const double b = v(n.b);
        push(n.a, g * b * std::pow(a, b - 1.0));
        if (a > 0.0) {
          push(n.b, g * val[i.pos()] * std::log(a));
        }
        break;
      }
      case TOp::sqr:
        push(n.a, 2.0 * g * v(n.a));
        break;
      case TOp::sqrt: {
        const double r = val[i.pos()];
        if (r > 0.0) {
          push(n.a, g / (2.0 * r));
        }
        break;
      }
      case TOp::exp:
        push(n.a, g * val[i.pos()]);
        break;
      case TOp::ln:
        push(n.a, g / v(n.a));
        break;
      case TOp::log10:
        push(n.a, g / (v(n.a) * std::numbers::ln10));
        break;
      case TOp::sin:
        push(n.a, g * std::cos(v(n.a)));
        break;
      case TOp::cos:
        push(n.a, -g * std::sin(v(n.a)));
        break;
      case TOp::tan: {
        const double c = std::cos(v(n.a));
        push(n.a, g / (c * c));
        break;
      }
      case TOp::asin: {
        const double a = v(n.a);
        push(n.a, g / std::sqrt(1.0 - (a * a)));
        break;
      }
      case TOp::acos: {
        const double a = v(n.a);
        push(n.a, -g / std::sqrt(1.0 - (a * a)));
        break;
      }
      case TOp::atan: {
        const double a = v(n.a);
        push(n.a, g / (1.0 + (a * a)));
        break;
      }
      case TOp::atan2: {
        const double y = v(n.a);
        const double x = v(n.b);
        const double d = (x * x) + (y * y);
        if (d > 0.0) {
          push(n.a, g * x / d);
          push(n.b, -g * y / d);
        }
        break;
      }
      case TOp::sinh:
        push(n.a, g * std::cosh(v(n.a)));
        break;
      case TOp::cosh:
        push(n.a, g * std::sinh(v(n.a)));
        break;
      case TOp::tanh: {
        const double t = val[i.pos()];
        push(n.a, g * (1.0 - (t * t)));
        break;
      }
      case TOp::abs:
        push(n.a, v(n.a) >= 0.0 ? g : -g);
        break;
      case TOp::min:
        push(v(n.a) <= v(n.b) ? n.a : n.b, g);
        break;
      case TOp::max:
        push(v(n.a) >= v(n.b) ? n.a : n.b, g);
        break;
      case TOp::frac:
        push(n.a, g);
        break;
      case TOp::modulo:
        push(n.a, g);
        break;
      case TOp::select:
        push(truthy(v(n.a)) ? n.b : n.c, g);
        break;
      case TOp::lim: {
        const double x = v(n.a);
        const double lo = v(n.b);
        const double hi = v(n.c);
        Clamp m = Clamp::free;
        if (env.live) {
          m = x < lo ? Clamp::low : (x > hi ? Clamp::high : Clamp::free);
        } else {
          m = env.clamps[i.pos()];
        }
        push(m == Clamp::low ? n.b : (m == Clamp::high ? n.c : n.a), g);
        break;
      }
      case TOp::lapprox:
        push(n.a,
             g * table_eval(m_tables_[static_cast<std::size_t>(n.aux)], v(n.a))
                     .second);
        break;
      default:  // constants, time, slots, conditions, sgn, trunc, round
        break;
    }
  }
}

std::vector<int> Tape::support(NodeId out) const
{
  std::set<int> cols;
  std::vector<std::uint8_t> seen(out.pos() + 1, 0);
  std::vector<NodeId> stack {out};
  while (!stack.empty()) {
    const auto i = stack.back();
    stack.pop_back();
    if (seen[i.pos()] != 0) {
      continue;
    }
    seen[i.pos()] = 1;
    const auto& n = m_n_[i];
    if (n.op == TOp::col) {
      cols.insert(n.aux);
    }
    for (const auto m : {n.a, n.b, n.c}) {
      if (m.has_value()) {
        stack.push_back(m.value());
      }
    }
  }
  return {cols.begin(), cols.end()};
}

std::vector<int> Tape::slot_support(NodeId out) const
{
  std::set<int> slots;
  std::vector<std::uint8_t> seen(out.pos() + 1, 0);
  std::vector<NodeId> stack {out};
  while (!stack.empty()) {
    const auto i = stack.back();
    stack.pop_back();
    if (seen[i.pos()] != 0) {
      continue;
    }
    seen[i.pos()] = 1;
    const auto& n = m_n_[i];
    if (n.op == TOp::slot) {
      slots.insert(n.aux);
    }
    for (const auto m : {n.a, n.b, n.c}) {
      if (m.has_value()) {
        stack.push_back(m.value());
      }
    }
  }
  return {slots.begin(), slots.end()};
}

}  // namespace gtopt::stab::dsl
