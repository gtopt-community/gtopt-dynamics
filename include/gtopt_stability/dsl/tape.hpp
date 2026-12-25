// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      tape.hpp
 * @brief     Expression DAG of a compiled DSL model: evaluation and exact
 *            reverse-mode derivatives
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A `Tape` is a list of nodes in dependency order (every argument of a
 * node comes before it), so one forward sweep evaluates every node and
 * one backward sweep per output gives the exact gradient of that output
 * over the leaves (reverse-mode automatic differentiation).  Shared
 * sub-expressions are one node.
 *
 * Leaves: constants, time, columns (`col`: a value supplied by the
 * owner: a DAE unknown of the device, an unknown of another device, a
 * variable of the initialisation system) and slots (`slot`: a value the
 * owner keeps between evaluations: initialisation constants, held
 * values).
 *
 * Discrete operators read a *mode* the owner keeps per node index
 * (`Modes`): a comparison reads its bit, `select` the bit of its
 * condition, `lim` its clamp state.  With `live = true` (the
 * initialisation) comparisons and limiters are evaluated from the
 * values instead.  Derivatives of a discrete operator follow the
 * active branch; comparisons and logical operators have zero
 * derivative.
 */

#pragma once

#include <cstdint>
#include <utility>
#include <span>
#include <string_view>
#include <vector>

#include <gtopt/index_vector.hpp>
#include <gtopt/strict_index.hpp>

namespace gtopt::stab::dsl
{

struct NodeTag  ///< node of a `Tape`
{
};
using NodeId = Idx<NodeTag>;
using MaybeNode = MaybeIdx<NodeTag>;

enum class TOp : std::uint8_t
{
  konst,
  time,
  col,  ///< leaf: column `aux`
  slot,  ///< leaf: owner slot `aux`
  add,
  sub,
  mul,
  div,
  neg,
  pow,
  sqr,
  sqrt,
  exp,
  ln,
  log10,
  sin,
  cos,
  tan,
  asin,
  acos,
  atan,
  atan2,
  sinh,
  cosh,
  tanh,
  abs,
  min,
  max,
  sgn,
  trunc,
  frac,
  round,
  modulo,
  // discrete
  lt,  ///< value: mode bit (live: a < b)
  le,
  gt,
  ge,
  eq,  ///< always live (|a − b| < 1e-12)
  ne,
  land,
  lor,
  lnot,
  truth,  ///< a used as a condition: mode bit (live: a >= 0.5)
  select,  ///< a ? b : c (a is a condition node)
  lim,  ///< clip(a, b, c) by mode (live: from the values)
  lapprox,  ///< piecewise-linear table `aux` at a
};

[[nodiscard]] std::string_view to_string(TOp op) noexcept;

/// True for operators whose value is a 0/1 condition.
[[nodiscard]] constexpr bool is_condition(TOp op) noexcept
{
  return op == TOp::lt || op == TOp::le || op == TOp::gt || op == TOp::ge
      || op == TOp::eq || op == TOp::ne || op == TOp::land || op == TOp::lor
      || op == TOp::lnot || op == TOp::truth;
}

/// Comparisons with a mode bit and a zero-crossing a − b.
[[nodiscard]] constexpr bool has_root(TOp op) noexcept
{
  return op == TOp::lt || op == TOp::le || op == TOp::gt || op == TOp::ge
      || op == TOp::truth;
}

struct TNode
{
  TOp op {TOp::konst};
  MaybeNode a {};
  MaybeNode b {};
  MaybeNode c {};
  double k {0.0};  ///< konst value
  int aux {-1};  ///< col / slot / table index
};

/// Mode of a clamp (`lim`) node.
enum class Clamp : std::uint8_t
{
  free,
  low,
  high,
};

/// Piecewise-linear table (x ascending).
struct Table
{
  std::vector<double> x {};
  std::vector<double> y {};
};

class Tape
{
public:
  NodeId add(TNode n);
  [[nodiscard]] NodeId konst(double v);
  [[nodiscard]] NodeId col(int c);
  [[nodiscard]] NodeId slot(int s);
  [[nodiscard]] NodeId unary(TOp op, NodeId a);
  [[nodiscard]] NodeId binary(TOp op, NodeId a, NodeId b);
  [[nodiscard]] NodeId ternary(TOp op, NodeId a, NodeId b, NodeId c);
  int add_table(Table t);

  [[nodiscard]] const TNode& node(NodeId n) const { return m_n_[n]; }
  [[nodiscard]] Count<NodeTag> size() const noexcept { return m_n_.size(); }
  [[nodiscard]] bool is_const(NodeId n) const
  {
    return m_n_[n].op == TOp::konst;
  }
  [[nodiscard]] const std::vector<Table>& tables() const noexcept
  {
    return m_tables_;
  }

  /// Evaluation context: leaf values and modes (indexed by node).
  struct Env
  {
    double t {0.0};
    std::span<const double> cols {};
    std::span<const double> slots {};
    std::span<const std::uint8_t> bits {};  ///< comparison / truth modes
    std::span<const Clamp> clamps {};  ///< lim modes
    bool live {false};
  };

  /// Forward sweep into `val` (resized to size()).
  void eval(const Env& env, std::vector<double>& val) const;
  /// Gradient of node `out` over the columns: `grad[c] += w · d out / d
  /// col c` for every column leaf reached (after `eval` into `val`).
  /// `adj` is scratch (resized).
  void gradient(const Env& env,
                std::span<const double> val,
                NodeId out,
                double w,
                std::vector<double>& adj,
                std::span<double> grad) const;
  /// Columns a node depends on (structural; every branch), sorted.
  [[nodiscard]] std::vector<int> support(NodeId out) const;
  /// Slots a node depends on (structural), sorted.
  [[nodiscard]] std::vector<int> slot_support(NodeId out) const;

  /// Value of a condition node read as a boolean.
  [[nodiscard]] static bool truthy(double v) noexcept { return v >= 0.5; }

private:
  IndexVector<NodeId, TNode> m_n_ {};
  std::vector<Table> m_tables_ {};
};

/// Piecewise-linear interpolation (constant beyond the ends) and its
/// slope.
[[nodiscard]] std::pair<double, double> table_eval(const Table& t, double x);

}  // namespace gtopt::stab::dsl
