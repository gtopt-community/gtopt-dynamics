// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      ast.hpp
 * @brief     Abstract syntax of the PowerFactory DSL equation language
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The equations of one DSL block definition (`BlkDef.sAddEquat` rows of
 * a DGS export) parse into a `Program`: a list of statements over an
 * expression pool.  The statements are the DSL forms
 *
 *     x. = expr            state derivative
 *     y  = expr            algebraic assignment
 *     inc(x) = expr        initial value (also inc0, incfix, loopinc,
 *                          newtoninc)
 *     limits(p) = [a, b)   parameter range check (also limfix)
 *     vardef(v) = 'unit';'description'
 *     output(cond, 'text') message at initialisation
 *     event(...)           kept, rejected by the compiler
 *
 * Expressions are numbers, strings (function arguments only),
 * identifiers, the arithmetic / comparison / logical operators
 * (`.and.`, `.or.`, `.not.`, `<>`), calls and `x.` (a state derivative
 * referenced on a right-hand side).  `{...}` groups like `(...)`.
 *
 * Every statement keeps its source line (1-based position in the
 * equation rows; a continuation row `&...` belongs to the statement it
 * continues), so later stages report model, line and construct.
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/index_vector.hpp>
#include <gtopt/strict_index.hpp>

namespace gtopt::stab::dsl
{

struct ExprTag  ///< node of a `Program`'s expression pool
{
};
using ExprId = Idx<ExprTag>;
using MaybeExpr = MaybeIdx<ExprTag>;

enum class ExprOp : std::uint8_t
{
  number,
  string,  ///< 'text' (function arguments: output, event)
  ident,  ///< variable or parameter
  deriv,  ///< x. on a right-hand side
  call,  ///< name(args)
  neg,
  lnot,
  add,
  sub,
  mul,
  div,
  pow,
  lt,
  le,
  gt,
  ge,
  eq,
  ne,
  land,
  lor,
};

[[nodiscard]] std::string_view to_string(ExprOp op) noexcept;

struct Expr
{
  ExprOp op {ExprOp::number};
  double value {0.0};  ///< number
  std::string name {};  ///< ident / deriv / call (lower-case) / string
  std::vector<ExprId> args {};
};

enum class StmtKind : std::uint8_t
{
  assign,  ///< target = expr
  deriv,  ///< target. = expr
  inc,  ///< inc(target) = expr
  inc0,  ///< inc0(target) = expr (only when target is not connected)
  incfix,  ///< incfix(target) = expr (fixed during iterative init)
  loopinc,  ///< loopinc(target) = estimate
  newtoninc,  ///< newtoninc(target) = estimate
  limits,  ///< limits(target) = interval
  limfix,  ///< limfix(target) = interval (checked once)
  vardef,  ///< vardef(target) = 'unit';'description'
  output,  ///< output(cond, 'text')
  event,  ///< event(...) (not compiled)
};

[[nodiscard]] std::string_view to_string(StmtKind k) noexcept;

/// A parameter range of limits() / limfix(): '[' / ']' closed.
struct Interval
{
  std::optional<double> lo {};
  std::optional<double> hi {};
  bool lo_closed {false};
  bool hi_closed {false};
};

struct Stmt
{
  StmtKind kind {StmtKind::assign};
  std::string target {};
  MaybeExpr expr {};  ///< value (assign, deriv, inc*), call (output/event)
  Interval range {};  ///< limits / limfix
  std::string unit {};  ///< vardef
  std::string description {};  ///< vardef
  int line {0};  ///< 1-based equation row
  std::string text {};  ///< source text (comments removed)
};

struct Program
{
  IndexVector<ExprId, Expr> pool {};
  std::vector<Stmt> stmts {};

  [[nodiscard]] const Expr& at(ExprId id) const { return pool[id]; }
  /// Render an expression back to DSL text (diagnostics, tests).
  [[nodiscard]] std::string render(ExprId id) const;
};

/// A diagnostic: model, line, construct and what is wrong.
struct DslError
{
  std::string model {};
  int line {0};
  std::string construct {};  ///< offending token / function / statement
  std::string message {};

  [[nodiscard]] std::string str() const;
};

}  // namespace gtopt::stab::dsl
