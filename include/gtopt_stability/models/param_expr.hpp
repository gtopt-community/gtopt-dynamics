// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      param_expr.hpp
 * @brief     The "=expression" parameter vocabulary of models.json:
 *            syntax check and evaluation against a record's CONs
 * @date      2026-12-14
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A block parameter, limit or init_state of a models.json model may be
 * a CON name, a number, or an expression "=<expr>" over the record's
 * CONs.  The vocabulary is the one the compiled tables' texts use
 * (`graph_detail::expr_ok`, block_graph.hpp), now evaluated rather
 * than only drawn:
 *
 *   expr    := rel
 *   rel     := add (('<' | '>') add)*        1.0 when true, else 0.0
 *   add     := mul (('+' | '-') mul)*
 *   mul     := unary (('*' | '/') unary)*
 *   unary   := ('-' | '+') unary | primary
 *   primary := number | CON | const | fn '(' expr {',' expr} ')'
 *            | '(' expr ')'
 *   const   := pi | inf
 *   fn      := sin | cos | sqrt (one argument), min | max (two),
 *              if (three: if(c, a, b) = c != 0 ? a : b)
 *
 * Precedence, associativity (left) and the operation order are C++'s,
 * so a text that spells a compiled table's value function evaluates to
 * the same double, bit for bit (the parity test of the compiled graphs
 * checks it, tests/test_models_json_parity.cpp).  The text is evaluated
 * once per record at case build: build-time work, nothing hot.
 */

#pragma once

#include <expected>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/models/param_resolver.hpp>

namespace gtopt::stab
{

/// Syntax check of an expression (without its leading '='): the CON
/// names it reads, in order of appearance (repeats kept), or the reason
/// with the offending position.  Builtins (pi, inf, sin, ...) are not
/// CONs.
[[nodiscard]] std::expected<std::vector<std::string>, std::string>
check_param_expr(std::string_view expr);

/// The value of an expression (without its leading '=') for one record:
/// CON names resolve through `resolver`; an unknown CON or a syntax
/// error is the error, naming the CON or the position.
[[nodiscard]] std::expected<double, std::string> eval_param_expr(
    std::string_view expr, const ParamResolver& resolver);

}  // namespace gtopt::stab
