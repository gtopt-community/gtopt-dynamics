// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      parser.hpp
 * @brief     Lexer and recursive-descent parser of the PowerFactory DSL
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Input: the equation rows of one block definition (`sAddEquat`), one
 * string per row.  `!` starts a comment (outside a string); a row whose
 * first non-blank character is `&` continues the previous statement.
 *
 * Operator precedence, lowest first: `.or.`, `.and.`, `.not.`, the
 * comparisons (`<  <=  >  >=  =  ==  <>  !=`, non-associative), `+ -`,
 * `* /`, unary `- +`, `^` (right associative).  Function names are
 * matched case-insensitively and stored lower-case; identifiers keep
 * their case (DSL variables are case-sensitive).
 *
 * Anything the grammar does not accept is an error naming the model,
 * the row and the offending text; nothing is skipped silently.
 */

#pragma once

#include <expected>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/dsl/ast.hpp>

namespace gtopt::stab::dsl
{

/// Parse the equation rows of block definition `model`.
[[nodiscard]] std::expected<Program, DslError> parse_program(
    std::string_view model, std::span<const std::string> rows);

/// Same, rows separated by '\n'.
[[nodiscard]] std::expected<Program, DslError> parse_program_text(
    std::string_view model, std::string_view text);

/// Parse one expression into `prog`'s pool (tests, table cells).
[[nodiscard]] std::expected<ExprId, DslError> parse_expression(
    Program& prog, std::string_view model, std::string_view text, int line);

}  // namespace gtopt::stab::dsl
