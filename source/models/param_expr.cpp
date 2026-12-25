// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      param_expr.cpp
 * @brief     "=expression" parameters of models.json (param_expr.hpp)
 * @date      2026-12-14
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <gtopt_stability/models/param_expr.hpp>

namespace gtopt::stab
{

namespace
{

/// Recursive-descent evaluator of the expression grammar of
/// param_expr.hpp.  Without a resolver it only checks the syntax and
/// collects the CON names (their values read 0).
class ParamExprParser
{
public:
  ParamExprParser(std::string_view text, const ParamResolver* resolver)
      : m_text_(text)
      , m_resolver_(resolver)
  {
  }

  /// The value of the whole text (error: syntax or unknown CON).
  std::expected<double, std::string> run()
  {
    skip_space();
    if (m_pos_ >= m_text_.size()) {
      return std::unexpected(std::string {"empty expression"});
    }
    const double v = rel();
    if (!m_error_.empty()) {
      return std::unexpected(m_error_);
    }
    skip_space();
    if (m_pos_ < m_text_.size()) {
      return std::unexpected(std::format(
          "unexpected '{}' at position {}", m_text_[m_pos_], m_pos_ + 1));
    }
    return v;
  }

  [[nodiscard]] const std::vector<std::string>& cons() const noexcept
  {
    return m_cons_;
  }

private:
  static constexpr double k_nan = std::numeric_limits<double>::quiet_NaN();

  void skip_space() noexcept
  {
    while (m_pos_ < m_text_.size() && m_text_[m_pos_] == ' ') {
      ++m_pos_;
    }
  }

  [[nodiscard]] bool at(char c) noexcept
  {
    skip_space();
    return m_pos_ < m_text_.size() && m_text_[m_pos_] == c;
  }

  double fail(std::string why)
  {
    if (m_error_.empty()) {
      m_error_ = std::move(why);
    }
    m_pos_ = m_text_.size();  // stop consuming: every caller unwinds
    return k_nan;
  }

  static bool is_ident_start(char c) noexcept
  {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
  }

  static bool is_ident_char(char c) noexcept
  {
    return is_ident_start(c) || (c >= '0' && c <= '9');
  }

  static bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }

  /// rel := add (('<' | '>') add)*: C++ gives a bool, read as 1 / 0
  double rel()
  {
    double v = add();
    while (at('<') || at('>')) {
      const char op = m_text_[m_pos_++];
      const double r = add();
      const bool holds = op == '<' ? v < r : v > r;
      v = holds ? 1.0 : 0.0;
    }
    return v;
  }

  double add()
  {
    double v = mul();
    while (at('+') || at('-')) {
      const char op = m_text_[m_pos_++];
      const double r = mul();
      v = op == '+' ? v + r : v - r;
    }
    return v;
  }

  double mul()
  {
    double v = unary();
    while (at('*') || at('/')) {
      const char op = m_text_[m_pos_++];
      const double r = unary();
      v = op == '*' ? v * r : v / r;
    }
    return v;
  }

  double unary()
  {
    if (at('-')) {
      ++m_pos_;
      return -unary();
    }
    if (at('+')) {
      ++m_pos_;
      return unary();
    }
    return primary();
  }

  double number()
  {
    const std::size_t b = m_pos_;
    while (m_pos_ < m_text_.size()
           && (is_digit(m_text_[m_pos_]) || m_text_[m_pos_] == '.'))
    {
      ++m_pos_;
    }
    if (m_pos_ < m_text_.size()
        && (m_text_[m_pos_] == 'e' || m_text_[m_pos_] == 'E'))
    {
      ++m_pos_;
      if (m_pos_ < m_text_.size()
          && (m_text_[m_pos_] == '+' || m_text_[m_pos_] == '-'))
      {
        ++m_pos_;
      }
      while (m_pos_ < m_text_.size() && is_digit(m_text_[m_pos_])) {
        ++m_pos_;
      }
    }
    const auto token = m_text_.substr(b, m_pos_ - b);
    double v = 0.0;
    const auto [end, ec] =
        std::from_chars(token.data(), token.data() + token.size(), v);
    if (ec != std::errc {} || end != token.data() + token.size()) {
      return fail(std::format("bad number '{}' at position {}", token, b + 1));
    }
    return v;
  }

  /// The arguments of fn(...): `n` expressions separated by commas.
  std::optional<std::vector<double>> args(std::string_view fn, std::size_t n)
  {
    if (!at('(')) {
      fail(std::format("'{}' needs '(' at position {}", fn, m_pos_ + 1));
      return std::nullopt;
    }
    ++m_pos_;
    std::vector<double> out;
    for (std::size_t k = 0; k < n; ++k) {
      if (k > 0) {
        if (!at(',')) {
          fail(std::format(
              "'{}' takes {} arguments: ',' expected at position {}",
              fn,
              n,
              m_pos_ + 1));
          return std::nullopt;
        }
        ++m_pos_;
      }
      out.push_back(rel());
    }
    if (!at(')')) {
      fail(std::format("'{}' takes {} argument{}: ')' expected at position {}",
                       fn,
                       n,
                       n == 1 ? "" : "s",
                       m_pos_ + 1));
      return std::nullopt;
    }
    ++m_pos_;
    return out;
  }

  double identifier()
  {
    const std::size_t b = m_pos_;
    while (m_pos_ < m_text_.size() && is_ident_char(m_text_[m_pos_])) {
      ++m_pos_;
    }
    const auto id = m_text_.substr(b, m_pos_ - b);
    if (id == "pi") {
      return std::numbers::pi;
    }
    if (id == "inf") {
      return std::numeric_limits<double>::infinity();
    }
    if (id == "sin" || id == "cos" || id == "sqrt") {
      const auto a = args(id, 1);
      if (!a) {
        return k_nan;
      }
      const double x = (*a)[0];
      if (id == "sin") {
        return std::sin(x);
      }
      if (id == "cos") {
        return std::cos(x);
      }
      return std::sqrt(x);
    }
    if (id == "if") {
      // if(c, a, b): a when c != 0, else b (both are evaluated: an
      // unknown CON fails in either branch)
      const auto a = args(id, 3);
      if (!a) {
        return k_nan;
      }
      return (*a)[0] != 0.0 ? (*a)[1] : (*a)[2];
    }
    if (id == "min" || id == "max") {
      const auto a = args(id, 2);
      if (!a) {
        return k_nan;
      }
      // std::min / std::max of the compiled tables: the first argument
      // wins a tie (min: b < a ? b : a; max: a < b ? b : a)
      const double x = (*a)[0];
      const double y = (*a)[1];
      if (id == "min") {
        return y < x ? y : x;
      }
      return x < y ? y : x;
    }
    m_cons_.emplace_back(id);
    if (m_resolver_ == nullptr) {
      return 0.0;  // syntax check only
    }
    if (const auto v = m_resolver_->find(id)) {
      return *v;
    }
    return fail(std::format("unknown CON '{}'", id));
  }

  double primary()
  {
    skip_space();
    if (m_pos_ >= m_text_.size()) {
      return fail(std::format("operand expected at position {}", m_pos_ + 1));
    }
    const char c = m_text_[m_pos_];
    if (c == '(') {
      ++m_pos_;
      const double v = rel();
      if (!at(')')) {
        return fail(std::format("')' expected at position {}", m_pos_ + 1));
      }
      ++m_pos_;
      return v;
    }
    if (is_digit(c) || c == '.') {
      return number();
    }
    if (is_ident_start(c)) {
      return identifier();
    }
    return fail(std::format("unexpected '{}' at position {}", c, m_pos_ + 1));
  }

  std::string_view m_text_;
  const ParamResolver* m_resolver_;
  std::size_t m_pos_ {0};
  std::string m_error_ {};
  std::vector<std::string> m_cons_ {};
};

}  // namespace

std::expected<std::vector<std::string>, std::string> check_param_expr(
    std::string_view expr)
{
  ParamExprParser parser {expr, nullptr};
  if (auto v = parser.run(); !v) {
    return std::unexpected(
        std::format("expression '={}': {}", expr, v.error()));
  }
  return parser.cons();
}

std::expected<double, std::string> eval_param_expr(
    std::string_view expr, const ParamResolver& resolver)
{
  ParamExprParser parser {expr, &resolver};
  auto v = parser.run();
  if (!v) {
    return std::unexpected(
        std::format("expression '={}': {}", expr, v.error()));
  }
  return *v;
}

}  // namespace gtopt::stab
