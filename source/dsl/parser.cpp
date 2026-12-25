// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      parser.cpp
 * @brief     Lexer and recursive-descent parser of the PowerFactory DSL
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <format>
#include <optional>
#include <utility>

#include <gtopt_stability/dsl/parser.hpp>

namespace gtopt::stab::dsl
{

std::string_view to_string(ExprOp op) noexcept
{
  switch (op) {
    case ExprOp::number:
      return "number";
    case ExprOp::string:
      return "string";
    case ExprOp::ident:
      return "ident";
    case ExprOp::deriv:
      return "deriv";
    case ExprOp::call:
      return "call";
    case ExprOp::neg:
      return "-";
    case ExprOp::lnot:
      return ".not.";
    case ExprOp::add:
      return "+";
    case ExprOp::sub:
      return "-";
    case ExprOp::mul:
      return "*";
    case ExprOp::div:
      return "/";
    case ExprOp::pow:
      return "^";
    case ExprOp::lt:
      return "<";
    case ExprOp::le:
      return "<=";
    case ExprOp::gt:
      return ">";
    case ExprOp::ge:
      return ">=";
    case ExprOp::eq:
      return "=";
    case ExprOp::ne:
      return "<>";
    case ExprOp::land:
      return ".and.";
    case ExprOp::lor:
      return ".or.";
  }
  return "?";
}

std::string_view to_string(StmtKind k) noexcept
{
  switch (k) {
    case StmtKind::assign:
      return "assign";
    case StmtKind::deriv:
      return "deriv";
    case StmtKind::inc:
      return "inc";
    case StmtKind::inc0:
      return "inc0";
    case StmtKind::incfix:
      return "incfix";
    case StmtKind::loopinc:
      return "loopinc";
    case StmtKind::newtoninc:
      return "newtoninc";
    case StmtKind::limits:
      return "limits";
    case StmtKind::limfix:
      return "limfix";
    case StmtKind::vardef:
      return "vardef";
    case StmtKind::output:
      return "output";
    case StmtKind::event:
      return "event";
  }
  return "?";
}

std::string DslError::str() const
{
  return std::format(
      "DSL model '{}' line {}: {} [{}]", model, line, message, construct);
}

namespace
{

// ---- lexer ---------------------------------------------------------------

enum class TokKind : std::uint8_t
{
  number,
  ident,
  string,
  op,  ///< punctuation / operator; keyword operators as "and" "or" "not"
  end,
};

struct Token
{
  TokKind kind {TokKind::end};
  std::string text {};
  double value {0.0};
};

[[nodiscard]] char dsl_lower(char c) noexcept
{
  return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
}

[[nodiscard]] bool dsl_is_alpha(char c) noexcept
{
  return std::isalpha(static_cast<unsigned char>(c)) != 0 || c == '_';
}

[[nodiscard]] bool dsl_is_digit(char c) noexcept
{
  return c >= '0' && c <= '9';
}

[[nodiscard]] std::string dsl_lower_str(std::string_view s)
{
  std::string out(s);
  std::ranges::transform(out, out.begin(), dsl_lower);
  return out;
}

/// ".and." / ".or." / ".not." at `pos` (case-insensitive): the keyword,
/// else empty.
[[nodiscard]] std::string_view dsl_keyword_at(std::string_view s,
                                              std::size_t pos) noexcept
{
  for (const std::string_view kw : {".and.", ".or.", ".not."}) {
    if (pos + kw.size() <= s.size()) {
      bool same = true;
      for (std::size_t k = 0; k < kw.size(); ++k) {
        if (dsl_lower(s[pos + k]) != kw[k]) {
          same = false;
          break;
        }
      }
      if (same) {
        return kw;
      }
    }
  }
  return {};
}

class Lexer
{
public:
  Lexer(std::string_view text, std::string_view model, int line)
      : m_s_(text)
      , m_model_(model)
      , m_line_(line)
  {
  }

  [[nodiscard]] std::expected<std::vector<Token>, DslError> run()
  {
    std::vector<Token> out;
    while (true) {
      while (m_i_ < m_s_.size()
             && std::isspace(static_cast<unsigned char>(m_s_[m_i_])) != 0)
      {
        ++m_i_;
      }
      if (m_i_ >= m_s_.size()) {
        out.push_back(Token {.kind = TokKind::end});
        return out;
      }
      auto t = next();
      if (!t) {
        return std::unexpected(t.error());
      }
      out.push_back(std::move(*t));
    }
  }

private:
  [[nodiscard]] DslError error(std::string construct, std::string msg) const
  {
    return DslError {.model = std::string(m_model_),
                     .line = m_line_,
                     .construct = std::move(construct),
                     .message = std::move(msg)};
  }

  [[nodiscard]] std::expected<Token, DslError> number()
  {
    const std::size_t b = m_i_;
    while (m_i_ < m_s_.size() && dsl_is_digit(m_s_[m_i_])) {
      ++m_i_;
    }
    if (m_i_ < m_s_.size() && m_s_[m_i_] == '.'
        && dsl_keyword_at(m_s_, m_i_).empty())
    {
      ++m_i_;
      while (m_i_ < m_s_.size() && dsl_is_digit(m_s_[m_i_])) {
        ++m_i_;
      }
    }
    if (m_i_ < m_s_.size() && (m_s_[m_i_] == 'e' || m_s_[m_i_] == 'E')) {
      std::size_t j = m_i_ + 1;
      if (j < m_s_.size() && (m_s_[j] == '+' || m_s_[j] == '-')) {
        ++j;
      }
      if (j < m_s_.size() && dsl_is_digit(m_s_[j])) {
        m_i_ = j;
        while (m_i_ < m_s_.size() && dsl_is_digit(m_s_[m_i_])) {
          ++m_i_;
        }
      }
    }
    const auto txt = m_s_.substr(b, m_i_ - b);
    double v = 0.0;
    // from_chars rejects a leading '.'; prefix a zero
    std::string buf =
        txt.front() == '.' ? "0" + std::string(txt) : std::string(txt);
    if (!buf.empty() && buf.back() == '.') {
      buf.push_back('0');
    }
    const auto r = std::from_chars(buf.data(), buf.data() + buf.size(), v);
    if (r.ec != std::errc {} || r.ptr != buf.data() + buf.size()) {
      return std::unexpected(error(std::string(txt), "bad number"));
    }
    return Token {
        .kind = TokKind::number, .text = std::string(txt), .value = v};
  }

  [[nodiscard]] std::expected<Token, DslError> next()
  {
    const char c = m_s_[m_i_];
    if (dsl_is_digit(c)
        || (c == '.' && m_i_ + 1 < m_s_.size() && dsl_is_digit(m_s_[m_i_ + 1])))
    {
      return number();
    }
    if (dsl_is_alpha(c)) {
      const std::size_t b = m_i_;
      while (m_i_ < m_s_.size()
             && (dsl_is_alpha(m_s_[m_i_]) || dsl_is_digit(m_s_[m_i_])))
      {
        ++m_i_;
      }
      return Token {.kind = TokKind::ident,
                    .text = std::string(m_s_.substr(b, m_i_ - b))};
    }
    if (c == '\'' || c == '"') {
      const std::size_t e = m_s_.find(c, m_i_ + 1);
      if (e == std::string_view::npos) {
        return std::unexpected(
            error(std::string(m_s_.substr(m_i_)), "unterminated string"));
      }
      Token t {.kind = TokKind::string,
               .text = std::string(m_s_.substr(m_i_ + 1, e - m_i_ - 1))};
      m_i_ = e + 1;
      return t;
    }
    if (c == '.') {
      if (const auto kw = dsl_keyword_at(m_s_, m_i_); !kw.empty()) {
        m_i_ += kw.size();
        return Token {.kind = TokKind::op,
                      .text = std::string(kw.substr(1, kw.size() - 2))};
      }
      ++m_i_;
      return Token {.kind = TokKind::op, .text = "."};
    }
    for (const std::string_view two : {"<=", ">=", "<>", "==", "!=", "**"}) {
      if (m_s_.substr(m_i_, 2) == two) {
        m_i_ += 2;
        return Token {
            .kind = TokKind::op,
            .text = two == "**" ? std::string("^") : std::string(two)};
      }
    }
    constexpr std::string_view singles = "+-*/^(){}[],;=<>";
    if (singles.contains(c)) {
      ++m_i_;
      return Token {.kind = TokKind::op, .text = std::string(1, c)};
    }
    return std::unexpected(error(std::string(1, c), "unexpected character"));
  }

  std::string_view m_s_;
  std::string_view m_model_;
  int m_line_;
  std::size_t m_i_ {0};
};

// ---- parser --------------------------------------------------------------

class Parser
{
public:
  Parser(Program& prog,
         std::vector<Token> toks,
         std::string_view model,
         int line)
      : m_p_(&prog)
      , m_t_(std::move(toks))
      , m_model_(model)
      , m_line_(line)
  {
  }

  [[nodiscard]] std::expected<ExprId, DslError> expression()
  {
    return or_expr();
  }

  [[nodiscard]] bool at_end() const noexcept
  {
    return peek().kind == TokKind::end;
  }
  [[nodiscard]] const Token& peek(std::size_t k = 0) const noexcept
  {
    const std::size_t i = std::min(m_k_ + k, m_t_.size() - 1);
    return m_t_[i];
  }
  [[nodiscard]] bool is_op(std::string_view s, std::size_t k = 0) const
  {
    return peek(k).kind == TokKind::op && peek(k).text == s;
  }
  void advance() noexcept
  {
    if (m_k_ + 1 < m_t_.size()) {
      ++m_k_;
    }
  }
  [[nodiscard]] DslError error(std::string msg) const
  {
    const auto& t = peek();
    return DslError {.model = std::string(m_model_),
                     .line = m_line_,
                     .construct = t.kind == TokKind::end
                         ? std::string("<end of statement>")
                         : t.text,
                     .message = std::move(msg)};
  }
  [[nodiscard]] std::expected<void, DslError> expect(std::string_view s)
  {
    if (!is_op(s)) {
      return std::unexpected(error(std::format("expected '{}'", s)));
    }
    advance();
    return {};
  }

  ExprId make(ExprOp op, std::vector<ExprId> args = {})
  {
    return m_p_->pool.push_back(Expr {.op = op, .args = std::move(args)});
  }

private:
  using Res = std::expected<ExprId, DslError>;

  Res or_expr()
  {
    auto lhs = and_expr();
    while (lhs && is_op("or")) {
      advance();
      auto rhs = and_expr();
      if (!rhs) {
        return rhs;
      }
      lhs = make(ExprOp::lor, {*lhs, *rhs});
    }
    return lhs;
  }

  Res and_expr()
  {
    auto lhs = not_expr();
    while (lhs && is_op("and")) {
      advance();
      auto rhs = not_expr();
      if (!rhs) {
        return rhs;
      }
      lhs = make(ExprOp::land, {*lhs, *rhs});
    }
    return lhs;
  }

  Res not_expr()
  {
    if (is_op("not")) {
      advance();
      auto a = not_expr();
      if (!a) {
        return a;
      }
      return make(ExprOp::lnot, {*a});
    }
    return cmp_expr();
  }

  Res cmp_expr()
  {
    auto lhs = add_expr();
    if (!lhs) {
      return lhs;
    }
    struct C
    {
      std::string_view s;
      ExprOp op;
    };
    static constexpr std::array<C, 8> cmps {{
        {.s = "<", .op = ExprOp::lt},
        {.s = "<=", .op = ExprOp::le},
        {.s = ">", .op = ExprOp::gt},
        {.s = ">=", .op = ExprOp::ge},
        {.s = "=", .op = ExprOp::eq},
        {.s = "==", .op = ExprOp::eq},
        {.s = "<>", .op = ExprOp::ne},
        {.s = "!=", .op = ExprOp::ne},
    }};
    for (const auto& c : cmps) {
      if (is_op(c.s)) {
        advance();
        auto rhs = add_expr();
        if (!rhs) {
          return rhs;
        }
        const auto e = make(c.op, {*lhs, *rhs});
        for (const auto& d : cmps) {
          if (is_op(d.s)) {
            return std::unexpected(error("chained comparison (use .and.)"));
          }
        }
        return e;
      }
    }
    return lhs;
  }

  Res add_expr()
  {
    auto lhs = mul_expr();
    while (lhs && (is_op("+") || is_op("-"))) {
      const auto op = is_op("+") ? ExprOp::add : ExprOp::sub;
      advance();
      auto rhs = mul_expr();
      if (!rhs) {
        return rhs;
      }
      lhs = make(op, {*lhs, *rhs});
    }
    return lhs;
  }

  Res mul_expr()
  {
    auto lhs = unary();
    while (lhs && (is_op("*") || is_op("/"))) {
      const auto op = is_op("*") ? ExprOp::mul : ExprOp::div;
      advance();
      auto rhs = unary();
      if (!rhs) {
        return rhs;
      }
      lhs = make(op, {*lhs, *rhs});
    }
    return lhs;
  }

  Res unary()
  {
    if (is_op("-")) {
      advance();
      auto a = unary();
      if (!a) {
        return a;
      }
      return make(ExprOp::neg, {*a});
    }
    if (is_op("+")) {
      advance();
      return unary();
    }
    if (is_op("not")) {  // ".not." after an operator: a > .not. b
      return not_expr();
    }
    return power();
  }

  Res power()
  {
    auto base = primary();
    if (base && is_op("^")) {
      advance();
      auto ex = unary();
      if (!ex) {
        return ex;
      }
      return make(ExprOp::pow, {*base, *ex});
    }
    return base;
  }

  Res primary()
  {
    const Token t = peek();
    if (t.kind == TokKind::number) {
      advance();
      const auto id = make(ExprOp::number);
      m_p_->pool[id].value = t.value;
      return id;
    }
    if (t.kind == TokKind::string) {
      advance();
      const auto id = make(ExprOp::string);
      m_p_->pool[id].name = t.text;
      return id;
    }
    if (t.kind == TokKind::ident) {
      advance();
      if (is_op("(")) {
        advance();
        std::vector<ExprId> args;
        if (!is_op(")")) {
          while (true) {
            auto a = or_expr();
            if (!a) {
              return a;
            }
            args.push_back(*a);
            if (is_op(",")) {
              advance();
              continue;
            }
            break;
          }
        }
        if (auto r = expect(")"); !r) {
          return std::unexpected(r.error());
        }
        const auto id = make(ExprOp::call, std::move(args));
        m_p_->pool[id].name = dsl_lower_str(t.text);
        return id;
      }
      if (is_op(".")) {  // x. on a right-hand side
        advance();
        const auto id = make(ExprOp::deriv);
        m_p_->pool[id].name = t.text;
        return id;
      }
      const auto id = make(ExprOp::ident);
      m_p_->pool[id].name = t.text;
      return id;
    }
    if (is_op("(") || is_op("{")) {
      const std::string close = is_op("(") ? ")" : "}";
      advance();
      auto e = or_expr();
      if (!e) {
        return e;
      }
      if (auto r = expect(close); !r) {
        return std::unexpected(r.error());
      }
      return e;
    }
    return std::unexpected(error("expected an operand"));
  }

  Program* m_p_;
  std::vector<Token> m_t_;
  std::string_view m_model_;
  int m_line_;
  std::size_t m_k_ {0};
};

/// Remove a '!' comment (outside quotes); returns the code part.
[[nodiscard]] std::string_view dsl_strip_comment(std::string_view row) noexcept
{
  char quote = 0;
  for (std::size_t i = 0; i < row.size(); ++i) {
    const char c = row[i];
    if (quote != 0) {
      if (c == quote) {
        quote = 0;
      }
      continue;
    }
    if (c == '\'' || c == '"') {
      quote = c;
    } else if (c == '!' && (i + 1 >= row.size() || row[i + 1] != '=')) {
      return row.substr(0, i);
    }
  }
  return row;
}

[[nodiscard]] std::string_view dsl_trim(std::string_view s) noexcept
{
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front())) != 0)
  {
    s.remove_prefix(1);
  }
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())) != 0)
  {
    s.remove_suffix(1);
  }
  return s;
}

/// A signed numeric constant of an interval bound.
[[nodiscard]] std::optional<double> dsl_const_value(const Program& p, ExprId e)
{
  const auto& x = p.at(e);
  if (x.op == ExprOp::number) {
    return x.value;
  }
  if (x.op == ExprOp::neg) {
    if (auto v = dsl_const_value(p, x.args[0])) {
      return -*v;
    }
  }
  return std::nullopt;
}

[[nodiscard]] std::expected<void, DslError> dsl_statement(
    Program& prog, std::string_view model, std::string_view text, int line)
{
  Lexer lex(text, model, line);
  auto toks = lex.run();
  if (!toks) {
    return std::unexpected(toks.error());
  }
  Parser ps(prog, std::move(*toks), model, line);
  Stmt st {.line = line, .text = std::string(text)};

  const Token first = ps.peek();
  const std::string head =
      first.kind == TokKind::ident ? dsl_lower_str(first.text) : std::string {};

  const auto finish = [&] -> std::expected<void, DslError>
  {
    if (!ps.at_end()) {
      return std::unexpected(ps.error("unexpected text after statement"));
    }
    prog.stmts.push_back(std::move(st));
    return {};
  };

  const auto target_list =
      [&] -> std::expected<std::vector<std::string>, DslError>
  {
    if (auto r = ps.expect("("); !r) {
      return std::unexpected(r.error());
    }
    std::vector<std::string> names;
    while (true) {
      if (ps.peek().kind != TokKind::ident) {
        return std::unexpected(ps.error("expected a variable name"));
      }
      names.push_back(ps.peek().text);
      ps.advance();
      if (ps.is_op(",")) {
        ps.advance();
        continue;
      }
      break;
    }
    if (auto r = ps.expect(")"); !r) {
      return std::unexpected(r.error());
    }
    return names;
  };

  struct IncForm
  {
    std::string_view name;
    StmtKind kind;
  };
  static constexpr std::array<IncForm, 5> inc_forms {{
      {.name = "inc", .kind = StmtKind::inc},
      {.name = "inc0", .kind = StmtKind::inc0},
      {.name = "incfix", .kind = StmtKind::incfix},
      {.name = "loopinc", .kind = StmtKind::loopinc},
      {.name = "newtoninc", .kind = StmtKind::newtoninc},
  }};

  if (ps.is_op("(", 1)) {
    for (const auto& f : inc_forms) {
      if (head != f.name) {
        continue;
      }
      ps.advance();
      auto names = target_list();
      if (!names) {
        return std::unexpected(names.error());
      }
      if (names->size() != 1) {
        return std::unexpected(DslError {
            .model = std::string(model),
            .line = line,
            .construct = std::string(f.name),
            .message = "initialisation of several variables at once"});
      }
      if (auto r = ps.expect("="); !r) {
        return std::unexpected(r.error());
      }
      auto e = ps.expression();
      if (!e) {
        return std::unexpected(e.error());
      }
      st.kind = f.kind;
      st.target = names->front();
      st.expr = *e;
      return finish();
    }
    if (head == "limits" || head == "limfix") {
      ps.advance();
      auto names = target_list();
      if (!names) {
        return std::unexpected(names.error());
      }
      if (auto r = ps.expect("="); !r) {
        return std::unexpected(r.error());
      }
      Interval iv;
      if (ps.is_op("[")) {
        iv.lo_closed = true;
      } else if (!ps.is_op("(")) {
        return std::unexpected(ps.error("expected '[' or '(' of a range"));
      }
      ps.advance();
      const auto bound = [&] -> std::expected<std::optional<double>, DslError>
      {
        if (ps.is_op(",") || ps.is_op("]") || ps.is_op(")")) {
          return std::optional<double> {};
        }
        auto e = ps.expression();
        if (!e) {
          return std::unexpected(e.error());
        }
        auto v = dsl_const_value(prog, *e);
        if (!v) {
          return std::unexpected(DslError {.model = std::string(model),
                                           .line = line,
                                           .construct = prog.render(*e),
                                           .message = "range bound is not a "
                                                      "number"});
        }
        return v;
      };
      auto lo = bound();
      if (!lo) {
        return std::unexpected(lo.error());
      }
      if (auto r = ps.expect(","); !r) {
        return std::unexpected(r.error());
      }
      auto hi = bound();
      if (!hi) {
        return std::unexpected(hi.error());
      }
      if (ps.is_op("]")) {
        iv.hi_closed = true;
      } else if (!ps.is_op(")")) {
        return std::unexpected(ps.error("expected ']' or ')' of a range"));
      }
      ps.advance();
      iv.lo = *lo;
      iv.hi = *hi;
      if (!ps.at_end()) {
        return std::unexpected(ps.error("unexpected text after range"));
      }
      for (const auto& n : *names) {
        prog.stmts.push_back(Stmt {
            .kind = head == "limits" ? StmtKind::limits : StmtKind::limfix,
            .target = n,
            .range = iv,
            .line = line,
            .text = std::string(text)});
      }
      return {};
    }
    if (head == "vardef") {
      ps.advance();
      auto names = target_list();
      if (!names) {
        return std::unexpected(names.error());
      }
      if (auto r = ps.expect("="); !r) {
        return std::unexpected(r.error());
      }
      std::vector<std::string> strs;
      // an empty unit: vardef(K) = ;'text' (PowerFactory writes it so)
      if (ps.is_op(";")) {
        strs.emplace_back();
        ps.advance();
      }
      while (ps.peek().kind == TokKind::string) {
        strs.push_back(ps.peek().text);
        ps.advance();
        if (ps.is_op(";")) {
          ps.advance();
        }
      }
      if (!ps.at_end()) {
        return std::unexpected(ps.error("vardef expects 'unit';'text'"));
      }
      for (const auto& n : *names) {
        prog.stmts.push_back(
            Stmt {.kind = StmtKind::vardef,
                  .target = n,
                  .unit = strs.empty() ? std::string {} : strs[0],
                  .description = strs.size() > 1 ? strs[1] : std::string {},
                  .line = line,
                  .text = std::string(text)});
      }
      return {};
    }
    if (head == "output" || head == "event") {
      auto e = ps.expression();
      if (!e) {
        return std::unexpected(e.error());
      }
      st.kind = head == "output" ? StmtKind::output : StmtKind::event;
      st.expr = *e;
      return finish();
    }
  }

  if (first.kind != TokKind::ident) {
    return std::unexpected(ps.error("a statement starts with a variable"));
  }
  ps.advance();
  st.target = first.text;
  st.kind = StmtKind::assign;
  if (ps.is_op(".")) {
    ps.advance();
    st.kind = StmtKind::deriv;
  }
  if (!ps.is_op("=")) {
    return std::unexpected(ps.error("statement form not recognised"));
  }
  ps.advance();
  auto e = ps.expression();
  if (!e) {
    return std::unexpected(e.error());
  }
  st.expr = *e;
  return finish();
}

}  // namespace

std::string Program::render(ExprId id) const
{
  const auto& e = at(id);
  switch (e.op) {
    case ExprOp::number:
      return std::format("{}", e.value);
    case ExprOp::string:
      return std::format("'{}'", e.name);
    case ExprOp::ident:
      return e.name;
    case ExprOp::deriv:
      return e.name + ".";
    case ExprOp::call: {
      std::string s = e.name + "(";
      for (std::size_t k = 0; k < e.args.size(); ++k) {
        if (k > 0) {
          s += ',';
        }
        s += render(e.args[k]);
      }
      return s + ")";
    }
    case ExprOp::neg:
      return "(-" + render(e.args[0]) + ")";
    case ExprOp::lnot:
      return "(.not." + render(e.args[0]) + ")";
    default:
      return "(" + render(e.args[0]) + std::string(to_string(e.op))
          + render(e.args[1]) + ")";
  }
}

std::expected<ExprId, DslError> parse_expression(Program& prog,
                                                 std::string_view model,
                                                 std::string_view text,
                                                 int line)
{
  Lexer lex(text, model, line);
  auto toks = lex.run();
  if (!toks) {
    return std::unexpected(toks.error());
  }
  Parser ps(prog, std::move(*toks), model, line);
  auto e = ps.expression();
  if (e && !ps.at_end()) {
    return std::unexpected(ps.error("unexpected text after expression"));
  }
  return e;
}

std::expected<Program, DslError> parse_program(
    std::string_view model, std::span<const std::string> rows)
{
  Program prog;
  std::string cur;
  int cur_line = 0;
  const auto flush = [&] -> std::expected<void, DslError>
  {
    const auto t = dsl_trim(cur);
    if (!t.empty()) {
      if (auto r = dsl_statement(prog, model, t, cur_line); !r) {
        return r;
      }
    }
    cur.clear();
    return {};
  };
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const auto code = dsl_trim(dsl_strip_comment(rows[i]));
    if (code.empty()) {
      continue;
    }
    if (code.front() == '&') {
      if (cur.empty()) {
        return std::unexpected(
            DslError {.model = std::string(model),
                      .line = static_cast<int>(i + 1),
                      .construct = "&",
                      .message = "continuation row without a statement"});
      }
      cur += ' ';
      cur += code.substr(1);
      continue;
    }
    if (auto r = flush(); !r) {
      return std::unexpected(r.error());
    }
    cur = std::string(code);
    cur_line = static_cast<int>(i + 1);
  }
  if (auto r = flush(); !r) {
    return std::unexpected(r.error());
  }
  return prog;
}

std::expected<Program, DslError> parse_program_text(std::string_view model,
                                                    std::string_view text)
{
  std::vector<std::string> rows;
  std::size_t b = 0;
  while (b <= text.size()) {
    const auto e = text.find('\n', b);
    const auto n = e == std::string_view::npos ? text.size() : e;
    rows.emplace_back(text.substr(b, n - b));
    if (e == std::string_view::npos) {
      break;
    }
    b = e + 1;
  }
  return parse_program(model, rows);
}

}  // namespace gtopt::stab::dsl
