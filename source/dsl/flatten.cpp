// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      flatten.cpp
 * @brief     Macro / composite / frame expansion of DSL definitions
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cctype>
#include <format>
#include <utility>

#include <gtopt_stability/dsl/flatten.hpp>
#include <gtopt_stability/dsl/parser.hpp>

namespace gtopt::stab::dsl
{

std::string signal_base(std::string_view name)
{
  auto s = name;
  if (!s.empty() && s.back() == ')') {
    const auto open = s.rfind('(');
    if (open != std::string_view::npos && open + 2 < s.size()) {
      const auto digits = s.substr(open + 1, s.size() - open - 2);
      if (std::ranges::all_of(digits,
                              [](char c) { return c >= '0' && c <= '9'; }))
      {
        s = s.substr(0, open);
      }
    }
  }
  return std::string(s);
}

namespace
{

constexpr int k_max_depth = 32;

[[nodiscard]] bool fl_is_ident(std::string_view s) noexcept
{
  if (s.empty()
      || (std::isalpha(static_cast<unsigned char>(s.front())) == 0
          && s.front() != '_'))
  {
    return false;
  }
  return std::ranges::all_of(s,
                             [](char c)
                             {
                               return std::isalnum(static_cast<unsigned char>(c))
                                   != 0
                                   || c == '_';
                             });
}

/// "ur;ui" -> {"ur", "ui"}.
[[nodiscard]] std::vector<std::string> fl_split_vector(std::string_view port)
{
  std::vector<std::string> out;
  std::size_t b = 0;
  while (b <= port.size()) {
    const auto e = port.find(';', b);
    const auto n = e == std::string_view::npos ? port.size() : e;
    auto part = port.substr(b, n - b);
    while (!part.empty() && part.front() == ' ') {
      part.remove_prefix(1);
    }
    while (!part.empty() && part.back() == ' ') {
      part.remove_suffix(1);
    }
    if (!part.empty()) {
      out.emplace_back(part);
    }
    if (e == std::string_view::npos) {
      break;
    }
    b = e + 1;
  }
  return out;
}

/// The scalar names of a port list ("a", "ur;ui", ...).
[[nodiscard]] std::vector<std::string> fl_scalars(
    const std::vector<std::string>& ports)
{
  std::vector<std::string> out;
  for (const auto& p : ports) {
    for (auto& n : fl_split_vector(p)) {
      out.push_back(std::move(n));
    }
  }
  return out;
}

[[nodiscard]] bool fl_contains(const std::vector<std::string>& v,
                               std::string_view n)
{
  return std::ranges::find(v, n) != v.end();
}

struct Scope
{
  std::string prefix {};
  std::map<std::string, ExprId> bind {};
  std::string origin {};
};

/// Ports of an expanded element: what feeds it, what it produces.
struct ElementPorts
{
  std::string type {};
  std::vector<std::string> in {};  ///< flat names of input ports (ref)
  std::vector<std::string> in_up {};  ///< upper limiting inputs (side 4)
  std::vector<std::string> in_low {};  ///< lower limiting inputs (side 3)
  std::vector<ExprId> out {};  ///< output port values
  std::map<int, ExprId> fed {};  ///< sum / mul / div / goto inputs by port
  std::vector<std::string> signs {};
  std::string out_var {};  ///< sum / mul / div: assigned variable
  std::string tag {};  ///< goto / from
};

class Flattener
{
public:
  Flattener(const DslLibrarySet& lib, FlattenOptions opts)
      : m_lib_(lib)
      , m_opts_(opts)
  {
  }

  FlatModel& out() noexcept { return m_out_; }

  [[nodiscard]] DslError error(const Scope& s,
                               int line,
                               std::string construct,
                               std::string msg) const
  {
    return DslError {.model = s.origin,
                     .line = line,
                     .construct = std::move(construct),
                     .message = std::move(msg)};
  }

  ExprId ident(std::string name)
  {
    const auto id = m_out_.prog.pool.push_back(Expr {.op = ExprOp::ident});
    m_out_.prog.pool[id].name = std::move(name);
    return id;
  }

  ExprId number(double v)
  {
    const auto id = m_out_.prog.pool.push_back(Expr {.op = ExprOp::number});
    m_out_.prog.pool[id].value = v;
    return id;
  }

  ExprId make(ExprOp op, std::vector<ExprId> args)
  {
    return m_out_.prog.pool.push_back(Expr {.op = op, .args = std::move(args)});
  }

  /// The flat expression of local name `n` in scope `s`.
  ExprId ref(Scope& s, const std::string& n)
  {
    if (const auto it = s.bind.find(n); it != s.bind.end()) {
      return it->second;
    }
    const auto id = ident(s.prefix + n);
    s.bind.emplace(n, id);
    return id;
  }

  /// Flat variable name of local `n` (must be a variable, not a value).
  [[nodiscard]] std::expected<std::string, DslError> var_name(Scope& s,
                                                             const std::string& n,
                                                             int line)
  {
    const auto& e = m_out_.prog.at(ref(s, n));
    if (e.op != ExprOp::ident) {
      return std::unexpected(
          error(s, line, n, "assignment to a parameter bound to a value"));
    }
    return e.name;
  }

  [[nodiscard]] std::expected<ExprId, DslError> copy(const Program& src,
                                                     ExprId e,
                                                     Scope& s,
                                                     int line)
  {
    const auto& x = src.at(e);
    switch (x.op) {
      case ExprOp::number:
        return number(x.value);
      case ExprOp::string: {
        const auto id = make(ExprOp::string, {});
        m_out_.prog.pool[id].name = x.name;
        return id;
      }
      case ExprOp::ident:
        return ref(s, x.name);
      case ExprOp::deriv: {
        auto n = var_name(s, x.name, line);
        if (!n) {
          return std::unexpected(n.error());
        }
        const auto id = make(ExprOp::deriv, {});
        m_out_.prog.pool[id].name = *n;
        return id;
      }
      default: {
        std::vector<ExprId> args;
        args.reserve(x.args.size());
        for (const auto a : x.args) {
          auto c = copy(src, a, s, line);
          if (!c) {
            return c;
          }
          args.push_back(*c);
        }
        const auto id = make(x.op, std::move(args));
        m_out_.prog.pool[id].name = x.name;
        return id;
      }
    }
  }

  /// A name list entry of a BlkRef bound in the parent scope: an
  /// identifier, a number, or an expression.
  [[nodiscard]] std::expected<ExprId, DslError> bind_text(Scope& parent,
                                                          const std::string& t)
  {
    if (fl_is_ident(t)) {
      return ref(parent, t);
    }
    Program tmp;
    auto e = parse_expression(tmp, parent.origin, t, 0);
    if (!e) {
      return std::unexpected(e.error());
    }
    return copy(tmp, *e, parent, 0);
  }

  void emit(FlatStmt st)
  {
    if (st.kind == StmtKind::assign || st.kind == StmtKind::deriv) {
      m_defined_.insert(st.target);
    }
    m_out_.stmts.push_back(std::move(st));
  }

  [[nodiscard]] bool defined(const std::string& v) const
  {
    return m_defined_.contains(v);
  }

  /// `target = value` unless it is the same variable.
  void alias(const std::string& target,
             ExprId value,
             const std::string& origin,
             int line)
  {
    const auto& v = m_out_.prog.at(value);
    if (v.op == ExprOp::ident && v.name == target) {
      return;
    }
    emit(FlatStmt {.kind = StmtKind::assign,
                   .target = target,
                   .expr = value,
                   .origin = origin,
                   .line = line});
  }

  [[nodiscard]] const Program* parsed(const DslBlockDef& def,
                                      DslError& err)
  {
    const auto key = def.key();
    if (const auto it = m_programs_.find(key); it != m_programs_.end()) {
      return &it->second;
    }
    auto p = parse_program(key, def.equations);
    if (!p) {
      err = p.error();
      return nullptr;
    }
    return &m_programs_.emplace(key, std::move(*p)).first->second;
  }

  [[nodiscard]] std::expected<void, DslError> instantiate(
      const DslBlockDef& def, Scope& s, int depth);

private:
  [[nodiscard]] std::expected<void, DslError> check_range(Scope& s,
                                                          const Stmt& st);

  const DslLibrarySet& m_lib_;
  FlattenOptions m_opts_;
  FlatModel m_out_ {};
  std::map<std::string, Program> m_programs_ {};
  std::set<std::string> m_defined_ {};
};

std::expected<void, DslError> Flattener::check_range(Scope& s, const Stmt& st)
{
  const auto& e = m_out_.prog.at(ref(s, st.target));
  if (e.op != ExprOp::number) {
    return {};
  }
  const double v = e.value;
  const auto& r = st.range;
  bool ok = true;
  if (r.lo) {
    ok = ok && (r.lo_closed ? v >= *r.lo : v > *r.lo);
  }
  if (r.hi) {
    ok = ok && (r.hi_closed ? v <= *r.hi : v < *r.hi);
  }
  if (ok) {
    return {};
  }
  const auto msg = std::format(
      "parameter {} = {} outside its range {}{},{}{}",
      st.target,
      v,
      r.lo_closed ? "[" : "(",
      r.lo ? std::format("{}", *r.lo) : std::string {},
      r.hi ? std::format("{}", *r.hi) : std::string {},
      r.hi_closed ? "]" : ")");
  if (m_opts_.strict_ranges) {
    return std::unexpected(error(s, st.line, st.text, msg));
  }
  m_out_.warnings.push_back(
      std::format("{} line {}: {}", s.origin, st.line, msg));
  return {};
}

std::expected<void, DslError> Flattener::instantiate(const DslBlockDef& def,
                                                     Scope& s,
                                                     int depth)
{
  if (depth > k_max_depth) {
    return std::unexpected(
        error(s, 0, def.key(), "composite nesting too deep (recursion?)"));
  }
  if (def.exported.has_value() && !*def.exported) {
    return std::unexpected(error(
        s, 0, def.name, "definition not exported (name-only DGS row)"));
  }
  DslError perr;
  const Program* prog = parsed(def, perr);
  if (prog == nullptr) {
    return std::unexpected(perr);
  }
  for (const auto& st : def.states) {
    auto n = var_name(s, st, 0);
    if (!n) {
      return std::unexpected(n.error());
    }
    m_out_.states.insert(*n);
  }

  // 1. the definition's own equations
  for (const auto& st : prog->stmts) {
    switch (st.kind) {
      case StmtKind::vardef: {
        const auto& e = m_out_.prog.at(ref(s, st.target));
        if (e.op == ExprOp::ident && !st.unit.empty()) {
          m_out_.units.emplace(e.name, st.unit);
        }
        continue;
      }
      case StmtKind::limits:
      case StmtKind::limfix:
        if (auto r = check_range(s, st); !r) {
          return r;
        }
        continue;
      case StmtKind::output:
      case StmtKind::event: {
        auto e = copy(*prog, st.expr.value(), s, st.line);
        if (!e) {
          return std::unexpected(e.error());
        }
        emit(FlatStmt {.kind = st.kind,
                       .expr = *e,
                       .origin = s.origin,
                       .line = st.line});
        continue;
      }
      default:
        break;
    }
    auto target = var_name(s, st.target, st.line);
    if (!target) {
      return std::unexpected(target.error());
    }
    auto e = copy(*prog, st.expr.value(), s, st.line);
    if (!e) {
      return std::unexpected(e.error());
    }
    if ((st.kind == StmtKind::assign || st.kind == StmtKind::deriv)
        && defined(*target))
    {
      return std::unexpected(error(
          s,
          st.line,
          st.target,
          std::format("'{}' is defined by two equations", st.target)));
    }
    emit(FlatStmt {.kind = st.kind,
                   .target = *target,
                   .expr = *e,
                   .origin = s.origin,
                   .line = st.line});
  }

  if (def.block_array.empty()) {
    return {};
  }

  // 2. the elements of the diagram
  std::map<std::string, ElementPorts> ports;
  for (const auto& el : def.block_array) {
    ElementPorts ep {.type = el.type};
    const std::string where = el.name.value_or(el.display.value_or(el.id));
    if (el.type == "ref") {
      auto child = m_lib_.find_ref(el.def.value_or(""));
      if (!child) {
        return std::unexpected(error(s, 0, where, child.error()));
      }
      const DslBlockDef& c = **child;
      Scope cs {.prefix = s.prefix + el.id + ".", .origin = c.key()};
      auto bind_list = [&](const std::vector<std::string>& parent_names,
                           std::vector<std::string> child_names,
                           std::string_view what) -> std::expected<void, DslError>
      {
        if (parent_names.size() != child_names.size()) {
          return std::unexpected(error(
              s,
              0,
              where,
              std::format("block reference binds {} {} to {} of '{}'",
                          parent_names.size(),
                          what,
                          child_names.size(),
                          c.name)));
        }
        for (std::size_t k = 0; k < parent_names.size(); ++k) {
          auto b = bind_text(s, parent_names[k]);
          if (!b) {
            return std::unexpected(b.error());
          }
          cs.bind.insert_or_assign(child_names[k], *b);
        }
        return {};
      };
      for (const auto& [pn, cn, what] :
           {std::tuple {&el.params, c.params, "parameters"},
            std::tuple {&el.states, c.states, "states"},
            std::tuple {&el.internals, c.internals, "internals"}})
      {
        if (!pn->empty() || !cn.empty()) {
          if (pn->empty() && std::string_view(what) != "parameters") {
            continue;  // states / internals of the child stay private
          }
          if (auto r = bind_list(*pn, cn, what); !r) {
            return r;
          }
        }
      }
      if (!el.up_limits.empty() || !c.up_limit_params.empty()) {
        if (auto r = bind_list(el.up_limits, c.up_limit_params, "upper limits");
            !r)
        {
          return r;
        }
      }
      if (!el.low_limits.empty() || !c.low_limit_params.empty()) {
        if (auto r =
                bind_list(el.low_limits, c.low_limit_params, "lower limits");
            !r)
        {
          return r;
        }
      }
      for (const auto& [list, dst] :
           {std::pair {fl_scalars(c.inputs), &ep.in},
            std::pair {fl_scalars(c.up_limit_inputs), &ep.in_up},
            std::pair {fl_scalars(c.low_limit_inputs), &ep.in_low}})
      {
        for (const auto& in : list) {
          auto n = var_name(cs, in, 0);
          if (!n) {
            return std::unexpected(n.error());
          }
          dst->push_back(*n);
        }
      }
      for (const auto& o : fl_scalars(c.outputs)) {
        ep.out.push_back(ref(cs, o));
      }
      if (auto r = instantiate(c, cs, depth + 1); !r) {
        return r;
      }
    } else if (el.type == "sum" || el.type == "mul" || el.type == "div") {
      ep.out_var = s.prefix + el.id + "." + el.type;
      ep.out.push_back(ident(ep.out_var));
      ep.signs = el.signs;
    } else if (el.type == "const") {
      ep.out.push_back(number(el.value.value_or(0.0)));
    } else if (el.type == "from") {
      ep.tag = el.tag.value_or(el.name.value_or(""));
      ep.out.push_back(ref(s, ep.tag));
    } else if (el.type == "goto") {
      ep.tag = el.tag.value_or("");
    } else if (el.type == "slot") {
      return std::unexpected(error(
          s, 0, where, "a frame used as a block (slots inside a composite)"));
    } else {
      return std::unexpected(error(
          s, 0, el.type, "diagram element type not supported"));
    }
    ports.emplace(el.id, std::move(ep));
  }

  const auto inputs = fl_scalars(def.inputs);
  const auto outputs = fl_scalars(def.outputs);
  // 3. the wires
  for (const auto& sig : def.signal_array) {
    const auto base = signal_base(sig.name);
    std::optional<ExprId> src;
    if (sig.from == "$self") {
      std::string n;
      if (fl_contains(inputs, base)) {
        n = base;
      } else if (sig.from_port >= 0
                 && static_cast<std::size_t>(sig.from_port) < inputs.size())
      {
        n = inputs[static_cast<std::size_t>(sig.from_port)];
      } else {
        return std::unexpected(error(
            s, 0, sig.name, "wire from an input the definition does not have"));
      }
      src = ref(s, n);
    } else if (const auto it = ports.find(sig.from); it != ports.end()) {
      const auto& ep = it->second;
      const auto p = static_cast<std::size_t>(std::max(sig.from_port, 0));
      if (ep.type == "ref") {
        if (p >= ep.out.size()) {
          return std::unexpected(error(
              s,
              0,
              sig.name,
              std::format("wire from output port {} of a block with {} outputs",
                          sig.from_port,
                          ep.out.size())));
        }
        src = ep.out[p];
      } else if (!ep.out.empty()) {
        src = ep.out.front();
      } else {
        return std::unexpected(
            error(s, 0, sig.name, "wire from an element without output"));
      }
    } else {
      m_out_.warnings.push_back(std::format(
          "{}: wire '{}' has no source (ignored)", s.origin, sig.name));
      continue;
    }

    // the wire's name is a variable of the parent
    if (fl_is_ident(base) && !fl_contains(inputs, base)) {
      auto n = var_name(s, base, 0);
      if (n && !defined(*n)) {
        alias(*n, *src, s.origin, 0);
      }
    }

    if (sig.to == "$self") {
      std::string n;
      if (fl_contains(outputs, base)) {
        n = base;
      } else if (sig.to_port >= 0
                 && static_cast<std::size_t>(sig.to_port) < outputs.size())
      {
        n = outputs[static_cast<std::size_t>(sig.to_port)];
      } else {
        return std::unexpected(error(
            s, 0, sig.name, "wire to an output the definition does not have"));
      }
      auto v = var_name(s, n, 0);
      if (!v) {
        return std::unexpected(v.error());
      }
      if (!defined(*v)) {
        alias(*v, *src, s.origin, 0);
      }
      continue;
    }
    const auto it = ports.find(sig.to);
    if (it == ports.end()) {
      m_out_.warnings.push_back(std::format(
          "{}: wire '{}' has no sink (ignored)", s.origin, sig.name));
      continue;
    }
    auto& ep = it->second;
    if (ep.type == "ref") {
      const auto p = static_cast<std::size_t>(std::max(sig.to_port, 0));
      // side 4 / 3: the upper / lower limiting inputs
      const auto& in = sig.to_side == 4
          ? ep.in_up
          : (sig.to_side == 3 ? ep.in_low : ep.in);
      if (p >= in.size()) {
        return std::unexpected(error(
            s,
            0,
            sig.name,
            std::format("wire to input port {} of a block with {} inputs",
                        sig.to_port,
                        in.size())));
      }
      if (defined(in[p])) {
        return std::unexpected(
            error(s, 0, sig.name, "two wires into one input port"));
      }
      alias(in[p], *src, s.origin, 0);
    } else if (ep.type == "goto") {
      const auto tag = ep.tag.empty() ? base : ep.tag;
      auto v = var_name(s, tag, 0);
      if (v && !defined(*v)) {
        alias(*v, *src, s.origin, 0);
      }
    } else if (ep.type == "sum" || ep.type == "mul" || ep.type == "div") {
      if (!ep.fed.emplace(sig.to_port, *src).second) {
        return std::unexpected(
            error(s, 0, sig.name, "two wires into one port"));
      }
    } else {
      return std::unexpected(
          error(s, 0, sig.name, "wire into an element without inputs"));
    }
  }

  // 4. summation points, multipliers, dividers
  for (auto& [id, ep] : ports) {
    if (ep.type == "ref") {
      std::vector<std::string> all = ep.in;
      all.insert(all.end(), ep.in_up.begin(), ep.in_up.end());
      all.insert(all.end(), ep.in_low.begin(), ep.in_low.end());
      for (const auto& in : all) {
        if (!defined(in)) {
          m_out_.free_inputs.insert(in);
          m_out_.warnings.push_back(std::format(
              "{}: block input {} is not wired (held at its initial value)",
              s.origin,
              in));
        }
      }
      continue;
    }
    if (ep.out_var.empty()) {
      continue;
    }
    if (ep.fed.empty()) {
      return std::unexpected(
          error(s, 0, ep.out_var, "summation / product point without inputs"));
    }
    std::optional<ExprId> acc;
    for (const auto& [port, src] : ep.fed) {
      ExprId term = src;
      if (ep.type == "sum") {
        const auto k = static_cast<std::size_t>(std::max(port, 0));
        const std::string sign = k < ep.signs.size() ? ep.signs[k] : "+";
        if (sign.empty()) {
          return std::unexpected(error(
              s,
              0,
              ep.out_var,
              std::format("wire into summation port {} marked unused", port)));
        }
        if (!acc) {
          acc = sign == "-" ? make(ExprOp::neg, {term}) : term;
        } else {
          acc = make(sign == "-" ? ExprOp::sub : ExprOp::add, {*acc, term});
        }
      } else if (!acc) {
        acc = term;
      } else {
        acc = make(ep.type == "mul" ? ExprOp::mul : ExprOp::div, {*acc, term});
      }
    }
    alias(ep.out_var, *acc, s.origin, 0);
  }
  return {};
}

/// Parameters of a model instance bound in the model's scope.
std::expected<void, DslError> fl_bind_params(Flattener& f,
                                             Scope& s,
                                             const DslBlockDef& def,
                                             const DslModelInstance& m)
{
  std::map<std::string, double> values;
  for (const auto& p : m.parameter_array) {
    values.insert_or_assign(p.name, p.value);
  }
  std::vector<std::string> names = def.params;
  names.insert(names.end(), def.up_limit_params.begin(), def.up_limit_params.end());
  names.insert(
      names.end(), def.low_limit_params.begin(), def.low_limit_params.end());
  int k_array = 0;
  int k_oarray = 0;
  for (const auto& n : names) {
    if (n.starts_with("array_") || n.starts_with("oarray_")) {
      const bool obj = n.starts_with("oarray_");
      const auto want = obj ? std::format("oarrmat:{}", k_oarray++)
                            : (k_array++ == 0 ? std::string("matrix")
                                              : std::format("matrix{}", k_array));
      const auto it = std::ranges::find_if(
          m.array_array, [&](const DslArray& a) { return a.source == want; });
      if (it == m.array_array.end()) {
        return std::unexpected(DslError {
            .model = def.key(),
            .construct = n,
            .message = std::format("table parameter of '{}' has no data ({})",
                                   m.name,
                                   want)});
      }
      auto var = f.var_name(s, n, 0);
      if (!var) {
        return std::unexpected(var.error());
      }
      f.out().arrays.insert_or_assign(*var, *it);
      continue;
    }
    const auto it = values.find(n);
    if (it == values.end()) {
      return std::unexpected(DslError {
          .model = def.key(),
          .construct = n,
          .message = std::format("parameter has no value in model '{}'", m.name)});
    }
    s.bind.insert_or_assign(n, f.number(it->second));
  }
  return {};
}

}  // namespace

std::expected<FlatModel, DslError> flatten_model(
    const DslLibrarySet& lib,
    const DslBlockDef& def,
    const std::map<std::string, double>& params,
    const FlattenOptions& opts)
{
  Flattener f(lib, opts);
  f.out().name = def.key();
  Scope s {.origin = def.key()};
  for (const auto& [n, v] : params) {
    s.bind.insert_or_assign(n, f.number(v));
  }
  if (auto r = f.instantiate(def, s, 0); !r) {
    return std::unexpected(r.error());
  }
  for (const auto& in : fl_scalars(def.inputs)) {
    auto n = f.var_name(s, in, 0);
    if (n) {
      f.out().free_inputs.insert(*n);
    }
  }
  return std::move(f.out());
}

std::expected<FlatModel, DslError> flatten_frame(
    const DslLibrarySet& lib,
    const DslFrameInstance& frame,
    const std::vector<DslModelInstance>& models,
    const FlattenOptions& opts)
{
  auto fdef = lib.find(frame.frame, frame.version.value_or(""));
  if (!fdef) {
    return std::unexpected(DslError {.model = frame.name,
                                     .construct = frame.frame,
                                     .message = fdef.error()});
  }
  const DslBlockDef& fd = **fdef;
  Flattener f(lib, opts);
  f.out().name = frame.name;

  struct SlotInfo
  {
    const DslElement* el {nullptr};
    const DslSlotFill* fill {nullptr};
    const DslBlockDef* def {nullptr};
    Scope scope {};
    std::set<std::string> connected {};
  };
  std::map<std::string, SlotInfo> slots;  // by element id
  for (const auto& el : fd.block_array) {
    if (el.type != "slot") {
      return std::unexpected(DslError {
          .model = fd.key(),
          .construct = el.type,
          .message = "frame diagrams with blocks outside slots are not "
                     "supported"});
    }
    SlotInfo si {.el = &el};
    const auto slot_name = el.name.value_or(el.id);
    const auto it = std::ranges::find_if(
        frame.slot_array,
        [&](const DslSlotFill& sf) { return sf.slot == slot_name; });
    if (it != frame.slot_array.end()) {
      si.fill = &*it;
    }
    if (si.fill != nullptr && si.fill->dsl_model) {
      const auto mit = std::ranges::find_if(
          models,
          [&](const DslModelInstance& m) { return m.uid == *si.fill->dsl_model; });
      if (mit == models.end()) {
        return std::unexpected(DslError {
            .model = frame.name,
            .construct = slot_name,
            .message = std::format("slot references DSL model uid {} that does "
                                   "not exist",
                                   *si.fill->dsl_model)});
      }
      if (!mit->out_of_service.value_or(false)) {
        if (mit->model.empty()) {
          return std::unexpected(DslError {
              .model = frame.name,
              .construct = mit->name,
              .message = "DSL model without an exported block definition"});
        }
        auto d = lib.find(mit->model, mit->version.value_or(""));
        if (!d) {
          return std::unexpected(DslError {.model = frame.name,
                                           .construct = mit->name,
                                           .message = d.error()});
        }
        si.def = *d;
        si.scope = Scope {.prefix = slot_name + ".", .origin = (*d)->key()};
        if (auto r = fl_bind_params(f, si.scope, **d, *mit); !r) {
          return std::unexpected(r.error());
        }
        if (auto r = f.instantiate(**d, si.scope, 0); !r) {
          return std::unexpected(r.error());
        }
      }
    }
    slots.emplace(el.id, std::move(si));
  }

  auto port_names = [](const std::vector<std::string>& list, int port)
  {
    std::vector<std::string> out;
    if (port >= 0 && static_cast<std::size_t>(port) < list.size()) {
      out = fl_split_vector(list[static_cast<std::size_t>(port)]);
    }
    return out;
  };

  for (const auto& sig : fd.signal_array) {
    const auto fit = slots.find(sig.from);
    const auto tit = slots.find(sig.to);
    if (fit == slots.end() || tit == slots.end()) {
      f.out().warnings.push_back(std::format(
          "{}: frame wire '{}' does not join two slots (ignored)",
          fd.name,
          sig.name));
      continue;
    }
    auto& from = fit->second;
    auto& to = tit->second;
    const auto src_names = port_names(from.el->outputs, sig.from_port);
    const auto dst_names = port_names(to.el->inputs, sig.to_port);
    if (src_names.empty() || dst_names.empty()) {
      return std::unexpected(DslError {
          .model = fd.key(),
          .construct = sig.name,
          .message = "frame wire on a port the slot does not have"});
    }
    if (src_names.size() != dst_names.size()) {
      return std::unexpected(DslError {
          .model = fd.key(),
          .construct = sig.name,
          .message = "frame wire joins vector ports of different widths"});
    }
    for (std::size_t k = 0; k < src_names.size(); ++k) {
      const auto& sn = src_names[k];
      const auto& dn = dst_names[k];
      // the source value
      std::optional<ExprId> src;
      if (from.def != nullptr) {
        if (!fl_contains(fl_scalars(from.def->outputs), sn)) {
          continue;  // the slot offers it, the model does not produce it
        }
        src = f.ref(from.scope, sn);
      } else if (from.fill != nullptr && from.fill->element_class
                 && !from.fill->element_class->empty()
                 && from.fill->element_class != "ElmDsl")
      {
        const auto var = std::format("{}.{}", from.el->name.value_or(""), sn);
        src = f.ident(var);
        const bool seen = std::ranges::any_of(
            f.out().sources, [&](const Endpoint& e) { return e.var == var; });
        if (!seen) {
          f.out().sources.push_back(
              Endpoint {.var = var,
                        .slot = from.el->name.value_or(""),
                        .element_class = from.fill->element_class.value_or(""),
                        .signal = sn,
                        .generator = from.fill->generator,
                        .bus = from.fill->bus});
        }
      } else {
        continue;  // empty slot: nothing flows
      }
      // the sink
      if (to.def != nullptr) {
        if (!fl_contains(fl_scalars(to.def->inputs), dn)) {
          continue;
        }
        auto v = f.var_name(to.scope, dn, 0);
        if (!v) {
          return std::unexpected(v.error());
        }
        if (to.connected.contains(dn)) {
          return std::unexpected(DslError {
              .model = fd.key(),
              .construct = sig.name,
              .message = std::format("two frame wires into input {}", dn)});
        }
        to.connected.insert(dn);
        f.alias(*v, *src, fd.key(), 0);
      } else if (to.fill != nullptr && to.fill->element_class
                 && !to.fill->element_class->empty()
                 && to.fill->element_class != "ElmDsl")
      {
        const auto& sv = f.out().prog.at(*src);
        std::string var;
        if (sv.op == ExprOp::ident) {
          var = sv.name;
        } else {
          var = std::format("{}.{}", to.el->name.value_or(""), dn);
          f.alias(var, *src, fd.key(), 0);
        }
        f.out().sinks.push_back(
            Endpoint {.var = var,
                      .slot = to.el->name.value_or(""),
                      .element_class = to.fill->element_class.value_or(""),
                      .signal = dn,
                      .generator = to.fill->generator,
                      .bus = to.fill->bus});
      }
    }
  }
  for (auto& [id, si] : slots) {
    if (si.def == nullptr) {
      continue;
    }
    for (const auto& in : fl_scalars(si.def->inputs)) {
      if (!si.connected.contains(in)) {
        auto v = f.var_name(si.scope, in, 0);
        if (v) {
          f.out().free_inputs.insert(*v);
        }
      }
    }
  }
  return std::move(f.out());
}

}  // namespace gtopt::stab::dsl
