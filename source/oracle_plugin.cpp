// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      oracle_plugin.cpp
 * @brief     The C operations table of the stability oracle
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/oracle_plugin.hpp>

namespace gtopt::stab
{

namespace detail
{

void oracle_write_error(char* err,
                        std::size_t len,
                        std::string_view msg) noexcept
{
  if (err == nullptr || len == 0) {
    return;
  }
  const std::size_t n = std::min(len - 1, msg.size());
  std::memcpy(err, msg.data(), n);
  err[n] = '\0';  // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
}

gtopt_oracle_status oracle_status_of(const std::exception_ptr& e,
                                     char* err,
                                     std::size_t len) noexcept
{
  try {
    std::rethrow_exception(e);
  } catch (const std::bad_alloc& x) {
    oracle_write_error(err, len, x.what());
    return GTOPT_ORACLE_E_MEMORY;
  } catch (const std::length_error& x) {
    oracle_write_error(err, len, x.what());
    return GTOPT_ORACLE_E_MEMORY;
  } catch (const std::exception& x) {
    oracle_write_error(err, len, x.what());
    return GTOPT_ORACLE_E_INTERNAL;
  } catch (...) {
    oracle_write_error(err, len, "unknown exception");
    return GTOPT_ORACLE_E_INTERNAL;
  }
}

}  // namespace detail

namespace
{

using detail::oracle_guard;
using detail::oracle_write_error;

/// The call-order states of an env (oracle_plugin.hpp).
enum class OracleState : std::uint8_t
{
  ready,  ///< initialised at the current point: solve / snapshot
  dirty,  ///< a setter changed the point: initialize first
  failed,  ///< the last initialize failed: a setter / restore first
};

/// What `void* env` points to.
struct OracleEnv
{
  std::unique_ptr<StabilityEnv> env {};
  OracleState state {OracleState::ready};
  std::optional<SnapshotHandle> snapshot {};
  std::vector<int> gradient_gens {};
  // scratch, kept between calls (their capacity is reused)
  std::vector<int> idx {};
  std::vector<double> p {}, q {};
  std::vector<std::uint8_t> in_service {};
  std::vector<std::complex<double>> v {};
  std::vector<Contingency> list {};
  OracleOptions opts {};
};

[[nodiscard]] OracleEnv* as_env(void* env) noexcept
{
  return static_cast<OracleEnv*>(env);
}

[[nodiscard]] const OracleEnv* as_env(const void* env) noexcept
{
  return static_cast<const OracleEnv*>(env);
}

[[nodiscard]] gtopt_oracle_status status_of(const EnvError& e,
                                            char* err,
                                            std::size_t len) noexcept
{
  oracle_write_error(err, len, e.message);
  return to_oracle_status(e.code);
}

template<class T>
[[nodiscard]] std::span<const T> c_span(const T* p, std::size_t n) noexcept
{
  return n == 0 ? std::span<const T> {} : std::span<const T> {p, n};
}

/// The indices of a setter (int32 -> int, in the env's scratch).
void copy_idx(OracleEnv& e, const std::int32_t* idx, std::size_t n)
{
  const auto s = c_span(idx, n);
  e.idx.assign(s.begin(), s.end());
}

void copy_flags(OracleEnv& e, const std::int32_t* flags, std::size_t n)
{
  e.in_service.clear();
  if (flags != nullptr) {
    for (const auto f : c_span(flags, n)) {
      e.in_service.push_back(f != 0 ? 1 : 0);
    }
  }
}

[[nodiscard]] const char* oracle_version() noexcept
{
  return "gtopt-dynamics oracle 1 (StabilityEnv, docs/stability-env.md rev "
         "2)";
}

[[nodiscard]] gtopt_oracle_status oracle_create(
    const char* const* files,
    std::size_t n_files,
    const gtopt_oracle_options* opts,
    void** env,
    char* err,
    std::size_t err_len) noexcept
{
  return oracle_guard(
      err,
      err_len,
      [&]
      {
        if (env == nullptr) {
          oracle_write_error(err, err_len, "create: env is NULL");
          return GTOPT_ORACLE_E_INPUT;
        }
        *env = nullptr;
        if (opts == nullptr || opts->abi != GTOPT_ORACLE_ABI
            || opts->struct_size < sizeof(gtopt_oracle_options))
        {
          oracle_write_error(
              err,
              err_len,
              std::format("create: options of ABI {} (size {}); this plugin "
                          "is ABI {} (size {})",
                          opts != nullptr ? opts->abi : 0U,
                          opts != nullptr ? opts->struct_size : 0U,
                          GTOPT_ORACLE_ABI,
                          sizeof(gtopt_oracle_options)));
          return GTOPT_ORACLE_E_ABI;
        }
        if (files == nullptr || opts->n_network_files == 0
            || opts->n_network_files >= n_files)
        {
          oracle_write_error(
              err,
              err_len,
              std::format("create: {} files with {} network files (needs at "
                          "least one network and one dynamic file)",
                          n_files,
                          opts->n_network_files));
          return GTOPT_ORACLE_E_INPUT;
        }
        if (opts->load_flow_start < 0 || opts->load_flow_start > 2) {
          oracle_write_error(
              err,
              err_len,
              std::format("create: load_flow_start {}", opts->load_flow_start));
          return GTOPT_ORACLE_E_INPUT;
        }
        std::vector<std::filesystem::path> net;
        std::vector<std::filesystem::path> dyn;
        for (std::size_t k = 0; k < n_files; ++k) {
          // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
          const char* f = files[k];
          if (f == nullptr) {
            oracle_write_error(
                err, err_len, std::format("create: file {} is NULL", k));
            return GTOPT_ORACLE_E_INPUT;
          }
          (k < opts->n_network_files ? net : dyn).emplace_back(f);
        }
        EnvOptions eo;
        eo.rebind = opts->rebind != 0;
        eo.load_flow_start = static_cast<LoadFlowStart>(opts->load_flow_start);
        auto nc = load_network_files(net);
        if (!nc) {
          oracle_write_error(err, err_len, nc.error());
          return GTOPT_ORACLE_E_INPUT;
        }
        auto ds = load_dynamic_files(dyn);
        if (!ds) {
          oracle_write_error(err, err_len, ds.error());
          return GTOPT_ORACLE_E_INPUT;
        }
        if (opts->case_events == 0) {
          ds->event_array.clear();  // the contingencies are the events
        }
        auto built = StabilityEnv::build(*nc, *ds, eo);
        if (!built) {
          return status_of(built.error(), err, err_len);
        }
        auto e = std::make_unique<OracleEnv>();
        e->env = std::move(*built);
        e->state = OracleState::ready;
        *env = e.release();
        return GTOPT_ORACLE_OK;
      });
}

void oracle_destroy(void* env) noexcept
{
  // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): created by create
  delete as_env(env);
}

[[nodiscard]] std::size_t oracle_workspace_bytes(const void* env) noexcept
{
  const auto* e = as_env(env);
  return e == nullptr || !e->env ? 0 : e->env->workspace_bytes();
}

[[nodiscard]] gtopt_oracle_status oracle_lookup(const void* env,
                                                gtopt_oracle_kind kind,
                                                std::int64_t uid,
                                                std::int32_t* index) noexcept
{
  return oracle_guard(nullptr,
                      0,
                      [&]
                      {
                        const auto* e = as_env(env);
                        if (e == nullptr || index == nullptr) {
                          return GTOPT_ORACLE_E_INPUT;
                        }
                        const Uid u {static_cast<Uid>(uid)};
                        std::optional<int> r;
                        switch (kind) {
                          case GTOPT_ORACLE_BUS:
                            r = e->env->lookup_bus(u);
                            break;
                          case GTOPT_ORACLE_GENERATOR:
                            r = e->env->lookup_generator(u);
                            break;
                          case GTOPT_ORACLE_DEMAND:
                            r = e->env->lookup_demand(u);
                            break;
                          case GTOPT_ORACLE_BRANCH:
                            r = e->env->lookup_branch(u);
                            break;
                          default:
                            return GTOPT_ORACLE_E_INPUT;
                        }
                        if (!r) {
                          *index = -1;
                          return GTOPT_ORACLE_E_LOOKUP;
                        }
                        *index = static_cast<std::int32_t>(*r);
                        return GTOPT_ORACLE_OK;
                      });
}

/// A setter's result: the point is dirty when it changed.
[[nodiscard]] gtopt_oracle_status after_set(
    OracleEnv& e, const std::expected<void, EnvError>& r) noexcept
{
  if (!r) {
    return to_oracle_status(r.error().code);
  }
  e.state = OracleState::dirty;
  return GTOPT_ORACLE_OK;
}

[[nodiscard]] gtopt_oracle_status oracle_set_injections(
    void* env,
    const std::int32_t* idx,
    const double* p,
    const double* q,
    const std::int32_t* in_service,
    std::size_t n,
    bool generators) noexcept
{
  return oracle_guard(
      nullptr,
      0,
      [&]
      {
        auto* e = as_env(env);
        if (e == nullptr
            || (n > 0 && (idx == nullptr || p == nullptr || q == nullptr)))
        {
          return GTOPT_ORACLE_E_INPUT;
        }
        copy_idx(*e, idx, n);
        const auto ps = c_span(p, n);
        const auto qs = c_span(q, n);
        e->p.assign(ps.begin(), ps.end());
        e->q.assign(qs.begin(), qs.end());
        copy_flags(*e, in_service, n);
        return after_set(
            *e,
            generators
                ? e->env->set_generators(e->idx, e->p, e->q, e->in_service)
                : e->env->set_demands(e->idx, e->p, e->q, e->in_service));
      });
}

[[nodiscard]] gtopt_oracle_status oracle_set_generators(
    void* env,
    const std::int32_t* idx,
    const double* p,
    const double* q,
    const std::int32_t* in_service,
    std::size_t n) noexcept
{
  return oracle_set_injections(
      env, idx, p, q, in_service, n, /*generators=*/true);
}

[[nodiscard]] gtopt_oracle_status oracle_set_demands(
    void* env,
    const std::int32_t* idx,
    const double* p,
    const double* q,
    const std::int32_t* in_service,
    std::size_t n) noexcept
{
  return oracle_set_injections(
      env, idx, p, q, in_service, n, /*generators=*/false);
}

[[nodiscard]] gtopt_oracle_status oracle_set_bus_voltages(
    void* env,
    const std::int32_t* idx,
    const double* vr,
    const double* vi,
    std::size_t n) noexcept
{
  return oracle_guard(
      nullptr,
      0,
      [&]
      {
        auto* e = as_env(env);
        if (e == nullptr
            || (n > 0 && (idx == nullptr || vr == nullptr || vi == nullptr)))
        {
          return GTOPT_ORACLE_E_INPUT;
        }
        copy_idx(*e, idx, n);
        const auto r = c_span(vr, n);
        const auto i = c_span(vi, n);
        e->v.clear();
        for (std::size_t k = 0; k < n; ++k) {
          e->v.emplace_back(r[k], i[k]);
        }
        return after_set(*e, e->env->set_bus_voltages(e->idx, e->v));
      });
}

[[nodiscard]] gtopt_oracle_status oracle_set_branch_status(
    void* env,
    const std::int32_t* idx,
    const std::int32_t* in_service,
    std::size_t n) noexcept
{
  return oracle_guard(
      nullptr,
      0,
      [&]
      {
        auto* e = as_env(env);
        if (e == nullptr
            || (n > 0 && (idx == nullptr || in_service == nullptr))) {
          return GTOPT_ORACLE_E_INPUT;
        }
        copy_idx(*e, idx, n);
        copy_flags(*e, in_service, n);
        return after_set(*e, e->env->set_branch_status(e->idx, e->in_service));
      });
}

[[nodiscard]] gtopt_oracle_status oracle_set_gradient_generators(
    void* env, const std::int32_t* idx, std::size_t n) noexcept
{
  return oracle_guard(nullptr,
                      0,
                      [&]
                      {
                        auto* e = as_env(env);
                        if (e == nullptr || (n > 0 && idx == nullptr)) {
                          return GTOPT_ORACLE_E_INPUT;
                        }
                        // reserve first: an absurd n is E_MEMORY, never a read
                        // past idx
                        std::vector<int> gens;
                        gens.reserve(n);
                        const auto ng =
                            static_cast<std::int64_t>(e->env->num_generators());
                        for (const auto g : c_span(idx, n)) {
                          if (g < 0 || g >= ng) {
                            return GTOPT_ORACLE_E_INDEX;
                          }
                          gens.push_back(g);
                        }
                        e->gradient_gens = std::move(gens);
                        return GTOPT_ORACLE_OK;
                      });
}

[[nodiscard]] gtopt_oracle_status oracle_initialize(
    void* env, char* err, std::size_t err_len) noexcept
{
  return oracle_guard(err,
                      err_len,
                      [&]
                      {
                        auto* e = as_env(env);
                        if (e == nullptr) {
                          oracle_write_error(
                              err, err_len, "initialize: env is NULL");
                          return GTOPT_ORACLE_E_INPUT;
                        }
                        auto r = e->env->initialize();
                        if (!r) {
                          e->state = OracleState::failed;
                          return status_of(r.error(), err, err_len);
                        }
                        e->state = OracleState::ready;
                        return GTOPT_ORACLE_OK;
                      });
}

[[nodiscard]] gtopt_oracle_status oracle_snapshot(void* env) noexcept
{
  return oracle_guard(nullptr,
                      0,
                      [&]
                      {
                        auto* e = as_env(env);
                        if (e == nullptr) {
                          return GTOPT_ORACLE_E_INPUT;
                        }
                        if (e->state != OracleState::ready) {
                          return GTOPT_ORACLE_E_STATE;
                        }
                        // one slot in C: a new snapshot replaces the old
                        if (e->snapshot) {
                          e->env->release(*e->snapshot);
                        }
                        e->snapshot = e->env->snapshot();
                        return GTOPT_ORACLE_OK;
                      });
}

[[nodiscard]] gtopt_oracle_status oracle_restore(void* env) noexcept
{
  return oracle_guard(nullptr,
                      0,
                      [&]
                      {
                        auto* e = as_env(env);
                        if (e == nullptr) {
                          return GTOPT_ORACLE_E_INPUT;
                        }
                        if (!e->snapshot) {
                          return GTOPT_ORACLE_E_STATE;
                        }
                        auto r = e->env->restore(*e->snapshot);
                        if (!r) {
                          e->state = OracleState::failed;
                          return to_oracle_status(r.error().code);
                        }
                        e->state = OracleState::ready;
                        return GTOPT_ORACLE_OK;
                      });
}

/// The C event type -> the case's event (type, target field).
[[nodiscard]] bool to_event(const gtopt_oracle_event& c, Event& e)
{
  const auto target = static_cast<Int>(c.uid);
  e.bus.reset();
  e.line.reset();
  e.generator.reset();
  e.demand.reset();
  e.fraction.reset();
  e.r.reset();
  e.x.reset();
  e.g.reset();
  e.b.reset();
  e.ref.reset();
  e.value.reset();
  e.mode.reset();
  e.time = c.t;
  switch (c.type) {
    case GTOPT_ORACLE_EV_BUS_FAULT:
      e.type = "bus_fault";
      e.bus = target;
      break;
    case GTOPT_ORACLE_EV_CLEAR_FAULT:
      e.type = "clear_fault";
      e.bus = target;
      break;
    case GTOPT_ORACLE_EV_LINE_TRIP:
      e.type = "line_trip";
      e.line = target;
      break;
    case GTOPT_ORACLE_EV_LINE_CLOSE:
      e.type = "line_close";
      e.line = target;
      break;
    case GTOPT_ORACLE_EV_GENERATOR_TRIP:
      e.type = "generator_trip";
      e.generator = target;
      break;
    case GTOPT_ORACLE_EV_GENERATION_REDUCE:
      e.type = "generation_reduce";
      e.generator = target;
      break;
    case GTOPT_ORACLE_EV_LOAD_SHED:
      e.type = "load_shed";
      e.demand = target;
      break;
    case GTOPT_ORACLE_EV_LOAD_RECONNECT:
      e.type = "load_reconnect";
      e.demand = target;
      break;
    case GTOPT_ORACLE_EV_LOAD_STEP:
      e.type = "load_step";
      e.bus = target;
      break;
    default:
      return false;
  }
  if (c.fraction > 0.0) {
    e.fraction = c.fraction;
  } else if (c.type == GTOPT_ORACLE_EV_GENERATION_REDUCE) {
    e.fraction = 1.0;  // the ABI's "0 = the whole element", said explicitly
  }
  if (c.r != 0.0 || c.x != 0.0) {
    e.r = c.r;
    e.x = c.x;
  }
  e.name = e.type;
  return true;
}

void to_c_margin(const Margin& m, gtopt_oracle_margin& c) noexcept
{
  c.value = m.value;
  c.contingency = m.contingency;
  c.uid_a = static_cast<std::int64_t>(m.where[0]);
  c.uid_b = static_cast<std::int64_t>(m.where[1]);
  c.t = m.t;
}

[[nodiscard]] gtopt_oracle_status check_solve_options(
    const gtopt_oracle_solve_options* o, char* err, std::size_t len)
{
  if (o == nullptr || o->abi != GTOPT_ORACLE_ABI
      || o->struct_size < sizeof(gtopt_oracle_solve_options))
  {
    oracle_write_error(
        err,
        len,
        std::format("solve: options of ABI {} (size {}); this plugin is ABI "
                    "{} (size {})",
                    o != nullptr ? o->abi : 0U,
                    o != nullptr ? o->struct_size : 0U,
                    GTOPT_ORACLE_ABI,
                    sizeof(gtopt_oracle_solve_options)));
    return GTOPT_ORACLE_E_ABI;
  }
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  if (!positive(o->t_end) || !positive(o->rtol) || !positive(o->atol)
      || o->solver < 0 || o->solver > 2 || !positive(o->rocof_window_s)
      || (o->gradients != 0
          && (!std::isfinite(o->gradient_dp) || o->gradient_dp == 0.0))
      || (o->cct != 0 && (!positive(o->cct_max_s) || !positive(o->cct_tol_s))))
  {
    oracle_write_error(err, len, "solve: invalid options");
    return GTOPT_ORACLE_E_INPUT;
  }
  return GTOPT_ORACLE_OK;
}

void to_oracle_options(const gtopt_oracle_solve_options& c,
                       const std::vector<int>& gens,
                       OracleOptions& o)
{
  static constexpr std::array<const char*, 3> k_solvers {"bdf", "trap", "cheb"};
  o.t_end = c.t_end;
  o.solver = k_solvers.at(static_cast<std::size_t>(c.solver));
  o.dae = DaeOptions {};
  o.dae.rtol = c.rtol;
  o.dae.atol = c.atol;
  o.criteria.angle_spread_rad = c.angle_spread_rad;
  o.criteria.nadir_hz =
      c.nadir_hz > 0.0 ? std::optional<double> {c.nadir_hz} : std::nullopt;
  o.criteria.rocof_hz_s = c.rocof_hz_s;
  o.criteria.rocof_window_s = c.rocof_window_s;
  o.criteria.voltage_pu = c.voltage_pu;
  o.criteria.voltage_recovery_s = c.voltage_recovery_s;
  o.stop.on = c.early_stop != 0;
  o.stop.angle_spread_rad = c.stop_angle_spread_rad;
  o.stop.frequency_band_hz = c.stop_frequency_band_hz;
  o.stop.damping_window_s = c.stop_damping_window_s;
  o.cct.on = c.cct != 0;
  o.cct.t_max = c.cct_max_s;
  o.cct.tol = c.cct_tol_s;
  o.gradients.on = c.gradients != 0;
  o.gradients.dp = c.gradient_dp;
  o.gradients.gens.assign(gens.begin(), gens.end());
}

/// The detail of an insecure result into the caller's buffer, whole or
/// not at all: insecure_detail, else insecure_detail_cause, else "".
/// (May throw std::bad_alloc: called inside oracle_guard.)
void write_insecure_detail(const OracleResult& r,
                           char* err,
                           std::size_t err_len)
{
  if (err == nullptr || err_len == 0) {
    return;
  }
  if (const auto d = insecure_detail(r); d.size() < err_len) {
    oracle_write_error(err, err_len, d);
    return;
  }
  if (const auto d = insecure_detail_cause(r); d.size() < err_len) {
    oracle_write_error(err, err_len, d);
    return;
  }
  oracle_write_error(err, err_len, "");
}

[[nodiscard]] gtopt_oracle_status oracle_solve(
    void* env,
    const gtopt_oracle_contingency* list,
    std::size_t n_contingencies,
    const gtopt_oracle_solve_options* opts,
    gtopt_oracle_result* out,
    char* err,
    std::size_t err_len) noexcept
{
  return oracle_guard(
      err,
      err_len,
      [&]
      {
        auto* e = as_env(env);
        if (e == nullptr || out == nullptr
            || (n_contingencies > 0 && list == nullptr))
        {
          oracle_write_error(err, err_len, "solve: NULL argument");
          return GTOPT_ORACLE_E_INPUT;
        }
        if (const auto s = check_solve_options(opts, err, err_len);
            s != GTOPT_ORACLE_OK)
        {
          return s;
        }
        if (e->state != OracleState::ready) {
          oracle_write_error(err,
                             err_len,
                             e->state == OracleState::dirty
                                 ? "solve: the point changed; initialize first"
                                 : "solve: the last initialize failed");
          return GTOPT_ORACLE_E_STATE;
        }
        const bool want_grad = opts->gradients != 0 && out->n_grad > 0;
        if (opts->gradients != 0 && out->n_grad != e->gradient_gens.size()) {
          oracle_write_error(
              err,
              err_len,
              std::format("solve: n_grad {} for {} gradient generators",
                          out->n_grad,
                          e->gradient_gens.size()));
          return GTOPT_ORACLE_E_INPUT;
        }
        // contingencies into the env's scratch (capacity kept)
        e->list.resize(n_contingencies);
        for (std::size_t k = 0; k < n_contingencies; ++k) {
          // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
          const auto& c = list[k];
          if (c.n_events > 0 && c.events == nullptr) {
            oracle_write_error(
                err, err_len, std::format("solve: contingency {} NULL", k));
            return GTOPT_ORACLE_E_INPUT;
          }
          auto& dst = e->list[k];
          dst.resize(c.n_events);
          const auto evs = c_span(c.events, c.n_events);
          for (std::size_t j = 0; j < evs.size(); ++j) {
            if (!to_event(evs[j], dst[j])) {
              oracle_write_error(
                  err,
                  err_len,
                  std::format("solve: contingency {} event {}: type {}",
                              k,
                              j,
                              evs[j].type));
              return GTOPT_ORACLE_E_INPUT;
            }
          }
        }
        to_oracle_options(*opts, e->gradient_gens, e->opts);
        // an array the caller left NULL is not computed either: each
        // costs a point and its integrations per generator
        e->opts.gradients.injection = MarginMask {
            .angle = out->d_angle_dp != nullptr,
            .nadir = out->d_nadir_dp != nullptr,
            .rocof = out->d_rocof_dp != nullptr,
            .voltage = out->d_voltage_dp != nullptr,
        };
        e->opts.gradients.state = MarginMask {
            .angle = out->d_angle_dst != nullptr,
            .nadir = out->d_nadir_dst != nullptr,
            .rocof = out->d_rocof_dst != nullptr,
            .voltage = out->d_voltage_dst != nullptr,
        };
        auto r = e->env->solve(e->list, e->opts);
        if (!r) {
          return status_of(r.error(), err, err_len);
        }
        out->stable = r->stable ? 1 : 0;
        to_c_margin(r->angle, out->angle);
        to_c_margin(r->nadir, out->nadir);
        to_c_margin(r->rocof, out->rocof);
        to_c_margin(r->voltage, out->voltage);
        out->has_cct = r->cct ? 1 : 0;
        out->cct = gtopt_oracle_margin {
            .value = std::numeric_limits<double>::infinity(),
            .contingency = -1,
            .uid_a = static_cast<std::int64_t>(unknown_uid),
            .uid_b = static_cast<std::int64_t>(unknown_uid),
            .t = 0.0,
        };
        if (r->cct) {
          to_c_margin(*r->cct, out->cct);
        }
        if (want_grad) {
          const auto put = [&](double* dst, const std::vector<double>& src)
          {
            if (dst != nullptr) {
              std::ranges::copy(src, dst);
            }
          };
          put(out->d_angle_dp, r->d_angle_dp);
          put(out->d_nadir_dp, r->d_nadir_dp);
          put(out->d_rocof_dp, r->d_rocof_dp);
          put(out->d_voltage_dp, r->d_voltage_dp);
          put(out->d_angle_dst, r->d_angle_dst);
          put(out->d_nadir_dst, r->d_nadir_dst);
          put(out->d_rocof_dst, r->d_rocof_dst);
          put(out->d_voltage_dst, r->d_voltage_dst);
        }
        out->shed_mw = r->shed_mw;
        out->tripped_mw = r->tripped_mw;
        out->steps = r->stats.steps;
        out->newton = r->stats.newton_iters;
        out->factorizations = r->stats.factorizations;
        out->numeric_bytes = r->stats.numeric_bytes;
        // why an insecure result is insecure (voltage collapse vs loss of
        // synchronism, ...), in the only text channel the ABI has: the
        // err buffer, a JSON object ("" when stable).  Never truncated
        // into invalid JSON: the whole object, else the cause alone,
        // else "" (a buffer too small even for that)
        write_insecure_detail(*r, err, err_len);
        return GTOPT_ORACLE_OK;
      });
}

constexpr gtopt_oracle_ops k_oracle_ops {
    .struct_size = sizeof(gtopt_oracle_ops),
    .abi = GTOPT_ORACLE_ABI,
    .name = "stability",
    .version = &oracle_version,
    .create = &oracle_create,
    .destroy = &oracle_destroy,
    .workspace_bytes = &oracle_workspace_bytes,
    .lookup = &oracle_lookup,
    .set_generators = &oracle_set_generators,
    .set_demands = &oracle_set_demands,
    .set_bus_voltages = &oracle_set_bus_voltages,
    .set_branch_status = &oracle_set_branch_status,
    .set_gradient_generators = &oracle_set_gradient_generators,
    .initialize = &oracle_initialize,
    .snapshot = &oracle_snapshot,
    .restore = &oracle_restore,
    .solve = &oracle_solve,
};

}  // namespace

const gtopt_oracle_ops* oracle_ops_table() noexcept
{
  return &k_oracle_ops;
}

}  // namespace gtopt::stab
