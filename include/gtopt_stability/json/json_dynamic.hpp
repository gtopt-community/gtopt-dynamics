// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_dynamic.hpp
 * @brief     daw_json_link contracts of the `*.dyn.json` side-car
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/json/json_protection.hpp>

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::Gencls>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"cosn", OptReal>,
                                json_number<"h", Real>,
                                json_number_null<"d", OptReal>,
                                json_number_null<"ra", OptReal>,
                                json_number<"xdp", Real>,
                                json_string_null<"swing", OptName>,
                                json_bool_null<"infinite_inertia", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::Gencls const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.mbase,
                                 v.cosn,
                                 v.h,
                                 v.d,
                                 v.ra,
                                 v.xdp,
                                 v.swing,
                                 v.infinite_inertia);
  }
};

template<>
struct json_data_contract<gtopt::stab::Genrou>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"cosn", OptReal>,
                                json_number<"td0p", Real>,
                                json_number<"td0pp", Real>,
                                json_number<"tq0p", Real>,
                                json_number<"tq0pp", Real>,
                                json_number<"h", Real>,
                                json_number_null<"d", OptReal>,
                                json_number<"xd", Real>,
                                json_number<"xq", Real>,
                                json_number<"xdp", Real>,
                                json_number<"xqp", Real>,
                                json_number<"xdpp", Real>,
                                json_number<"xl", Real>,
                                json_number_null<"s10", OptReal>,
                                json_number_null<"s12", OptReal>,
                                json_number_null<"ra", OptReal>,
                                json_string_null<"swing", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Genrou const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.mbase,
                                 v.cosn,
                                 v.td0p,
                                 v.td0pp,
                                 v.tq0p,
                                 v.tq0pp,
                                 v.h,
                                 v.d,
                                 v.xd,
                                 v.xq,
                                 v.xdp,
                                 v.xqp,
                                 v.xdpp,
                                 v.xl,
                                 v.s10,
                                 v.s12,
                                 v.ra,
                                 v.swing);
  }
};

template<>
struct json_data_contract<gtopt::stab::Sixth>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"cosn", OptReal>,
                                json_number<"h", Real>,
                                json_number_null<"d", OptReal>,
                                json_number<"xd", Real>,
                                json_number<"xq", Real>,
                                json_number<"xdp", Real>,
                                json_number<"xqp", Real>,
                                json_number<"xdpp", Real>,
                                json_number<"td0p", Real>,
                                json_number<"tq0p", Real>,
                                json_number<"td0pp", Real>,
                                json_number<"tq0pp", Real>,
                                json_string_null<"swing", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Sixth const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.mbase,
                                 v.cosn,
                                 v.h,
                                 v.d,
                                 v.xd,
                                 v.xq,
                                 v.xdp,
                                 v.xqp,
                                 v.xdpp,
                                 v.td0p,
                                 v.tq0p,
                                 v.td0pp,
                                 v.tq0pp,
                                 v.swing);
  }
};

template<>
struct json_data_contract<gtopt::stab::Regca>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"lvplsw", OptInt>,
                                json_number<"tg", Real>,
                                json_number<"rrpwr", Real>,
                                json_number<"brkpt", Real>,
                                json_number<"zerox", Real>,
                                json_number<"lvpl1", Real>,
                                json_number<"volim", Real>,
                                json_number<"lvpnt1", Real>,
                                json_number<"lvpnt0", Real>,
                                json_number<"iolim", Real>,
                                json_number<"tfltr", Real>,
                                json_number<"khv", Real>,
                                json_number<"iqrmax", Real>,
                                json_number<"iqrmin", Real>,
                                json_number_null<"accel", OptReal>,
                                json_string_null<"rate_convention", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Regca const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.mbase,
                                 v.lvplsw,
                                 v.tg,
                                 v.rrpwr,
                                 v.brkpt,
                                 v.zerox,
                                 v.lvpl1,
                                 v.volim,
                                 v.lvpnt1,
                                 v.lvpnt0,
                                 v.iolim,
                                 v.tfltr,
                                 v.khv,
                                 v.iqrmax,
                                 v.iqrmin,
                                 v.accel,
                                 v.rate_convention);
  }
};

template<>
struct json_data_contract<gtopt::stab::Sexs>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"ta_tb", Real>,
                                json_number<"tb", Real>,
                                json_number<"k", Real>,
                                json_number<"te", Real>,
                                json_number<"emin", Real>,
                                json_number<"emax", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Sexs const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.generator, v.ta_tb, v.tb, v.k, v.te, v.emin, v.emax);
  }
};

template<>
struct json_data_contract<gtopt::stab::Ieeet1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"tr", Real>,
                                json_number<"ka", Real>,
                                json_number<"ta", Real>,
                                json_number<"vrmax", Real>,
                                json_number<"vrmin", Real>,
                                json_number<"ke", Real>,
                                json_number<"te", Real>,
                                json_number<"kf", Real>,
                                json_number<"tf", Real>,
                                json_number_null<"switch", OptReal>,
                                json_number_null<"e1", OptReal>,
                                json_number_null<"se1", OptReal>,
                                json_number_null<"e2", OptReal>,
                                json_number_null<"se2", OptReal>,
                                json_number_null<"sat_a", OptReal>,
                                json_number_null<"sat_b", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Ieeet1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.tr,
                                 v.ka,
                                 v.ta,
                                 v.vrmax,
                                 v.vrmin,
                                 v.ke,
                                 v.te,
                                 v.kf,
                                 v.tf,
                                 v.switch_,
                                 v.e1,
                                 v.se1,
                                 v.e2,
                                 v.se2,
                                 v.sat_a,
                                 v.sat_b);
  }
};

template<>
struct json_data_contract<gtopt::stab::Gensal>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"cosn", OptReal>,
                                json_number<"td0p", Real>,
                                json_number<"td0pp", Real>,
                                json_number<"tq0pp", Real>,
                                json_number<"h", Real>,
                                json_number_null<"d", OptReal>,
                                json_number<"xd", Real>,
                                json_number<"xq", Real>,
                                json_number<"xdp", Real>,
                                json_number<"xdpp", Real>,
                                json_number<"xl", Real>,
                                json_number_null<"s10", OptReal>,
                                json_number_null<"s12", OptReal>,
                                json_number_null<"ra", OptReal>,
                                json_string_null<"swing", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Gensal const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.mbase,
                                 v.cosn,
                                 v.td0p,
                                 v.td0pp,
                                 v.tq0pp,
                                 v.h,
                                 v.d,
                                 v.xd,
                                 v.xq,
                                 v.xdp,
                                 v.xdpp,
                                 v.xl,
                                 v.s10,
                                 v.s12,
                                 v.ra,
                                 v.swing);
  }
};

template<>
struct json_data_contract<gtopt::stab::Esst1a>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"uel", OptInt>,
                                json_number_null<"vos", OptInt>,
                                json_number<"tr", Real>,
                                json_number_null<"vimax", OptReal>,
                                json_number_null<"vimin", OptReal>,
                                json_number<"tc", Real>,
                                json_number<"tb", Real>,
                                json_number_null<"tc1", OptReal>,
                                json_number_null<"tb1", OptReal>,
                                json_number<"ka", Real>,
                                json_number<"ta", Real>,
                                json_number_null<"vamax", OptReal>,
                                json_number_null<"vamin", OptReal>,
                                json_number<"vrmax", Real>,
                                json_number<"vrmin", Real>,
                                json_number<"kc", Real>,
                                json_number<"kf", Real>,
                                json_number<"tf", Real>,
                                json_number_null<"klr", OptReal>,
                                json_number_null<"ilr", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Esst1a const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.uel,
                                 v.vos,
                                 v.tr,
                                 v.vimax,
                                 v.vimin,
                                 v.tc,
                                 v.tb,
                                 v.tc1,
                                 v.tb1,
                                 v.ka,
                                 v.ta,
                                 v.vamax,
                                 v.vamin,
                                 v.vrmax,
                                 v.vrmin,
                                 v.kc,
                                 v.kf,
                                 v.tf,
                                 v.klr,
                                 v.ilr);
  }
};

template<>
struct json_data_contract<gtopt::stab::Esst4b>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"tr", Real>,
                                json_number<"kpr", Real>,
                                json_number<"kir", Real>,
                                json_number<"vrmax", Real>,
                                json_number<"vrmin", Real>,
                                json_number<"ta", Real>,
                                json_number<"kpm", Real>,
                                json_number<"kim", Real>,
                                json_number<"vmmax", Real>,
                                json_number<"vmmin", Real>,
                                json_number_null<"kg", OptReal>,
                                json_number<"kp", Real>,
                                json_number_null<"ki", OptReal>,
                                json_number_null<"vbmax", OptReal>,
                                json_number<"kc", Real>,
                                json_number_null<"xl", OptReal>,
                                json_number_null<"thetap", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Esst4b const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.tr,
                                 v.kpr,
                                 v.kir,
                                 v.vrmax,
                                 v.vrmin,
                                 v.ta,
                                 v.kpm,
                                 v.kim,
                                 v.vmmax,
                                 v.vmmin,
                                 v.kg,
                                 v.kp,
                                 v.ki,
                                 v.vbmax,
                                 v.kc,
                                 v.xl,
                                 v.thetap);
  }
};

template<>
struct json_data_contract<gtopt::stab::Esac7b>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"tr", Real>,
                                json_number<"kpr", Real>,
                                json_number<"kir", Real>,
                                json_number<"kdr", Real>,
                                json_number<"tdr", Real>,
                                json_number<"vrmax", Real>,
                                json_number<"vrmin", Real>,
                                json_number<"kpa", Real>,
                                json_number<"kia", Real>,
                                json_number<"vamax", Real>,
                                json_number<"vamin", Real>,
                                json_number<"kp", Real>,
                                json_number<"kl", Real>,
                                json_number<"te", Real>,
                                json_number<"kc", Real>,
                                json_number<"kd", Real>,
                                json_number<"ke", Real>,
                                json_number<"kf1", Real>,
                                json_number<"kf2", Real>,
                                json_number<"kf3", Real>,
                                json_number<"tf3", Real>,
                                json_number<"vemin", Real>,
                                json_number<"vfemax", Real>,
                                json_number_null<"e1", OptReal>,
                                json_number_null<"se1", OptReal>,
                                json_number_null<"e2", OptReal>,
                                json_number_null<"se2", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Esac7b const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.tr,
                                 v.kpr,
                                 v.kir,
                                 v.kdr,
                                 v.tdr,
                                 v.vrmax,
                                 v.vrmin,
                                 v.kpa,
                                 v.kia,
                                 v.vamax,
                                 v.vamin,
                                 v.kp,
                                 v.kl,
                                 v.te,
                                 v.kc,
                                 v.kd,
                                 v.ke,
                                 v.kf1,
                                 v.kf2,
                                 v.kf3,
                                 v.tf3,
                                 v.vemin,
                                 v.vfemax,
                                 v.e1,
                                 v.se1,
                                 v.e2,
                                 v.se2);
  }
};

template<>
struct json_data_contract<gtopt::stab::Tgov5>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"k", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"uo", Real>,
                                json_number<"uc", Real>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"t4", Real>,
                                json_number<"k1", Real>,
                                json_number_null<"k2", OptReal>,
                                json_number_null<"t5", OptReal>,
                                json_number_null<"k3", OptReal>,
                                json_number_null<"k4", OptReal>,
                                json_number_null<"t6", OptReal>,
                                json_number_null<"k5", OptReal>,
                                json_number_null<"k6", OptReal>,
                                json_number_null<"t7", OptReal>,
                                json_number_null<"k7", OptReal>,
                                json_number_null<"k8", OptReal>,
                                json_number<"k9", Real>,
                                json_number<"k10", Real>,
                                json_number<"k11", Real>,
                                json_number<"k12", Real>,
                                json_number<"k13", Real>,
                                json_number<"k14", Real>,
                                json_number<"rmax", Real>,
                                json_number<"rmin", Real>,
                                json_number<"lmax", Real>,
                                json_number<"lmin", Real>,
                                json_number<"c1", Real>,
                                json_number<"c2", Real>,
                                json_number<"c3", Real>,
                                json_number<"b", Real>,
                                json_number<"cb", Real>,
                                json_number<"ki", Real>,
                                json_number<"ti", Real>,
                                json_number<"tr", Real>,
                                json_number<"tr1", Real>,
                                json_number<"cmax", Real>,
                                json_number<"cmin", Real>,
                                json_number<"td", Real>,
                                json_number<"tf", Real>,
                                json_number<"tw", Real>,
                                json_number<"tmw", Real>,
                                json_number<"kl", Real>,
                                json_number<"kmw", Real>,
                                json_number<"dpe", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Tgov5 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.k,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.uo,
                                 v.uc,
                                 v.vmax,
                                 v.vmin,
                                 v.t4,
                                 v.k1,
                                 v.k2,
                                 v.t5,
                                 v.k3,
                                 v.k4,
                                 v.t6,
                                 v.k5,
                                 v.k6,
                                 v.t7,
                                 v.k7,
                                 v.k8,
                                 v.k9,
                                 v.k10,
                                 v.k11,
                                 v.k12,
                                 v.k13,
                                 v.k14,
                                 v.rmax,
                                 v.rmin,
                                 v.lmax,
                                 v.lmin,
                                 v.c1,
                                 v.c2,
                                 v.c3,
                                 v.b,
                                 v.cb,
                                 v.ki,
                                 v.ti,
                                 v.tr,
                                 v.tr1,
                                 v.cmax,
                                 v.cmin,
                                 v.td,
                                 v.tf,
                                 v.tw,
                                 v.tmw,
                                 v.kl,
                                 v.kmw,
                                 v.dpe);
  }
};

template<>
struct json_data_contract<gtopt::stab::Pidgov>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"feedback_flag", OptInt>,
                                json_number<"rperm", Real>,
                                json_number<"treg", Real>,
                                json_number<"kp", Real>,
                                json_number<"ki", Real>,
                                json_number<"kd", Real>,
                                json_number<"ta", Real>,
                                json_number<"tb", Real>,
                                json_number<"dturb", Real>,
                                json_number<"g0", Real>,
                                json_number<"g1", Real>,
                                json_number<"p1", Real>,
                                json_number<"g2", Real>,
                                json_number<"p2", Real>,
                                json_number<"p3", Real>,
                                json_number<"gmax", Real>,
                                json_number<"gmin", Real>,
                                json_number<"atw", Real>,
                                json_number<"tw", Real>,
                                json_number<"velmax", Real>,
                                json_number<"velmin", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Pidgov const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.feedback_flag,
                                 v.rperm,
                                 v.treg,
                                 v.kp,
                                 v.ki,
                                 v.kd,
                                 v.ta,
                                 v.tb,
                                 v.dturb,
                                 v.g0,
                                 v.g1,
                                 v.p1,
                                 v.g2,
                                 v.p2,
                                 v.p3,
                                 v.gmax,
                                 v.gmin,
                                 v.atw,
                                 v.tw,
                                 v.velmax,
                                 v.velmin);
  }
};

template<>
struct json_data_contract<gtopt::stab::Hygov>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"r_perm", Real>,
                                json_number<"r_temp", Real>,
                                json_number<"tr", Real>,
                                json_number<"tf", Real>,
                                json_number<"tg", Real>,
                                json_number<"velm", Real>,
                                json_number<"gmax", Real>,
                                json_number<"gmin", Real>,
                                json_number<"tw", Real>,
                                json_number<"at", Real>,
                                json_number<"dturb", Real>,
                                json_number<"qnl", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Hygov const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.r_perm,
                                 v.r_temp,
                                 v.tr,
                                 v.tf,
                                 v.tg,
                                 v.velm,
                                 v.gmax,
                                 v.gmin,
                                 v.tw,
                                 v.at,
                                 v.dturb,
                                 v.qnl);
  }
};

template<>
struct json_data_contract<gtopt::stab::Ggov1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"rselect", OptInt>,
                                json_number_null<"flag", OptInt>,
                                json_number<"r", Real>,
                                json_number<"tpelec", Real>,
                                json_number<"maxerr", Real>,
                                json_number<"minerr", Real>,
                                json_number<"kpgov", Real>,
                                json_number<"kigov", Real>,
                                json_number_null<"kdgov", OptReal>,
                                json_number_null<"tdgov", OptReal>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"tact", Real>,
                                json_number<"kturb", Real>,
                                json_number<"wfnl", Real>,
                                json_number<"tb", Real>,
                                json_number_null<"tc", OptReal>,
                                json_number_null<"teng", OptReal>,
                                json_number<"tfload", Real>,
                                json_number<"kpload", Real>,
                                json_number<"kiload", Real>,
                                json_number<"ldref", Real>,
                                json_number_null<"dm", OptReal>,
                                json_number<"ropen", Real>,
                                json_number<"rclose", Real>,
                                json_number_null<"kimw", OptReal>,
                                json_number<"aset", Real>,
                                json_number<"ka", Real>,
                                json_number<"ta", Real>,
                                json_number_null<"trate", OptReal>,
                                json_number_null<"db", OptReal>,
                                json_number<"tsa", Real>,
                                json_number<"tsb", Real>,
                                json_number_null<"rup", OptReal>,
                                json_number_null<"rdown", OptReal>,
                                json_number_null<"delt", OptReal>,
                                json_string_null<"load_limiter", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Ggov1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.rselect,
                                 v.flag,
                                 v.r,
                                 v.tpelec,
                                 v.maxerr,
                                 v.minerr,
                                 v.kpgov,
                                 v.kigov,
                                 v.kdgov,
                                 v.tdgov,
                                 v.vmax,
                                 v.vmin,
                                 v.tact,
                                 v.kturb,
                                 v.wfnl,
                                 v.tb,
                                 v.tc,
                                 v.teng,
                                 v.tfload,
                                 v.kpload,
                                 v.kiload,
                                 v.ldref,
                                 v.dm,
                                 v.ropen,
                                 v.rclose,
                                 v.kimw,
                                 v.aset,
                                 v.ka,
                                 v.ta,
                                 v.trate,
                                 v.db,
                                 v.tsa,
                                 v.tsb,
                                 v.rup,
                                 v.rdown,
                                 v.delt,
                                 v.load_limiter);
  }
};

template<>
struct json_data_contract<gtopt::stab::Ieeeg1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"ibus2", OptInt>,
                                json_number_null<"im2", OptInt>,
                                json_number<"k", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"uo", Real>,
                                json_number<"uc", Real>,
                                json_number<"pmax", Real>,
                                json_number<"pmin", Real>,
                                json_number<"t4", Real>,
                                json_number<"k1", Real>,
                                json_number_null<"k2", OptReal>,
                                json_number_null<"t5", OptReal>,
                                json_number_null<"k3", OptReal>,
                                json_number_null<"k4", OptReal>,
                                json_number_null<"t6", OptReal>,
                                json_number_null<"k5", OptReal>,
                                json_number_null<"k6", OptReal>,
                                json_number_null<"t7", OptReal>,
                                json_number_null<"k7", OptReal>,
                                json_number_null<"k8", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Ieeeg1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.ibus2,
                                 v.im2,
                                 v.k,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.uo,
                                 v.uc,
                                 v.pmax,
                                 v.pmin,
                                 v.t4,
                                 v.k1,
                                 v.k2,
                                 v.t5,
                                 v.k3,
                                 v.k4,
                                 v.t6,
                                 v.k5,
                                 v.k6,
                                 v.t7,
                                 v.k7,
                                 v.k8);
  }
};

template<>
struct json_data_contract<gtopt::stab::Ieeest>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"ics", OptInt>,
                                json_number_null<"ib", OptInt>,
                                json_number<"a1", Real>,
                                json_number<"a2", Real>,
                                json_number<"a3", Real>,
                                json_number<"a4", Real>,
                                json_number<"a5", Real>,
                                json_number<"a6", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"t4", Real>,
                                json_number<"t5", Real>,
                                json_number<"t6", Real>,
                                json_number<"ks", Real>,
                                json_number<"lsmax", Real>,
                                json_number<"lsmin", Real>,
                                json_number_null<"vcu", OptReal>,
                                json_number_null<"vcl", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Ieeest const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.ics,
                                 v.ib,
                                 v.a1,
                                 v.a2,
                                 v.a3,
                                 v.a4,
                                 v.a5,
                                 v.a6,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.t4,
                                 v.t5,
                                 v.t6,
                                 v.ks,
                                 v.lsmax,
                                 v.lsmin,
                                 v.vcu,
                                 v.vcl);
  }
};

template<>
struct json_data_contract<gtopt::stab::Pss1a>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"ics", OptInt>,
                                json_number_null<"ib", OptInt>,
                                json_number<"a1", Real>,
                                json_number<"a2", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"t4", Real>,
                                json_number<"t5", Real>,
                                json_number<"t6", Real>,
                                json_number<"ks", Real>,
                                json_number<"vstmax", Real>,
                                json_number<"vstmin", Real>,
                                json_number_null<"vcu", OptReal>,
                                json_number_null<"vcl", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Pss1a const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.ics,
                                 v.ib,
                                 v.a1,
                                 v.a2,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.t4,
                                 v.t5,
                                 v.t6,
                                 v.ks,
                                 v.vstmax,
                                 v.vstmin,
                                 v.vcu,
                                 v.vcl);
  }
};

template<>
struct json_data_contract<gtopt::stab::Pss2a>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"ics1", OptInt>,
                                json_number_null<"ib1", OptInt>,
                                json_number_null<"ics2", OptInt>,
                                json_number_null<"ib2", OptInt>,
                                json_number_null<"m", OptInt>,
                                json_number_null<"n", OptInt>,
                                json_number<"tw1", Real>,
                                json_number<"tw2", Real>,
                                json_number<"t6", Real>,
                                json_number<"tw3", Real>,
                                json_number<"tw4", Real>,
                                json_number<"t7", Real>,
                                json_number<"ks2", Real>,
                                json_number<"ks3", Real>,
                                json_number<"t8", Real>,
                                json_number<"t9", Real>,
                                json_number<"ks1", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"t4", Real>,
                                json_number<"vstmax", Real>,
                                json_number<"vstmin", Real>,
                                json_number_null<"t10", OptReal>,
                                json_number_null<"t11", OptReal>,
                                json_number_null<"vsi1max", OptReal>,
                                json_number_null<"vsi1min", OptReal>,
                                json_number_null<"vsi2max", OptReal>,
                                json_number_null<"vsi2min", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Pss2a const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.ics1,
                                 v.ib1,
                                 v.ics2,
                                 v.ib2,
                                 v.m,
                                 v.n,
                                 v.tw1,
                                 v.tw2,
                                 v.t6,
                                 v.tw3,
                                 v.tw4,
                                 v.t7,
                                 v.ks2,
                                 v.ks3,
                                 v.t8,
                                 v.t9,
                                 v.ks1,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.t4,
                                 v.vstmax,
                                 v.vstmin,
                                 v.t10,
                                 v.t11,
                                 v.vsi1max,
                                 v.vsi1min,
                                 v.vsi2max,
                                 v.vsi2min);
  }
};

template<>
struct json_data_contract<gtopt::stab::DynSource>
{
  using type = json_member_list<json_string_null<"format", OptName>,
                                json_string_null<"version", OptName>,
                                json_string_null<"file", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::DynSource const& v)
  {
    return std::forward_as_tuple(v.format, v.version, v.file);
  }
};

template<>
struct json_data_contract<gtopt::stab::Provenance>
{
  using type = json_member_list<
      json_string<"array", Name>,
      json_number<"uid", Uid>,
      json_string_null<"block", OptName>,
      json_string_null<"frame", OptName>,
      json_array_null<"notes", Array<Name>, std::string>,
      json_array_null<"fallback_params", Array<Name>, std::string>,
      json_string_null<"fallback_source", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Provenance const& v)
  {
    return std::forward_as_tuple(v.array,
                                 v.uid,
                                 v.block,
                                 v.frame,
                                 v.notes,
                                 v.fallback_params,
                                 v.fallback_source);
  }
};

template<>
struct json_data_contract<gtopt::stab::UnmappedModel>
{
  using type =
      json_member_list<json_string<"block", Name>,
                       json_string_null<"frame", OptName>,
                       json_string<"reason", Name>,
                       json_number_null<"count", OptInt>,
                       json_array_null<"units", Array<Name>, std::string>>;

  constexpr static auto to_json_data(gtopt::stab::UnmappedModel const& v)
  {
    return std::forward_as_tuple(v.block, v.frame, v.reason, v.count, v.units);
  }
};

template<>
struct json_data_contract<gtopt::stab::NetworkRepair>
{
  using type = json_member_list<json_string<"element", Name>,
                                json_number_null<"uid", OptUid>,
                                json_string_null<"name", OptName>,
                                json_string<"kind", Name>,
                                json_string_null<"detail", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::NetworkRepair const& v)
  {
    return std::forward_as_tuple(v.element, v.uid, v.name, v.kind, v.detail);
  }
};

template<>
struct json_data_contract<gtopt::stab::Tgov1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"r", Real>,
                                json_number<"t1", Real>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number_null<"dt", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Tgov1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.r,
                                 v.t1,
                                 v.vmax,
                                 v.vmin,
                                 v.t2,
                                 v.t3,
                                 v.dt);
  }
};

template<>
struct json_data_contract<gtopt::stab::Stab1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"k_t", Real>,
                                json_number<"t", Real>,
                                json_number<"t1_t3", Real>,
                                json_number<"t3", Real>,
                                json_number<"t2_t4", Real>,
                                json_number<"t4", Real>,
                                json_number<"hlim", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Stab1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.k_t,
                                 v.t,
                                 v.t1_t3,
                                 v.t3,
                                 v.t2_t4,
                                 v.t4,
                                 v.hlim);
  }
};

template<>
struct json_data_contract<gtopt::stab::Reeca>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"pfflag", OptInt>,
                                json_number_null<"vflag", OptInt>,
                                json_number_null<"qflag", OptInt>,
                                json_number_null<"pflag", OptInt>,
                                json_number_null<"pqflag", OptInt>,
                                json_number<"vdip", Real>,
                                json_number<"vup", Real>,
                                json_number<"trv", Real>,
                                json_number<"dbd1", Real>,
                                json_number<"dbd2", Real>,
                                json_number<"kqv", Real>,
                                json_number<"iqh1", Real>,
                                json_number<"iql1", Real>,
                                json_number<"vref0", Real>,
                                json_number_null<"iqfrz", OptReal>,
                                json_number_null<"thld", OptReal>,
                                json_number_null<"thld2", OptReal>,
                                json_number<"tp", Real>,
                                json_number<"qmax", Real>,
                                json_number<"qmin", Real>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"kqp", Real>,
                                json_number<"kqi", Real>,
                                json_number<"kvp", Real>,
                                json_number<"kvi", Real>,
                                json_number<"vref1", Real>,
                                json_number<"tiq", Real>,
                                json_number<"dpmax", Real>,
                                json_number<"dpmin", Real>,
                                json_number<"pmax", Real>,
                                json_number<"pmin", Real>,
                                json_number<"imax", Real>,
                                json_number<"tpord", Real>,
                                json_number<"vq1", Real>,
                                json_number<"iq1", Real>,
                                json_number<"vq2", Real>,
                                json_number<"iq2", Real>,
                                json_number<"vq3", Real>,
                                json_number<"iq3", Real>,
                                json_number<"vq4", Real>,
                                json_number<"iq4", Real>,
                                json_number<"vp1", Real>,
                                json_number<"ip1", Real>,
                                json_number<"vp2", Real>,
                                json_number<"ip2", Real>,
                                json_number<"vp3", Real>,
                                json_number<"ip3", Real>,
                                json_number<"vp4", Real>,
                                json_number<"ip4", Real>,
                                json_number_null<"tpfilt", OptReal>,
                                json_number_null<"t_track", OptReal>,
                                json_number_null<"exit_hyst", OptReal>,
                                json_string_null<"rate_convention", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Reeca const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.pfflag,
                                 v.vflag,
                                 v.qflag,
                                 v.pflag,
                                 v.pqflag,
                                 v.vdip,
                                 v.vup,
                                 v.trv,
                                 v.dbd1,
                                 v.dbd2,
                                 v.kqv,
                                 v.iqh1,
                                 v.iql1,
                                 v.vref0,
                                 v.iqfrz,
                                 v.thld,
                                 v.thld2,
                                 v.tp,
                                 v.qmax,
                                 v.qmin,
                                 v.vmax,
                                 v.vmin,
                                 v.kqp,
                                 v.kqi,
                                 v.kvp,
                                 v.kvi,
                                 v.vref1,
                                 v.tiq,
                                 v.dpmax,
                                 v.dpmin,
                                 v.pmax,
                                 v.pmin,
                                 v.imax,
                                 v.tpord,
                                 v.vq1,
                                 v.iq1,
                                 v.vq2,
                                 v.iq2,
                                 v.vq3,
                                 v.iq3,
                                 v.vq4,
                                 v.iq4,
                                 v.vp1,
                                 v.ip1,
                                 v.vp2,
                                 v.ip2,
                                 v.vp3,
                                 v.ip3,
                                 v.vp4,
                                 v.ip4,
                                 v.tpfilt,
                                 v.t_track,
                                 v.exit_hyst,
                                 v.rate_convention);
  }
};

template<>
struct json_data_contract<gtopt::stab::Reecb>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"pfflag", OptInt>,
                                json_number_null<"vflag", OptInt>,
                                json_number_null<"qflag", OptInt>,
                                json_number_null<"pqflag", OptInt>,
                                json_number<"vdip", Real>,
                                json_number<"vup", Real>,
                                json_number<"trv", Real>,
                                json_number<"dbd1", Real>,
                                json_number<"dbd2", Real>,
                                json_number<"kqv", Real>,
                                json_number<"iqh1", Real>,
                                json_number<"iql1", Real>,
                                json_number<"vref0", Real>,
                                json_number<"tp", Real>,
                                json_number<"qmax", Real>,
                                json_number<"qmin", Real>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"kqp", Real>,
                                json_number<"kqi", Real>,
                                json_number<"kvp", Real>,
                                json_number<"kvi", Real>,
                                json_number<"tiq", Real>,
                                json_number<"dpmax", Real>,
                                json_number<"dpmin", Real>,
                                json_number<"pmax", Real>,
                                json_number<"pmin", Real>,
                                json_number<"imax", Real>,
                                json_number<"tpord", Real>,
                                json_number_null<"tpfilt", OptReal>,
                                json_number_null<"t_track", OptReal>,
                                json_number_null<"exit_hyst", OptReal>,
                                json_string_null<"rate_convention", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Reecb const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.pfflag,
                                 v.vflag,
                                 v.qflag,
                                 v.pqflag,
                                 v.vdip,
                                 v.vup,
                                 v.trv,
                                 v.dbd1,
                                 v.dbd2,
                                 v.kqv,
                                 v.iqh1,
                                 v.iql1,
                                 v.vref0,
                                 v.tp,
                                 v.qmax,
                                 v.qmin,
                                 v.vmax,
                                 v.vmin,
                                 v.kqp,
                                 v.kqi,
                                 v.kvp,
                                 v.kvi,
                                 v.tiq,
                                 v.dpmax,
                                 v.dpmin,
                                 v.pmax,
                                 v.pmin,
                                 v.imax,
                                 v.tpord,
                                 v.tpfilt,
                                 v.t_track,
                                 v.exit_hyst,
                                 v.rate_convention);
  }
};

template<>
struct json_data_contract<gtopt::stab::Repca>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_array_null<"reec", gtopt::Array<Uid>, Uid>,
                                json_string_null<"share", OptName>,
                                json_number_null<"busr", OptUid>,
                                json_number<"line", Uid>,
                                json_number_null<"line_end", OptUid>,
                                json_number_null<"vcflag", OptInt>,
                                json_number_null<"refflag", OptInt>,
                                json_number_null<"fflag", OptInt>,
                                json_number<"tfltr", Real>,
                                json_number<"kp", Real>,
                                json_number<"ki", Real>,
                                json_number<"tft", Real>,
                                json_number<"tfv", Real>,
                                json_number<"vfrz", Real>,
                                json_number<"rc", Real>,
                                json_number<"xc", Real>,
                                json_number<"kc", Real>,
                                json_number<"emax", Real>,
                                json_number<"emin", Real>,
                                json_number<"dbd1", Real>,
                                json_number<"dbd2", Real>,
                                json_number<"qmax", Real>,
                                json_number<"qmin", Real>,
                                json_number<"kpg", Real>,
                                json_number<"kig", Real>,
                                json_number<"tp", Real>,
                                json_number<"fdbd1", Real>,
                                json_number<"fdbd2", Real>,
                                json_number<"femax", Real>,
                                json_number<"femin", Real>,
                                json_number<"pmax", Real>,
                                json_number<"pmin", Real>,
                                json_number<"tg", Real>,
                                json_number<"ddn", Real>,
                                json_number<"dup", Real>,
                                json_number<"vref", Real>,
                                json_number_null<"tf_meter", OptReal>,
                                json_number_null<"t_track", OptReal>,
                                json_number_null<"exit_hyst", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Repca const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.reec,
                                 v.share,
                                 v.busr,
                                 v.line,
                                 v.line_end,
                                 v.vcflag,
                                 v.refflag,
                                 v.fflag,
                                 v.tfltr,
                                 v.kp,
                                 v.ki,
                                 v.tft,
                                 v.tfv,
                                 v.vfrz,
                                 v.rc,
                                 v.xc,
                                 v.kc,
                                 v.emax,
                                 v.emin,
                                 v.dbd1,
                                 v.dbd2,
                                 v.qmax,
                                 v.qmin,
                                 v.kpg,
                                 v.kig,
                                 v.tp,
                                 v.fdbd1,
                                 v.fdbd2,
                                 v.femax,
                                 v.femin,
                                 v.pmax,
                                 v.pmin,
                                 v.tg,
                                 v.ddn,
                                 v.dup,
                                 v.vref,
                                 v.tf_meter,
                                 v.t_track,
                                 v.exit_hyst);
  }
};

template<>
struct json_data_contract<gtopt::stab::Csvgn1>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number<"k", Real>,
                                json_number<"t1", Real>,
                                json_number<"t2", Real>,
                                json_number<"t3", Real>,
                                json_number<"t4", Real>,
                                json_number<"t5", Real>,
                                json_number<"rmin", Real>,
                                json_number<"vmax", Real>,
                                json_number<"vmin", Real>,
                                json_number<"cbase", Real>,
                                json_number_null<"mbase", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Csvgn1 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.k,
                                 v.t1,
                                 v.t2,
                                 v.t3,
                                 v.t4,
                                 v.t5,
                                 v.rmin,
                                 v.vmax,
                                 v.vmin,
                                 v.cbase,
                                 v.mbase);
  }
};

template<>
struct json_data_contract<gtopt::stab::ZipLoad>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"demand", Uid>,
                                json_number_null<"pz", OptReal>,
                                json_number_null<"pi", OptReal>,
                                json_number_null<"pp", OptReal>,
                                json_number_null<"qz", OptReal>,
                                json_number_null<"qi", OptReal>,
                                json_number_null<"qp", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::ZipLoad const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.demand, v.pz, v.pi, v.pp, v.qz, v.qi, v.qp);
  }
};

template<>
struct json_data_contract<gtopt::stab::ExpLoad>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"demand", Uid>,
                                json_number<"np", Real>,
                                json_number<"nq", Real>,
                                json_number_null<"kpf", OptReal>,
                                json_number_null<"kqf", OptReal>,
                                json_string_null<"frequency_form", OptName>,
                                json_number_null<"tf", OptReal>,
                                json_number_null<"vlow", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::ExpLoad const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.demand,
                                 v.np,
                                 v.nq,
                                 v.kpf,
                                 v.kqf,
                                 v.frequency_form,
                                 v.tf,
                                 v.vlow);
  }
};

template<>
struct json_data_contract<gtopt::stab::Cim5>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"demand", Uid>,
                                json_number_null<"it", OptInt>,
                                json_number<"ra", Real>,
                                json_number<"xa", Real>,
                                json_number<"xm", Real>,
                                json_number<"r1", Real>,
                                json_number<"x1", Real>,
                                json_number_null<"r2", OptReal>,
                                json_number_null<"x2", OptReal>,
                                json_number_null<"e1", OptReal>,
                                json_number_null<"se1", OptReal>,
                                json_number_null<"e2", OptReal>,
                                json_number_null<"se2", OptReal>,
                                json_number_null<"mbase", OptReal>,
                                json_number_null<"pmult", OptReal>,
                                json_number<"h", Real>,
                                json_number_null<"vi", OptReal>,
                                json_number_null<"ti", OptReal>,
                                json_number_null<"tb", OptReal>,
                                json_number_null<"d", OptReal>,
                                json_number_null<"tnom", OptReal>,
                                json_number_null<"c1", OptReal>,
                                json_number_null<"c2", OptReal>,
                                json_number_null<"c3", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Cim5 const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.demand,
                                 v.it,
                                 v.ra,
                                 v.xa,
                                 v.xm,
                                 v.r1,
                                 v.x1,
                                 v.r2,
                                 v.x2,
                                 v.e1,
                                 v.se1,
                                 v.e2,
                                 v.se2,
                                 v.mbase,
                                 v.pmult,
                                 v.h,
                                 v.vi,
                                 v.ti,
                                 v.tb,
                                 v.d,
                                 v.tnom,
                                 v.c1,
                                 v.c2,
                                 v.c3);
  }
};

template<>
struct json_data_contract<gtopt::stab::Event>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"time", Real>,
                                json_string<"type", Name>,
                                json_number_null<"bus", OptInt>,
                                json_number_null<"line", OptInt>,
                                json_number_null<"g", OptReal>,
                                json_number_null<"b", OptReal>,
                                json_number_null<"r", OptReal>,
                                json_number_null<"x", OptReal>,
                                json_number_null<"generator", OptInt>,
                                json_number_null<"demand", OptInt>,
                                json_number_null<"fraction", OptReal>,
                                json_string_null<"ref", OptName>,
                                json_number_null<"value", OptReal>,
                                json_string_null<"mode", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::Event const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.time,
                                 v.type,
                                 v.bus,
                                 v.line,
                                 v.g,
                                 v.b,
                                 v.r,
                                 v.x,
                                 v.generator,
                                 v.demand,
                                 v.fraction,
                                 v.ref,
                                 v.value,
                                 v.mode);
  }
};

template<>
struct json_data_contract<gtopt::stab::DynamicOptions>
{
  using type =
      json_member_list<json_string_null<"frequency_reference", OptName>,
                       json_string_null<"unmodeled_generator", OptName>,
                       json_string_null<"converter_rate_convention", OptName>,
                       json_string_null<"ieeeg1_engine", OptName>,
                       json_string_null<"reec_thld", OptName>,
                       json_string_null<"swing", OptName>,
                       json_number_null<"relay_f_dropout_hz", OptReal>,
                       json_bool_null<"relay_watch_operated", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::DynamicOptions const& v)
  {
    return std::forward_as_tuple(v.frequency_reference,
                                 v.unmodeled_generator,
                                 v.converter_rate_convention,
                                 v.ieeeg1_engine,
                                 v.reec_thld,
                                 v.swing,
                                 v.relay_f_dropout_hz,
                                 v.relay_watch_operated);
  }
};

template<>
struct json_data_contract<gtopt::stab::DynamicSystem>
{
  using type = json_member_list<
      json_number_null<"version", OptInt>,
      json_class_null<"source", gtopt::stab::DynSource>,
      json_string_null<"planning", OptName>,
      json_string_null<"network", OptName>,
      json_class_null<"options", gtopt::stab::DynamicOptions>,
      json_array_null<"gencls_array",
                      gtopt::Array<gtopt::stab::Gencls>,
                      gtopt::stab::Gencls>,
      json_array_null<"genrou_array",
                      gtopt::Array<gtopt::stab::Genrou>,
                      gtopt::stab::Genrou>,
      json_array_null<"gensal_array",
                      gtopt::Array<gtopt::stab::Gensal>,
                      gtopt::stab::Gensal>,
      json_array_null<"sixth_array",
                      gtopt::Array<gtopt::stab::Sixth>,
                      gtopt::stab::Sixth>,
      json_array_null<"regca_array",
                      gtopt::Array<gtopt::stab::Regca>,
                      gtopt::stab::Regca>,
      json_array_null<"reeca_array",
                      gtopt::Array<gtopt::stab::Reeca>,
                      gtopt::stab::Reeca>,
      json_array_null<"reecb_array",
                      gtopt::Array<gtopt::stab::Reecb>,
                      gtopt::stab::Reecb>,
      json_array_null<"repca_array",
                      gtopt::Array<gtopt::stab::Repca>,
                      gtopt::stab::Repca>,
      json_array_null<"csvgn1_array",
                      gtopt::Array<gtopt::stab::Csvgn1>,
                      gtopt::stab::Csvgn1>,
      json_array_null<"sexs_array",
                      gtopt::Array<gtopt::stab::Sexs>,
                      gtopt::stab::Sexs>,
      json_array_null<"ieeet1_array",
                      gtopt::Array<gtopt::stab::Ieeet1>,
                      gtopt::stab::Ieeet1>,
      json_array_null<"esst1a_array",
                      gtopt::Array<gtopt::stab::Esst1a>,
                      gtopt::stab::Esst1a>,
      json_array_null<"esst4b_array",
                      gtopt::Array<gtopt::stab::Esst4b>,
                      gtopt::stab::Esst4b>,
      json_array_null<"esac7b_array",
                      gtopt::Array<gtopt::stab::Esac7b>,
                      gtopt::stab::Esac7b>,
      json_array_null<"tgov1_array",
                      gtopt::Array<gtopt::stab::Tgov1>,
                      gtopt::stab::Tgov1>,
      json_array_null<"hygov_array",
                      gtopt::Array<gtopt::stab::Hygov>,
                      gtopt::stab::Hygov>,
      json_array_null<"ggov1_array",
                      gtopt::Array<gtopt::stab::Ggov1>,
                      gtopt::stab::Ggov1>,
      json_array_null<"pidgov_array",
                      gtopt::Array<gtopt::stab::Pidgov>,
                      gtopt::stab::Pidgov>,
      json_array_null<"ieeeg1_array",
                      gtopt::Array<gtopt::stab::Ieeeg1>,
                      gtopt::stab::Ieeeg1>,
      json_array_null<"tgov5_array",
                      gtopt::Array<gtopt::stab::Tgov5>,
                      gtopt::stab::Tgov5>,
      json_array_null<"stab1_array",
                      gtopt::Array<gtopt::stab::Stab1>,
                      gtopt::stab::Stab1>,
      json_array_null<"ieeest_array",
                      gtopt::Array<gtopt::stab::Ieeest>,
                      gtopt::stab::Ieeest>,
      json_array_null<"pss1a_array",
                      gtopt::Array<gtopt::stab::Pss1a>,
                      gtopt::stab::Pss1a>,
      json_array_null<"pss2a_array",
                      gtopt::Array<gtopt::stab::Pss2a>,
                      gtopt::stab::Pss2a>,
      json_array_null<"zip_load_array",
                      gtopt::Array<gtopt::stab::ZipLoad>,
                      gtopt::stab::ZipLoad>,
      json_array_null<"exp_load_array",
                      gtopt::Array<gtopt::stab::ExpLoad>,
                      gtopt::stab::ExpLoad>,
      json_array_null<"cim5_array",
                      gtopt::Array<gtopt::stab::Cim5>,
                      gtopt::stab::Cim5>,
      json_array_null<"event_array",
                      gtopt::Array<gtopt::stab::Event>,
                      gtopt::stab::Event>,
      json_array_null<"protection_files",
                      gtopt::Array<gtopt::Name>,
                      std::string>,
      json_array_null<"frequency_meter_array",
                      gtopt::Array<gtopt::stab::FrequencyMeter>,
                      gtopt::stab::FrequencyMeter>,
      json_array_null<"frequency_relay_array",
                      gtopt::Array<gtopt::stab::FrequencyRelay>,
                      gtopt::stab::FrequencyRelay>,
      json_array_null<"voltage_relay_array",
                      gtopt::Array<gtopt::stab::VoltageRelay>,
                      gtopt::stab::VoltageRelay>,
      json_array_null<"generator_protection_array",
                      gtopt::Array<gtopt::stab::GeneratorProtection>,
                      gtopt::stab::GeneratorProtection>,
      json_array_null<"edac_array",
                      gtopt::Array<gtopt::stab::Edac>,
                      gtopt::stab::Edac>,
      json_array_null<"edag_array",
                      gtopt::Array<gtopt::stab::Edag>,
                      gtopt::stab::Edag>,
      json_array_null<"protection_override_array",
                      gtopt::Array<gtopt::stab::ProtectionOverride>,
                      gtopt::stab::ProtectionOverride>,
      json_array_null<"provenance_array",
                      gtopt::Array<gtopt::stab::Provenance>,
                      gtopt::stab::Provenance>,
      json_array_null<"unmapped_array",
                      gtopt::Array<gtopt::stab::UnmappedModel>,
                      gtopt::stab::UnmappedModel>,
      json_array_null<"network_repair_array",
                      gtopt::Array<gtopt::stab::NetworkRepair>,
                      gtopt::stab::NetworkRepair>>;

  constexpr static auto to_json_data(gtopt::stab::DynamicSystem const& v)
  {
    return std::forward_as_tuple(v.version,
                                 v.source,
                                 v.planning,
                                 v.network,
                                 v.options,
                                 v.gencls_array,
                                 v.genrou_array,
                                 v.gensal_array,
                                 v.sixth_array,
                                 v.regca_array,
                                 v.reeca_array,
                                 v.reecb_array,
                                 v.repca_array,
                                 v.csvgn1_array,
                                 v.sexs_array,
                                 v.ieeet1_array,
                                 v.esst1a_array,
                                 v.esst4b_array,
                                 v.esac7b_array,
                                 v.tgov1_array,
                                 v.hygov_array,
                                 v.ggov1_array,
                                 v.pidgov_array,
                                 v.ieeeg1_array,
                                 v.tgov5_array,
                                 v.stab1_array,
                                 v.ieeest_array,
                                 v.pss1a_array,
                                 v.pss2a_array,
                                 v.zip_load_array,
                                 v.exp_load_array,
                                 v.cim5_array,
                                 v.event_array,
                                 v.protection_files,
                                 v.frequency_meter_array,
                                 v.frequency_relay_array,
                                 v.voltage_relay_array,
                                 v.generator_protection_array,
                                 v.edac_array,
                                 v.edag_array,
                                 v.protection_override_array,
                                 v.provenance_array,
                                 v.unmapped_array,
                                 v.network_repair_array);
  }
};

}  // namespace daw::json
