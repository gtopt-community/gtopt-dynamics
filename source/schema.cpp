// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      schema.cpp
 * @brief     Registry of the input contracts, walked at compile time
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

#include <daw/json/daw_json_link.h>
#include <gtopt_stability/json/json_dynamic.hpp>
#include <gtopt_stability/json/json_network.hpp>
#include <gtopt_stability/json/json_schema.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/schema.hpp>
#include <gtopt_stability/schema_types.hpp>

namespace gtopt::stab
{

namespace
{

using daw::json::JsonParseTypes;
using detail::schema_type_name;
using detail::schema_unwrap_t;

/// Units, bounds, references and descriptions of the contract members.
/// `model` empty: any model with a member of that name; a row with the
/// model name overrides it.  Strings in `choices` are '|'-separated.
struct FieldMeta
{
  std::string_view model {};
  std::string_view field {};
  std::string_view unit {};
  std::optional<double> minimum {};
  std::optional<double> maximum {};
  std::string_view reference {};
  std::string_view choices {};
  std::string_view description {};
};

constexpr std::array schema_field_meta {
    // ---- common --------------------------------------------------------
    FieldMeta {
        .field = "uid",
        .minimum = 0.0,
        .description = "unique id of the element in its array",
    },
    FieldMeta {
        .field = "name",
        .description = "element name",
    },
    FieldMeta {
        .field = "generator",
        .reference = "generator",
        .description = "uid of the generator (machine) it belongs to",
    },
    FieldMeta {
        .field = "demand",
        .reference = "demand",
        .description = "uid of the demand it models",
    },
    FieldMeta {
        .field = "bus",
        .reference = "bus",
        .description = "uid of the bus",
    },
    FieldMeta {
        .field = "line",
        .reference = "line",
        .description = "uid of the branch",
    },
    // ---- machines ------------------------------------------------------
    FieldMeta {
        .field = "mbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "machine base (default: system base)",
    },
    FieldMeta {
        .field = "cosn",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "rated power factor (default 1): rated active power "
                       "mbase·cosn, the base of PowerFactory turbine power",
    },
    FieldMeta {
        .field = "h",
        .unit = "s",
        .minimum = 0.0,
        .description = "inertia constant on mbase (0 = infinite bus at the "
                       "terminal; PSS/E H = 0 is infinite_inertia)",
    },
    FieldMeta {
        .field = "d",
        .unit = "p.u.",
        .description = "damping on mbase",
    },
    FieldMeta {
        .field = "ra",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "armature resistance",
    },
    FieldMeta {
        .field = "xd",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "d-axis synchronous reactance Xd",
    },
    FieldMeta {
        .field = "xq",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "q-axis synchronous reactance Xq",
    },
    FieldMeta {
        .field = "xdp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "d-axis transient reactance X'd",
    },
    FieldMeta {
        .field = "xqp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "q-axis transient reactance X'q",
    },
    FieldMeta {
        .field = "xdpp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "subtransient reactance X''d = X''q",
    },
    FieldMeta {
        .field = "xl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "stator leakage reactance Xl",
    },
    FieldMeta {
        .field = "td0p",
        .unit = "s",
        .minimum = 0.0,
        .description = "d-axis transient open-circuit time constant T'do",
    },
    FieldMeta {
        .field = "td0pp",
        .unit = "s",
        .minimum = 0.0,
        .description = "d-axis subtransient open-circuit time constant T''do",
    },
    FieldMeta {
        .field = "tq0p",
        .unit = "s",
        .minimum = 0.0,
        .description = "q-axis transient open-circuit time constant T'qo",
    },
    FieldMeta {
        .field = "tq0pp",
        .unit = "s",
        .minimum = 0.0,
        .description = "q-axis subtransient open-circuit time constant T''qo",
    },
    FieldMeta {
        .field = "s10",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation factor at 1.0 p.u. flux",
    },
    FieldMeta {
        .field = "s12",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation factor at 1.2 p.u. flux",
    },
    FieldMeta {
        .field = "swing",
        .choices = "pss_e|torque|power|torque_terminal|power_terminal",
        .description = "swing-equation form (default pss_e)",
    },
    FieldMeta {
        .field = "infinite_inertia",
        .description = "GENCLS: PSS/E H = 0, an EMF of infinite inertia behind "
                       "ra + j xdp (gtopt h = 0 instead holds the terminal "
                       "voltage)",
    },
    // ---- exciters ------------------------------------------------------
    FieldMeta {
        .model = "sexs",
        .field = "ta_tb",
        .unit = "-",
        .minimum = 0.0,
        .description = "lead-lag ratio TA/TB",
    },
    FieldMeta {
        .model = "sexs",
        .field = "tb",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag time constant TB",
    },
    FieldMeta {
        .model = "sexs",
        .field = "k",
        .unit = "p.u.",
        .description = "regulator gain K",
    },
    FieldMeta {
        .model = "sexs",
        .field = "te",
        .unit = "s",
        .minimum = 0.0,
        .description = "exciter time constant TE",
    },
    FieldMeta {
        .field = "emin",
        .unit = "p.u.",
        .description = "minimum field voltage",
    },
    FieldMeta {
        .field = "emax",
        .unit = "p.u.",
        .description = "maximum field voltage",
    },
    FieldMeta {
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage transducer time constant TR",
    },
    FieldMeta {
        .field = "ka",
        .unit = "p.u.",
        .description = "regulator gain KA",
    },
    FieldMeta {
        .field = "ta",
        .unit = "s",
        .minimum = 0.0,
        .description = "regulator time constant TA",
    },
    FieldMeta {
        .field = "vrmax",
        .unit = "p.u.",
        .description = "maximum regulator output",
    },
    FieldMeta {
        .field = "vrmin",
        .unit = "p.u.",
        .description = "minimum regulator output",
    },
    FieldMeta {
        .field = "ke",
        .unit = "p.u.",
        .description = "exciter constant KE",
    },
    FieldMeta {
        .model = "ieeet1",
        .field = "te",
        .unit = "s",
        .minimum = 0.0,
        .description = "exciter time constant TE",
    },
    FieldMeta {
        .field = "kf",
        .unit = "p.u.",
        .description = "rate feedback gain KF",
    },
    FieldMeta {
        .field = "tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "rate feedback time constant TF",
    },
    FieldMeta {
        .field = "e1",
        .unit = "p.u.",
        .description = "field voltage of the first saturation point",
    },
    FieldMeta {
        .field = "se1",
        .unit = "-",
        .minimum = 0.0,
        .description = "saturation at E1",
    },
    FieldMeta {
        .field = "e2",
        .unit = "p.u.",
        .description = "field voltage of the second saturation point",
    },
    FieldMeta {
        .field = "se2",
        .unit = "-",
        .minimum = 0.0,
        .description = "saturation at E2",
    },
    // ---- governors -----------------------------------------------------
    FieldMeta {
        .model = "tgov1",
        .field = "r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "permanent droop R",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "governor time constant T1",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead time constant T2",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag (reheat) time constant T3",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "vmax",
        .unit = "p.u.",
        .description = "maximum valve position",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "vmin",
        .unit = "p.u.",
        .description = "minimum valve position",
    },
    FieldMeta {
        .model = "tgov1",
        .field = "dt",
        .unit = "p.u.",
        .description = "turbine damping Dt",
    },
    // ---- exciter: ESAC7B (IEEE 421.5 AC7B)
    FieldMeta {
        .model = "esac7b",
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage transducer time constant TR",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kpr",
        .unit = "p.u.",
        .description = "regulator proportional gain KPR",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kir",
        .unit = "p.u./s",
        .description = "regulator integral gain KIR",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kdr",
        .unit = "p.u.·s",
        .description = "regulator derivative gain KDR",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "tdr",
        .unit = "s",
        .minimum = 0.0,
        .description = "regulator derivative lag TDR",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vrmax",
        .unit = "p.u.",
        .description = "regulator output maximum VRMAX",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vrmin",
        .unit = "p.u.",
        .description = "regulator output minimum VRMIN",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kpa",
        .unit = "p.u.",
        .description = "field-current regulator proportional gain KPA",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kia",
        .unit = "p.u./s",
        .description = "field-current regulator integral gain KIA",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vamax",
        .unit = "p.u.",
        .description = "field-current regulator maximum VAMAX",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vamin",
        .unit = "p.u.",
        .description = "field-current regulator minimum VAMIN",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kp",
        .unit = "p.u.",
        .description = "potential circuit gain KP",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kl",
        .unit = "p.u.",
        .description =
            "lower limit of the exciter field input: -KL·VFE (as OpenIPSL)",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "te",
        .unit = "s",
        .minimum = 0.0,
        .description = "exciter time constant TE",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kc",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "rectifier loading factor KC",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kd",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "demagnetizing factor KD",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "ke",
        .unit = "p.u.",
        .description = "exciter constant KE",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kf1",
        .unit = "p.u.",
        .description = "EFD feedback gain KF1",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kf2",
        .unit = "p.u.",
        .description = "VFE feedback gain KF2",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "kf3",
        .unit = "p.u.",
        .description = "rate feedback gain KF3",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "tf3",
        .unit = "s",
        .minimum = 0.0,
        .description = "rate feedback time constant TF3",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vemin",
        .unit = "p.u.",
        .description = "minimum exciter voltage VEMIN",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "vfemax",
        .unit = "p.u.",
        .description = "exciter field current limit VFEMAX",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "e1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation point E1",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "se1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation SE(E1)",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "e2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation point E2",
    },
    FieldMeta {
        .model = "esac7b",
        .field = "se2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "saturation SE(E2)",
    },
    // ---- governor: PIDGOV (PSS/E PIDGOV)
    FieldMeta {
        .model = "pidgov",
        .field = "feedback_flag",
        .choices = "0|1",
        .description =
            "droop feedback: 0 electrical power, 1 gate opening (default 1)",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "rperm",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "permanent droop Rperm",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "treg",
        .unit = "s",
        .minimum = 0.0,
        .description = "speed detector time constant Treg",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "kp",
        .unit = "p.u.",
        .description = "PID proportional gain Kp",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "ki",
        .unit = "p.u./s",
        .description = "PID integral gain Ki",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "kd",
        .unit = "p.u.·s",
        .description = "PID derivative gain Kd",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "ta",
        .unit = "s",
        .minimum = 0.0,
        .description = "controller time constant Ta",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "tb",
        .unit = "s",
        .minimum = 0.0,
        .description = "gate servo time constant Tb",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "dturb",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine damping Dturb",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "g0",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "gate opening at zero power G0",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "g1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "gate opening G1",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "p1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "power at G1",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "g2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "gate opening G2",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "p2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "power at G2",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "p3",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "power at full gate",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "gmax",
        .unit = "p.u.",
        .description = "maximum gate opening Gmax",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "gmin",
        .unit = "p.u.",
        .description = "minimum gate opening Gmin",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "atw",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "water inertia factor Atw",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "tw",
        .unit = "s",
        .minimum = 0.0,
        .description = "water inertia time constant Tw",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "velmax",
        .unit = "p.u./s",
        .description = "maximum gate velocity",
    },
    FieldMeta {
        .model = "pidgov",
        .field = "velmin",
        .unit = "p.u./s",
        .description = "minimum gate velocity",
    },
    // ---- governor: IEEEG3 (PSS/E IEEEG3, IEEE 1973 hydro governor)
    FieldMeta {
        .model = "ieeeg3",
        .field = "tg",
        .unit = "s",
        .minimum = 0.0,
        .description = "gate servo time constant TG",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "pilot valve time constant TP",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "uo",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "maximum gate opening velocity Uo",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "uc",
        .unit = "p.u./s",
        .description = "maximum gate closing velocity Uc (< 0)",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "pmax",
        .unit = "p.u.",
        .description = "maximum gate opening PMAX",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "pmin",
        .unit = "p.u.",
        .description = "minimum gate opening PMIN",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "sigma",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "permanent droop σ",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "delta",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "temporary droop δ",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "dashpot (temporary droop) time constant TR",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "tw",
        .unit = "s",
        .minimum = 0.0,
        .description = "water inertia time constant TW",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "a11",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine coefficient a11 (∂q/∂h; ideal 0.5)",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "a13",
        .unit = "p.u.",
        .description = "turbine coefficient a13 (∂q/∂g; ideal 1.0)",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "a21",
        .unit = "p.u.",
        .description = "turbine coefficient a21 (∂P/∂h; ideal 1.5)",
    },
    FieldMeta {
        .model = "ieeeg3",
        .field = "a23",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine coefficient a23 (∂P/∂g; ideal 1.0)",
    },
    // ---- governor: GGOV1 (PSS/E GGOV1, GE general governor)
    // ------------------------------
    FieldMeta {
        .model = "ggov1",
        .field = "rselect",
        .choices = "1|0|-1|-2",
        .description =
            "droop feedback: 1 electrical power, 0 none (isochronous), -1 "
            "governor output FSR, -2 valve stroke (default 1)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "flag",
        .choices = "0|1",
        .description = "1: fuel flow proportional to speed (default), 0: "
                       "independent of speed",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "permanent droop R",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tpelec",
        .unit = "s",
        .minimum = 0.0,
        .description = "electrical power transducer time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "maxerr",
        .unit = "p.u.",
        .description = "speed error signal maximum",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "minerr",
        .unit = "p.u.",
        .description = "speed error signal minimum",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kpgov",
        .unit = "p.u.",
        .description = "governor proportional gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kigov",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "governor integral gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kdgov",
        .unit = "s",
        .description = "governor derivative gain (only 0 is modelled)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tdgov",
        .unit = "s",
        .minimum = 0.0,
        .description = "governor derivative time constant (default 1)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "vmax",
        .unit = "p.u.",
        .description = "maximum valve position",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "vmin",
        .unit = "p.u.",
        .description = "minimum valve position",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tact",
        .unit = "s",
        .minimum = 0.0,
        .description = "actuator time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kturb",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "wfnl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "no-load fuel flow",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tb",
        .unit = "s",
        .minimum = 0.0,
        .description = "turbine lag time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tc",
        .unit = "s",
        .minimum = 0.0,
        .description = "turbine lead time constant (default 0)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "teng",
        .unit = "s",
        .minimum = 0.0,
        .description = "diesel engine transport delay (only 0 is modelled)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tfload",
        .unit = "s",
        .minimum = 0.0,
        .description = "load limiter (exhaust temperature) time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kpload",
        .unit = "p.u.",
        .description = "load limiter proportional gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kiload",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "load limiter integral gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "ldref",
        .unit = "p.u.",
        .description = "load limiter reference (turbine base)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "dm",
        .unit = "p.u.",
        .description =
            "mechanical damping: Pm − Dm·ω (default 0; < 0 not modelled)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "ropen",
        .unit = "p.u./s",
        .description = "maximum valve opening rate",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "rclose",
        .unit = "p.u./s",
        .description = "maximum valve closing rate",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "kimw",
        .unit = "1/s",
        .description = "power controller (reset) gain (only 0 is modelled)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "aset",
        .unit = "p.u./s",
        .description = "acceleration limiter set point",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "ka",
        .unit = "p.u.",
        .description = "acceleration limiter gain",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "ta",
        .unit = "s",
        .minimum = 0.0,
        .description = "acceleration limiter (speed derivative) time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "trate",
        .unit = "MW",
        .minimum = 0.0,
        .description = "turbine rating (only 0, the machine base, is modelled)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "db",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "speed governor deadband (default 0)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tsa",
        .unit = "s",
        .minimum = 0.0,
        .description = "exhaust temperature lead time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "tsb",
        .unit = "s",
        .minimum = 0.0,
        .description = "exhaust temperature lag time constant",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "rup",
        .unit = "p.u./s",
        .description = "load limit increase rate (not modelled, as OpenIPSL)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "rdown",
        .unit = "p.u./s",
        .description = "load limit decrease rate (not modelled, as OpenIPSL)",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "delt",
        .unit = "s",
        .minimum = 0.0,
        .description = "PSS/E time step of the acceleration limiter (default "
                       "0.005): FSR is lagged by DELT",
    },
    FieldMeta {
        .model = "ggov1",
        .field = "load_limiter",
        .choices = "pss_e|nonwindup",
        .description = "load-limiter integrator: pss_e (default, winds up as "
                       "PSS/E and OpenIPSL) | nonwindup (stops at 1)",
    },
    // ---- steam governor: TGOV5 ------------------------------------------
    FieldMeta {
        .model = "tgov5",
        .field = "k",
        .unit = "p.u.",
        .description = "governor gain K (1/droop) of K (1 + T2 s)/(1 + T1 s)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag T1 of the speed lead-lag",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead T2 of the speed lead-lag",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "servo time constant T3",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "uo",
        .unit = "p.u./s",
        .description = "valve opening rate limit UO",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "uc",
        .unit = "p.u./s",
        .description = "valve closing rate limit UC (negative)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "vmax",
        .unit = "p.u.",
        .description = "valve position limit VMAX",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "vmin",
        .unit = "p.u.",
        .description = "valve position limit VMIN",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "steam-chest time constant T4 (output ms)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP fraction K1 (on ms)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k2",
        .unit = "p.u.",
        .description = "LP-shaft fraction K2 (second machine; unsupported, 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t5",
        .unit = "s",
        .minimum = 0.0,
        .description = "reheater time constant T5",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k3",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP fraction K3",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k4",
        .unit = "p.u.",
        .description = "LP-shaft fraction K4 (unsupported, 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t6",
        .unit = "s",
        .minimum = 0.0,
        .description = "time constant T6",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k5",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP fraction K5",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k6",
        .unit = "p.u.",
        .description = "LP-shaft fraction K6 (unsupported, 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "t7",
        .unit = "s",
        .minimum = 0.0,
        .description = "crossover time constant T7",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k7",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP fraction K7",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k8",
        .unit = "p.u.",
        .description = "LP-shaft fraction K8 (unsupported, 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k9",
        .unit = "p.u.",
        .description =
            "pressure-drop coefficient K9: PT = PD − ms²·(C1 − K9·PD)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k10",
        .unit = "p.u.",
        .description = "fuel feed-forward of the steam flow K10",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k11",
        .unit = "p.u.",
        .description = "fuel feed-forward of the Desired MW K11",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k12",
        .unit = "p.u.",
        .description = "pressure-error gain K12 of the coordinated correction",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k13",
        .unit = "p.u.",
        .description = "pressure set point per MW demand K13",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "k14",
        .unit = "1/s",
        .description = "load-reference integral gain K14",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "rmax",
        .unit = "p.u./s",
        .description = "load-reference rate limit RMAX",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "rmin",
        .unit = "p.u./s",
        .description = "load-reference rate limit RMIN",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "lmax",
        .unit = "p.u.",
        .description = "load-reference limit LMAX",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "lmin",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "load-reference limit LMIN (>= 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "c1",
        .unit = "p.u.",
        .description = "pressure-drop coefficient C1",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "c2",
        .unit = "p.u.",
        .description = "coordinated-correction constant C2",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "c3",
        .unit = "p.u.",
        .description = "pressure set point offset C3",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "b",
        .unit = "p.u.",
        .description = "frequency bias B of the Desired MW",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "cb",
        .unit = "s",
        .minimum = 0.0,
        .description = "drum storage time constant CB",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "ki",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "pressure-controller integral gain KI (> 0)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "ti",
        .unit = "s",
        .minimum = 0.0,
        .description = "pressure-controller lead TI",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "pressure-controller lead TR",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "tr1",
        .unit = "s",
        .minimum = 0.0,
        .description = "pressure-controller lag TR1",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "cmax",
        .unit = "p.u.",
        .description = "pressure-controller limit CMAX",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "cmin",
        .unit = "p.u.",
        .description = "pressure-controller limit CMIN",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "td",
        .unit = "s",
        .minimum = 0.0,
        .description = "fuel delay TD (Padé 2/2; 0 = no delay)",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "fuel time constant TF",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "tw",
        .unit = "s",
        .minimum = 0.0,
        .description = "fuel-flow (water-wall) time constant TW",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "tmw",
        .unit = "s",
        .minimum = 0.0,
        .description = "MW transducer time constant TMW",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "kl",
        .unit = "p.u.",
        .description = "load-reference feedback KL",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "kmw",
        .unit = "p.u.",
        .description = "MW transducer gain KMW",
    },
    FieldMeta {
        .model = "tgov5",
        .field = "dpe",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "pressure-error dead band ΔPE (±)",
    },
    // ---- steam governor: IEEEG1 -----------------------------------------
    FieldMeta {
        .model = "ieeeg1",
        .field = "ibus2",
        .description = "second machine bus (unsupported; 0)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "im2",
        .description = "second machine id (unsupported; 0)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k",
        .unit = "p.u.",
        .description = "governor gain K (1/droop)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag T1 of K (1 + T2 s)/(1 + T1 s)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead T2",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "valve servo time constant T3",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "uo",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "valve opening rate limit UO",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "uc",
        .unit = "p.u./s",
        .description = "valve closing rate limit UC (< 0)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "pmax",
        .unit = "p.u.",
        .description = "maximum valve position",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "pmin",
        .unit = "p.u.",
        .description = "minimum valve position",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "steam chest lag T4 (0: none)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP shaft share after T4",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LP shaft share after T4 (dropped)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t5",
        .unit = "s",
        .minimum = 0.0,
        .description = "reheater lag T5",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k3",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP share after T5",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k4",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LP share after T5 (dropped)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t6",
        .unit = "s",
        .minimum = 0.0,
        .description = "crossover lag T6",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k5",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP share after T6",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k6",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LP share after T6 (dropped)",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "t7",
        .unit = "s",
        .minimum = 0.0,
        .description = "double-reheat lag T7",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k7",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "HP share after T7",
    },
    FieldMeta {
        .model = "ieeeg1",
        .field = "k8",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LP share after T7 (dropped)",
    },
    // ---- hydro governor: HYGOV ----------------------------------------
    FieldMeta {
        .model = "hygov",
        .field = "r_perm",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "permanent droop R",
    },
    FieldMeta {
        .model = "hygov",
        .field = "r_temp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "temporary droop r",
    },
    FieldMeta {
        .model = "hygov",
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "governor time constant Tr (PI (1 + Tr s)/(r Tr s))",
    },
    FieldMeta {
        .model = "hygov",
        .field = "tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter time constant Tf",
    },
    FieldMeta {
        .model = "hygov",
        .field = "tg",
        .unit = "s",
        .minimum = 0.0,
        .description = "gate servo time constant Tg",
    },
    FieldMeta {
        .model = "hygov",
        .field = "velm",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "gate velocity limit VELM",
    },
    FieldMeta {
        .model = "hygov",
        .field = "gmax",
        .unit = "p.u.",
        .description = "maximum gate opening",
    },
    FieldMeta {
        .model = "hygov",
        .field = "gmin",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "minimum gate opening",
    },
    FieldMeta {
        .model = "hygov",
        .field = "tw",
        .unit = "s",
        .minimum = 0.0,
        .description = "water inertia time constant Tw",
    },
    FieldMeta {
        .model = "hygov",
        .field = "at",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine gain At",
    },
    FieldMeta {
        .model = "hygov",
        .field = "dturb",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "turbine damping Dturb (on Δω·g)",
    },
    FieldMeta {
        .model = "hygov",
        .field = "qnl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "no-load flow qNL",
    },
    // ---- PSS/E IEEEST ---------------------------------------------------
    FieldMeta {
        .model = "ieeest",
        .field = "ics",
        .description =
            "input signal: 1 speed, 2 bus frequency deviation, 3 electrical "
            "power, 4 accelerating power, 5 terminal voltage (default 1)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "ib",
        .description =
            "remote bus of the input (0 / absent: own bus; only 0 supported)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a1",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter denominator 1 + A1 s + A2 s²: A1",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a2",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter: A2",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a3",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter denominator 1 + A3 s + A4 s²: A3",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a4",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter: A4",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a5",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter numerator 1 + A5 s + A6 s²: A5",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "a6",
        .unit = "s",
        .minimum = 0.0,
        .description = "filter: A6",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead T1 of (1 + T1 s)/(1 + T2 s)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag T2",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead T3 of (1 + T3 s)/(1 + T4 s)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag T4",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t5",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout numerator T5 of KS T5 s/(1 + T6 s)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "t6",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout lag T6 (> 0)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "ks",
        .unit = "p.u.",
        .description = "stabiliser gain KS",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "lsmax",
        .unit = "p.u.",
        .description = "output upper limit",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "lsmin",
        .unit = "p.u.",
        .description = "output lower limit",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "vcu",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "output cut-off: 0 when VCT > VCU (0: not used)",
    },
    FieldMeta {
        .model = "ieeest",
        .field = "vcl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "output cut-off: 0 when VCT < VCL (0: not used)",
    },
    // ---- exciter: ESST4B (IEEE 421.5 ST4B)
    // -----------------------------------
    FieldMeta {
        .model = "esst4b",
        .field = "tr",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage transducer time constant TR",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kpr",
        .unit = "p.u.",
        .description = "voltage regulator proportional gain KPR",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kir",
        .unit = "p.u./s",
        .description = "voltage regulator integral gain KIR",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "vrmax",
        .unit = "p.u.",
        .description = "voltage regulator upper limit VRMAX",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "vrmin",
        .unit = "p.u.",
        .description = "voltage regulator lower limit VRMIN",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "ta",
        .unit = "s",
        .minimum = 0.0,
        .description = "thyristor bridge firing time constant TA",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kpm",
        .unit = "p.u.",
        .description = "inner field-voltage loop proportional gain KPM",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kim",
        .unit = "p.u./s",
        .description = "inner field-voltage loop integral gain KIM",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "vmmax",
        .unit = "p.u.",
        .description = "inner loop upper limit VMMAX",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "vmmin",
        .unit = "p.u.",
        .description = "inner loop lower limit VMMIN",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kg",
        .unit = "p.u.",
        .description = "inner loop feedback gain KG on Efd (default 0)",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kp",
        .unit = "p.u.",
        .description = "potential circuit gain KP",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "ki",
        .unit = "p.u.",
        .description = "compound circuit (current) gain KI (default 0)",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "vbmax",
        .unit = "p.u.",
        .description = "maximum available exciter voltage VBMAX (default 99)",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "kc",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "rectifier loading factor KC (IN = KC·IFD/VE)",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "xl",
        .unit = "p.u.",
        .description = "reactance of the potential source XL (default 0)",
    },
    FieldMeta {
        .model = "esst4b",
        .field = "thetap",
        .unit = "deg",
        .description = "potential circuit phase angle THETAP (default 0)",
    },
    // ---- PSS2A / PSS2B (IEEE 421.5 dual-input stabilizer)
    // --------------------
    FieldMeta {
        .model = "pss2a",
        .field = "ics1",
        .description =
            "input 1 signal: 1 speed, 2 bus frequency deviation, 3 electrical "
            "power, 4 accelerating power, 5 terminal voltage (default 1)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ib1",
        .description =
            "remote bus of input 1 (0 / absent: own bus; only 0 supported)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ics2",
        .description = "input 2 signal, codes as ics1 (default 3)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ib2",
        .description =
            "remote bus of input 2 (0 / absent: own bus; only 0 supported)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "m",
        .minimum = 0.0,
        .description =
            "ramp-tracking filter denominator order M (default 5; M·N <= 8)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "n",
        .minimum = 0.0,
        .description = "ramp-tracking filter order N (default 1; N <= 4)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "tw1",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 1 first washout TW1 (0: bypassed)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "tw2",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 1 second washout TW2 (0: bypassed)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t6",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 1 lag T6 (0: bypassed)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "tw3",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 2 first washout TW3 (0: bypassed)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "tw4",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 2 second washout TW4 (0: bypassed)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t7",
        .unit = "s",
        .minimum = 0.0,
        .description = "input 2 lag T7 of KS2/(1+sT7) (0: the gain KS2 alone)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ks2",
        .unit = "p.u.",
        .description = "input 2 gain KS2",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ks3",
        .unit = "p.u.",
        .description = "input 2 gain KS3 into the ramp-tracking filter",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t8",
        .unit = "s",
        .minimum = 0.0,
        .description = "ramp-tracking filter lead T8",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t9",
        .unit = "s",
        .minimum = 0.0,
        .description = "ramp-tracking filter lag T9 (> 0 when M·N > 0)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "ks1",
        .unit = "p.u.",
        .description = "stabilizer gain KS1",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "first lead T1",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "first lag T2",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "second lead T3",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "second lag T4",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vstmax",
        .unit = "p.u.",
        .description = "output upper limit VSTMAX",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vstmin",
        .unit = "p.u.",
        .description = "output lower limit VSTMIN",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t10",
        .unit = "s",
        .minimum = 0.0,
        .description = "PSS2B third lead T10 (default 0: none)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "t11",
        .unit = "s",
        .minimum = 0.0,
        .description = "PSS2B third lag T11 (default 0: none)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vsi1max",
        .unit = "p.u.",
        .description = "PSS2B input 1 upper limit VSI1MAX (default: none)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vsi1min",
        .unit = "p.u.",
        .description = "PSS2B input 1 lower limit VSI1MIN (default: none)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vsi2max",
        .unit = "p.u.",
        .description = "PSS2B input 2 upper limit VSI2MAX (default: none)",
    },
    FieldMeta {
        .model = "pss2a",
        .field = "vsi2min",
        .unit = "p.u.",
        .description = "PSS2B input 2 lower limit VSI2MIN (default: none)",
    },
    // ---- power system stabiliser ---------------------------------------
    FieldMeta {
        .model = "stab1",
        .field = "k",
        .unit = "p.u.",
        .description = "washout gain K of K·s/(1+sT)",
    },
    FieldMeta {
        .model = "stab1",
        .field = "t",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout time constant T",
    },
    FieldMeta {
        .model = "stab1",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "first lead time constant T1",
    },
    FieldMeta {
        .model = "stab1",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "second lead time constant T2",
    },
    FieldMeta {
        .model = "stab1",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "first lag time constant T3",
    },
    FieldMeta {
        .model = "stab1",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "second lag time constant T4",
    },
    FieldMeta {
        .model = "stab1",
        .field = "hlim",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "output limit",
    },
    // ---- playback source -----------------------------------------------
    FieldMeta {
        .model = "playback",
        .field = "generator",
        .reference = "generator",
        .description = "boundary generator: its bus becomes an ideal source "
                       "driven by the recording",
    },
    FieldMeta {
        .model = "playback",
        .field = "file",
        .description = "CSV / Parquet series (Arrow), relative to the "
                       "side-car; read into the inline arrays at load",
    },
    FieldMeta {
        .model = "playback",
        .field = "time_column",
        .description = "time column of the file (default t)",
    },
    FieldMeta {
        .model = "playback",
        .field = "vm_column",
        .description = "voltage magnitude column of the file (default vm)",
    },
    FieldMeta {
        .model = "playback",
        .field = "va_column",
        .description = "voltage angle column of the file (default va)",
    },
    FieldMeta {
        .model = "playback",
        .field = "f_column",
        .description = "frequency column of the file (default f)",
    },
    FieldMeta {
        .model = "playback",
        .field = "time",
        .unit = "s",
        .description = "recording time of the samples, strictly increasing",
    },
    FieldMeta {
        .model = "playback",
        .field = "vm",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "recorded voltage magnitude (divided by v_base)",
    },
    FieldMeta {
        .model = "playback",
        .field = "va",
        .description = "recorded voltage angle (angle_unit); relative "
                       "changes are played",
    },
    FieldMeta {
        .model = "playback",
        .field = "f",
        .unit = "Hz",
        .description = "recorded frequency, integrated to the angle when no "
                       "va",
    },
    FieldMeta {
        .model = "playback",
        .field = "angle_unit",
        .choices = "deg|rad",
        .description = "unit of va (default deg)",
    },
    FieldMeta {
        .model = "playback",
        .field = "v_base",
        .minimum = 0.0,
        .description = "vm is divided by it (e.g. kV base), default 1",
    },
    FieldMeta {
        .model = "playback",
        .field = "f_nominal",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "nominal frequency of f (default: the system's)",
    },
    FieldMeta {
        .model = "playback",
        .field = "magnitude",
        .choices = "relative|offset",
        .description = "relative: |V_lf|·vm/vm(t0) (default); offset: "
                       "|V_lf| + vm − vm(t0)",
    },
    FieldMeta {
        .model = "playback",
        .field = "t_offset",
        .unit = "s",
        .description = "recording time at simulation time 0",
    },
    FieldMeta {
        .model = "playback",
        .field = "max_step",
        .unit = "s",
        .minimum = 0.0,
        .description = "largest integrator step while playing (0: none)",
    },
    // ---- shunt FACTS: CSVGN1 ------------------------------------------
    FieldMeta {
        .model = "csvgn1",
        .field = "k",
        .unit = "p.u.",
        .description = "regulator gain K (reactor p.u. per p.u. voltage)",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "t1",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead time constant T1",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "t2",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead time constant T2",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "t3",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag time constant T3",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "t4",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag time constant T4",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "t5",
        .unit = "s",
        .minimum = 0.0,
        .description = "thyristor delay T5 (> 0)",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "rmin",
        .unit = "Mvar",
        .minimum = 0.0,
        .description = "minimum reactor output RMIN",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "vmax",
        .unit = "p.u.",
        .description = "regulator output upper limit VMAX",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "vmin",
        .unit = "p.u.",
        .description = "regulator output lower limit VMIN",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "cbase",
        .unit = "Mvar",
        .minimum = 0.0,
        .description = "capacitor bank CBASE",
    },
    FieldMeta {
        .model = "csvgn1",
        .field = "mbase",
        .unit = "Mvar",
        .minimum = 0.0,
        .description = "reactor rating (default: system base)",
    },
    // ---- LCC-HVDC (models/lcc_hvdc_dae.hpp) ---------------------
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "generator_r",
        .reference = "generator",
        .description = "load-flow generator of the rectifier (P < 0)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "generator_i",
        .reference = "generator",
        .description = "load-flow generator of the inverter (P > 0)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "sbase",
        .unit = "MW",
        .minimum = 0.0,
        .description = "DC power base, the link rating (default: system base)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "r_dc",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "DC loop resistance (unset: from the load-flow losses)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "l_dc",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "DC loop inductance L/Z_base incl. smoothing reactors (> 0)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "vd0_r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description =
            "rectifier no-load DC voltage at 1 p.u. AC, operating tap (1.35)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "vd0_i",
        .unit = "p.u.",
        .minimum = 0.0,
        .description =
            "inverter no-load DC voltage at 1 p.u. AC, operating tap (1.35)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "dx_r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "rectifier commutation drop (3/pi) Xc (0.1)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "dx_i",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "inverter commutation drop (3/pi) Xc (0.1)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "alpha_min",
        .unit = "deg",
        .minimum = 0.0,
        .description = "minimum firing angle (5)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "alpha_max",
        .unit = "deg",
        .minimum = 0.0,
        .description = "maximum firing angle (150)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "gamma_min",
        .unit = "deg",
        .minimum = 0.0,
        .description = "inverter extinction angle in normal operation (17)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "gamma_max",
        .unit = "deg",
        .minimum = 0.0,
        .description =
            "largest extinction angle of inverter current control (80)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "kp_r",
        .unit = "1/p.u.",
        .description = "rectifier current controller gain on cos(alpha)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "ki_r",
        .unit = "1/(p.u. s)",
        .description = "rectifier current controller integral gain",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "kp_i",
        .unit = "1/p.u.",
        .description = "inverter current controller gain on cos(gamma)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "ki_i",
        .unit = "1/(p.u. s)",
        .description = "inverter current controller integral gain",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "margin",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "inverter current margin below the order (0.1)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "t_idm",
        .unit = "s",
        .minimum = 0.0,
        .description = "DC current measurement lag (0)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "t_vdm",
        .unit = "s",
        .minimum = 0.0,
        .description = "DC voltage measurement lag (power order and VDCOL) (0)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "mode",
        .choices = "power|current",
        .description =
            R"(rectifier order: "power" (default, I = P/Vd) | "current")",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "vdcol_v_low",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "VDCOL: DC voltage of the lowest current (0.4)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "vdcol_v_high",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "VDCOL: DC voltage of the full current (0.9)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "vdcol_i_low",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "VDCOL: lowest current order (0.3)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "i_max",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "current order limit (1.1)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "u_cf",
        .unit = "p.u.",
        .minimum = 0.0,
        .description =
            "inverter AC voltage that starts a commutation failure (0: off)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "t_cf",
        .unit = "s",
        .minimum = 0.0,
        .description = "minimum duration of a commutation failure (0.1)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "b_filter_r",
        .unit = "p.u.",
        .description =
            "rectifier filter bank at 1 p.u. AC (unset: from the load-flow Q)",
    },
    FieldMeta {
        .model = "lcc_hvdc",
        .field = "b_filter_i",
        .unit = "p.u.",
        .description =
            "inverter filter bank at 1 p.u. AC (unset: from the load-flow Q)",
    },
    // ---- VSC-HVDC (models/hvdc_dae.hpp) ---------------------------------
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "generator_a",
        .reference = "generator",
        .description = "load-flow generator of end a",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "generator_b",
        .reference = "generator",
        .description = "load-flow generator of end b",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "p_end",
        .choices = "a|b",
        .description = R"(end controlling P: "a" (default) | "b")",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "sbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "converter rating (default: system base)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "r_dc",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "total series resistance (unset: load flow)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "l_dc",
        .unit = "s",
        .minimum = 0.0,
        .description = "total series inductance L/Z_base (default 0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "c_dc_a",
        .unit = "s",
        .minimum = 0.0,
        .description = "capacitance at end a, C·Z_base",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "c_dc_b",
        .unit = "s",
        .minimum = 0.0,
        .description = "capacitance at end b, C·Z_base",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "dc_imbalance_max",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "limit of the capacitor currents",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "vdc_ref",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "DC voltage reference (default 1)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "in",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "current rating",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ipmax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "P-end active-current limit (default in)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "priority",
        .choices = "d|q|rte",
        .description = R"(current limit priority: "d" (default) | "q" | "rte")",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_id",
        .unit = "s",
        .minimum = 0.0,
        .description = "inner active-current loop (default 0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_iq",
        .unit = "s",
        .minimum = 0.0,
        .description = "inner reactive-current loop (default 0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "kp_pll",
        .description = "PLL proportional gain (0: ideal alignment)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ki_pll",
        .unit = "1/s",
        .description = "PLL integral gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "kp_p",
        .unit = "p.u. current / p.u. power",
        .description = "P controller proportional gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ki_p",
        .unit = "1/s",
        .description = "P controller integral gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_mp",
        .unit = "s",
        .minimum = 0.0,
        .description = "P measurement lag (default 0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "dpref_max",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "P reference rate limit (unset: none)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_slew",
        .unit = "s",
        .minimum = 0.0,
        .description = "time constant of the rate limiters (1e-3)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "pmax",
        .unit = "p.u.",
        .description = "P order upper limit (default in)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "pmin",
        .unit = "p.u.",
        .description = "P order lower limit (default −in)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "kp_dc",
        .unit = "p.u. current / p.u. V",
        .description = "DC voltage controller proportional gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ki_dc",
        .unit = "1/s",
        .description = "DC voltage controller integral gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "r_comp",
        .unit = "p.u.",
        .description = "DC line-drop compensation resistance",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "comp_max",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "|compensation| limit (default 0.15)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "vdcref_max",
        .unit = "p.u.",
        .description = "DC voltage reference upper limit",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "vdcref_min",
        .unit = "p.u.",
        .description = "DC voltage reference lower limit",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "kp_dp",
        .unit = "p.u. current / p.u. V",
        .description = "DeltaP (DC voltage band limiter at the P end) "
                       "proportional gain (default 0: off)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ki_dp",
        .unit = "1/s",
        .description = "DeltaP integral gain (default 0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "udc_max",
        .unit = "p.u.",
        .description = "band upper edge (default 1.05)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "udc_min",
        .unit = "p.u.",
        .description = "band lower edge (default 0.95)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ip_deadband",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "\"rte\": activation margin (0.01)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "mode_a",
        .choices = "q|v",
        .description = R"("q" (default) | "v")",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "mode_b",
        .choices = "q|v",
        .description = R"("q" (default) | "v")",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "kp_ac",
        .unit = "p.u. Q / p.u. V",
        .description = "AC voltage controller proportional gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "ki_ac",
        .unit = "1/s",
        .description = "AC voltage controller integral gain",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "lambda",
        .unit = "p.u. V / p.u. Q",
        .description = "voltage droop on Q (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_mu",
        .unit = "s",
        .minimum = 0.0,
        .description = "AC voltage measurement lag (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_mq",
        .unit = "s",
        .minimum = 0.0,
        .description = "Q measurement lag (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t_q",
        .unit = "s",
        .minimum = 0.0,
        .description = "Q order to reactive current lag (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "duref_max",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "AC voltage reference rate limit",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "dqref_max",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "Q reference rate limit",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "qmax",
        .unit = "p.u.",
        .description = "Q order upper limit (default in)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "qmin",
        .unit = "p.u.",
        .description = "Q order lower limit (default −in)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "u_qmax",
        .unit = "p.u.",
        .description = "AC voltage above which (plus du_q) the Q order is <= 0 "
                       "(unset: none)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "u_qmin",
        .unit = "p.u.",
        .description =
            "AC voltage below which the Q order is >= 0 (unset: none)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "du_q",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "width of those ramps (default 1e-3)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "k_iqmod",
        .unit = "p.u. / p.u. V",
        .description = "fault reactive current gain (0: off)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "u_iqmod_low",
        .unit = "p.u.",
        .description =
            "AC voltage below which the fault reactive current is > 0 (0.8)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "u_iqmod_high",
        .unit = "p.u.",
        .description =
            "AC voltage above which the fault reactive current is < 0 (1.2)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "k_f",
        .unit = "p.u./p.u.",
        .description = "P droop on the P-end frequency (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "f_db",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "frequency droop deadband (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "tf_meter",
        .unit = "s",
        .minimum = 0.0,
        .description = "bus frequency meter washout (0.02)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "k_pod",
        .unit = "p.u. P / p.u. f",
        .description = "POD gain on f_a − f_b (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "tw_pod",
        .unit = "s",
        .minimum = 0.0,
        .description = "POD washout (default 5)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t1_pod",
        .unit = "s",
        .minimum = 0.0,
        .description = "POD lead (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "t2_pod",
        .unit = "s",
        .minimum = 0.0,
        .description = "POD lag (0)",
    },
    FieldMeta {
        .model = "vsc_hvdc",
        .field = "pod_max",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "POD output limit (default 0.1)",
    },
    // ---- converters ----------------------------------------------------
    FieldMeta {
        .model = "regca",
        .field = "lvplsw",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "low-voltage power logic on (1, default) or off (0)",
    },
    FieldMeta {
        .model = "regca",
        .field = "tg",
        .unit = "s",
        .minimum = 0.0,
        .description = "converter current lag Tg",
    },
    FieldMeta {
        .model = "regca",
        .field = "rrpwr",
        .unit = "p.u./s",
        .minimum = 0.0,
        .description = "active current recovery rate limit (up)",
    },
    FieldMeta {
        .model = "regca",
        .field = "brkpt",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LVPL breakpoint voltage",
    },
    FieldMeta {
        .model = "regca",
        .field = "zerox",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LVPL zero-crossing voltage",
    },
    FieldMeta {
        .model = "regca",
        .field = "lvpl1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "LVPL active current limit at the breakpoint",
    },
    FieldMeta {
        .model = "regca",
        .field = "volim",
        .unit = "p.u.",
        .minimum = 0.0,
        .description =
            "voltage of the high-voltage reactive current management",
    },
    FieldMeta {
        .model = "regca",
        .field = "lvpnt1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "full active current above this voltage",
    },
    FieldMeta {
        .model = "regca",
        .field = "lvpnt0",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "no active current below this voltage",
    },
    FieldMeta {
        .model = "regca",
        .field = "iolim",
        .unit = "p.u.",
        .description =
            "lower limit of the reactive current output (HV management)",
    },
    FieldMeta {
        .model = "regca",
        .field = "tfltr",
        .unit = "s",
        .minimum = 0.0,
        .description = "terminal voltage filter of the LVPL",
    },
    FieldMeta {
        .model = "regca",
        .field = "khv",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "high-voltage reactive current gain",
    },
    FieldMeta {
        .model = "regca",
        .field = "iqrmax",
        .unit = "p.u./s",
        .description = "reactive current rate limit, up (if Qgen0 > 0)",
    },
    FieldMeta {
        .model = "regca",
        .field = "iqrmin",
        .unit = "p.u./s",
        .description = "reactive current rate limit, down (if Qgen0 < 0)",
    },
    FieldMeta {
        .model = "regca",
        .field = "accel",
        .unit = "-",
        .description = "PSS/E network-solution acceleration factor (not used)",
    },
    FieldMeta {
        .model = "regca",
        .field = "rate_convention",
        .unit = "-",
        .choices = "wecc|andes",
        .description = "what rrpwr / iqrmax / iqrmin limit: wecc = dI/dt "
                       "(default, WECC spec), andes = Tg*dI/dt (ANDES)",
    },
    // ---- grid-forming converters --------------------------------------
    FieldMeta {
        .model = "regfma1",
        .field = "qvflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): Qref = 0 (pure Q-V droop); 0: Qref = initial Q",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "vflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): PI on the filtered |V|; 0: E = Vcmd (limited)",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "re",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling resistance (machine base)",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "xl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling reactance (machine base)",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "mp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "P-f droop (frequency deviation per p.u. P)",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "mq",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "Q-V droop (voltage per p.u. Q)",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "tpf",
        .unit = "s",
        .minimum = 0.0,
        .description = "active power filter",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "tqf",
        .unit = "s",
        .minimum = 0.0,
        .description = "reactive power filter",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "tvf",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage filter",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "emax",
        .unit = "p.u.",
        .description = "internal voltage upper limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "emin",
        .unit = "p.u.",
        .description = "internal voltage lower limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kpv",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage PI proportional gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kiv",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "voltage PI integral gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "pmax",
        .unit = "p.u.",
        .description = "P overload limiter upper limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "pmin",
        .unit = "p.u.",
        .description = "P overload limiter lower limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kppmax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "P limiter proportional gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kipmax",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "P limiter integral gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "qmax",
        .unit = "p.u.",
        .description = "Q overload limiter upper limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "qmin",
        .unit = "p.u.",
        .description = "Q overload limiter lower limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kpqmax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "Q limiter proportional gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "kiqmax",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "Q limiter integral gain",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "imax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "fault current limit",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "current_limiter",
        .unit = "-",
        .choices = "clamp|virtual_resistor|none",
        .description = "clamp (default, PSS/E REGFMA1), virtual_resistor (Du "
                       "2024) or none",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description = "settling time of the non-windup integrators at a limit "
                       "(default 1e-5)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "omegaflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "droop frequency input: 0 (default) VSM speed, 1 PLL",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "vdrpflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "Q-V droop input: 0 (default) Q, 1 reactive current",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "qvflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1 (default): Qref = 0; 0: Qref = initial Q",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "pqflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1 (default) P priority, 0 Q priority",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "fflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "P-f droop on (1, default) or off (0)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "esflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "energy storage (1, default): may absorb P; 0: not",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "re",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling resistance (machine base)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "xl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling reactance (machine base)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "mq",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "Q-V droop",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "kpv",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage PI proportional gain",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "kiv",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "voltage PI integral gain",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "mp",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "P-f droop",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "dwmax",
        .unit = "p.u.",
        .description = "VSM speed deviation upper limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "dwmin",
        .unit = "p.u.",
        .description = "VSM speed deviation lower limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "kppll",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "PLL proportional gain",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "kipll",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "PLL integral gain",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "dwpllmax",
        .unit = "p.u.",
        .description = "PLL frequency upper limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "dwpllmin",
        .unit = "p.u.",
        .description = "PLL frequency lower limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "droop input filter (0: none)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "h",
        .unit = "s",
        .minimum = 0.0,
        .description = "virtual inertia constant",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "d1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "damping on the speed relative to the PLL",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "d2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "transient (washout) damping",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "wd",
        .unit = "rad/s",
        .minimum = 0.0,
        .description = "washout corner frequency",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "imaxss",
        .unit = "p.u.",
        .description = "steady-state current limit (<= 0: 1/xl)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "kf",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "priority current factor (0: 1)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "ki",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "active current limiting integral gain",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "imaxf",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "transient (fault) current limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "tpf",
        .unit = "s",
        .minimum = 0.0,
        .description = "active power filter",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "tqf",
        .unit = "s",
        .minimum = 0.0,
        .description = "reactive power filter",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "tvf",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage filter",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "tif",
        .unit = "s",
        .minimum = 0.0,
        .description = "current filter",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "ke",
        .unit = "-",
        .minimum = 0.0,
        .description = "scale of the absorption current limit",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "vpllfrz",
        .unit = "p.u.",
        .description = "PLL freeze voltage (<= 0: off)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description = "settling time of the non-windup integrators at a limit "
                       "(default 1e-5)",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "re",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling resistance (machine base)",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "xl",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "coupling reactance (machine base)",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "eta",
        .unit = "rad/s",
        .minimum = 0.0,
        .description = "synchronisation gain",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "alpha",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage regulation gain",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "kappa",
        .unit = "rad",
        .description = "network impedance angle (default pi/2)",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "imax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "current limit",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "current_limiter",
        .unit = "-",
        .choices = "clamp|virtual_resistor|none",
        .description = "clamp (default), virtual_resistor or none",
    },
    FieldMeta {
        .model = "regfma1",
        .field = "mbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "converter rating (default: system base)",
    },
    FieldMeta {
        .model = "regfmb1",
        .field = "mbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "converter rating (default: system base)",
    },
    FieldMeta {
        .model = "dvoc",
        .field = "mbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "converter rating (default: system base)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "pfflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1: constant power factor (Pe_f*tan(pfaref)); 0 (default): Qext",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1: reactive power PI (Kqp, Kqi) feeds the voltage PI; "
                       "0 (default): Vref1 + Q reference",
    },
    FieldMeta {
        .model = "reeca",
        .field = "qflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1: voltage PI (Kvp, Kvi) gives Iq; 0 (default): "
                       "constant Q, lag Tiq of Q/Vt_filt",
    },
    FieldMeta {
        .model = "reeca",
        .field = "pflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1: Pref times the drive-train speed (not supported); 0 (default)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "pqflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "current limit priority: 1 P, 0 (default) Q",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vdip",
        .unit = "p.u.",
        .description = "voltage dip below this terminal voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vup",
        .unit = "p.u.",
        .description = "voltage dip above this terminal voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "trv",
        .unit = "s",
        .minimum = 0.0,
        .description = "terminal voltage filter Trv",
    },
    FieldMeta {
        .model = "reeca",
        .field = "dbd1",
        .unit = "p.u.",
        .maximum = 0.0,
        .description = "voltage-error dead band, lower edge",
    },
    FieldMeta {
        .model = "reeca",
        .field = "dbd2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage-error dead band, upper edge",
    },
    FieldMeta {
        .model = "reeca",
        .field = "kqv",
        .unit = "p.u./p.u.",
        .minimum = 0.0,
        .description = "reactive current injection gain in a dip",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iqh1",
        .unit = "p.u.",
        .description = "upper limit of the dip injection Iqinj",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iql1",
        .unit = "p.u.",
        .description = "lower limit of the dip injection Iqinj",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vref0",
        .unit = "p.u.",
        .minimum = 0.0,
        .description =
            "reference of the dip injection (0: the initial filtered voltage)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iqfrz",
        .unit = "p.u.",
        .description = "Iqinj held after the dip for Thld (not modelled)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "thld",
        .unit = "s",
        .description = "hold time of Iqinj after the dip (not modelled, "
                       "treated as 0; options.reec_thld)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "thld2",
        .unit = "s",
        .minimum = 0.0,
        .description = "hold time of the current limits after the dip (not "
                       "modelled, treated as 0; options.reec_thld)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "electrical power filter Tp",
    },
    FieldMeta {
        .model = "reeca",
        .field = "qmax",
        .unit = "p.u.",
        .description = "upper limit of the reactive power reference",
    },
    FieldMeta {
        .model = "reeca",
        .field = "qmin",
        .unit = "p.u.",
        .description = "lower limit of the reactive power reference",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vmax",
        .unit = "p.u.",
        .description = "upper limit of the voltage reference (and of the Q PI)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vmin",
        .unit = "p.u.",
        .description = "lower limit of the voltage reference (and of the Q PI)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "kqp",
        .unit = "p.u./p.u.",
        .description = "reactive power PI proportional gain",
    },
    FieldMeta {
        .model = "reeca",
        .field = "kqi",
        .unit = "1/s",
        .description = "reactive power PI integral gain",
    },
    FieldMeta {
        .model = "reeca",
        .field = "kvp",
        .unit = "p.u./p.u.",
        .description = "voltage PI proportional gain",
    },
    FieldMeta {
        .model = "reeca",
        .field = "kvi",
        .unit = "1/s",
        .description = "voltage PI integral gain",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vref1",
        .unit = "p.u.",
        .description =
            "voltage reference bias added to the Q reference (vflag 0)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "tiq",
        .unit = "s",
        .minimum = 0.0,
        .description = "reactive current lag Tiq (qflag 0)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "dpmax",
        .unit = "p.u./s",
        .description = "Pref up ramp rate limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "dpmin",
        .unit = "p.u./s",
        .description = "Pref down ramp rate limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "pmax",
        .unit = "p.u.",
        .description = "upper limit of Pord",
    },
    FieldMeta {
        .model = "reeca",
        .field = "pmin",
        .unit = "p.u.",
        .description = "lower limit of Pord",
    },
    FieldMeta {
        .model = "reeca",
        .field = "imax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "converter current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "tpord",
        .unit = "s",
        .minimum = 0.0,
        .description = "Pord lag Tpord",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vq1",
        .unit = "p.u.",
        .description = "VDL1 point 1: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iq1",
        .unit = "p.u.",
        .description = "VDL1 point 1: reactive current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vq2",
        .unit = "p.u.",
        .description = "VDL1 point 2: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iq2",
        .unit = "p.u.",
        .description = "VDL1 point 2: reactive current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vq3",
        .unit = "p.u.",
        .description = "VDL1 point 3: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iq3",
        .unit = "p.u.",
        .description = "VDL1 point 3: reactive current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vq4",
        .unit = "p.u.",
        .description = "VDL1 point 4: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "iq4",
        .unit = "p.u.",
        .description = "VDL1 point 4: reactive current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vp1",
        .unit = "p.u.",
        .description = "VDL2 point 1: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "ip1",
        .unit = "p.u.",
        .description = "VDL2 point 1: active current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vp2",
        .unit = "p.u.",
        .description = "VDL2 point 2: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "ip2",
        .unit = "p.u.",
        .description = "VDL2 point 2: active current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vp3",
        .unit = "p.u.",
        .description = "VDL2 point 3: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "ip3",
        .unit = "p.u.",
        .description = "VDL2 point 3: active current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "vp4",
        .unit = "p.u.",
        .description = "VDL2 point 4: filtered voltage",
    },
    FieldMeta {
        .model = "reeca",
        .field = "ip4",
        .unit = "p.u.",
        .description = "VDL2 point 4: active current limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "tpfilt",
        .unit = "s",
        .minimum = 0.0,
        .description = "time constant of the Pref rate limiter (default 0.02, "
                       "as ANDES; the ideal PSS/E rate limiter as tpfilt -> 0)",
    },
    FieldMeta {
        .model = "reeca",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description = "limit tracking of the Q and V PIs (default 3e-5; 0: "
                       "event-only hold): the PI output slides along a limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "exit_hyst",
        .unit = "-",
        .minimum = 0.0,
        .description = "exit hysteresis of the PI limit tracking (default "
                       "0): the hold ends (1 + h)*ki*|in|*t_track inside "
                       "the limit",
    },
    FieldMeta {
        .model = "reeca",
        .field = "rate_convention",
        .unit = "-",
        .choices = "wecc|andes",
        .description = "what dpmax / dpmin limit: wecc = dPref/dt (default, "
                       "WECC spec, PSS/E), andes = tpfilt*dPref/dt (ANDES)",
    },
    FieldMeta {
        .model = "regcb",
        .field = "frame",
        .unit = "-",
        .choices = "terminal|pll",
        .description = "reference frame of Ed/Eq: terminal (default, the "
                       "terminal voltage angle) or pll (a PLL with kppll, "
                       "kipll, wmax, wmin, vdip, as Dynawo REGCb)",
    },
    FieldMeta {
        .model = "regcb",
        .field = "rateflg",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): rrpwr limits the active power; 0: the active current",
    },
    FieldMeta {
        .model = "regcb",
        .field = "dqflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "current limit priority: 0 (default) Q, 1 P",
    },
    FieldMeta {
        .model = "regcb",
        .field = "xe",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "source reactance (VSC filter), typically 0.1-0.2",
    },
    FieldMeta {
        .model = "regcb",
        .field = "te",
        .unit = "s",
        .minimum = 0.0,
        .description = "source voltage lag (firing delay emulation)",
    },
    FieldMeta {
        .model = "regcb",
        .field = "imax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "converter current rating",
    },
    FieldMeta {
        .model = "regcc",
        .field = "rateflg",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): rrpwr limits the active power; 0: the active current",
    },
    FieldMeta {
        .model = "regcc",
        .field = "dqflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "current limit priority: 0 (default) Q, 1 P",
    },
    FieldMeta {
        .model = "regcc",
        .field = "kip",
        .unit = "p.u./p.u.",
        .minimum = 0.0,
        .description = "inner current loop proportional gain",
    },
    FieldMeta {
        .model = "regcc",
        .field = "kii",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "inner current loop integral gain",
    },
    FieldMeta {
        .model = "regcc",
        .field = "kppll",
        .unit = "rad/s/p.u.",
        .minimum = 0.0,
        .description = "PLL proportional gain (Dynawo KpPLL x omega_nom)",
    },
    FieldMeta {
        .model = "regcc",
        .field = "kipll",
        .unit = "rad/s2/p.u.",
        .minimum = 0.0,
        .description = "PLL integral gain (Dynawo KiPLL x omega_nom)",
    },
    FieldMeta {
        .model = "regcc",
        .field = "vdip",
        .unit = "p.u.",
        .description = "the PLL is frozen while Vt_filt < vdip",
    },
    FieldMeta {
        .model = "regcc",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "tracking constant of the command rate limiters (default 1e-3)",
    },
    FieldMeta {
        .model = "reecc",
        .field = "t",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "discharge time at 1 p.u. power: capacity [MWh]/mbase [MVA] x 3600",
    },
    FieldMeta {
        .model = "reecc",
        .field = "socini",
        .unit = "p.u.",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "initial state of charge",
    },
    FieldMeta {
        .model = "reecc",
        .field = "socmax",
        .unit = "p.u.",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "no charging (Ipmin = 0) at or above it",
    },
    FieldMeta {
        .model = "reecc",
        .field = "socmin",
        .unit = "p.u.",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "no discharging (Ipmax = 0) at or below it",
    },
    FieldMeta {
        .model = "reecd",
        .field = "vcmpflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): Vcmp = |Vt - (rc + j xc) It|; 0: Vt + kc Qgen",
    },
    FieldMeta {
        .model = "reecd",
        .field = "tr1",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag of the compensated voltage (> 0)",
    },
    FieldMeta {
        .model = "reecd",
        .field = "ke",
        .unit = "-",
        .minimum = 0.0,
        .description = "Ipmin = -ke Ipmax (0: no charging, 1: storage)",
    },
    FieldMeta {
        .model = "reecd",
        .field = "vblkl",
        .unit = "p.u.",
        .description =
            "current blocking at Vt_filt <= vblkl (momentary cessation)",
    },
    FieldMeta {
        .model = "reecd",
        .field = "vblkh",
        .unit = "p.u.",
        .description = "current blocking at Vt_filt >= vblkh",
    },
    FieldMeta {
        .model = "reecd",
        .field = "tblkdelay",
        .unit = "s",
        .minimum = 0.0,
        .description = "the current limits are released tblkdelay after the "
                       "voltage is back",
    },
    FieldMeta {
        .model = "reecd",
        .field = "vq",
        .unit = "p.u.",
        .description = "VDLq voltages, up to 10, ascending (empty: no limit)",
    },
    FieldMeta {
        .model = "reecd",
        .field = "iq",
        .unit = "p.u.",
        .description = "VDLq reactive current limits",
    },
    FieldMeta {
        .model = "reecd",
        .field = "vp",
        .unit = "p.u.",
        .description = "VDLp voltages, up to 10, ascending (empty: no limit)",
    },
    FieldMeta {
        .model = "reecd",
        .field = "ip",
        .unit = "p.u.",
        .description = "VDLp active current limits",
    },
    FieldMeta {
        .model = "reecd",
        .field = "baseload",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 0.0,
        .description = "baseload flag: only 0 is modelled",
    },
    FieldMeta {
        .model = "reecb",
        .field = "pfflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1: constant power factor (Pe_f*tan(pfaref)); 0 (default): Qext",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1: reactive power PI (Kqp, Kqi) feeds the voltage PI; "
                       "0 (default): the Q reference is the voltage reference",
    },
    FieldMeta {
        .model = "reecb",
        .field = "qflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1: voltage PI (Kvp, Kvi) gives Iq; 0 (default): "
                       "constant Q, lag Tiq of Q/Vt_filt",
    },
    FieldMeta {
        .model = "reecb",
        .field = "pqflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "current limit priority: 1 P, 0 (default) Q",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vdip",
        .unit = "p.u.",
        .description = "voltage dip below this terminal voltage",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vup",
        .unit = "p.u.",
        .description = "voltage dip above this terminal voltage",
    },
    FieldMeta {
        .model = "reecb",
        .field = "trv",
        .unit = "s",
        .minimum = 0.0,
        .description = "terminal voltage filter Trv",
    },
    FieldMeta {
        .model = "reecb",
        .field = "dbd1",
        .unit = "p.u.",
        .maximum = 0.0,
        .description = "voltage-error dead band, lower edge",
    },
    FieldMeta {
        .model = "reecb",
        .field = "dbd2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage-error dead band, upper edge",
    },
    FieldMeta {
        .model = "reecb",
        .field = "kqv",
        .unit = "p.u./p.u.",
        .minimum = 0.0,
        .description = "reactive current injection gain (always active)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "iqh1",
        .unit = "p.u.",
        .description = "upper limit of the injection Iqinj",
    },
    FieldMeta {
        .model = "reecb",
        .field = "iql1",
        .unit = "p.u.",
        .description = "lower limit of the injection Iqinj",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vref0",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "reference of the injection Iqinj (0: the initial "
                       "filtered voltage)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "electrical power filter Tp",
    },
    FieldMeta {
        .model = "reecb",
        .field = "qmax",
        .unit = "p.u.",
        .description = "upper limit of the reactive power reference",
    },
    FieldMeta {
        .model = "reecb",
        .field = "qmin",
        .unit = "p.u.",
        .description = "lower limit of the reactive power reference",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vmax",
        .unit = "p.u.",
        .description = "upper limit of the voltage reference (and of the Q PI)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "vmin",
        .unit = "p.u.",
        .description = "lower limit of the voltage reference (and of the Q PI)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "kqp",
        .unit = "p.u./p.u.",
        .description = "reactive power PI proportional gain",
    },
    FieldMeta {
        .model = "reecb",
        .field = "kqi",
        .unit = "1/s",
        .description = "reactive power PI integral gain",
    },
    FieldMeta {
        .model = "reecb",
        .field = "kvp",
        .unit = "p.u./p.u.",
        .description = "voltage PI proportional gain",
    },
    FieldMeta {
        .model = "reecb",
        .field = "kvi",
        .unit = "1/s",
        .description = "voltage PI integral gain",
    },
    FieldMeta {
        .model = "reecb",
        .field = "tiq",
        .unit = "s",
        .minimum = 0.0,
        .description = "reactive current lag Tiq (qflag 0)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "dpmax",
        .unit = "p.u./s",
        .description = "Pref up ramp rate limit",
    },
    FieldMeta {
        .model = "reecb",
        .field = "dpmin",
        .unit = "p.u./s",
        .description = "Pref down ramp rate limit",
    },
    FieldMeta {
        .model = "reecb",
        .field = "pmax",
        .unit = "p.u.",
        .description = "upper limit of Pord",
    },
    FieldMeta {
        .model = "reecb",
        .field = "pmin",
        .unit = "p.u.",
        .description = "lower limit of Pord",
    },
    FieldMeta {
        .model = "reecb",
        .field = "imax",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "converter current limit",
    },
    FieldMeta {
        .model = "reecb",
        .field = "tpord",
        .unit = "s",
        .minimum = 0.0,
        .description = "Pord lag Tpord",
    },
    FieldMeta {
        .model = "reecb",
        .field = "tpfilt",
        .unit = "s",
        .minimum = 0.0,
        .description = "time constant of the Pref rate limiter (default 0.02, "
                       "as ANDES; the ideal PSS/E rate limiter as tpfilt -> 0)",
    },
    FieldMeta {
        .model = "reecb",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description = "limit tracking of the Q and V PIs (default 3e-5; 0: "
                       "event-only hold): the PI output slides along a limit",
    },
    FieldMeta {
        .model = "reecb",
        .field = "exit_hyst",
        .unit = "-",
        .minimum = 0.0,
        .description = "exit hysteresis of the PI limit tracking (default "
                       "0): the hold ends (1 + h)*ki*|in|*t_track inside "
                       "the limit",
    },
    FieldMeta {
        .model = "reecb",
        .field = "rate_convention",
        .unit = "-",
        .choices = "wecc|andes",
        .description = "what dpmax / dpmin limit: wecc = dPref/dt (default, "
                       "WECC spec, PSS/E), andes = tpfilt*dPref/dt (ANDES)",
    },
    FieldMeta {
        .model = "repca",
        .field = "reec",
        .unit = "-",
        .description = "uids of the REEC_A / REEC_B records it drives (empty: "
                       "the REEC of its own generator)",
    },
    FieldMeta {
        .model = "repca",
        .field = "share",
        .unit = "-",
        .choices = "equal|init",
        .description =
            "how the REECs share Pref / Qext: equal (default; PSS/E: each "
            "reads the output, their initial values must agree) or init (unit "
            "k reads output*v_k/mean(v), its initial share)",
    },
    FieldMeta {
        .model = "repca",
        .field = "busr",
        .unit = "-",
        .minimum = 0.0,
        .description = "regulated bus uid (V, f; unset or 0: the unit's bus)",
    },
    FieldMeta {
        .model = "repca",
        .field = "line",
        .unit = "-",
        .minimum = 0.0,
        .description = "uid of the measured line (P, Q, I of the plant)",
    },
    FieldMeta {
        .model = "repca",
        .field = "line_end",
        .unit = "-",
        .minimum = 0.0,
        .description = "bus uid of the measured end of the line (unset or 0: "
                       "bus_a); P, Q, I flow into the line there",
    },
    FieldMeta {
        .model = "repca",
        .field = "vcflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1 (default): line drop compensation |V - (Rc + jXc) "
                       "I|; 0: reactive droop V + Kc Q",
    },
    FieldMeta {
        .model = "repca",
        .field = "refflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "1 (default): plant voltage control; 0: plant reactive "
                       "power control",
    },
    FieldMeta {
        .model = "repca",
        .field = "fflag",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "1 (default): P / frequency control; 0: Pref constant (Plant_pref)",
    },
    FieldMeta {
        .model = "repca",
        .field = "tfltr",
        .unit = "s",
        .minimum = 0.0,
        .description = "V / Q measurement filter time constant",
    },
    FieldMeta {
        .model = "repca",
        .field = "kp",
        .unit = "p.u./p.u.",
        .description = "V / Q PI proportional gain",
    },
    FieldMeta {
        .model = "repca",
        .field = "ki",
        .unit = "1/s",
        .description = "V / Q PI integral gain",
    },
    FieldMeta {
        .model = "repca",
        .field = "tft",
        .unit = "s",
        .minimum = 0.0,
        .description = "lead time constant of the Qext lead-lag",
    },
    FieldMeta {
        .model = "repca",
        .field = "tfv",
        .unit = "s",
        .minimum = 0.0,
        .description = "lag time constant of the Qext lead-lag (> 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "vfrz",
        .unit = "p.u.",
        .description = "the V / Q PI state is frozen while |Vreg| < vfrz",
    },
    FieldMeta {
        .model = "repca",
        .field = "rc",
        .unit = "p.u.",
        .description = "line drop compensation resistance (unit base)",
    },
    FieldMeta {
        .model = "repca",
        .field = "xc",
        .unit = "p.u.",
        .description = "line drop compensation reactance (unit base)",
    },
    FieldMeta {
        .model = "repca",
        .field = "kc",
        .unit = "p.u./p.u.",
        .description = "reactive droop gain (vcflag 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "emax",
        .unit = "p.u.",
        .description = "upper limit of the V / Q error",
    },
    FieldMeta {
        .model = "repca",
        .field = "emin",
        .unit = "p.u.",
        .description = "lower limit of the V / Q error",
    },
    FieldMeta {
        .model = "repca",
        .field = "dbd1",
        .unit = "p.u.",
        .maximum = 0.0,
        .description = "V / Q error deadband, lower (<= 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "dbd2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "V / Q error deadband, upper (>= 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "qmax",
        .unit = "p.u.",
        .description = "upper limit of Qext (V / Q PI output)",
    },
    FieldMeta {
        .model = "repca",
        .field = "qmin",
        .unit = "p.u.",
        .description = "lower limit of Qext (V / Q PI output)",
    },
    FieldMeta {
        .model = "repca",
        .field = "kpg",
        .unit = "p.u./p.u.",
        .description = "P PI proportional gain",
    },
    FieldMeta {
        .model = "repca",
        .field = "kig",
        .unit = "1/s",
        .description = "P PI integral gain",
    },
    FieldMeta {
        .model = "repca",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "P measurement filter time constant",
    },
    FieldMeta {
        .model = "repca",
        .field = "fdbd1",
        .unit = "p.u.",
        .maximum = 0.0,
        .description = "frequency error deadband, lower (<= 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "fdbd2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "frequency error deadband, upper (>= 0)",
    },
    FieldMeta {
        .model = "repca",
        .field = "femax",
        .unit = "p.u.",
        .description = "upper limit of the P error",
    },
    FieldMeta {
        .model = "repca",
        .field = "femin",
        .unit = "p.u.",
        .description = "lower limit of the P error",
    },
    FieldMeta {
        .model = "repca",
        .field = "pmax",
        .unit = "p.u.",
        .description = "upper limit of the P PI output",
    },
    FieldMeta {
        .model = "repca",
        .field = "pmin",
        .unit = "p.u.",
        .description = "lower limit of the P PI output",
    },
    FieldMeta {
        .model = "repca",
        .field = "tg",
        .unit = "s",
        .minimum = 0.0,
        .description = "Pref lag time constant",
    },
    FieldMeta {
        .model = "repca",
        .field = "ddn",
        .unit = "p.u./p.u.",
        .description = "droop gain for over-frequency (1/droop)",
    },
    FieldMeta {
        .model = "repca",
        .field = "dup",
        .unit = "p.u./p.u.",
        .description = "droop gain for under-frequency (1/droop)",
    },
    FieldMeta {
        .model = "repca",
        .field = "vref",
        .unit = "p.u.",
        .description =
            "voltage setpoint (0, default: solved at initialisation, PSS/E); "
            "nonzero must lie within [dbd1, dbd2] of the solved one",
    },
    FieldMeta {
        .model = "repca",
        .field = "tf_meter",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout of the bus frequency meter of busr (default "
                       "0.02, as IEEEST ics 2)",
    },
    FieldMeta {
        .model = "repca",
        .field = "t_track",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "limit tracking of the PIs (default 3e-5; 0: event-only hold)",
    },
    FieldMeta {
        .model = "repca",
        .field = "exit_hyst",
        .unit = "-",
        .minimum = 0.0,
        .description = "exit hysteresis of the PI limit tracking (default 0)",
    },
    // ---- loads ---------------------------------------------------------
    FieldMeta {
        .model = "zip_load",
        .field = "pz",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-impedance share of P",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "pi",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-current share of P",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "pp",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-power share of P",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "qz",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-impedance share of Q",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "qi",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-current share of Q",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "qp",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "constant-power share of Q",
    },
    FieldMeta {
        .model = "zip_load",
        .field = "pq_break",
        .choices = "hard|smooth",
        .description = "constant-power shares below vlow = 0.7: hard "
                       "(default, constant impedance at once) or smooth "
                       "(C1 PSS/E PQBRAK curve, OpenIPSL form)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "np",
        .unit = "-",
        .description =
            "P voltage exponent (0 constant power, 1 current, 2 impedance)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "nq",
        .unit = "-",
        .description = "Q voltage exponent",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "kpf",
        .unit = "-",
        .description = "P frequency sensitivity (default 0)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "kqf",
        .unit = "-",
        .description = "Q frequency sensitivity (default 0)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "bus frequency washout (default 0.02)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "vlow",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "constant impedance below it (default 0.7)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "vhigh",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "constant impedance above it (> vlow; default unset: "
                       "never)",
    },
    FieldMeta {
        .model = "exp_load",
        .field = "frequency_form",
        .choices = "linear|power",
        .description = "F = 1 + k*df (linear, default) or (1 + df)^k (power)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "it",
        .unit = "-",
        .description = "1 double cage, 2 deep bar (treated as 1)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "ra",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "stator resistance on mbase",
    },
    FieldMeta {
        .model = "cim5",
        .field = "xa",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "stator leakage reactance",
    },
    FieldMeta {
        .model = "cim5",
        .field = "xm",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "magnetising reactance",
    },
    FieldMeta {
        .model = "cim5",
        .field = "r1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "first cage resistance",
    },
    FieldMeta {
        .model = "cim5",
        .field = "x1",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "first cage reactance",
    },
    FieldMeta {
        .model = "cim5",
        .field = "r2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "second cage resistance (0: single cage)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "x2",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "second cage reactance",
    },
    FieldMeta {
        .model = "cim5",
        .field = "e1",
        .unit = "p.u.",
        .description = "saturation point 1 (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "se1",
        .unit = "-",
        .description = "saturation at e1 (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "e2",
        .unit = "p.u.",
        .description = "saturation point 2 (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "se2",
        .unit = "-",
        .description = "saturation at e2 (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "mbase",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "motor base (0 / absent: pmult x MW)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "pmult",
        .unit = "MVA/MW",
        .minimum = 0.0,
        .description = "MVA per MW of the load when mbase is 0 (default 1)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "h",
        .unit = "s",
        .minimum = 0.0,
        .description = "inertia on mbase",
    },
    FieldMeta {
        .model = "cim5",
        .field = "vi",
        .unit = "p.u.",
        .description = "undervoltage trip voltage (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "ti",
        .unit = "cycles",
        .description = "undervoltage trip time (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "tb",
        .unit = "cycles",
        .description = "breaker delay (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "d",
        .unit = "-",
        .description = "load torque speed exponent (default 0)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "tnom",
        .unit = "p.u.",
        .description = "nominal load torque (not modelled)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "c1",
        .unit = "-",
        .description = "load torque polynomial, constant term (default 1)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "c2",
        .unit = "-",
        .description = "load torque polynomial, linear term (default 0)",
    },
    FieldMeta {
        .model = "cim5",
        .field = "c3",
        .unit = "-",
        .description = "load torque polynomial, quadratic term (default 0)",
    },
    // ---- events --------------------------------------------------------
    FieldMeta {
        .model = "event",
        .field = "time",
        .unit = "s",
        .minimum = 0.0,
        .description = "instant of the event",
    },
    FieldMeta {
        .model = "event",
        .field = "type",
        .choices = "bus_fault|clear_fault|line_trip|line_close|load_step|"
                   "generator_trip|generation_reduce|load_shed|"
                   "load_reconnect|reference_change|source_voltage|"
                   "source_frequency|source_phase|hvdc_block|line_fault|"
                   "pole_open|pole_close",
        .description = "kind of disturbance",
    },
    FieldMeta {
        .model = "event",
        .field = "g",
        .unit = "p.u.",
        .description = "fault / step conductance (bolted fault: 1e6)",
    },
    FieldMeta {
        .model = "event",
        .field = "b",
        .unit = "p.u.",
        .description = "fault / step susceptance",
    },
    FieldMeta {
        .model = "event",
        .field = "r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "fault resistance (instead of g, b)",
    },
    FieldMeta {
        .model = "event",
        .field = "x",
        .unit = "p.u.",
        .description = "fault reactance (instead of g, b)",
    },
    FieldMeta {
        .model = "event",
        .field = "fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description =
            "share: load_shed of the initial load, generation_reduce of Pm "
            "(required), "
            "hvdc_block of the link (1: bipole, 0.5: one pole, 0: deblock); "
            "line_fault: the fault point from bus_a (default 0.5)",
    },
    FieldMeta {
        .model = "event",
        .field = "fault_type",
        .choices = "3ph|1ph|2ph|2phg",
        .description = "bus_fault / line_fault: the fault (3ph, 1ph LG, 2ph "
                       "LL, 2phg LLG) with fault impedance r + jx; unbalanced "
                       "ones as the shunt of the negative- and zero-sequence "
                       "Thevenin impedances (docs/fallas-desbalanceadas.md)",
    },
    FieldMeta {
        .model = "event",
        .field = "ref",
        .choices = "vref|pref|ref|plant_pref|vdc_ref|vref_a|vref_b|qref_a|"
                   "qref_b",
        .description = "reference_change: the exciter's voltage reference "
                       "(vref), the governor's reference (pref), the plant "
                       "references (ref, plant_pref) or the VSC-HVDC ones "
                       "(pref, vdc_ref, vref_a/b, qref_a/b)",
    },
    FieldMeta {
        .model = "event",
        .field = "value",
        .unit = "p.u.",
        .description = "reference_change: the new reference (absolute) or "
                       "its change (delta)",
    },
    FieldMeta {
        .model = "event",
        .field = "mode",
        .choices = "absolute|delta",
        .description = "reference_change: value is the new reference "
                       "(absolute, default) or a step on it (delta)",
    },
    // ---- protections (docs/protections.md) -------------------------------
    FieldMeta {
        .model = "frequency_relay",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "bus",
        .description = "measurement bus (default: the generator's bus)",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "forming",
        .choices = "gfl|gfm",
        .description =
            "phase-jump default: 25 deg gfl (AT IBR 4-1 d), 30 deg gfm (3-8)",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "uv_t",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "under-voltage curve: trip when |V| < uv_v[k] longer than it",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "uv_v",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "under-voltage curve levels",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "ov_t",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "over-voltage curve: trip when |V| > ov_v[k] longer than it",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "ov_v",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "over-voltage curve levels",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "uf_t",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "under-frequency curve: trip when f < uf_hz[k] longer than it",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "uf_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "under-frequency curve levels",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "of_t",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "over-frequency curve: trip when f > of_hz[k] longer than it",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "of_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "over-frequency curve levels",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "rocof_hz_s",
        .unit = "Hz/s",
        .minimum = 0.0,
        .description = "|RoCoF| trip level",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "rocof_delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "RoCoF trip delay",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "phase_jump_deg",
        .unit = "deg",
        .maximum = 180.0,
        .description = "phase-jump trip (<= 0 disables)",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "phase_jump_tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout of the phase-jump measure",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "phase_jump_vmin",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "phase jump armed only above this |V|",
    },
    FieldMeta {
        .model = "ibr_protection",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "edac",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "edac",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "edag",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "edag",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "f_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "frequency threshold",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "dropout differential: a picked-up stage resets "
                       "when the frequency is back past f_hz by this much "
                       "(default options.relay_f_dropout_hz)",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "rocof_hz_s",
        .unit = "Hz/s",
        .description = "RoCoF threshold (negative: falling frequency); with "
                       "f_hz both must hold",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "rocof_dropout_hz_s",
        .unit = "Hz/s",
        .minimum = 0.0,
        .description =
            "RoCoF dropout differential: a picked-up stage resets when the "
            "RoCoF is back past rocof_hz_s by this much "
            "(default options.relay_rocof_dropout_hz_s)",
    },
    FieldMeta {
        .model = "edac",
        .field = "f_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "frequency threshold",
    },
    FieldMeta {
        .model = "edac",
        .field = "f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "dropout differential: a picked-up stage resets "
                       "when the frequency is back past f_hz by this much "
                       "(default options.relay_f_dropout_hz)",
    },
    FieldMeta {
        .model = "edac",
        .field = "rocof_hz_s",
        .unit = "Hz/s",
        .description = "RoCoF threshold (negative: falling frequency); with "
                       "f_hz both must hold",
    },
    FieldMeta {
        .model = "edac",
        .field = "rocof_dropout_hz_s",
        .unit = "Hz/s",
        .minimum = 0.0,
        .description =
            "RoCoF dropout differential: a picked-up stage resets when the "
            "RoCoF is back past rocof_hz_s by this much "
            "(default options.relay_rocof_dropout_hz_s)",
    },
    FieldMeta {
        .model = "edag",
        .field = "f_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "frequency threshold",
    },
    FieldMeta {
        .model = "edag",
        .field = "f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "dropout differential: a picked-up stage resets "
                       "when the frequency is back past f_hz by this much "
                       "(default options.relay_f_dropout_hz)",
    },
    FieldMeta {
        .model = "edag",
        .field = "rocof_hz_s",
        .unit = "Hz/s",
        .description = "RoCoF threshold (negative: falling frequency); with "
                       "f_hz both must hold",
    },
    FieldMeta {
        .model = "edag",
        .field = "rocof_dropout_hz_s",
        .unit = "Hz/s",
        .minimum = 0.0,
        .description =
            "RoCoF dropout differential: a picked-up stage resets when the "
            "RoCoF is back past rocof_hz_s by this much "
            "(default options.relay_rocof_dropout_hz_s)",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "shed_demand",
        .reference = "demand",
        .description = "demands shed when the stage operates",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "shed_fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "share of each demand's initial load shed",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "trip_generator",
        .reference = "generator",
        .description = "generators tripped when the stage operates",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "open_line",
        .reference = "line",
        .description = "lines opened when the stage operates",
    },
    FieldMeta {
        .model = "frequency_relay",
        .field = "mode",
        .choices = "under|over",
        .description = "operate below (under) or above (over) the threshold",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "shed_demand",
        .reference = "demand",
        .description = "demands shed when the stage operates",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "shed_fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "share of each demand's initial load shed",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "trip_generator",
        .reference = "generator",
        .description = "generators tripped when the stage operates",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "open_line",
        .reference = "line",
        .description = "lines opened when the stage operates",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "mode",
        .choices = "under|over",
        .description = "operate below (under) or above (over) the threshold",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "reset_ratio",
        .unit = "-",
        .minimum = 0.0,
        .description = "reset value / pickup (IEC 60255-127): >= 1 under, "
                       "<= 1 over (default options.relay_uv_reset_ratio / "
                       "relay_ov_reset_ratio)",
    },
    FieldMeta {
        .model = "frequency_meter",
        .field = "tf",
        .unit = "s",
        .minimum = 0.0,
        .description = "washout filter of the bus angle derivative",
    },
    FieldMeta {
        .model = "frequency_meter",
        .field = "t_rocof",
        .unit = "s",
        .minimum = 0.0,
        .description = "RoCoF measurement window",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "v_pu",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage pickup",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "curve",
        .choices = "definite|inverse",
        .description = "definite or inverse time t = tms k/(M^alpha - 1)",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "tms",
        .unit = "s",
        .minimum = 0.0,
        .description = "inverse time: time multiplier",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "k",
        .unit = "-",
        .minimum = 0.0,
        .description = "inverse time: constant",
    },
    FieldMeta {
        .model = "voltage_relay",
        .field = "alpha",
        .unit = "-",
        .minimum = 0.0,
        .description = "inverse time: exponent",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "over_speed_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "over-speed trip",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "under_speed_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "under-speed trip",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "dropout differential of the speed stages "
                       "(default options.relay_f_dropout_hz)",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "pole_slip_deg",
        .unit = "deg",
        .minimum = 0.0,
        .maximum = 180.0,
        .description =
            "loss of synchronism: load angle |delta - theta| above it",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "efd_max",
        .unit = "p.u.",
        .description = "field voltage upper trip",
    },
    FieldMeta {
        .model = "generator_protection",
        .field = "efd_min",
        .unit = "p.u.",
        .description = "field voltage lower trip",
    },
    FieldMeta {
        .model = "edac",
        .field = "scheme",
        .description = "scheme name (log prefix)",
    },
    FieldMeta {
        .model = "edac",
        .field = "stage",
        .unit = "-",
        .minimum = 1.0,
        .description = "stage number",
    },
    FieldMeta {
        .model = "edac",
        .field = "meter_bus",
        .reference = "bus",
        .description =
            "bus where the frequency is measured (default: the load's bus)",
    },
    FieldMeta {
        .model = "edac",
        .field = "shed_fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "share of the initial load shed by this stage",
    },
    FieldMeta {
        .model = "edag",
        .field = "mode",
        .choices = "trip|reduce",
        .description = "EDAG disconnects (trip), ERAG reduces Pm (reduce)",
    },
    FieldMeta {
        .model = "edag",
        .field = "trigger",
        .choices = "frequency|line_flow|line_open",
        .description = "what triggers the scheme",
    },
    FieldMeta {
        .model = "edag",
        .field = "f_mode",
        .choices = "over|under",
        .description = "frequency trigger direction",
    },
    FieldMeta {
        .model = "edag",
        .field = "p_mw",
        .unit = "MW",
        .minimum = 0.0,
        .description = "line_flow trigger: |P| at bus_a above it",
    },
    FieldMeta {
        .model = "edag",
        .field = "generators",
        .reference = "generator",
        .description = "generators tripped or reduced",
    },
    FieldMeta {
        .model = "edag",
        .field = "fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "reduce: share of Pm removed",
    },
    // ---- special protection schemes (docs/protections.md §3c) -----------
    FieldMeta {
        .model = "special_protection",
        .field = "arm_mode",
        .choices = "initial|continuous",
        .description = "arming conditions read on the pre-disturbance point "
                       "(initial) or AND-ed into every group (continuous)",
    },
    FieldMeta {
        .model = "special_protection",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "intentional delay after pickup",
    },
    FieldMeta {
        .model = "special_protection",
        .field = "channel_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "communication delay from the trip to the actions",
    },
    FieldMeta {
        .model = "special_protection",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the action arrives",
    },
    FieldMeta {
        .model = "special_protection",
        .field = "one_shot",
        .description = "the first group that trips ends the scheme "
                       "(default true)",
    },
    FieldMeta {
        .model = "special_protection",
        .field = "monitor",
        .description = "true: log only, act on nothing",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "scheme",
        .reference = "special_protection",
        .description = "the scheme this condition belongs to",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "role",
        .choices = "trigger|arm",
        .description = "trigger (OR of AND-groups) or arming condition",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "group",
        .unit = "-",
        .minimum = 1.0,
        .description = "trigger group: AND inside a group, OR between groups "
                       "(default 1)",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "kind",
        .choices = "frequency|rocof|voltage|line_flow|line_open|line_closed|"
                   "angle_difference",
        .description = "what is measured",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "bus",
        .reference = "bus",
        .description = "measured bus (f, RoCoF, |V|, angle) or the measured "
                       "end of the line (line_flow; default bus_a)",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "bus_b",
        .reference = "bus",
        .description = "angle_difference: the second bus",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "line",
        .reference = "line",
        .description = "line of a line_flow / line_open / line_closed "
                       "condition",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "mode",
        .choices = "over|under",
        .description = "holds above (over, default) or below the value",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "value",
        .unit = "Hz|Hz/s|p.u.|MW|deg",
        .description = "threshold in the unit of the kind",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "dropout",
        .minimum = 0.0,
        .description = "pickup / dropout differential (unit of the kind; "
                       "default: frequency, rocof and voltage the "
                       "options.relay_* bands, else 0)",
    },
    FieldMeta {
        .model = "scheme_condition",
        .field = "signed_flow",
        .description = "line_flow: signed P into the line at `bus` "
                       "(default |P|)",
    },
    FieldMeta {
        .model = "scheme_action",
        .field = "scheme",
        .reference = "special_protection",
        .description = "the scheme this action belongs to",
    },
    FieldMeta {
        .model = "scheme_action",
        .field = "kind",
        .choices = "trip_generator|reduce_generation|shed_load|open_line|"
                   "block_reclose",
        .description = "EDAG, ERAG, EDAC, line opening or reclose blocking",
    },
    FieldMeta {
        .model = "scheme_action",
        .field = "elements",
        .description = "generator, demand or line uids (by kind)",
    },
    FieldMeta {
        .model = "scheme_action",
        .field = "fraction",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "reduce_generation: share of Pm; shed_load: share of "
                       "the initial load (default 1)",
    },
    FieldMeta {
        .model = "scheme_action",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "extra delay after the scheme's channel time",
    },
    // ---- impedance protections (docs/protections.md) ---------------------
    FieldMeta {
        .model = "distance_relay",
        .field = "bus",
        .reference = "bus",
        .description = "relay end: the line's bus_a (default) or bus_b",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "unit",
        .choices = "pu|ohm|line",
        .description = "unit of the impedance settings: system p.u., primary "
                       "ohm (bus kV) or multiples of |z| of the line",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "angle_deg",
        .unit = "deg",
        .minimum = 0.0,
        .maximum = 180.0,
        .description = "characteristic / blinder angle (default: the line's "
                       "impedance angle)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "open_line",
        .reference = "line",
        .description = "lines opened on a trip (default: the protected line)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "monitor",
        .description = "true: log only, open nothing",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "bus",
        .reference = "bus",
        .description = "relay end: the line's bus_a (default) or bus_b",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "unit",
        .choices = "pu|ohm|line",
        .description = "unit of the impedance settings: system p.u., primary "
                       "ohm (bus kV) or multiples of |z| of the line",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "angle_deg",
        .unit = "deg",
        .minimum = 0.0,
        .maximum = 180.0,
        .description = "characteristic / blinder angle (default: the line's "
                       "impedance angle)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "open_line",
        .reference = "line",
        .description = "lines opened on a trip (default: the protected line)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "monitor",
        .description = "true: log only, open nothing",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "zone",
        .unit = "-",
        .minimum = 1.0,
        .description = "zone number (the log's stage)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "shape",
        .choices = "mho|quadrilateral",
        .description = "zone characteristic",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "direction",
        .choices = "forward|reverse",
        .description = "forward (into the line) or reverse (behind the relay)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "reach",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "mho: forward reach along angle_deg",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "offset",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "mho: reverse offset (default 0)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "x_reach",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "quadrilateral: reactive reach",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "r_reach",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "quadrilateral: right blinder at R = r_reach",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "r_reach_left",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "quadrilateral: left blinder at R = -r_reach_left "
                       "(default r_reach)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "dir_deg",
        .unit = "deg",
        .minimum = 0.0,
        .maximum = 90.0,
        .description =
            "quadrilateral: directional line below the R axis (default 15)",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "power_swing",
        .reference = "power_swing",
        .description =
            "power-swing element whose blocking signal blocks this zone",
    },
    FieldMeta {
        .model = "distance_relay",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "zone time after pickup",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "r_outer",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "blinders: outer blinders at R = +-r_outer; mho: the "
                       "outer reach",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "r_inner",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "blinders: inner blinders at R = +-r_inner; mho: the "
                       "inner reach (< r_outer)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "x_outer",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "outer top reactance limit X < x_outer (with "
                       "x_inner; bottom default -x_outer)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "x_inner",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "inner top reactance limit X < x_inner (< x_outer; "
                       "bottom default -x_inner)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "shape",
        .choices = "blinders|mho",
        .description = "concentric characteristics: blinders / rectangles "
                       "(default) or mho circles (PSRC D6 4.1)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "x_outer_bottom",
        .unit = "pu|ohm|line",
        .description = "outer bottom reactance limit X > x_outer_bottom "
                       "(default -x_outer; PSRC D6 App. B BX-Outer)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "x_inner_bottom",
        .unit = "pu|ohm|line",
        .description = "inner bottom reactance limit X > x_inner_bottom "
                       "(default -x_inner; above x_outer_bottom)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "offset_outer",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "mho: reverse offset of the outer circle (default 0)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "offset_inner",
        .unit = "pu|ohm|line",
        .minimum = 0.0,
        .description = "mho: reverse offset of the inner circle (default 0, "
                       "<= offset_outer)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "t_psb",
        .unit = "s",
        .minimum = 0.0,
        .description = "swing timer between the blinders (default 0.03)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "t_unblock",
        .unit = "s",
        .minimum = 0.0,
        .description = "longest blocking time (default unlimited)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "block",
        .description = "assert the power-swing blocking signal (default true)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "oos_trip",
        .choices = "none|way_in|way_out",
        .description =
            "out-of-step trip on the way in / way out (default none)",
    },
    FieldMeta {
        .model = "power_swing",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "out-of-step trip delay",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "scheme",
        .choices = "pott|acceleration",
        .description =
            "permissive overreaching transfer trip or zone acceleration",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "local_zone",
        .reference = "distance_relay",
        .description = "the zone at this end that the scheme trips",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "remote_zone",
        .reference = "distance_relay",
        .description = "the zone at the other end that sends",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "channel_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "communication channel time (default 0.02)",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "delay",
        .unit = "s",
        .minimum = 0.0,
        .description = "coordination delay after send and pickup",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "breaker_time",
        .unit = "s",
        .minimum = 0.0,
        .description = "breaker operating time after the trip",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "open_line",
        .reference = "line",
        .description = "lines opened (default: the local zone's line)",
    },
    FieldMeta {
        .model = "teleprotection",
        .field = "monitor",
        .description = "true: log only, open nothing",
    },
    // ---- network -------------------------------------------------------
    FieldMeta {
        .model = "options",
        .field = "s_base",
        .unit = "MVA",
        .minimum = 0.0,
        .description = "system base (default 100)",
    },
    FieldMeta {
        .model = "options",
        .field = "f_base",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "nominal frequency (default 50)",
    },
    FieldMeta {
        .model = "options",
        .field = "frequency_reference",
        .choices = "synchronous|coi",
        .description = "speed reference of the machines (default synchronous)",
    },
    FieldMeta {
        .model = "options",
        .field = "converter_rate_convention",
        .choices = "wecc|andes",
        .description = "default rate_convention of the converter records "
                       "(default wecc)",
    },
    FieldMeta {
        .model = "options",
        .field = "ieeeg1_engine",
        .choices = "native|graph",
        .description = "IEEEG1 implementation: native (default, hand-written) "
                       "or graph (its block graph, same equations)",
    },
    FieldMeta {
        .model = "options",
        .field = "reec_thld",
        .choices = "warning|error",
        .description = "REEC_A records with Thld / Thld2 != 0 (not modelled, "
                       "treated as 0): warning (default) or error",
    },
    FieldMeta {
        .model = "options",
        .field = "swing",
        .choices = "pss_e|torque|power|torque_terminal|power_terminal",
        .description = "default swing form of the machine records (default: "
                       "each model's own; power for ANDES / PSAT / PSD "
                       "comparisons)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_reset_band",
        .description = "built-in relay reset bands (default true; false: "
                       "defaults 0 / ratio 1, reset at the threshold as "
                       "before the band)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "default pickup/dropout differential of the "
                       "frequency stages (default 0.02)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_rocof_dropout_hz_s",
        .unit = "Hz/s",
        .minimum = 0.0,
        .description = "default pickup/dropout differential of the RoCoF "
                       "stages (default 0.10)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_uv_reset_ratio",
        .unit = "-",
        .minimum = 1.0,
        .description = "default reset ratio of the under-voltage stages "
                       "(default 1.05)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_ov_reset_ratio",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "default reset ratio of the over-voltage stages "
                       "(default 0.95)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_watch_operated",
        .description = "tripping / done relay stages keep their condition "
                       "root functions (default false: constant; same "
                       "relay logic, fewer integrator stops)",
    },
    FieldMeta {
        .model = "options",
        .field = "strict_root_policy",
        .description = "a device root without a declared hold policy is a "
                       "build error (default false: one warning per device "
                       "type, re-armed as before; debug builds and --check "
                       "always refuse)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs",
        .description = "evaluate the NTSyCS compliance metrics after the run "
                       "(default false)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_min_pu",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "Art. 5-34: |V| floor after the clearing delay (0.70)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_min_delay_s",
        .unit = "s",
        .minimum = 0.0,
        .description = "Art. 5-34: the floor applies from this after the fault "
                       "clearing (0.050)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_low_pu",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "Art. 5-34: low-voltage level (0.80)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_low_max_s",
        .unit = "s",
        .minimum = 0.0,
        .description = "Art. 5-34: longest stay below ntsycs_v_low_pu (1)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_band",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "Art. 5-34: band around the final value (0.10)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_v_settle_s",
        .unit = "s",
        .minimum = 0.0,
        .description =
            "Art. 5-34: time to enter the band, from the contingency (20)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_bus_kv_min",
        .unit = "kV",
        .minimum = 0.0,
        .description = "buses checked: nominal voltage >= this (0: all)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_zeta_min",
        .unit = "-",
        .minimum = 0.0,
        .maximum = 1.0,
        .description = "Art. 5-38: minimum damping ratio, fraction (0.05)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_damping_line",
        .reference = "line",
        .description = "Art. 5-38: line whose P is measured (unset: the most "
                       "loaded near the contingency)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_damping_hops",
        .minimum = 1.0,
        .description = "automatic damping line: search radius in buses (1)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_angle_max_deg",
        .unit = "deg",
        .minimum = 0.0,
        .description = "Art. 5-43: rotor-angle excursion limit (120)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_angle_reference",
        .choices = "machine|coi",
        .description = "Art. 5-43: representative machine of the COI (default) "
                       "or the COI angle",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_f_technology",
        .choices = "all|hydro|thermal|ibr|storage",
        .description =
            "Art. 3-10 column of minimum operating times (all: the smallest)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_f_signals",
        .choices = "coi|all",
        .description = "frequency signals: the COI speed (default) or also "
                       "every meter and machine",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_f_min_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description =
            "Art. 5-35: minimum frequency at 50 Hz, scaled with f_base (48.30)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_f_min_max_s",
        .unit = "s",
        .minimum = 0.0,
        .description = "Art. 5-35: accepted time below the minimum (0)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_t_contingency",
        .unit = "s",
        .description = "contingency instant (unset: the first event)",
    },
    FieldMeta {
        .model = "options",
        .field = "ntsycs_t_clear",
        .unit = "s",
        .description = "fault clearing instant (unset: the last clear_fault)",
    },
    FieldMeta {
        .model = "options",
        .field = "zero_impedance",
        .choices = "floor|open",
        .description = "a line with zero series impedance: floor (x = 1e-9 "
                       "p.u.) or open (out); unset: an error",
    },
    FieldMeta {
        .model = "options",
        .field = "name",
        .description = "case name",
    },
    FieldMeta {
        .model = "bus",
        .field = "type",
        .choices = "slack|pv|pq",
        .description = "load-flow type (unset: pv with a v_set generator)",
    },
    FieldMeta {
        .model = "bus",
        .field = "voltage",
        .unit = "kV",
        .minimum = 0.0,
        .description = "nominal voltage",
    },
    FieldMeta {
        .model = "bus",
        .field = "g_shunt",
        .unit = "MW",
        .description = "shunt conductance at 1 p.u.",
    },
    FieldMeta {
        .model = "bus",
        .field = "b_shunt",
        .unit = "MVAr",
        .description = "shunt susceptance at 1 p.u. (capacitive > 0)",
    },
    FieldMeta {
        .model = "bus",
        .field = "vm",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "operating-point |V| (with va_deg): the load flow's "
                       "initial point, repaired by it",
    },
    FieldMeta {
        .model = "bus",
        .field = "va_deg",
        .unit = "deg",
        .description = "operating-point angle (with vm)",
    },
    FieldMeta {
        .model = "line",
        .field = "active",
        .description = "in service at t = 0 (default true)",
    },
    FieldMeta {
        .model = "line",
        .field = "bus_a",
        .reference = "bus",
        .description = "from bus (tap side)",
    },
    FieldMeta {
        .model = "line",
        .field = "bus_b",
        .reference = "bus",
        .description = "to bus",
    },
    FieldMeta {
        .model = "line",
        .field = "r",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "series resistance",
    },
    FieldMeta {
        .model = "line",
        .field = "x",
        .unit = "p.u.",
        .description = "series reactance",
    },
    FieldMeta {
        .model = "line",
        .field = "b",
        .unit = "p.u.",
        .description = "total charging susceptance",
    },
    FieldMeta {
        .model = "line",
        .field = "tap",
        .unit = "-",
        .minimum = 0.0,
        .description = "off-nominal ratio at bus_a (default 1)",
    },
    FieldMeta {
        .model = "line",
        .field = "shift",
        .unit = "deg",
        .description = "phase shift at bus_a",
    },
    FieldMeta {
        .model = "generator",
        .field = "active",
        .description = "in service (default true); false: off the load flow "
                       "and its machine tripped at t = 0",
    },
    FieldMeta {
        .model = "generator",
        .field = "pgen",
        .unit = "MW",
        .description = "scheduled active power (slack: initial guess)",
    },
    FieldMeta {
        .model = "generator",
        .field = "qgen",
        .unit = "MVAr",
        .description = "reactive power of a PQ generator",
    },
    FieldMeta {
        .model = "generator",
        .field = "v_set",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage set-point (PV / slack)",
    },
    FieldMeta {
        .model = "generator",
        .field = "qmin",
        .unit = "MVAr",
        .description = "reactive capability at the operating P (unset: "
                       "unbounded); splits the bus Q (acpf::split_bus_q)",
    },
    FieldMeta {
        .model = "generator",
        .field = "qmax",
        .unit = "MVAr",
        .description = "reactive capability at the operating P (unset: "
                       "unbounded); splits the bus Q (acpf::split_bus_q)",
    },
    FieldMeta {
        .model = "demand",
        .field = "p",
        .unit = "MW",
        .description = "active power consumed",
    },
    FieldMeta {
        .model = "demand",
        .field = "q",
        .unit = "MVAr",
        .description = "reactive power consumed",
    },
    // ---- restorative loads, LTCs, switched shunts ---------------------
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "tp",
        .unit = "s",
        .minimum = 0.0,
        .description = "active power recovery time constant Tp",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "tq",
        .unit = "s",
        .minimum = 0.0,
        .description = "reactive power recovery time constant Tq",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "alpha_s",
        .unit = "-",
        .description = "steady-state active power voltage exponent",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "alpha_t",
        .unit = "-",
        .description = "transient active power voltage exponent",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "beta_s",
        .unit = "-",
        .description = "steady-state reactive power voltage exponent",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "beta_t",
        .unit = "-",
        .description = "transient reactive power voltage exponent",
    },
    FieldMeta {
        .model = "exp_recovery_load",
        .field = "vlow",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "constant impedance below it (default 0.7)",
    },
    FieldMeta {
        .model = "ltc",
        .field = "line",
        .reference = "line",
        .description = "uid of the branch whose tap (at bus_a) it moves",
    },
    FieldMeta {
        .model = "ltc",
        .field = "bus",
        .reference = "bus",
        .description = "controlled bus (default: the line's bus_b)",
    },
    FieldMeta {
        .model = "ltc",
        .field = "v_set",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage setpoint of the controlled bus",
    },
    FieldMeta {
        .model = "ltc",
        .field = "deadband",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "half width of the band around v_set",
    },
    FieldMeta {
        .model = "ltc",
        .field = "tap_min",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "lowest tap ratio",
    },
    FieldMeta {
        .model = "ltc",
        .field = "tap_max",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "highest tap ratio",
    },
    FieldMeta {
        .model = "ltc",
        .field = "tap_step",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "ratio change per tap step",
    },
    FieldMeta {
        .model = "ltc",
        .field = "delay_first",
        .unit = "s",
        .minimum = 0.0,
        .description = "delay of the first step after |V| leaves the band",
    },
    FieldMeta {
        .model = "ltc",
        .field = "delay_next",
        .unit = "s",
        .minimum = 0.0,
        .description = "delay between the next steps (default delay_first)",
    },
    FieldMeta {
        .model = "ltc",
        .field = "direction",
        .description = "+1: a higher tap raises the controlled voltage, -1: "
                       "lowers it (default from the controlled end)",
    },
    FieldMeta {
        .model = "ltc",
        .field = "timer",
        .choices = "reset|integrate",
        .description = "reset (V6 / RAMSES, default): the first delay "
                       "restarts on re-entry; integrate (OpenIPSL ULTC): "
                       "time outside the band accumulates",
    },
    FieldMeta {
        .model = "ltc",
        .field = "v_block",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "no tap step while |V| is below it (0: never)",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "controlled_bus",
        .reference = "bus",
        .description = "bus whose |V| it controls (default: bus)",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "b_step",
        .unit = "MVAr",
        .description = "reactive power per step at 1 p.u.: > 0 capacitor "
                       "(MSC), < 0 reactor (MSR)",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "steps",
        .minimum = 1.0,
        .description = "steps of the bank",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "steps_on",
        .minimum = 0.0,
        .description = "steps in service at the load flow (part of the "
                       "bus b_shunt of the network case; default 0)",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "v_low",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "below it one step more capacitive",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "v_high",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "above it one step more inductive",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "delay_first",
        .unit = "s",
        .minimum = 0.0,
        .description = "delay of the first switching",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "delay_next",
        .unit = "s",
        .minimum = 0.0,
        .description = "delay between switchings (default delay_first)",
    },
    FieldMeta {
        .model = "switched_shunt",
        .field = "timer",
        .choices = "reset|integrate",
        .description = "reset (default) | integrate, as the LTC",
    },
    // ---- excitation limiters (IEEE 421.5-2016) -----------------------------
    FieldMeta {
        .model = "oel2c",
        .field = "position",
        .minimum = 1.0,
        .description =
            "1 (default): summing point; 2: take-over gate of the exciter",
    },
    FieldMeta {
        .model = "uel1",
        .field = "position",
        .minimum = 1.0,
        .description =
            "1 (default): summing point; 2: take-over gate of the exciter",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "position",
        .minimum = 1.0,
        .description =
            "1 (default): summing point; 2: take-over gate of the exciter",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "position",
        .minimum = 1.0,
        .description = "1 (only): summing point",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kscale",
        .unit = "-",
        .description = "input scaling KSCALE of IFD",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "troel",
        .unit = "s",
        .minimum = 0.0,
        .description = "input filter TROEL",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kact",
        .unit = "-",
        .description = "actual-value scaling KACT",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "itfpu",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "reference current ITFPU of the inverse-time curve",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "iinst",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "instantaneous field current limit IINST",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "ilim",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "thermal field current limit ILIM",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "ireset",
        .unit = "p.u.",
        .description = "reset reference IRESET (not modelled: 0 only)",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "c1",
        .unit = "-",
        .description = "ramp exponent C1",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "k1",
        .unit = "p.u./s",
        .description = "ramp gain K1 (SW1 = 1)",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "c2",
        .unit = "-",
        .description = "heating exponent C2",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "k2",
        .unit = "s/s",
        .description = "heating gain K2",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "vinvmax",
        .unit = "s/s",
        .description = "maximum inverse-time rate VINVMAX",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "vinvmin",
        .unit = "s/s",
        .description = "minimum inverse-time rate VINVMIN",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "fixedru",
        .unit = "s/s",
        .description = "fixed timer rate at IS <= 1 FIXEDRU",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "fixedrd",
        .unit = "s/s",
        .description = "fixed timer rate at IS > 1 FIXEDRD",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "tfcl",
        .unit = "s",
        .minimum = 0.0,
        .description = "timer level releasing the ramp TFCL",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "tmax",
        .unit = "s",
        .description = "timer maximum TMAX",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "tmin",
        .unit = "s",
        .description = "timer minimum TMIN",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kfb",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "timer feedback KFB",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "krd",
        .unit = "p.u./s",
        .description = "fixed ramp-down rate KRD (< 0)",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kru",
        .unit = "p.u./s",
        .description = "fixed ramp-up rate KRU (> 0)",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kzru",
        .unit = "-",
        .description = "ramp-up release threshold as a share of TFCL",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "sw1",
        .minimum = 0.0,
        .description = "1: ramp rate K1 (IS^C1 - 1); 0 (default): KRD / KRU",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "taoel",
        .unit = "s",
        .minimum = 0.0,
        .description = "reference filter TAOEL",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kpoel",
        .unit = "p.u.",
        .description = "PID proportional gain",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kioel",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "PID integral gain",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "kdoel",
        .unit = "s",
        .minimum = 0.0,
        .description = "PID derivative gain",
    },
    FieldMeta {
        .model = "oel2c",
        .field = "tdoel",
        .unit = "s",
        .minimum = 0.0,
        .description = "PID derivative time constant",
    },
    FieldMeta {
        .model = "uel1",
        .field = "kuc",
        .unit = "-",
        .description = "centre setting KUC",
    },
    FieldMeta {
        .model = "uel1",
        .field = "kur",
        .unit = "-",
        .description = "radius setting KUR",
    },
    FieldMeta {
        .model = "uel1",
        .field = "vucmax",
        .unit = "p.u.",
        .description = "maximum centre VUCMAX",
    },
    FieldMeta {
        .model = "uel1",
        .field = "vurmax",
        .unit = "p.u.",
        .description = "maximum radius VURMAX",
    },
    FieldMeta {
        .model = "uel1",
        .field = "kuf",
        .unit = "-",
        .description = "stabilizer gain KUF (not modelled: 0 only)",
    },
    FieldMeta {
        .model = "uel1",
        .field = "kul",
        .unit = "p.u.",
        .description = "PI proportional gain KUL",
    },
    FieldMeta {
        .model = "uel1",
        .field = "kui",
        .unit = "1/s",
        .minimum = 0.0,
        .description = "PI integral gain KUI",
    },
    FieldMeta {
        .model = "uel1",
        .field = "vuimax",
        .unit = "p.u.",
        .description = "maximum output VUIMAX",
    },
    FieldMeta {
        .model = "uel1",
        .field = "vuimin",
        .unit = "p.u.",
        .description = "minimum output VUIMIN",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p1",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 1 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q1",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 1 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p2",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 2 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q2",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 2 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p3",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 3 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q3",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 3 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p4",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 4 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q4",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 4 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p5",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 5 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q5",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 5 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p6",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 6 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q6",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 6 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "p7",
        .unit = "p.u.",
        .description = "F(P) table: active power of point 7 (machine base)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "q7",
        .unit = "p.u.",
        .description =
            "F(P) table: reactive power of point 7 (< 0 under-excited)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "tuv",
        .unit = "s",
        .minimum = 0.0,
        .description = "voltage filter TUV",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "vbias",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "voltage bias VBIAS",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "k1",
        .unit = "-",
        .description = "voltage exponent of P",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "k2",
        .unit = "-",
        .description = "voltage exponent of QREF",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "kuf",
        .unit = "-",
        .description = "stabilizer gain KUF (not modelled: 0 only)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "kfb",
        .unit = "-",
        .description = "ST7C feedback KFB (not modelled: 0 only)",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "sw1",
        .minimum = 0.0,
        .description = "1: fixed gain KFIX; 0 (default): adjustable gain",
    },
    FieldMeta {
        .model = "uel2c",
        .field = "xq",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "machine Xq of the adjustable gain",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "isclim",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "terminal current pick-up ISCLIM",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "k",
        .unit = "-",
        .minimum = 0.0,
        .description = "timing exponent K",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "iqmin",
        .unit = "p.u.",
        .description = "reactive current dead band IQMIN",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "vscldb",
        .unit = "p.u.",
        .minimum = 0.0,
        .description = "reactive power dead band VSCLDB",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "sw1",
        .minimum = 0.0,
        .description = "1: reactive current error; 0 (default): Q selector",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "sw2",
        .minimum = 0.0,
        .description = "1: inverse time; 0 (default): fixed time TDSCL",
    },
    FieldMeta {
        .model = "scl1c",
        .field = "tdscl",
        .unit = "s",
        .minimum = 0.0,
        .description = "fixed pick-up delay TDSCL",
    },
};

/// Role of each known array that is not a dynamic model (those come from
/// the model registry, models/model_registry.hpp); unknown arrays get one
/// by heuristics.
struct ModelMeta
{
  std::string_view name {};
  std::string_view role {};
  std::string_view description {};
};

constexpr std::array schema_model_meta {
    ModelMeta {
        .name = "frequency_meter",
        .role = "protection",
        .description = "bus frequency and RoCoF measurement",
    },
    ModelMeta {
        .name = "frequency_relay",
        .role = "protection",
        .description = "under/over-frequency and RoCoF relay stage",
    },
    ModelMeta {
        .name = "voltage_relay",
        .role = "protection",
        .description =
            "under/over-voltage relay stage (definite or inverse time)",
    },
    ModelMeta {
        .name = "generator_protection",
        .role = "protection",
        .description = "generator over/under-speed, pole slip and Efd trips",
    },
    ModelMeta {
        .name = "ibr_protection",
        .role = "protection",
        .description = "IBR ride-through: V / f curves, RoCoF and phase "
                       "jump trips of an inverter-based resource",
    },
    ModelMeta {
        .name = "edac",
        .role = "protection",
        .description = "EDAC table row: under-frequency load shedding stage",
    },
    ModelMeta {
        .name = "edag",
        .role = "protection",
        .description =
            "EDAG/ERAG: automatic generation disconnection or reduction",
    },
    ModelMeta {
        .name = "distance_relay",
        .role = "protection",
        .description = "distance relay zone (21): mho or quadrilateral on "
                       "the apparent impedance at a line end",
    },
    ModelMeta {
        .name = "power_swing",
        .role = "protection",
        .description = "power-swing blocking (68) and out-of-step tripping "
                       "(78) between two concentric characteristics "
                       "(blinders, rectangles or mho circles)",
    },
    ModelMeta {
        .name = "teleprotection",
        .role = "protection",
        .description = "teleprotection (POTT, zone acceleration) between "
                       "the two ends of a line",
    },
    ModelMeta {
        .name = "special_protection",
        .role = "protection",
        .description = "special protection scheme / multi-area protection: "
                       "OR of AND-groups, arming, communication delay",
    },
    ModelMeta {
        .name = "scheme_condition",
        .role = "protection",
        .description = "condition of a special protection scheme (f, RoCoF, "
                       "|V|, line flow or state, bus angle difference)",
    },
    ModelMeta {
        .name = "scheme_action",
        .role = "protection",
        .description = "action of a special protection scheme (EDAG, ERAG, "
                       "EDAC, line opening, reclose blocking)",
    },
    ModelMeta {
        .name = "ltc",
        .role = "discrete_control",
        .description = "on-load tap changer of a branch: deadband, first "
                       "and next delays, tap limits (long-term voltage)",
    },
    ModelMeta {
        .name = "switched_shunt",
        .role = "discrete_control",
        .description = "mechanically switched capacitor / reactor bank "
                       "(MSC / MSR) with voltage band and delays",
    },
    ModelMeta {
        .name = "playback",
        .role = "source",
        .description = "boundary source playing a recorded voltage "
                       "(PMU / disturbance recorder) into the plant",
    },
    ModelMeta {
        .name = "event",
        .role = "event",
        .description = "scheduled disturbance (fault, clearing, trip)",
    },
    ModelMeta {
        .name = "options",
        .role = "options",
    },
    ModelMeta {
        .name = "bus",
        .role = "bus",
        .description = "AC bus",
    },
    ModelMeta {
        .name = "line",
        .role = "branch",
        .description = "pi line or transformer (tap at bus_a)",
    },
    ModelMeta {
        .name = "generator",
        .role = "generator",
        .description = "load-flow injection of a machine",
    },
    ModelMeta {
        .name = "demand",
        .role = "demand",
        .description = "load-flow demand",
    },
};

[[nodiscard]] Array<Name> schema_split(std::string_view s)
{
  Array<Name> out;
  while (!s.empty()) {
    const auto pos = s.find('|');
    out.emplace_back(s.substr(0, pos));
    if (pos == std::string_view::npos) {
      break;
    }
    s.remove_prefix(pos + 1);
  }
  return out;
}

void schema_apply_meta(std::string_view model, SchemaField& f)
{
  const auto apply = [&f](const FieldMeta& m)
  {
    if (!m.unit.empty()) {
      f.unit = Name {m.unit};
    }
    if (m.minimum) {
      f.minimum = m.minimum;
    }
    if (m.maximum) {
      f.maximum = m.maximum;
    }
    if (!m.reference.empty()) {
      f.reference = Name {m.reference};
    }
    if (!m.choices.empty()) {
      f.choices = schema_split(m.choices);
    }
    if (!m.description.empty()) {
      f.description = Name {m.description};
    }
  };
  for (const auto& m : schema_field_meta) {
    if (m.model.empty() && m.field == f.name) {
      apply(m);
    }
  }
  for (const auto& m : schema_field_meta) {
    if (m.model == model && m.field == f.name) {
      apply(m);
    }
  }
}

template<typename V>
void schema_set_default(SchemaField& f, const V& v)
{
  if constexpr (std::is_same_v<V, bool>) {
    f.default_bool = v;
  } else if constexpr (std::is_arithmetic_v<V>) {
    f.default_number = static_cast<double>(v);
  } else if constexpr (std::is_convertible_v<const V&, std::string_view>) {
    f.default_string = Name {std::string_view {v}};
  } else if constexpr (requires { v.has_value(); }) {
    if (v.has_value()) {
      schema_set_default(f, *v);
    }
  }
}

template<typename M>
[[nodiscard]] std::string_view schema_member_name()
{
  return {M::name.data(), M::name.size()};
}

template<typename M, typename V>
[[nodiscard]] SchemaField schema_field(std::string_view model, const V& value)
{
  SchemaField f {
      .name = Name {schema_member_name<M>()},
      .type = Name {schema_type_name<M>()},
      .required = !daw::json::json_details::is_json_nullable_v<M>,
  };
  schema_set_default(f, value);
  schema_apply_meta(model, f);
  return f;
}

template<typename Tuple, typename... Ms, std::size_t... I>
void schema_fields(std::string_view model,
                   const Tuple& values,
                   daw::json::json_member_list<Ms...>* /*tag*/,
                   std::index_sequence<I...> /*idx*/,
                   Array<SchemaField>& out)
{
  (out.push_back(schema_field<Ms>(model, std::get<I>(values))), ...);
}

[[nodiscard]] std::string_view schema_role(const SchemaModel& m)
{
  if (const auto* k = find_model_kind(m.name); k != nullptr) {
    return to_string(k->role);
  }
  for (const auto& mm : schema_model_meta) {
    if (mm.name == m.name) {
      return mm.role;
    }
  }
  const auto has = [&m](std::string_view n)
  {
    return std::ranges::any_of(m.fields,
                               [n](const auto& f) { return f.name == n; });
  };
  if (has("generator")) {
    return has("h") ? "machine" : "controller";
  }
  return has("demand") ? "load" : "other";
}

template<typename T>
[[nodiscard]] SchemaModel schema_model(std::string_view key)
{
  using contract = daw::json::json_data_contract<T>;
  constexpr std::string_view suffix = "_array";
  const bool is_array = key.ends_with(suffix);
  SchemaModel m {
      .name = Name {is_array ? key.substr(0, key.size() - suffix.size()) : key},
      .key = Name {key},
      .kind = is_array ? "array" : "object",
  };
  const T element {};
  const auto values = contract::to_json_data(element);
  schema_fields(
      m.name,
      values,
      static_cast<contract::type*>(nullptr),
      std::make_index_sequence<std::tuple_size_v<decltype(values)>> {},
      m.fields);
  m.role = Name {schema_role(m)};
  if (const auto* k = find_model_kind(m.name);
      k != nullptr && !k->description.empty())
  {
    m.description = Name {k->description};
  }
  if (const auto* k = find_model_kind(m.name);
      k != nullptr && !k->validation.empty())
  {
    m.validation = Name {k->validation};
  }
  for (const auto& mm : schema_model_meta) {
    if (mm.name == m.name && !mm.description.empty()) {
      m.description = Name {mm.description};
    }
  }
  for (const auto* owner : {"generator", "demand"}) {
    const std::string_view o {owner};
    if (!m.attach && m.role != "event" && m.role != "generator"
        && m.role != "demand"
        && std::ranges::any_of(m.fields,
                               [o](const auto& f) { return f.name == o; }))
    {
      m.attach = Name {o};
    }
  }
  m.blocks = schema_block_graph(m.name);
  return m;
}

/// One model per class or array-of-class member of the root contract.
template<typename M>
void schema_root_member(Array<SchemaModel>& out)
{
  using U = schema_unwrap_t<M>;
  constexpr auto kind = U::expected_type;
  if constexpr (kind == JsonParseTypes::Array) {
    using Elem = U::json_element_t;
    // arrays of scalars (e.g. `protection_files`) are not models
    if constexpr (schema_unwrap_t<Elem>::expected_type == JsonParseTypes::Class)
    {
      using E = daw::json::json_details::json_base_type_t<Elem>;
      out.push_back(schema_model<E>(schema_member_name<M>()));
    }
  } else if constexpr (kind == JsonParseTypes::Class) {
    using E = daw::json::json_details::json_base_type_t<U>;
    out.push_back(schema_model<E>(schema_member_name<M>()));
  }
}

template<typename... Ms>
[[nodiscard]] Array<SchemaModel> schema_root(
    daw::json::json_member_list<Ms...>* /*tag*/)
{
  Array<SchemaModel> out;
  (schema_root_member<Ms>(out), ...);
  return out;
}

template<typename Root>
[[nodiscard]] SchemaDocument schema_document(std::string_view name,
                                             std::string_view suffix)
{
  return {
      .name = Name {name},
      .suffix = Name {suffix},
      .models = schema_root(
          static_cast<daw::json::json_data_contract_trait_t<Root>*>(nullptr)),
  };
}

}  // namespace

std::optional<SchemaBlockGraph> schema_block_graph(std::string_view model)
{
  // the model's block-graph declaration (models/model_registry.hpp)
  if (const auto* k = find_model_kind(model);
      k != nullptr && k->schema != nullptr)
  {
    return k->schema();
  }
  return std::nullopt;
}

SchemaRegistry make_schema_registry()
{
  SchemaRegistry reg;
  reg.documents.push_back(schema_document<NetworkCase>("network", ".json"));
  reg.documents.push_back(
      schema_document<DynamicSystem>("dynamic", ".dyn.json"));
  return reg;
}

std::string dump_schema_json()
{
  namespace opts = daw::json::options;
  auto out =
      daw::json::to_json(make_schema_registry(),
                         opts::output_flags<opts::SerializationFormat::Pretty,
                                            opts::IndentationType::Space2>);
  out += '\n';
  return out;
}

}  // namespace gtopt::stab
