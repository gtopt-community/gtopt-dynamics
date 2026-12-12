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
        .choices = "pss_e|torque|power",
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
        .description = "reactive current rate limit (up)",
    },
    FieldMeta {
        .model = "regca",
        .field = "iqrmin",
        .unit = "p.u./s",
        .description = "reactive current rate limit (down)",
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
                   "load_reconnect|reference_change",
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
            "share: load_shed of the initial load, generation_reduce of Pm",
    },
    FieldMeta {
        .model = "event",
        .field = "ref",
        .choices = "vref|pref",
        .description = "reference_change: the exciter's voltage reference "
                       "(vref) or the governor's reference (pref)",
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
        .choices = "pss_e|torque|power",
        .description = "default swing form of the machine records (default: "
                       "each model's own; power for ANDES / PSAT / PSD "
                       "comparisons)",
    },
    FieldMeta {
        .model = "options",
        .field = "relay_f_dropout_hz",
        .unit = "Hz",
        .minimum = 0.0,
        .description = "default pickup/dropout differential of the "
                       "frequency stages (default 0: reset at the "
                       "threshold)",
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
