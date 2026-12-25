# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The canonical documentation metadata of the library models.

One record per model: the README (models/<Package>/<model>.md) and the
catalog are generated from these fields; tools.model_library check
requires them for every committed library model.  The same fields are
written into the models.json `meta` member (gtopt-stab-models/1), so
the JSON file of a model carries its own documentation; split keeps an
existing meta, so this table is the place to curate it.
"""

from __future__ import annotations

MODEL_META: dict[str, dict] = {
  "esac1a": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 AC1A alternator-rectifier exciter (PSS/E ESAC1A)",
    "references": [
      {
        "title": "IEEE 421.5-2005 AC1A; PSS/E ESAC1A (OpenIPSL PSSE.ES.ESAC1A, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/ESAC1A.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "esac7b": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 AC7B rotating exciter (PSS/E ESAC7B)",
    "references": [
      {
        "title": "IEEE Std 421.5-2016 AC7B; PSS/E ESAC7B (OpenIPSL PSSE.ES.AC7B, not marked verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/AC7B.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "esac8b": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 AC8B rotating exciter (PSS/E ESAC8B)",
    "references": [
      {
        "title": "IEEE Std 421.5-2016 AC8B; PSS/E ESAC8B (OpenIPSL PSSE.ES.AC8B, not marked verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/AC8B.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "esdc1a": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 DC1A DC commutator exciter (PSS/E ESDC1A)",
    "references": [
      {
        "title": "IEEE 421.5-2005 DC1A; PSS/E ESDC1A (OpenIPSL PSSE.ES.ESDC1A, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/ESDC1A.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "esdc4b": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 DC4B PID DC exciter (PSS/E ESDC4B)",
    "references": [
      {
        "title": "IEEE 421.5-2016 DC4B; PSS/E ESDC4B (OpenIPSL PSSE.ES.DC4B)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/DC4B.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "esst1a": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 ST1A static exciter (PSS/E ESST1A)",
    "references": [
      {
        "title": "IEEE 421.5-2016 ST1A; PSS/E ESST1A (OpenIPSL PSSE.ES.ESST1A, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/ESST1A.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "esst4b": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 ST4B static exciter (PSS/E ESST4B)",
    "references": [
      {
        "title": "IEEE 421.5-2016 ST4B; PSS/E ESST4B, PSS/E Model Library (OpenIPSL PSSE.ES.ESST4B, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/ESST4B.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "exac1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 1981 AC1 alternator-rectifier exciter (PSS/E EXAC1)",
    "references": [
      {
        "title": "IEEE 1981 AC1; PSS/E EXAC1 (OpenIPSL PSSE.ES.EXAC1, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/EXAC1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "exac2": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 1981 AC2 alternator-rectifier exciter (PSS/E EXAC2)",
    "references": [
      {
        "title": "IEEE 1981 AC2; PSS/E EXAC2 (OpenIPSL PSSE.ES.EXAC2, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/EXAC2.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "gast": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E GAST gas turbine-governor",
    "references": [
      {
        "title": "PSS/E GAST, PSS/E Model Library (OpenIPSL PSSE.TG.GAST, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/TG/GAST.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "ggov1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E GGOV1 general governor-turbine (GE)",
    "references": [
      {
        "title": "PSS/E GGOV1; IEEE PES TR, Dynamic Models for Turbine-Governors in Power System Studies (2013), §4.1 (OpenIPSL PSSE.TG.GGOV1, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/TG/GGOV1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "ieeeg1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE type 1 steam turbine governor (PSS/E IEEEG1)",
    "references": [
      {
        "title": "IEEE type 1 speed-governing model (PSS/E IEEEG1); IEEE PES-TR1 (2013) Fig. 2-2"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/TG/IEEEG1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "andes"
  },
  "ieeeg3": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E IEEEG3 hydro governor-turbine (IEEE 1973 mechanical-hydraulic governor)",
    "references": [
      {
        "title": "PSS/E IEEEG3 (IEEE type 3 speed-governing model), PSS/E Model Library; IEEE Committee Report, Dynamic models for steam and hydro turbines in power system studies, IEEE Trans. PAS-92 (1973) 1904-1915"
      },
      {
        "title": "PSS/E Model Library (Siemens PSS/E)",
        "url": "https://www.siemens.com/global/en/products/energy/energy-automation-and-smart-grid/pss-software/pss-e.html"
      }
    ],
    "updated": "2026-12-15",
    "validation": "analytic"
  },
  "ieeest": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E IEEEST power system stabilizer",
    "references": [
      {
        "title": "PSS/E IEEEST (IEEE 421.5-1981 PSS), PSS/E Model Library"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/PSS/IEEEST.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "pss_e-verified"
  },
  "ieeet1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE type 1 exciter (PSS/E IEEET1)",
    "references": [
      {
        "title": "IEEE type 1 (DC1) exciter, IEEE Committee Report 1968; PSS/E IEEET1"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/IEEET1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "ieeex1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 1979 type 1 exciter with lead-lag (PSS/E IEEEX1)",
    "references": [
      {
        "title": "IEEE 1979 type 1 / PSS/E IEEEX1 (OpenIPSL PSSE.ES.IEEEX1)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/IEEEX1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "oel2c": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5-2016 OEL2C over-excitation limiter",
    "references": [
      {
        "title": "IEEE 421.5-2016 OEL2C; Dynawo Oel2c (RTE, MPL-2.0)"
      },
      {
        "title": "IEEE Std 421.5-2016",
        "url": "https://standards.ieee.org/ieee/421.5/6713/"
      },
      {
        "title": "Dynawo (RTE, MPL-2.0)",
        "url": "https://github.com/dynawo/dynawo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "pidgov": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E PIDGOV hydro turbine-governor (PID)",
    "references": [
      {
        "title": "PSS/E PIDGOV; PowerSimulationsDynamics.jl PIDGOV (its PSS/E comparison has no published results)"
      },
      {
        "title": "PowerSimulationsDynamics.jl (NREL-Sienna)",
        "url": "https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl"
      }
    ],
    "updated": "2026-12-15",
    "validation": "psd-only"
  },
  "pss1a": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 PSS1A single-input stabilizer",
    "references": [
      {
        "title": "IEEE 421.5-2016 PSS1A (the IEEEST graph with A3..A6 = 0)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/PSS/IEEEST.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "pss2a": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5 PSS2A dual-input stabilizer (PSS2B options)",
    "references": [
      {
        "title": "IEEE 421.5-2005 PSS2A / PSS2B; PSS/E PSS2A, PSS2B, PSS/E Model Library"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/PSS/PSS2A.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "pss_e-verified"
  },
  "reeca": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "WECC REEC_A electrical control of a REGC_A converter (PSS/E REECA1)",
    "references": [
      {
        "title": "WECC REMTF (2014) REEC_A; PSS/E REECA1; OpenIPSL REECA1 (46b137b1) wiring"
      },
      {
        "title": "WECC REMTF / second-generation renewable models (2014)",
        "url": "https://www.wecc.biz/"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "reecb": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "WECC REEC_B electrical control of a REGC_A converter (PSS/E REECB1)",
    "references": [
      {
        "title": "WECC REMTF (2014) REEC_B; PSS/E REECB1; the REEC_A graph without VDL1/VDL2, Vref1 and the dip switch on Iqinj"
      },
      {
        "title": "WECC REMTF / second-generation renewable models (2014)",
        "url": "https://www.wecc.biz/"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-unverified"
  },
  "reecc": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "WECC REEC_C electrical control of a battery (PSS/E REECCU1): REEC_A with Ipmin = -Ipmax and the state-of-charge limits",
    "references": [
      {
        "title": "EPRI 3002027129 (2023) Fig. 4-7 REEC_C; PSS/E REECCU1; the REEC_A graph with the SOC logic of OpenIPSL REECCU1"
      },
      {
        "title": "EPRI 3002027129 (2023)",
        "url": "https://www.epri.com/"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "reecd": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "WECC REEC_D electrical control (PSS/E REECDU1): compensated voltage, 10-point VDL, Ke, current blocking of a REGC_B / REGC_C",
    "references": [
      {
        "title": "EPRI 3002027129 (2023) Fig. 4-8 and App. B REEC_D; PSS/E REECDU1; the REEC_A graph with the REEC_D blocks"
      },
      {
        "title": "EPRI 3002027129 (2023)",
        "url": "https://www.epri.com/"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "scl1c": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5-2016 SCL1C stator current limiter",
    "references": [
      {
        "title": "IEEE 421.5-2016 SCL1C; Dynawo Scl1c (RTE, MPL-2.0)"
      },
      {
        "title": "IEEE Std 421.5-2016",
        "url": "https://standards.ieee.org/ieee/421.5/6713/"
      },
      {
        "title": "Dynawo (RTE, MPL-2.0)",
        "url": "https://github.com/dynawo/dynawo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "scrx": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E SCRX bus- or solid-fed SCR exciter",
    "references": [
      {
        "title": "PSS/E SCRX, PSS/E Model Library (OpenIPSL PSSE.ES.SCRX, PSS/E verified)"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/SCRX.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "sexs": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E SEXS simplified excitation system",
    "references": [
      {
        "title": "PSS/E SEXS (simplified excitation system), PSS/E Model Library"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/ES/SEXS.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "pss_e-verified"
  },
  "stab1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E STAB1 power system stabiliser (speed input)",
    "references": [
      {
        "title": "PSS/E STAB1 (speed-sensitive stabilising model), PSS/E Model Library"
      },
      {
        "title": "PSS/E Model Library (Siemens PSS/E)",
        "url": "https://www.siemens.com/global/en/products/energy/energy-automation-and-smart-grid/pss-software/pss-e.html"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "tgov1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E TGOV1 steam turbine-governor",
    "references": [
      {
        "title": "PSS/E TGOV1 (steam turbine-governor), PSS/E Model Library"
      },
      {
        "title": "OpenIPSL equivalent",
        "url": "https://github.com/OpenIPSL/OpenIPSL/blob/master/OpenIPSL/Electrical/Controls/PSSE/TG/TGOV1.mo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "openipsl-verified"
  },
  "tgov5": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "PSS/E TGOV5 steam turbine-governor with boiler and coordinated control",
    "references": [
      {
        "title": "PSS/E TGOV5; IEEE PES-TR1 (2013) Fig. 2-10 (the fuel delay as a Padé 2/2)"
      },
      {
        "title": "IEEE PES-TR1 (2013), Steam Turbine Modeling for the 21st Century",
        "url": "https://www.pes-psrc.org/kbase/reports/"
      }
    ],
    "updated": "2026-12-15",
    "validation": "reduction-only"
  },
  "uel1": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5-2016 UEL1 circular under-excitation limiter",
    "references": [
      {
        "title": "IEEE 421.5-2016 UEL1; Dynawo Uel1 (RTE, MPL-2.0)"
      },
      {
        "title": "IEEE Std 421.5-2016",
        "url": "https://standards.ieee.org/ieee/421.5/6713/"
      },
      {
        "title": "Dynawo (RTE, MPL-2.0)",
        "url": "https://github.com/dynawo/dynawo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  },
  "uel2c": {
    "authors": [
      "Marcelo Matus, gtopt-dynamics"
    ],
    "description": "IEEE 421.5-2016 UEL2C P-Q under-excitation limiter",
    "references": [
      {
        "title": "IEEE 421.5-2016 UEL2C; Dynawo Uel2c (RTE, MPL-2.0)"
      },
      {
        "title": "IEEE Std 421.5-2016",
        "url": "https://standards.ieee.org/ieee/421.5/6713/"
      },
      {
        "title": "Dynawo (RTE, MPL-2.0)",
        "url": "https://github.com/dynawo/dynawo"
      }
    ],
    "updated": "2026-12-15",
    "validation": "no external reference yet"
  }
}


def apply_meta(definition: dict) -> None:
    """Merge the canonical metadata into a model definition (the table
    is the single place to curate it; unknown models keep whatever the
    definition already has)."""
    record = MODEL_META.get(definition.get("model", ""))
    if record is not None:
        definition["meta"] = record
