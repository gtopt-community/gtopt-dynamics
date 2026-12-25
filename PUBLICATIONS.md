# Publications

How to cite gtopt-dynamics, the bibliography the engine is built on and
validated against, and the data sources of the validation cases. If you
publish work that uses gtopt-dynamics, please open a pull request adding
it to this file.

## Citing the software

If you use gtopt-dynamics in your work, please cite:

M. Matus, *gtopt-dynamics: Open-Source RMS/Transient Simulation for
Power-System Planning and Operation* — the RMS (phasor) time-domain
simulator of the gtopt ecosystem, 2026.
Repository: [gtopt-community/gtopt-dynamics](https://github.com/gtopt-community/gtopt-dynamics)
· Archive: Zenodo (DOI pending).

```bibtex
@software{matus2026gtoptdynamics,
  author = {Matus, Marcelo},
  title  = {{gtopt-dynamics}: Open-Source {RMS}/Transient Simulation
            for Power-System Planning and Operation},
  year   = {2026},
  url    = {https://github.com/gtopt-community/gtopt-dynamics},
  note   = {Zenodo archive, DOI pending},
}
```

When citing results produced with the oracle integration, please also
cite [GTOpt](https://github.com/gtopt-community/gtopt) itself (see its
[`PUBLICATIONS.md`](https://github.com/gtopt-community/gtopt/blob/master/PUBLICATIONS.md))
— the master that the stability oracle serves.

## Oracle white paper

**gtopt-dynamics — The Stability Oracle: embedding RMS simulation in
energy-system optimization.**
Product paper in this repository:
[`docs/whitepaper-oracle.md`](docs/whitepaper-oracle.md).
It describes the two roles of the engine (standalone analyzer and oracle
plugin), the master–slave decomposition with the GTOpt planner, the C
ABI (`gtopt_oracle_ops`), the model layer and the roadmap.

## Books

- P. Kundur, *Power System Stability and Control*, McGraw-Hill, 1994.
  The reference text behind the machine models and the Kundur two-area
  and SMIB validation cases (`cases/kundur_k2a`, `cases/ieee9_classical`).
- P. W. Sauer, M. A. Pai, *Power System Dynamics and Stability*,
  Prentice Hall, 1998.
- P. M. Anderson, A. A. Fouad, *Power System Control and Stability*,
  2nd ed., IEEE Press/Wiley, 2003 (IEEE 9-bus classical data,
  `cases/ieee9_classical`).
- F. Milano, *Power System Modelling and Scripting*, Springer, 2010
  (academic component models; background of the open-source review).

## Standards and technical reports

- IEEE Power & Energy Society, Task Force on Turbine-Governor Modeling,
  *Dynamic Models for Turbine-Governors in Power System Studies*,
  Technical Report PES-TR1, January 2013 — source of the TGOV5 model
  (Fig. 2-10) implemented and validated in `cases/cen_cta_tgov5`.
- IEEE Std 421.5-2016, *Recommended Practice for Excitation System
  Models for Power System Stability Studies* — exciter and PSS block
  structures and the windup / non-windup limiter forms
  (`docs/model-blocks.md`).
- IEEE PES TR-18 (2015), *Benchmark Systems for Small-Signal Stability
  Analysis and Control* — target of the small-signal milestone.
- IEC 61970-302, *CIM for dynamics specification* — dynamics model
  exchange background.
- WECC Modeling and Validation Work Group, *Solar PV Power Plant
  Dynamic Modeling Guide* and *WECC Second Generation Wind Turbine
  Models*, 2014 — background of the REGC/REEC/REPC IBR models.

## Validation tools and references

Third-party simulators whose equations, cases or reference trajectories
gtopt-dynamics is validated against. None of their code is linked into
the core; GPL/LGPL tools are used only as external oracles
([`LICENSING.md`](LICENSING.md)).

- J. D. Lara, R. Henriquez-Auba, M. Bossart, D. S. Callaway and
  C. Barrows, "PowerSimulationsDynamics.jl — An Open Source Modeling
  Package for Modern Power Systems with Inverter-Based Resources,"
  *arXiv:2308.02921*, 2023 —
  [repository](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl)
  (BSD-3-Clause). PSS®E-grade reference trajectories of the OMIB,
  three-bus and WECC cases (`cases/psd_*`; the WECC case data is not distributed
  here).
- H. Haugdal et al., *TOPS (Tiny Open Power System Simulator)* —
  [repository](https://github.com/hallvar-h/TOPS) (MIT). PowerFactory-grade
  reference of the Kundur two-area case (`cases/kundur_k2a`, commit
  41d913dff6) and model-equation source.
- H. Cui, F. Li and K. Tomsovic, "Hybrid Symbolic-Numeric Framework for
  Power System Modeling and Analysis," *IEEE Transactions on Power
  Systems*, vol. 36, no. 2, pp. 1373–1384, 2021.
  DOI: [10.1109/TPWRS.2020.3017019](https://doi.org/10.1109/TPWRS.2020.3017019)
  — the ANDES simulator ([repository](https://github.com/CURENT/andes)),
  reference of the IEEE 14-bus load and REGC cases (case files not distributed here).
- L. Vanfretti, T. Rabuzin, M. Baudette and M. Murad, "iTesla Power
  Systems Library (iPSL): A Modelica library for phasor time-domain
  simulations," *SoftwareX*, vol. 5, pp. 84–88, 2016.
  DOI: [10.1016/j.softx.2016.05.001](https://doi.org/10.1016/j.softx.2016.05.001)
  — the library OpenIPSL
  ([repository](https://github.com/OpenIPSL/OpenIPSL)) descends from;
  reference of the exciter, governor and IBR cases (`cases/openipsl_*`).

## System-operator data (Chile)

- Coordinador Eléctrico Nacional (CEN), *Estudio de representación
  dinámica de las instalaciones de acuerdo a la NTSyCS, Entrega Nº 3,
  Informe de implementación de modelos, Unidad CTA*, document 126760 —
  source of the TGOV5 parameters of TER Andina U1 validated in
  [`cases/cen_cta_tgov5`](cases/cen_cta_tgov5) (unit 1964,
  [Infotécnica](https://api-infotecnica.coordinador.cl/v1/unidades-generadoras/1964/)).
- CEN, *Modelación del SEN* (DIgSILENT bases and operating databases) —
  [coordinador.cl/modelacion-sen](https://www.coordinador.cl/modelacion-sen/).
- CEN, *Procedimiento de Modelación y Homologación de Instalaciones del
  SEN*, v1, 2022.
- Comisión Nacional de Energía (CNE), *Norma Técnica de Seguridad y
  Calidad de Servicio (NTSyCS)*, May 2018 —
  [PDF](https://www.cne.cl/wp-content/uploads/2015/06/NTSyCS_May18.pdf).

## Sparse linear algebra (runtime plugins)

- T. A. Davis and E. Palamadai Natarajan, "Algorithm 907: KLU, a Direct
  Sparse Solver for Circuit Simulation Problems," *ACM Transactions on
  Mathematical Software*, vol. 37, no. 3, art. 36, 2010.
  DOI: [10.1145/1824801.1824814](https://doi.org/10.1145/1824801.1824814)
  — loaded at run time as a plugin (LGPL), never linked into the core.
- [Eigen](https://eigen.tuxfamily.org) (MPL-2.0), compiled in.
- [SuperLU](https://github.com/xiaoyeli/superlu) (BSD-3-Clause), loaded
  at run time as a plugin.
