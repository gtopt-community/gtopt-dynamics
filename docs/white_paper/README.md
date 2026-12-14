# gtopt-dynamics White Paper — LaTeX Source

**gtopt-dynamics: Open-Source RMS Simulation for Power-System Planning
and Operation — The Stability Oracle.**  The reference paper of the
repository: the coherence principle (one case file set for the planner
and the simulator), the two roles of the engine (standalone analyzer
and oracle plugin), the master–slave decomposition with the GTOpt
planner, the oracle ABI (`gtopt_oracle_ops`), the model layer (models
as data, derived models, composition, layout), the validation
methodology, and the case study on the Chilean system operator's data
(CEN document 126760, TGOV5 of TER Andina U1).

This LaTeX paper is the typeset version of
[`docs/whitepaper-oracle.md`](../whitepaper-oracle.md), which remains
the plain-text source of the same content.

- **Status**: preprint; the publication venue will be announced in
  `PUBLICATIONS.md` in the repository root.

## Licence

The text and figures of the paper (`main.tex`, `sections/`,
`references.bib`, `figures/`, `diagrams/`, `tables/` and the compiled
`main.pdf`) are licensed under the
[Creative Commons Attribution 4.0 International licence](https://creativecommons.org/licenses/by/4.0/)
(CC BY 4.0): they may be shared and adapted for any purpose, provided
the paper is cited.  The build script (`CMakeLists.txt`) follows the
licence of the gtopt-dynamics core (`AGPL-3.0-or-later OR
LicenseRef-gtopt-commercial`, see `LICENSING.md` in the repository
root).

If the paper is later published in a journal, the version in this
directory remains the authors' preprint; the journal's typeset version
is not distributed here.

The author biography is only for the journal version: set
`\journalversiontrue` in `main.tex` (the default) to include
`sections/biographies.tex`.

## Directory Structure

```
docs/white_paper/
├── main.tex                  # Main document (includes all sections)
├── references.bib            # BibTeX bibliography (all entries real)
├── .latexmkrc                # Build configuration
├── README.md                 # This file
├── STYLE_GUIDE.md            # Writing style summary
├── sections/
│   ├── introduction.tex      # Section I
│   ├── literature_review.tex # Section II (state of the art)
│   ├── formulation.tex       # Section III (master–slave formulation,
│                             #   oracle interface)
│   ├── solution_methods.tex  # Section IV (initialization, DAE, integrators)
│   ├── architecture.tex      # Section V (ABI, model layer, trust, security)
│   ├── validation.tex        # Section VI (validation & verification)
│   ├── case_studies.tex      # Section VII (CEN TGOV5 case, case library)
│   ├── conclusions.tex       # Section VIII (conclusions & roadmap)
│   └── biographies.tex       # Author biography (journal version)
├── figures/                  # Raster images (PNG, PDF)
│   └── .gitkeep
├── diagrams/                 # Source diagrams (TikZ, Mermaid)
│   └── .gitkeep
└── tables/                   # Standalone table files (if needed)
    └── .gitkeep
```

## Compilation

### Using latexmk (requires TeX Live)

```bash
cd docs/white_paper
latexmk -pdf main.tex        # main.pdf
latexmk -C main.tex          # clean auxiliary files
```

### Using CMake
```bash
cmake -S docs/white_paper -B build-paper
cmake --build build-paper
# PDF at build-paper/main.pdf
```

CMake auto-detects tectonic (preferred) or latexmk.

### Manual compilation
```bash
pdflatex main
bibtex main
pdflatex main
pdflatex main
```

### On Overleaf
1. Upload the entire `docs/white_paper/` directory as a new project
2. Set `main.tex` as the main document
3. Overleaf will auto-detect the IEEEtran class and compile

## Figure TODO

No images are invented for this paper.  The two architecture diagrams
(`fig:master_slave` in `sections/formulation.tex` and
`fig:arch_layers` in `sections/architecture.tex`) are drawn natively in
TikZ from the engine's actual structure, as in the GTOpt white paper.
Figures that would show actual simulation output are pending and should
be generated from the repository's cases (never drawn by hand):

- Validation traces: OMIB / GENROU rotor angle and the Kundur two-area
  worst-machine angle against the PSS®E (PowerSimulationsDynamics.jl)
  and PowerFactory (TOPS) references (`cases/psd_omib`,
  `cases/psd_three_bus`, `cases/kundur_k2a`).
- REEC_B trace comparison against the OpenModelica/OpenIPSL reference
  (`cases/openipsl_reecb1`, test `CurrentLimitCircle`).
- TGOV5 of TER Andina U1: load-step response and the IEEEG1 reduction
  (`cases/cen_cta_tgov5`), once the CTA curves are digitized.

Until these are generated, the corresponding evidence is reported as
tables (`tab:accuracy`, `tab:reecb`, `tab:tgov5`) taken from the
validation record `docs/dae-validation.md` and the case READMEs.

## Notes for Collaborators

- Each section is in a separate `.tex` file under `sections/`
- Follow `STYLE_GUIDE.md` (the style of the GTOpt white paper)
- Use `\label{}` and `\ref{}` for cross-references
- Use `\cite{}` for citations; every `\cite` must exist in
  `references.bib`, and every entry must be real and verifiable
- The content source of truth is `docs/whitepaper-oracle.md`; status
  annotations ([shipped] / [in development] / [planned]) are reflected
  in the section text
