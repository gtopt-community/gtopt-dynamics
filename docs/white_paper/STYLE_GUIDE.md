<!-- markdownlint-disable MD026 -->
# Writing Style Guide — gtopt-dynamics white paper
<!-- markdownlint-enable MD026 -->

Summary of the style guide of the GTOpt white paper
(`docs/white_paper/STYLE_GUIDE.md` in the
[gtopt](https://github.com/gtopt-community/gtopt) repository), extracted
from published papers (IEEE Transactions on Power Delivery, IEEE KPEC,
Energy Procedia, IEEE PES General Meeting), for consistent authoring of
this paper and future gtopt-dynamics publications.

## Voice and Tone

- **Passive voice and impersonal constructions** throughout:
  "A master–slave decomposition is proposed…", "The engine is validated
  against…".
- Third-person references to own tools: "This paper presents
  gtopt-dynamics, …", never "we developed" or "our tool".
- Formal, technical, concise.  No colloquial language.

## Abstract Structure (6-part pattern)

1. **Context/motivation** — why the problem matters.
2. **Gap/challenge** — what is needed or what tradeoff exists.
3. **Contribution** — what this work does.
4. **Method summary** — how it works, key technical approach.
5. **Application/validation** — where it was tested, with quantitative
   scope.
6. **Results** — what was found, with numbers.

## Contribution Listing

- Formal `\enumerate` with each item as a complete noun phrase ending
  with a section cross-reference in parentheses:
  "A master–slave decomposition that embeds an RMS evaluator in a
  planner (Section~\ref{sec:formulation})."
- Close with "The remainder of this paper is organized as follows.
  Section~\ref{…} reviews…".

## Vocabulary Tendencies

- "novel" for new contributions; "heuristic" for algorithmic methods
- "tradeoff between … and …" for framing problems
- "is applied to" for validation/case studies
- status annotations: [shipped] / [in development] / [planned] reflect
  the repository truth and are stated explicitly in the text

## Formatting Conventions

- IEEE-style double-column journal format (IEEEtran, journal mode).
- Two-space sentence separation after periods in the LaTeX source.
- LaTeX `\texttt{}` for software names and code identifiers
  (`gtopt_dyn`, `libgtopt_oracle_stability.so`, `models.json`).
- SI units via `\SI{}{}` or manual `\,` thin-space notation; per-unit is
  declared with `\DeclareSIUnit{\pu}{p.u.}`.
- All equations numbered; referenced as~\eqref{eq:label}.
- Figures referenced as Fig.~\ref{fig:label} (IEEE style); tables as
  Table~\ref{tab:label}.
- booktabs tables (`\toprule`/`\midrule`/`\bottomrule`).

## Things to Avoid

- First person ("we", "our") — use passive or "this paper".
- Informal transitions ("So", "Now", "Let's").
- Overly long paragraphs without structure (break with `\paragraph{}`).
- Unexplained acronyms on first use.
- Empty adjectives without quantitative support ("significant" without
  a number).
- Invented references: every `\cite` must exist in `references.bib` and
  be real and verifiable; invented or "recalled from memory" citations
  are not acceptable.
- Invented results: a validation claim must trace to a case directory,
  `docs/dae-validation.md`, or a case README; pending comparisons are
  reported as pending (as done for the TGOV5 plot-level comparison).
