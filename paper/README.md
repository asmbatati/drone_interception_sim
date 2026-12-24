# Shaheen interception paper (draft)

IEEE conference-format (ICRA/IROS) draft comparing the three interception
method families — guidance strategies, FSM/BT mission heads over the pluggable
pipeline, and the RL policy — on the Shaheen benchmark scene. The numbers come
from the Gazebo-refereed campaigns in [`../BENCHMARKS.md`](../BENCHMARKS.md)
and the status in [`../../../ROADMAP.md`](../../../ROADMAP.md).

## Build

`IEEEtran.cls` and `IEEEtran.bst` are bundled, so no texlive-publishers install
is needed. From this directory:

```bash
pdflatex -interaction=nonstopmode main.tex
bibtex main
pdflatex -interaction=nonstopmode main.tex
pdflatex -interaction=nonstopmode main.tex
```

or just `make`. Output is `main.pdf` (5 pages as of this draft). `make clean`
removes the LaTeX aux files; `make distclean` also removes `main.pdf`.

## Files

- `main.tex` — the paper.
- `references.bib` — bibliography.
- `figures/` — result figures, copied from the `2026-11-16_b14_mocap` and
  `2026-11-04_b14_referee` campaign reports. Regenerate with
  `scripts/analyze_benchmark.py <campaign-dir>` and re-copy if the campaigns
  are re-run.
- `IEEEtran.cls`, `IEEEtran.bst` — bundled IEEE class and bib style.

## What still needs the owner (search the source for `TODO`)

- **Author list, affiliations, contact, acknowledgments.** The draft lists only
  Abdulrahman S. Al-Batati with a placeholder for co-authors/advisor and
  funding.
- **Lab-internal citations.** The `abdelkader2024d2dtracker` and `smarttrack2024`
  bib entries are placeholders — confirm the exact authors, venue, year, and
  DOI before submission. `towers2024gymnasium` also needs its full author list
  checked.
- **Framing choices.** Combined three-family paper vs. splitting the RL work
  into its own paper (Track C in the roadmap); the title and abstract assume the
  combined framing the owner chose.
- **Length.** Currently ~5 pages; trim or extend to the target venue's limit.

The draft deliberately reports the negative results (June PN orbiting after the
frame fix; RL not transferring to the faster target) as findings.
