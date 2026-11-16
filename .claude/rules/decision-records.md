---
paths:
  - "decision/**"
  - "ideas/**"
---

# Decision records and ideas

- **A decision record captures motivation (why) and logic (what), never implementation (how).** No code blocks, no
  function signatures: code drifts and lives in the repository. Describe the algorithm in prose; an ASCII diagram
  of where something sits in a pipeline is fine.
- **A later change is a dated amendment** to the record it changes ("Amendment — YYYY-MM-DD: ..."), not a rewrite of the
  original reasoning. A record that is replaced says so in its status line and points to its successor.
- **No attribution.** State facts and corrections as standalone reasoning: no "community review", "forum feedback" or named
  contributors.
- **Evidence is cited by what anyone can find again:** a run folder (`test_runs/flights/<id>`), a tuning log, a datasheet
  section.
- **An idea (`ideas/IDEA-NNN-*.md`)** states the problem, what is known, and what a solution has to settle. Once decided
  and built, the outcome goes into a decision record, and the idea points to it.
