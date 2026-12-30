---
paths:
  - "bench/decision/**"
  - "bench/ideas/**"
  - "flight_controller/decision/**"
  - "flight_controller/ideas/**"
---

# Decision records and ideas

- **Each record and idea is in its owner's folder.** What is about the drone (control, motors, sensors on board, flight
  log) is in `flight_controller/`; what is about the bench (lever, encoder, preflight, running and judging a flight) is in
  `bench/`. One that touches both goes to the owner of the code it changes most.
- **Numbers are shared by both folders and never reused:** `DR-017` is one record wherever it is. A new one takes the
  highest number of the two folders plus one.
- **A decision record captures motivation (why) and logic (what), never implementation (how).** No code blocks, no
  function signatures: code drifts and lives in the repository. Describe the algorithm in prose; an ASCII diagram
  of where something sits in a pipeline is fine.
- **A later change is a dated amendment** to the record it changes ("Amendment — YYYY-MM-DD: ..."), not a rewrite of the
  original reasoning. A record that is replaced says so in its status line and points to its successor.
- **A record or idea that no longer applies to anything we have is deleted**, with the references to it. Git keeps it, and its
  number stays used.
- **No attribution.** State facts and corrections as standalone reasoning: no "community review", "forum feedback" or named
  contributors.
- **Evidence is cited by what anyone can find again:** a run folder (`bench/test_runs/flights/<id>`), a datasheet
  section.
- **An idea (`ideas/IDEA-NNN-*.md`)** states the problem, what is known, and what a solution has to settle. Once decided
  and built, the outcome goes into a decision record, and the idea points to it.
