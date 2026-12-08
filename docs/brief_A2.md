# Brief A2 (master) — press: decisions applied

*French original: [brief_A2.fr.md](brief_A2.fr.md)*

Decisions in the section "Master decisions" of CLAUDE.md; `layout.py` is up to date (`DIE_TOP_Z = 1.0925`,
`RAM_OPEN = 0.105`).
1. Option (c) of your request 0: shorten the punch so that the ram opens cleanly up to `RAM_OPEN` (+ 5 mm margin), full
   conversion from the STEP; check with `--ram-top` and `--check`.
2. Machine at its natural height (`DIE_TOP_Z = 1.0925`): no more feet under the floor.
3. Run `worlds/test_press.wbt` and `check_clearance.py` again.
4. Report `docs/report_A2.md` (same format). Warning agent C is not your job: the master does it.
