# Round 6 (master) — Z video and English documentation before the public release

Production validated (report_C5, "Tour 5 bis"): U and Z, 6 parts each, 0 fault, 0 contact. The repository will be
published on GitHub (public). Everything must be in English, with French versions kept next to the English ones.
Vendor meshes (Amada, OnRobot) stay excluded from git.

## Agent A
1. `docs/cycle_Z.mp4` (+ `docs/cycle_Z.jpg`) like `cycle_U.mp4`, from the current working tree (not HEAD: the Z work is
   not committed yet), English captions. Re-render `cycle_U.mp4` with English captions too.
2. Translate your reports (`docs/report_A*.md`) to English; keep the French originals as `docs/report_A*.fr.md`.
Report: `docs/report_A6.md` (English).

## Agent B
1. `README.md` in English (presentation, the two parts U and Z with their numbers, cycle, video links, files,
   commands, credits and licences: Amada community model with unknown licence and OnRobot meshes are NOT in the
   repository and must be regenerated from the STEP files; UR, SICK, Werma, Rittal terms) and `README.fr.md` (French).
2. `CLAUDE.md` in English (keep the French as `CLAUDE.fr.md`), and the master's briefs/requests (`docs/brief_*.md`,
   `docs/requests_*.md`): English versions, French kept as `*.fr.md`. Your own reports likewise.
3. Comments / strings still in French in code and worlds: translate to English.
Report: `docs/report_B6.md` (English).

## Agent C
Translate your reports (`docs/report_C*.md`) to English, French originals kept as `docs/report_C*.fr.md`. Check that
logs and messages of your controllers are in English. Report: `docs/report_C6.md` (English).
