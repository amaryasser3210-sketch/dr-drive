# Milestone Tracker

Live status of milestones (see `HANDBOOK.md` §14).

| ID | Target | Milestone | Status |
|---|---|---|---|
| M0 | 17 Nov 2026 | Kickoff: repo + workspace + responsibilities + BOM | 🟡 in progress — repo pushed ✅, BOM issued ✅; §13 names still placeholders; workspace built locally but uncommitted |
| M1 | 22 Nov 2026 | Robot model in Gazebo; TF valid; interfaces build; HW ordered | 🟡 in progress — interfaces build reported (uncommitted), HW ordered ✅; no robot model, no TF tree |
| M2 | 29 Nov 2026 | Task 1 closed-loop in sim | 🟡 in progress — **target 29 Nov passed**; no work started |
| M3 | 06 Dec 2026 | Task 1 pass in sim; chassis assembled; sensors streaming | 🟡 in progress — **target 6 Dec not met**; only BOM/procurement done, no sim pass, chassis, or sensor streams |
| M4 | 14 Dec 2026 | Task 1 + Task 2 pass in sim (lane following, avoidance, lane switching, return) | ⬜ not started |
| M5 | 22 Dec 2026 | Both tasks pass on hardware | ⬜ not started |
| M6 | **25 Dec 2026** | **Submission** | ⬜ not started |

Legend: ⬜ not started · 🟡 in progress · ✅ done · 🔴 blocked

## Change log
- 17 Nov 2026 — tracker created.
- 06 Dec 2026 — W3 close / M3 target date. Recorded actual status, not plan: hardware BOM issued and parts
  ordered; ROS2 workspace + `amr_interfaces` build reported but **not committed to this repo** (no
  `package.xml` or `.msg` in the tree); no modeling, perception, localization, control, or testing work
  started. M2 and M3 targets slipped. `HANDBOOK.md` §14/§15 updated to match (version 1.2).
- 08 Dec 2026 — Delivery compressed to two working blocks. **W4 (8–14 Dec)** is the simulation completion
  sprint and must close both tasks in Gazebo; **W5 (15–25 Dec)** covers hardware bring-up/validation,
  freeze, report, video, and submission. M4 moved to 14 Dec and M5 moved to 22 Dec; M6 remains 25 Dec.
  `HANDBOOK.md` §14/§15/§16 updated (version 1.3).
