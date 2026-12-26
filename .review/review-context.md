# Code-review context

## Review target
- Repo: remote host `/home/admin/Documents/dj_main/XRToolKit` (git repo), fixed point = `HEAD` (commit `17209ca "gpt try add EDG"`).
- Changes under review are **uncommitted working-tree changes** there, restricted to `demo/`.
- A copy of the diff (`git diff HEAD`) is at `.review/diff.patch` (same for both sub-agents).
- Do NOT run git on the local workspace; it is a different, unsynced checkout. Read `.review/diff.patch`.

## Standards sources
No `CONTRIBUTING.md`, `CODING_STANDARDS.md`, or similar standards docs exist in the repo (searched). So only the smell baseline below applies. Tooling-enforced things (compiler warnings, etc.) are out of scope.

### Smell baseline (Fowler, Refactoring ch.3) — always judgement calls
- **Mysterious Name**: function/variable/type name doesn't reveal what it does/holds. → rename.
- **Duplicated Code**: same logic shape appears in >1 hunk/file. → extract shared shape.
- **Feature Envy**: method reaches into another object's data more than its own. → move method.
- **Data Clumps**: same few fields/params travel together. → bundle into one type.
- **Primitive Obsession**: primitive/string standing in for a domain concept. → small type.
- **Repeated Switches**: same switch/if-cascade on same type recurs. → polymorphism or shared map.
- **Shotgun Surgery**: one logical change forces scattered edits across many files. → gather what changes together.
- **Divergent Change**: one file/module edited for several unrelated reasons. → split.
- **Speculative Generality**: abstraction/params/hooks for needs the spec doesn't have. → delete/inline.
- **Message Chains**: long `a.b().c().d()`. → hide behind one method.
- **Middle Man**: class/function mostly delegates. → cut it.
- **Refused Bequest**: subclass/implementer ignores most of inherited behaviour. → composition.

Rules: repo standard overrides baseline; smells are labelled heuristic judgement calls, never hard violations.

## Spec / requirements (from the user's conversation; there is no separate spec file)
1. EDG node becomes the **default** launch mode (both arms) via `./run_teleop.zsh`; `use_edg:=false` reverts to the legacy `rc_ctrl_node`.
2. EDG mode must **power on and enable** the arms automatically, like the legacy mode.
3. Both modes had pose (6D) default on; after EDG motion problems the user agreed to a **minimal rollback**: remove `none_filter`, remove the 0.1 mm/cycle translation clamp, and set `use_rpy_ctrl` back to `false` (re-enable 6D later after verification).
4. Quest→arm direction mapping must be correct (user now reports it is correct).
5. **Arm must not make abnormal noise during motion** — this is the current open problem (user says: mapping OK, but the arm still makes obvious abnormal noise).
6. When orientation is enabled, position and orientation should move together.
7. `demo` must be self-contained (EDG SDK vendored under `demo/external_inputs/jaka_edg_sdk`), README quick-start covers all demo code, AMR default on, `./build.zsh` builds all nodes including the EDG node.
8. All changes must stay inside `demo/`.
9. Keep README concise.

## Runtime evidence — latest post-rollback EDG runs (17:50 and 17:52, used to find the noise cause)
Run config in the node logs: `use_rpy_ctrl` **false** (6D off), `servo_max_tran_step = 2.00 mm/cycle`, `timer_driven=on`, controller filter **not set** by the EDG path.
- No `edg_servo_p` errors, `errcode` 0, no alarm events, feedback valid on every row. Cadence p50 = 8.00 ms, p99 ≈ 9.5–10.9 ms (≈125 Hz). So the EDG transport itself is healthy.
- Right arm 17:50: `servo` rows 2937, `sent` rows 293 (≈10%), `incr |mm|` p50 0.166, p95 1.116, max 1.490; right arm moved ≈44 mm in Y. So position now follows.
- Within movement bursts: **avg 1.5 zero-increment `hold` rows between consecutive `sent` steps**; sent-to-sent gap p50 = 16 ms, p90 = 32 ms. The timer sends `servo_hold` (zero increment) whenever `servo_cartesian()` does not send.
- Joint feedback shows per-cycle delta **sign-flip rate**: J4 ≈ 35–39% (left 39%, right 35–38%); J5 high with tiny amplitude. Joint speeds modest (J4 ≤ ~26 deg/s).
- Legacy default-mode run (17:14) with the same bridge had no reported noise and used `servo_p`, message-driven (`timer_driven=off`), and `servo_move_use_carte_NLF(...)`.

## Key code facts (pointers)
- `rc_ctrl_node.cpp` current line ~1613: `robot.servo_move_use_carte_NLF(1500.0, 2500.0, 2800.0,1120.0, 1180.0, 1720.0);` is called **only in the non-EDG branch** of `bring_up_arm`. The EDG branch sets **no** filter (rollback removed `servo_move_use_none_filter(0)` from EDG bring-up and re-arm; an earlier 17:35 run had called `none_filter`, so controller filter state may be sticky).
- `SERVO_TRAN_DEADBAND = 0.5` mm: `servo_cartesian()` skips commanded increments below 0.5 mm and `hold_stream_callback()`'s EDG timer path then calls `servo_hold()` (zero increment). `servo_hold()` also calls `guard_accel.reset()`, so translation acceleration ramp restarts after every hold.
- `hold_stream_callback()` timer = 8 ms; EDG forces `servo_timer_driven = true`; the timer is the only caller of `servo_cartesian()` in EDG mode.
- `servo_move_use_none_filter` must not appear in the final code (minimal rollback).

## What we want from the review
Focus on what could plausibly cause the **abnormal audible noise** in the current EDG path (translation-only, 125 Hz timer-driven), plus any real standards/spec issues introduced by the diff. Be concrete and quote the diff.
