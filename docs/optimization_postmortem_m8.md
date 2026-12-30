# 512-Bot Optimization Pass — Postmortem (Milestone 8)

## Overview
During Milestone 8 prep we audited our worst-case scene — **512/512 bots** on `DSL-IRL 2.6\Arenas\Honey I Shrunk the Bots\shrunken.gmf` (`3,355–3,366` bodies, 16-core CPU) — while enforcing strict physics parity:
- **No mega-rumble solver scaling:** `kStepHz = 240`, `mNumVelocitySteps = 15`, `mNumPositionSteps = 3`, and exact rigid-body dynamics must remain unchanged.

Two exploratory optimization passes (**Pass 1** and **Pass 2**) introduced an **intermittent deadlock/hang** (`EXIT=-805306369` / `0xCFFFFFFF`, `STATUS_APPLICATION_HANG`). We rolled back the risky physics/Jolt changes, kept only verified low-risk wins, and shipped **Milestone 8.0–8.2** cleanly.

This note records what we measured, what broke, what remains suspect, and how to revisit optimization safely later.

---

## Clean Baseline (`shrunken.gmf`, 512/512 bots, `--bench 8`)
Two prerequisite fixes unlocked clean measurement first:
1. **`arena_script.cpp`:** Replaced `"import " + moduleName` with `py_import(moduleName.c_str())` so spaced arena script names (`Honey I Shrunk the Bots.py`) load cleanly.
2. **`main.cpp`:** Skipped the 3-second pre-match countdown when `--bench` is active (`other_wait` dropped from **`24.76 ms` (28.9%) → `0.01 ms` (0.01%)**).

Baseline numbers (`bench_512_shrunken_clean.txt`):
- **`loadBotsMs`:** `14,848.49 ms` | **`startDropMs`:** `2,124.12 ms`
- **`avgFps`:** `8.69` | **`low1Fps`:** `5.62`
- **`avgMs`:** `115.12 ms` (`p50=127.70`, `p95=161.52`, `max=177.93`)
- **`avgPhysSteps`:** `6.00` (pegged at `maxPhysSteps = 6`)
- **`avgDrawCalls`:** `6,510` | **`avgCulled`:** `256` | **`avgTransItems`:** `483`
- Phase breakdown:
  - **`physics`:** **`94.71 ms` (82.27%)** — ~88% of each step (`~14–17.5 ms`) is inside Jolt `system.Update()`
  - **`draw_opaque`:** `8.57 ms` (7.44%)
  - **`combat_fx`:** `5.59 ms` (4.85%)
  - **`draw_trans`:** `2.75 ms` (2.39%)
  - **`audio`:** `0.88 ms`, **`hud_swap`:** `0.84 ms`, **`rules`:** `0.57 ms`, **`ai_*`:** `0.91 ms`, **`pose_cull`:** `0.30 ms`, **`other_wait`:** `0.01 ms`

With `RA2_PHYS_PROF=1` (Pass 1, 512 bots):
- Steps 1–120: `avgStep=9.80 ms` (`active=3377/3415`), `jolt=8.35 ms`, `magicP1=0.89 ms`, `magicP2=0.04 ms`, `magicP3=0.21 ms`
- Steps 121–240: `avgStep=16.70 ms`, `jolt=14.33 ms`
- Steps 241–360: `avgStep=19.91 ms`, `jolt=17.57 ms`

---

## What Went Wrong (Symptom & Evidence)
After Pass 2, **intermittent freezes/hangs** appeared in both windowed and headless runs:
- **Windowed 512-bot `--bench 8`:** Exited with **`EXIT=-805306369` (`0xCFFFFFFF` = `STATUS_APPLICATION_HANG`)** mid-run without writing the benchmark output file.
- **Headless 512-bot (`--headless 4`):** Froze at **`CPU=17.11 s`, `RAM=1.71 GB`** for >120 s (wall clock kept advancing while CPU time stayed completely flat — a true deadlock/wait stall, not a slow loop).
- **Headless 128-bot / 256-bot stress tests:**
  - `bots=128`: hung at `CPU=11.92 s`, `RAM=508 MB` (and `CPU=10.02 s`, `RAM=511.2 MB` on run 7/7 in repro).
  - `bots=256`: hung at `CPU=17.72 s`, `RAM=889 MB`.
  - Meanwhile, other runs at `128` and `512` bots succeeded cleanly with `nanBodies=0`.
- **Single hang caught by `RA2_HANG_TRACE`:**
  - `[HANG_TRACE] STUCK at step=317 stage=doneStep` (`CPU=7.94 s`, `RAM=505.6 MB`, run 15/15).
  - This proved the stall occurred **outside** `PhysicsWorld::advance()` — i.e., **between** physics steps in the main loop (`processCombatImpacts()`, `pollZones()`, `stepAiBatch()`, or script/rules). Both `pollZones()` and `stepAiBatch()` share Jolt's `parallelBarrier` via `physics->parallelFor()`.

### Why We Didn't Notice Immediately
- `ra2_jolt_smoke.exe` passed **`135/135`** in both Pass 1 and Pass 2.
- The deadlock was **probabilistic** (~1 in 7 to 1 in 15 at 128 bots, higher at 256–512 bots), so single runs could pass by luck.

---

## Changes Made & Risk Classification

### Rolled Back (Most Suspect First)
1. **Dynamic `bi.SetMotionQuality()` switching in `stepFlatDrag()` + selective `LinearCast`** (`physics_world.cpp`)
   - *Risk:* **Highest.** Flipped non-weapon bodies between `Discrete` and `LinearCast` on the fly during simulation (and re-called `SetMotionQuality()` in `rebuildDynamicCompound()`) while hundreds of bodies were actively colliding.
   - *Payoff:* Modest; did not meaningfully address `jolt=17.57 ms/step`.
2. **`s.mAllowSleeping = true` + `ActivateBody()` calls + `chassisWakeScratch`** (`physics_world.cpp`)
   - *Risk:* **High.** Changed Jolt island formation and sleep/wake transitions across 3,400+ interacting bodies (`setWheelDrive`, `setHingeMotor`, `addDynamicCompound`).
   - *Payoff:* **Near zero** on 512-bot `shrunken.gmf` — **`3,377 / 3,415` bodies stayed active** because nearly all bots are constantly driving or colliding.
3. **1-hull `StaticCompoundShape` unwrapping** (`buildCompoundShape`)
   - *Risk:* **Moderate.** Changed runtime shape type (`CompoundShape` → raw `ConvexHullShape`/`BoxShape`), altering sub-shape ID semantics anywhere contacts/raycasts/rebuilds inspect shapes.
   - *Payoff:* Very small.
4. **`sharedHullShapes` cache** (`buildCompoundShape`)
   - *Risk:* **Low–Moderate.** Shared immutable `RefConst<Shape>` pointers across duplicate bot slots (201 unique `.bot` files across 512 slots), clearing the entire map past `8,192` entries.
   - *Payoff:* Saves load time and RAM; negligible runtime impact.
5. **`optimizeBroadPhase()` in `startDrop()`** (`physics_world.hpp/.cpp`, `main.cpp`)
   - *Risk:* **Low–Moderate.** One-time broadphase rebuild right before physics starts; ran in Pass 2 right before hang frequency jumped.
   - *Payoff:* Minor first-step broadphase tightening.
6. **Diagnostic tooling removed:** `RA2_PHYS_PROF` and `RA2_HANG_TRACE` watchdog.
7. **Other reverted item:** `sortIdx` indirection in `opaque_batcher.cpp` (regressed `draw_opaque` in Pass 1).

### Also Found Along the Way (Minor Regressions Fixed Before Rollback)
- In Pass 1, adding redundant `bi.IsAdded(bid)` and `bi.IsActive(bid)` calls before `BodyLockWrite` inside `stepFlatDrag()` turned 1 lock into 3 locks per body (`drag` jumped `0.07 → 0.17 ms/step`). Fixed back to a single `BodyLockWrite` before Pass 2.

---

## Kept (Verified Low-Risk Wins)
None of these touch Jolt body state, shapes, broadphase, or threading:
- **`sGmfCache`** (`src/scene/bot_assembly.cpp`): mutex-guarded GMF cache (size + mtime validated, capped at `2048`).
- **`botMassCache` + `botMassDirty`** (`src/sim/physics_world.cpp`): caches attached total robot mass per slot instead of locking all 3,362 bodies every step (`magicP2` cut **2.6×**, `0.13 → 0.05 ms/step`).
- **Splash redraw throttle (`100 ms`)** (`simtest/main.cpp`): avoids per-bot swap stalls during `loadAllActiveSlots()`.
- **`deformFlushCursor` cap (`8/frame`)** (`simtest/main.cpp`): spreads chassis deform mesh uploads across frames.
- **`static thread_local` scratch buffers** (`simtest/main.cpp`): eliminates per-frame heap churn in `processCombatImpacts()`.
- **Batched `BLEND_ADDITIVE` / `BLEND_ALPHA` transitions** (`simtest/main.cpp`): cuts state switches across transparent draw items.
- **`O(nTris)` quantized-UV island hash** (`simtest/chassis_decals.hpp`): replaces `O(nTris²)` UV island builder.
- **Direct `rlSetUniform`** (`simtest/opaque_batcher.cpp`): skips raylib `SetShaderValue` wrapper overhead.

### Verified Results After Rollback + Low-Risk Batch
- **Rollback-only check:** `ra2_jolt_smoke.exe` **`135/135`**, 128-bot headless stress **`15/15`, `hangs=0`, `nanBodies=0`** (avg `~7.35 s` wall).
- **Low-risk batch check:**
  - `ra2_jolt_smoke.exe`: **`135/135` passed, `0` failed, `0` skipped**.
  - 128-bot headless stress: **`15/15`, `hangs=0`, `nanBodies=0`**, avg wall time **`~7.35 s → ~5.92 s` (−19%)**.
  - 512-bot windowed `--bench 8` (`bench_512_shrunken_lowrisk.txt`, `EXIT=0`):
    - **`loadBotsMs`:** `14,848.49 ms →` **`12,861.82 ms` (−13.4%)**
    - **`p50Ms` (median):** `127.70 ms →` **`120.15 ms` (−5.9%)**
    - **`avgFps` / `avgMs`:** `8.69` / `115.12 ms` → `8.28` / `120.72 ms` *(flat — within random rumble collision variance, since `physics` is still ~80% of the frame)*

---

## Key Process Lessons
1. **Never bundle multiple Jolt/threading changes in one pass.** Because Pass 1 & 2 bundled `mAllowSleeping`, `SetMotionQuality`, `sharedHullShapes`, 1-hull unwrapping, and `optimizeBroadPhase` together, isolating the exact culprit required a full rollback.
2. **Stress-test headless at scale before trusting a change.** `ra2_jolt_smoke.exe` alone cannot catch probabilistic 128–512 bot deadlocks. Every Jolt/threading change must pass **15–20 consecutive headless 128-bot runs** (plus a 512-bot check) with **`0` hangs** before moving on.
3. **Keep `RA2_HANG_TRACE` handy as a scratch diagnostic** (and extend it to stamp `pollZones`, `stepAiBatch`, `processCombatImpacts`, and `arenaScript.step` — not just stages inside `PhysicsWorld::advance()` — since our hang occurred at `stage=doneStep`).
4. **Always compare `main.cpp` loop bottlenecks before micro-optimizing Jolt.** With exact `240 Hz` and `15/3` iterations locked, `mAllowSleeping` can't help when `99%` of bodies stay awake.

---

## Safe Next Steps When Revisiting Optimization
Test **one change at a time**, gated by `ra2_jolt_smoke.exe` + 5× headless 128-bot stress + 512-bot `--bench 8`:

---

## Follow-Up Audit Results (Post-`v0.8.2-m8`, Uncommitted)

### Proven Root Cause of the M8 Pass 1/2 Deadlock
The earlier hypothesis that `parallelBarrier`, `mAllowSleeping`, or `optimizeBroadPhase()` might be causing the `stage=doneStep` hang was **incorrect**. A line-by-line audit proved the exact root cause:
- In Pass 1/2, `PhysicsWorld::rebuildDynamicCompound()` held a **`BodyLockRead`** on `bid` and called `bi.SetMotionQuality(bid, EMotionQuality::LinearCast)` **inside** that lock scope.
- Jolt's `BodyInterface::SetMotionQuality()` (`BodyInterface.cpp:895-900`) acquires a **`BodyLockWrite`** on the same `bid` → deterministic single-thread **self-deadlock** whenever a weapon-bearing compound body fractured during `processCombatImpacts()` (`stage=doneStep`).
- Jolt's `JobSystemWithBarrier`, `JobSystemThreadPool`, `Semaphore`, and our `parallelFor`/`parallelBarrier` have **no deadlock bug**.
- Jolt (`PhysicsSystem.cpp:1563-1577`) already skips CCD automatically for slow `LinearCast` bodies, so dynamic `SetMotionQuality()` switching is unnecessary.

### Changes Tested One-by-One (Physics Parity Locked)
All runs used `DSL-IRL 2.6\Arenas\Honey I Shrunk the Bots\shrunken.gmf` (`512/512` bots, `3,351–3,369` bodies, `kStepHz=240`, `mNumVelocitySteps=15`, `mNumPositionSteps=3`, `mAllowSleeping=false`, `EMotionQuality::LinearCast`):

| Step | Change | `loadBotsMs` | `startDropMs` | `avgFps` | `low1Fps` | `avgMs` | `p50Ms` | `physics` | `draw_opaque` | `avgDrawCalls` | 512 Headless | 128 Stress (5×) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | Baseline (`v0.8.2-m8`) | 13,034.82 | 2,303.11 | 8.46 | 5.58 | 118.19 | 127.51 | 96.62 | 9.23 | 6,650 | 20,853 ms | — |
| 1 | `RA2_PHYS_WORKERS=15` (`hw-1`, **kept**) | 12,555.99 | 2,016.76 | 8.21 | 5.21 | 121.83 | 134.80 | 100.62 | 9.32 | 6,939 | 19,813 ms | — |
| 1 | `RA2_PHYS_WORKERS=11` | 12,683.92 | 1,971.60 | 7.78 | 4.81 | 128.57 | 123.98 | 107.76 | 8.99 | 6,106 | 20,276 ms | — |
| 1 | `RA2_PHYS_WORKERS=7` | 12,530.77 | 1,998.51 | 7.12 | 4.35 | 140.51 | 141.53 | 119.61 | 8.83 | 6,414 | 23,111 ms | — |
| 1 | `RA2_PHYS_WORKERS=5` | 12,465.65 | 1,999.98 | 6.08 | 3.56 | 164.53 | 172.48 | 143.03 | 9.47 | 6,400 | 25,126 ms | — |
| 1 | `RA2_PHYS_WORKERS=3` | 12,202.13 | 1,948.64 | 5.32 | 3.15 | 187.80 | 177.38 | 163.59 | 10.68 | 6,680 | 31,380 ms | — |
| 2 | `optimizeBroadPhase()` in `startDrop()` (**kept**) | 12,256.14 | 1,969.92 | 8.38 | 5.91 | 119.28 | 129.47 | 99.69 | 8.59 | 6,508 | 19,384 ms | `5/5`, 0 hangs (`5,478–6,695 ms`) |
| 3 | Dedicated `opaqueShader` (`kOpaqueVs`, `matViewProj` uploaded once/frame, **kept**) | 12,112.68 | 1,919.31 | 7.84 | 4.95 | 127.50 | 130.75 | 107.50 | 8.65 | 6,726 | — | — |
| 4 | `findTexture()` path lookup cache (`gTexPathCache`, cap 8,192, **kept**) | **11,263.93** | **1,718.20** | **8.43** | **5.71** | **118.59** | 132.43 | 100.80 | **7.00** | 6,509 | **19,366 ms** | `5/5`, 0 hangs (`5,377–6,308 ms`) |

### Key Takeaways
1. **Worker count (`RA2_PHYS_WORKERS`):** `W=15` (`hw - 1`) beat every lower worker count (`11`, `7`, `5`, `3`) monotonically on both headless and windowed 512-bot runs. Kept `hw - 1` as default plus optional `RA2_PHYS_WORKERS` override.
2. **`optimizeBroadPhase()` alone:** Safe once `SetMotionQuality()` self-deadlock was gone — `ra2_jolt_smoke` `135/135`, 5× 128-bot stress `5/5` (`0` hangs, `nanBodies=0`), 512-bot headless `19,384 ms` (vs `19,813 ms` W=15 / `20,853 ms` baseline).
3. **`kOpaqueVs` (`matViewProj` once per frame):** Eliminated per-draw `MatrixMultiply(cmd.matModel, matViewProj)` and `mvp` uniform upload; `draw_opaque` improved from `9.23 ms / 6,650 calls` (`1.388 µs/call`) to `8.65 ms / 6,726 calls` (`1.286 µs/call`, ~7% faster per call) in Step 3 and `7.00 ms / 6,509 calls` (`1.075 µs/call`) in Step 4 (note `draw_trans` also dipped `2.55 → 1.89 ms` in Step 4, so part of that drop reflects frame/GPU variance). Visual check (`HW - Avalon`, `boxarena.gmf`) was clean with zero shader warnings/errors.
4. **`findTexture()` path cache:** Cut `loadBotsMs` from `12,112.68 → 11,263.93 ms` (**−848.75 ms / −7.0%** vs Step 3; **−1,770.89 ms / −13.6%** vs Step 0) and `startDropMs` to `1,718.20 ms` (**−25.4%** vs Step 0). *(Note: OS filesystem cache warmup likely explains part of the Step 0 → Step 3 `loadBotsMs` drift from `13.03 s → 12.11 s`; Step 4's drop vs Step 3 is the clean incremental cache win.)*
5. **Why `sharedHullShapes` and naive `OpaqueBodyBatch` GPU instancing were skipped:** `rebuildRumbleSpawns()` (`main.cpp:693`) assigns each of the 512 spawns a unique yaw angle that `loadBotScene()` (`scene_loader.cpp:2585-2595`) bakes directly into both `SimHull.xyz` and `GpuPart::model.transform` (baked into `OpaqueBodyBatch` vertices). Without refactoring `loadBotScene()` to separate spawn yaw from local mesh/hull space, naive geometry hashing or VAO sharing gets `~0%` cache hits across 512 spawns.
6. **Bottom line:** Total steady-state `avgFps` stays flat around **`~8.4 FPS`** because `physics` (`~100 ms / 85%` of frame time) dominates at locked `240 Hz` + `15/3` iterations with `~99%` active bodies. Further big FPS gains require either refactoring `loadBotScene()` to unlock true GPU instancing (cuts the `~7–9 ms` `draw_opaque` slice) or optimizing Jolt/magic-drive per-step CPU cost without reducing solver fidelity.
