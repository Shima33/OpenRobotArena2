# OpenRA2Bench Results & Optimization Roadmap (Milestone 8.3)

## Test Hardware
- **CPU:** AMD Ryzen 7 5700X (8C / 16T)
- **GPU:** NVIDIA GeForce GTX 1080
- **RAM:** 32 GB DDR4

---

## Maximum Playable Robot Count by Target FPS

| Pack | 30 FPS | 60 FPS | 120 FPS | 240 FPS |
|---|---:|---:|---:|---:|
| **Stock RA2** | 512 | 340 | 220 | 176 |
| **DSL 2.1** | 170 | 90 | 59 | 49 |
| **RW2004** | 130 | 110 | 85 | 53 |
| **DSL 2.2** | 115 | 78 | 59 | 44 |
| **DSL-IRL 2.6** | 38 | 21 | 12 | 8 |

### Observations
- **WreckTangle 2 outlier:** Lag spiked noticeably whenever **WreckTangle 2** was in the match, skewing the `DSL 2.1` and `DSL 2.2` numbers downward.
  - Quick inspection of `AI/Team14/Bot5.bot` (*WreckTangle 2*, `337,042` bytes, present in `DSL 2.1`, `DSL 2.2 Reference`, and `DSL-IRL 2.6`): **`81` components / `81` placed parts** (`66` `Component`, `4` `SpinMotor`, `4` `Wheel`, `3` `Weapon`, `2` `Battery`, `1` `Chassis`, `1` `ControlBoard`).
  - `DSL-IRL 2.6` also ships a `16.85 MB` `WreckTangle`-named `.bot` (`AI/Team13/Bot1.bot`), likely due to an uncompressed skin texture.
  - Note: *WreckTangle 2* is also a useful single-bot stress case for profiling why high-part-count compound robots degrade physics narrowphase/contact cost disproportionately (lots of convex hulls/proxies in a single rigid body).

---

## Baseline Reference (Automated 512-Bot Audit, Post-`v0.8.2-m8` / `d9dbb5c`)
From `DSL-IRL 2.6\Arenas\Honey I Shrunk the Bots\shrunken.gmf` (`512/512` bots, `~3,369` bodies; full history in [`optimization_postmortem_m8.md`](optimization_postmortem_m8.md)):
- **`loadBotsMs`:** `11,263.93 ms` (down from `14,848.49 ms` pre-M8 polish)
- **`startDropMs`:** `1,718.20 ms` (down from `2,303.11 ms`)
- **`avgFps`:** `8.43` | **`low1Fps`:** `5.71` | **`avgMs`:** `118.59 ms`
- **Phase breakdown:**
  - `physics`: **`100.80 ms` (`85.00%`)**
  - `combat_fx`: **`5.82 ms` (`4.90%`)**
  - `draw_opaque`: **`7.00 ms` (`5.90%`, `6,509` draw calls)**
  - `draw_trans`: **`1.89 ms` (`1.59%`)**
  - `audio` / `rules` / `ai_*` / `pose_cull` / `hud_swap`: `< 1 ms` each

---

## Next Optimization Steps (Prioritized by Impact)

All steps preserve strict physics parity: **`kStepHz = 240`**, **`mNumVelocitySteps = 15`**, **`mNumPositionSteps = 3`**, **`mAllowSleeping = false`**, **`EMotionQuality::LinearCast`**. Every change should be tested **one at a time**, gated by `ra2_jolt_smoke.exe`, `5×` headless 128-bot stress (`0` hangs, `nanBodies = 0`), and `512`-bot `--bench 8`.

### 1. Physics (~100 ms / 85% of frame time — biggest lever)
1. **Optional AVX2 + FMA build of Jolt (`CMakeLists.txt`):**
   - Currently Jolt compiles with baseline SSE2 only (`USE_SSE4_1`, `USE_AVX`, `USE_AVX2`, `USE_FMADD`, `USE_LZCNT`, `USE_TZCNT` are all `OFF`) for Windows 7 SP1 / Core 2 compatibility.
   - Shipping an optional AVX2+FMA binary (or a small CPU-detecting launcher) speeds up narrowphase and constraint solving on modern CPUs (including Ryzen 5700X) with zero change to physics behavior.
2. **Lock-free / thread-local `ContactListener` accumulation:**
   - In dense pileups (and high-hull bots like *WreckTangle 2*), Jolt worker threads contend on `OnContactAdded` / `OnContactPersisted`.
   - Buffering contact events per worker and merging once inside `flushStepImpacts()` eliminates cross-thread contention inside `system.Update()`.
3. **Collision filtering & layer cleanup (`physics_world.cpp`):**
   - Replace `ArenaPairFilter`'s `std::unordered_set` lookup on hot broadphase pairs with a flat lookup/bitset.
   - Audit whether detached debris or non-colliding sub-parts can move to cheaper layers.
4. **Profile our own per-step C++ overhead (~12% of physics time):**
   - Re-measure `applyMagicDrive`, `stepFlatDrag`, `stepPowerPools`, `stepBurst*`, and `flushStepImpacts` with an env-gated profiler (`RA2_PHYS_PROF`) to trim the `~2 ms/step` spent outside `system.Update()`.
5. **Investigate *WreckTangle 2* specifically:**
   - Profile its hull/triangle count, compound shape size, and contact-pair count per step to see if complex multi-part DSL bots hit a pathological broadphase/narrowphase or `processCombatImpacts()` path.

### 2. Rendering (`draw_opaque` ~7–9 ms + `draw_trans` ~2–2.7 ms) & Load Time (~11.3 s)
- **`loadBotScene()` canonical-space yaw refactor:**
  - Currently `rebuildRumbleSpawns()` assigns each spawn a unique yaw that `loadBotScene()` bakes directly into both `SimHull.xyz` and `OpaqueBodyBatch` vertex buffers.
  - Refactoring `loadBotScene()` to build meshes and convex hulls in canonical bot-local space (applying spawn yaw only through the initial body rotation) unlocks three wins at once:
    1. **True GPU instancing (`rlDrawVertexArrayInstanced`)** across duplicate `.bot` designs (collapsing `~6,500` draw calls).
    2. **True `sharedHullShapes` + shared GPU mesh VAOs** (slashing `startDropMs` and RAM usage).
    3. **Template-cached + parallel CPU bot loading** (parsing each unique `.bot` once instead of 512 times, cutting `loadBotsMs` from `~11.3 s` down to a few seconds).

### 3. `combat_fx` (~5.6–6.2 ms/frame — nearly as large as opaque rendering)
- Profile inside `processCombatImpacts()` (`simtest/main.cpp`) for per-impact deform vertex scans, particle/spark bursts, and component detachment lookups under high contact rates (both 512-bot rumbles and high-part-count bots like *WreckTangle 2*).
