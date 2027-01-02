# Spinner Physics Research Notes (Milestone 8.5 Item #7)

**Status:** Complete & verified (Milestone 8.5 — 2 Jan 2027). Ghidra audit, spinner throw/restitution calibration, retail `SpinMotor` audio pitch (`0x004f5b50`), and 8-match BBEANS 2/4/6 reference comparisons are all complete and playtest-verified.

**Symptom reported:** *"Dual perms seem underpowered, and in fact spinners in general lack their throwing force and seem to be stopped very easily."*

---

## 1. SpinMotor Electrical Drain (`0x004f59c0`)

- Retail RA2 computes SpinMotor electrical consumption as:
  `outElec = -(float)abs(*(int*)(this + 0x298)) * dt` (`-100.0f/s` max), completely ignoring `.txt` `elecMaxInOutRate` (for example, DSL 2.2 / 2.6 `dualperm.txt` lists `elecMaxInOutRate = -3094`).
- OpenRA2 (`Engine/simtest/scene_loader.cpp:2467`) already caps `SpinMotor` electrical drain to `100.f/s`.
- **Conclusion:** Dual Perms are **not** browning out on battery charge.

---

## 2. `HingeController` Torque & Target Velocity

| Address | Function | Verified Behavior |
|---|---|---|
| `0x004810e0` | `HingeController::SetPowerSettings` | `maxTorque = gain * 40.0f` (`_DAT_006a69f8 = 40.0f`) |
| `0x00481450` | `HingeController::Step` | Target velocity `-(dir * 0.01f * maxVel)` truncated via `__ftol()`, forwarded to Havok hinge motor via `0x004815c0` (`+0x10 = maxTorque`, `+0x14 = targetVel`) |
| `0x005257a0` | Havok `HingeConstraint` ctor | Sets `+0x9c = 1.0f` |
| `0x00534480` | Havok constraint solver | Runs 4 PGS iterations (`relaxation = [1.0, 1.0, 1.0, 0.8]`) at `60 Hz` |

Derived retail `maxTorque` values from `.txt` `power = <maxVel> <gain>`:

- `dualperm.txt` (`power = 200 68`) → `maxTorque = 2720 N·m`
- `perm.txt` (`power = 200 30`) → `maxTorque = 1200 N·m`
- `ztek1.txt` (`power = 36 24`) → `maxTorque = 960 N·m`
- `ztek2.txt` (`power = 36 48`) → `maxTorque = 1920 N·m`

---

## 3. OpenRA2 vs. Retail Discrepancies (Calibration Levers)

1. **`ra2EffectiveSpinSpeed()` high-RPM compression (`Engine/src/sim/physics_world.hpp:26-31`)**
   - Current formula for `mag > 35`: `35 + 0.41 * (mag - 35)`.
   - Compresses `200 rad/s` (Dual Perm / E-Tek / Perm) down to **`102.65 rad/s`** (`0.513×` angular speed → **`0.263×` rotational kinetic energy**, since $E = \frac{1}{2}I\omega^2$).
   - Lower-speed motors (`<= 35 rad/s`, e.g., Z-Tek) are uncompressed (`1.0×`), disproportionately nerfing high-RPM spinners like Dual Perm.

2. **Hardcoded `s.mRestitution = 0.2f` on robot dynamic compounds (`Engine/src/sim/physics_world.cpp:1644`)**
   - Retail Havok `RigidBody` ctor (`0x0051f8c0`) defaults `+0x194` (`elasticity`) = `0.2f` and `+0x198` (`friction`) = `0.5f`.
   - Retail GMF loader `FUN_004afa20` (`0x00414190` / `0x004afce0`) explicitly loads per-body `elasticity` and `friction` for **every** rigid body.
   - OpenRA2 currently forwards GMF `b.elasticity` on arena bodies (`Engine/simtest/scene_loader.cpp:1497, 2084`), **not** on robot parts, which strips higher weapon/armor restitution values.

3. **240 Hz vs. 60 Hz contact & impulse stall behavior**
   - Jolt's higher substep rate, contact restitution combine mode, and velocity solver step count can bleed spinner angular velocity across repeated micro-contacts differently than Havok's 4-iteration 60 Hz PGS solver.

---

## 4. Implemented Calibration & Audio Parity (Milestone 8.5)

All changes were verified via `physics/spinner_throw_restitution_and_stall_resistance`, `audio/dsp_and_compressor`, and live playtest:

1. **`ra2EffectiveSpinSpeed()` high-RPM slope raised (`Engine/src/sim/physics_world.hpp`)**
   - Above `35 rad/s`, slope raised from `0.41 → 0.68` (`200 rad/s → 147.2 rad/s`), restoring competitive high-RPM kinetic energy without breaking low-speed motor parity.
2. **Per-subshape GMF `elasticity` & Havok restitution combine (`Engine/src/sim/physics_world.{hpp,cpp}`, `Engine/simtest/scene_loader.cpp`)**
   - Forwarded per-subshape GMF `elasticity` via `HullPart::restitution = -1.f` sentinel → `FrictionMaterial` → `SetCombineRestitution(sqrt(r1 * r2))`, matching Havok's geometric-mean combine.
   - Set retail `0.2f` default restitution on `addStaticBox` / `addStaticMesh` so floor bounces do not multiply against Jolt's `0.0f` default.
3. **Fast-spinner tangential friction cap (`Engine/src/sim/physics_world.cpp`)**
   - In bot-vs-bot contacts on unlimited non-wheel `SpinMotor` sub-bodies spinning at `>= 40 rad/s`, capped `mCombinedFriction` down to `0.12f` to prevent artificial micro-contact stall drag.
   - *Rejected experiment:* `mInvInertiaScale = 0.42f` + `max()` restitution combine over-threw targets (`17.09 m/s`) during playtest and was removed.
   - Resulting unit test metrics (`physics/spinner_throw_restitution_and_stall_resistance`): `bounceLo=0.32 bounceHi=0.56 preW=103.1 minW=34.5 throwSpd=10.94`.
4. **Ghidra-verified retail `SpinMotor` audio pitch (`0x004f5b50`, vtable `0x006ab284`)**
   - Exact formula: `pitch = 0.50f + 0.50f * (omega / ratedMaxSpeed)` — wired into `audio_dsp.hpp`, `match_audio.cpp`, and Bot Lab live preview (`simtest/main.cpp`).
   - Also fixed the stale Bot Lab guard (`if (ws.tab != WorkshopState::Tab::Wiring) stopWorkshopWiringAudio();`) so motor audio continues smoothly across all non-Test tabs.

---

## 5. BBEANS 2 / 4 / 6 Reference Calibration

Using the local `DSL 2.1 - BBEANS` install (`191` `.bot` files + `Arenas\bbeans\bbeans{,2}.gmf`), 8 classic matches from BBEANS 2, 4, and 6 were downloaded, reviewed, and compared against 30-second headless OpenRA2 simulations:

- `final2`, `Mako_T1`, `Enfilad3_HazCon`, `HazCon_Diarrhea`, `final6`, `Bane_Death`, `Death_Acornia`, and `Acornia_Violation` (`Acornia 3`, `Team30\Bot3.bot`).
- **Results:** **8/8** runs completed with `exit=0`, `nanBodies=0`, zero Havok explosions, and matching throw height, damage pacing, and motor audio pitch.
