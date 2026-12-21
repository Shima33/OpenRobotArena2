# RA2 Engine Rebuild – the plain-English plan

*(Companion to `ENGINE_SPEC.md`, which has the technical detail. Read this one first.)*

## What we're building
A brand-new Robot Arena 2 game engine, written in modern C++, that:
* **Reads your existing RA2 game files** (robots, components, arenas) – we ship none of the original art or code.
* Uses **Jolt Physics** instead of Havok, so bots stop randomly "exploding" and we're no longer limited to **4 bots**.
* Gets built in this order: **viewer → combat → Bot Lab**.

## What we've already cracked (the "decompile" is basically finished)
| Thing | What it is | State |
|---|---|---|
| `.cfz` files | Zip-like archives holding components and UI art | ✅ fully readable |
| `.gmf` | 3D models **and** their physics (joints, motors, collision shapes) | ✅ all 180 files read perfectly |
| Component `.txt` | Stats for every part (hitpoints, power, grip, weapons…) | ✅ all keys understood (one called `frequency` is a mystery, and doesn't matter) |
| `.bot` | A saved robot: chassis shape, parts, wiring, key bindings | ✅ all 331 stock + DSL bots read perfectly; a few minor fields still unnamed |
| Arenas | Model, AI "map" grid, hazards, cameras, start points | ✅ understood |
| `Scripts` | Python code running menus, arenas, AI | ✅ understood; we'll port it, not reuse it |

Our Python tools in `Engine\tools` double as living documentation – the new C++ code will be tested against them.

## Combat (solved in M3)
All core combat formulas (impact damage, surface-area armor, internal spill damage, HP degradation, fracture/detachment, and `critHits` destruction) were extracted via Ghidra and implemented in **M3** — see `docs\combat.md` and `docs\damage_formula_research.md`. The **Milestone 4.5** Ghidra verification pass (hinge axis/torque scaling, Bot Lab exact weight formula, `Arena::vt[6]`, FlexTop dashpot, Cheatbot2 specs, and remaining `.bot`/GMF fields) is also complete.

## Where we're up to (last updated 21 Dec 2026)
**M0, M1, M2, M3, M4, M4.5, and M5 are done!** The C++ code in `Engine\` loads, simulates, battles, runs live arena scripts, and plays full audio using the original files (plus DSL 2.1 & Starcore mod packs) across `ra2_viewer` and `ra2_simtest`:
* **Bots, actuators & calibration:** Stock, DSL, and custom bots assemble and simulate cleanly — including `master` transforms, `Axle_M`-canonicalized `SpinMotor`/`ServoMotor`/`AxleMount` hinge axes (fixing Z-Tek & 34/67 DSL motors whose raw `Hinge01.axis` was exported flipped), `.bot` `orientation` nose fallback for custom bots, sideways/end-cap `BurstMotor` axles (`BurstStart` impact locking + `1.5 s` reset duty cycle + low-battery droop), `ServoMotor` (`Whipper`), `BurstPiston`/`ServoPiston`, and `CarSteering` (`Sentinel` / `BEAR`).
* **Arenas, physics & navigation:** every stock arena loads, renders, and collides accurately — single-sided volumetric shells & enclosing-shell inward orientation, Compressor dynamic `deathY`, and a multi-layer **2.5D NavGrid** (ramp-centerline routing, curb/edge avoidance, drop limits, hazard avoidance, dynamic dead-bot avoidance around pileups, and geometry-validated Rumble spawn placement).
* **Combat, visual FX & destruction (`M3`):** Ghidra-verified impact damage (`10 dmg` deadzone, edge-normal clamping, per-pair contact spam filter, calibrated mass), surface-area armor & internal component spill damage, exponential battery & linear air power models (`status_meters.tga` HUD + horizontal `critHits` traffic lights & `0 HP + 3 hits` destruction), 50%-floor HP degradation, ~25%-tuned recursive component fracture & loose `Arenium` debris (with wheel-only detachment keeping motor axles attached to their parent motor and transferring axle damage into the motor), welded visual chassis denting (pinned baseplate, match-time subdivision + rest-position distance evaluation so underside popup hits balloon the top panel upward, and hidden internal parts unless `C` is toggled), sparks/chips/smoke particles, coalesced damage popups with Rumble opacity scaling, procedural crit electric arcs, and UV-masked chassis combat decals.
* **Live mod-pack AI & teams (`M3`):** live parsers for `<assets>/AI/Teams.txt`, `<assets>/AI/Bindings.py` (with `math.pi` arithmetic, multi-line tuples, duplicate keys), and declarative `AI/*.py` class profiles + inheritance (`Omni`, `Frenzy`, `SwitchWep`, `Topknot`, `Dual`, `FBS`, `EcoOmni`, etc.), verified across Stock (`45/45`), DSL 2.1 (`125/125`), and Starcore (`120/120` + `127` profiles).
* **Sound, audio, Options UI & release polish (`M4`):** `AudioEngine` on raylib/`miniaudio` (auto-upgrading 8-bit WAVs to 16-bit for seamless streaming, bypassed in `--headless`, and protected by a lock-free master-bus dynamic compressor/soft-limiter instead of a hard voice cap); uniform-gain speed/battery-linked `motorsound` loops, `firesound`, log-scaled `damagesounds` (±2% pitch, plus `chassis_plast/alum/steel/tit.txt` playing prominently alongside weapon SFX with a dedicated chassis cooldown per `Chassis::vt[27]` parity), `frc_generic1/2/4/5` (unused `frc_generic3.wav` omitted), `critical_hit` + `zapped_1..3`, and gentle arena-scale 3D spatialization; 6-tier `CrowdAudioDirector` (`LoudCheer`-only `chant.wav`/`stompstompclap.wav`, bored heckling) and Priority `AnnouncerQueue` (`Arena_*`/`Intro_*`/`Ready_*`/`Begin_*`/`End_*`, with retail-unused `Misc_*` combat callouts omitted and hazard lines saved for M5); 3-second `"COMPETITORS READY!"` countdown (`match_countdown.wav` → `match_countdown_high.wav` → `Begin_*`), optional skippable Arena Introductions (`Sounds/intro_music/`), Menu Music (`Enter the Battlefield.mp3`), KOTH per-10-point `start_scoring.wav` (`stop_scoring.wav` omitted), and uniform `button_click.wav` UI pips; stock-styled **Options** dialog (Video + Audio with 4 independent sliders: Sound Effects, Music with `droneloop.wav` fade preview, Crowd Noise, Announcer) and in-match `ESC` Pause menu backed by isolated `openra2.cfg` (50% `-2000` defaults, `u^2.5` taper), `F7` auto-rotate rebind, and hidden-by-default Windows console (`/SUBSYSTEM:WINDOWS`, `--console` / `RA2_CONSOLE=1` opt-in).

**Current focus:** Move into **M6 – Bot Lab** (chassis editor, component placement/wiring, `.bot` saving, and Cheatbot2 components).

* **Live arena scripting, hazards & VFX (`M5`):** Embedded **PocketPy v2.2.1** (`ra2py`) runs stock (`12/12`) and custom/DSL (`10/10`) `Arenas/*.py` scripts directly — covering `Spikes`, `Saws`, `HellRaiser`, `PitSlider`, `Hammer`, `Smasher`, `TrapDoor` (+ Parking Lot's 25 cinderblocks), `ClawTop` claws, `FlexTop` spring platform (Ghidra-verified `200 * strength` stock dashpot, tuned to a playable `1.4x` `strength * 280`, `0.38 rad` max tilt), shared additive `Fire` flame jets (`0.25s` ray damage, internal spill, no-detach), live `ElectricArcPool` grille lightning (multi-bot, alive-only, no-detach), and all 16 hazard SFX (`AudioBus::Sfx`, pause/mute/3D/time-scale). Striking limited arena hinges (Half-Circle Hammer, Octagon HellRaiser) drive in `Velocity` mode with stock torque (`|gain| * 40`) and `±13 rad/s` cap, while high-gain clamps (Compressor) stay on the tracked-angle soft PD `Position` motor.
* **Better Cameras, 512-bot Rumble scaling & 7-Tier Weight Classes (`M5`):** `F2` Orbit (player/winner auto-orbit, all-active-bot `deathY + 0.5f` framing with Rumble percentile radius cap, and open-air stepped-surface fix), `F3` Static, `F4` Watch (`deathY + 0.5f` filtering), `F5` Driver, `F6` Cinematic, `F7` Auto-Rotate, and `F10` noclip Free Cam (LMB mouselook toggle). Jolt caps raised to `65536` bodies / `262144` pairs & constraints (`128 MB` temp allocator) with progressive 512-bot spawn passes, **`64` debris bodies per robot** with priority eviction, `512`-cap Green (robot) / Red (arena) damage popups, **7-Tier Weight Classes** (`Antweight`–`Gigaheavyweight` + `Stock` toggle, cached in `openra2_botcache.tsv`), and accurate install-selector team/component counting.

## The plan, step by step
1. **M0 – Load everything.** ✅ *Done.* C++ code that opens all the game files. *Test:* every file loads and matches our Python tools.
2. **M1 – Viewer.** ✅ *Done.* See arenas and fully assembled bots on screen.
3. **M2 – Physics sandbox.** ✅ *Done.* Bots drive and actuate with Jolt, controlled by original key bindings and AI. *Test:* 8+ bots, 10 minutes, zero NaNs or explosions.
   * **Sub-milestone – Component mechanics & actuators:**
     1. **Jolt world, Magic Mobility wheels, `SpinMotor` / `AxleMount`:** ✅ *Done.*
     2. **Arena & `.bot` SmartZones:** ✅ *Done.*
     3. **`BurstMotor`:** ✅ *Done.* Fires across `[burstStart, burstEnd]` using component `burst`/`power` stats, holds `0.5s`, locks at `burstStart`, retracts, and supports inverted self-righting + live-target filtering.
     4. **`ServoMotor`:** ✅ *Done.* Hinge servo drive + `Whipper` AI (`zone`, `whip="around"`).
     5. **Pistons / Actuators (`BurstPiston` / `ServoPiston`):** ✅ *Done.* `SliderConstraint` from `prismatic`, exterior piston hull handling (`The Boxer`), `1 Hz` cooldown, and `Poker` AI triggers.
     6. **Steering Unit (`CarSteering`):** ✅ *Done.* GMF type `46` multi-hub kingpin hinge steering (`carsteering*.txt`), cornering tyre physics, `Sentinel` / `BEAR` controls, and `car=True` AI handling.
     7. **`F1` Show Controls overlay & wheel `.txt` calibration:** ✅ *Done.* Transmitter-art `F1` pause overlay (player-only, `F1–F4` legend), normalized wheel `resistance` (`1.00` locks drive), forward/coasting `grip`, `attaching`/`contact` mesh roles, and `loadStatsDir` guards.
     8. **M2 Exit Test (Spawn clearance & 10-min 8+ bot soak):** ✅ *Done.* Added `3.0 m` Rumble spawn spacing + `1.45 m` (`clearance >= 2`, `|dy| <= 0.15 m`) 2.5D flat-patch validation + Jolt `hasStaticOverlapCylinder` static clearance check (keeping all 29 FlexTop spawns cleanly off its `y = 1.63 m` raised outer rim and validating `27`–`73` clean spawns across all 12 stock arenas). Passed full-capacity 10-minute (`600 s`, `144,000` steps at `240 Hz`) **73-bot** Electric Arena soak (`421.77 s` wall-clock, `nanBodies=0`, `maxSpeed=22.11 m/s`), `10`-bot Electric soak (`nanBodies=0`, `maxSpeed=22.13 m/s`), `30 s` `12`-bot FlexTop soak (`nanBodies=0`), and `ra2_jolt_smoke.exe`.
   * *(Weapons, damage, parts breaking, power use, and chassis damage will be implemented in Milestone 3.)*
4. **M3 – Combat.** ✅ *Done.* Ghidra-verified combat formulas implemented end-to-end (`damage`, `armor`/`spill`, `HP degradation`, `recursive fracture` & `Arenium` debris, `critHits` traffic lights & destruction, exponential battery & linear air drain), visual combat feedback (welded chassis denting, particles, Rumble-scaled damage popups, crit electric arcs, UV-masked combat decals), dead-bot NavGrid avoidance, custom bot `.orientation` + `Axle_M` hinge axis canonicalization, and live `Bindings.py` / `Teams.txt` / `AI/*.py` mod-pack parser (`28/28` `ra2_jolt_smoke.exe` checks PASS).
5. **M4 – Sound & Audio.** ✅ *Done.* `AudioEngine` on raylib/`miniaudio` with `Sounds/`, `announcers/`, `crowd/`, `intro_music/`, `Music/`, 8-bit→16-bit WAV streaming upgrade, component `.txt` uniform-gain `motorsound`/`firesound`/`damagesounds` (plus `chassis_plast/alum/steel/tit.txt`), `frc_generic1/2/4/5` + `critical_hit`/`zapped_1..3`, gentle arena-scale spatialization & stereo panning, 6-tier `CrowdAudioDirector` (`LoudCheer`-only `chant`/`stompstompclap`), Priority `AnnouncerQueue` (`Arena_*`/`Intro_*`/`Ready_*`/`Begin_*`/`End_*`), 3-second countdown (`match_countdown` → `match_countdown_high` → `Begin_*`), optional Arena Introductions, Menu Music (`Enter the Battlefield.mp3`), KOTH per-10-point `start_scoring.wav`, uniform UI pips, isolated `openra2.cfg` (50% defaults) + Options/Pause UI (4 independent audio sliders), hidden default console (`/SUBSYSTEM:WINDOWS`), and a **master-bus dynamic compressor / soft limiter** instead of a hard voice cap so Mega-Rumbles stay loud without clipping (disabled in `--headless`).
5.5. **M4.5 – Ghidra Verification Pass.** ✅ *Done.* Verified and applied RA2's native arena hinge axis/sign & soft PD motor (`octagon`, `compressor`, `clawtop`), exact Bot Lab weight-summing (`EMERGENCY = 795.8 kg`, `SaberTooth = 409.9 kg`, `ORA2_BOTCACHE_V5`), `Arena::vt[6]` / `SetSubMaterial[Sound]` (+ Compressor `Spike1_Zone..4` colliding static sub-bodies), FlexTop `200 * strength` angular dashpot & `SetPinned`/`SetActive`, Cheatbot2 specs for M6, and remaining `.bot`/GMF fields.
6. **M5 – Playable arenas.** ✅ *Done.* Embedded PocketPy `ArenaScriptRuntime` (`stock=12/12`, `dsl=10/10`), all mechanical hazards + `HazardsOn` ON/OFF, Parking Lot reversed-hinge & cinderblock collision fixes, Ghidra-verified `compressor`/`clawtop`/`octagon` hinge motors, Compressor `Spike1_Zone..4` collision + static sub-materials, FlexTop `200 * strength` dashpot, Fire VFX & Electric Arena live lightning (multi-bot, alive-only, no-detach), all 16 hazard SFX, **Better Cameras** (`F2`–`F7`, `F10`), 512-bot Jolt & `64` debris/bot scaling, Green/Red damage popups, **7-Tier Weight Classes** + `ORA2_BOTCACHE_V5` cache, and install-selector count fix.
7. **M6 – Bot Lab.** Build and save robots (including **Cheatbot2 components** `Cannon`/`Flamethrower`/`Hovercraft`/`Magnet` and typing `"cheatbot2"` in the Robot Name field to flash white and unlock `hidden = 2` components, plus `attachsound` hooks into M4); the original game should still open them.
8. **M7 – Menus, campaign, settings, polish.** (Includes UI volume/audio settings sliders.)
9. **M8 – Netcode & replays.** Online multiplayer synchronization and full match replay recording/playback (saved last for good reason).

### DSL / Mod-Pack Compatibility (planned)
* **Distant DSL component attachment points:** Unlike stock components (whose attachment points sit near or on the component), DSL components sometimes place attachment points far away from their actual meshes — a primary cause of broken DSL bot assembly and physics.
* **DSL arena objects misplaced at `(0, 0)`:** Investigate why DSL arenas place a large number of objects at `(0, 0)` without respecting their authored transforms.

## Key decisions (shout if you disagree!)
| Decision | My suggestion | Why |
|---|---|---|
| Physics | Jolt | you asked for it; stable and fast |
| Window/input | SDL3 | works everywhere, handles keyboards and gamepads |
| Graphics | **raylib** (decided at the viewer stage; replaces the bgfx/Vulkan idea) | quick to build on, includes window/input/UI drawing |
| Old Python scripts | Embedded **PocketPy v2.2.1** (`ra2py`) | Runs stock & custom/DSL `Arenas/*.py` directly (sandboxed, `PK_ENABLE_OS=0`) |
| More than 4 bots | Yes – the "4" only comes from 4 start points in the arena files | easy to add more |
| UI | Rebuild from scratch; use ImGui for dev tools first | old UI isn't worth copying 1:1 |
| Your game folder | Never modified; saves go in a separate profile folder | safety |

## Things I'm not 100% sure of
* Remaining minor `.bot`/GMF fields were verified in M4.5 (`isStandardBot`, `armor_extra`, control `kind`, component `height`, `RIGIDBODY +0x9c/+0xa0`).
* How to regenerate a chassis from its outline (needed for Bot Lab, not for the viewer).
* Legal side: we ship no original assets and write the code from our own notes, but check the law/EULA where you live before releasing anything.

## Current focus
1. Begin **M6 – Bot Lab** (chassis editor, placement/wiring, `.bot` export, and Cheatbot2 components).
