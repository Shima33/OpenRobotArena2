<p align="center">
  <img src="Engine/simtest/data/openra2_logo.png" alt="OpenRobotArena2" width="640">
</p>

# OpenRobotArena2

An open-source, clean-room **C++20** engine reimplementation for *Robot Arena 2: Design & Destroy*, built from scratch on **Jolt Physics** and **raylib**.

> **Disclaimer:** *OpenRobotArena2* is an unofficial community engine rewrite and is not affiliated with or endorsed by the original copyright or trademark holders. This repository contains **zero** copyrighted game assets, original artwork, sound files, or original binaries — you must supply your own installation of *Robot Arena 2*.

> **Note on DSL & Robot Wars Mods:** Full cross-version bot, component, physics, arena, HUD, and AI compatibility for **`DSL 1.0`**, **`DSL 2.1`**, **`DSL 2.2`**, and **`DSL-IRL 2.6`** is complete (**Milestone 7**), and compatibility for **`RA2 RW2004`** and **`Robot Wars RA2 Mod+`** is now complete (**Milestone 8**).

---

## Project Status (Milestone 8.5 Complete — 2 Jan 2027)

| Milestone | Status | Highlights |
|---|---|---|
| **M0 – Asset Loaders** | Done | Native C++ loaders for `.cfz`/`.cfl3`, `.gmf`, `.bot`, component `.txt`, and `.map` |
| **M1 – Viewer** | Done | Full arena & robot assembly renderer (`ra2_viewer`), multi-UV lightmaps, orbit/arena cameras |
| **M2 – Physics Sandbox** | Done | 240 Hz Jolt Physics world, Magic Mobility wheels, `SpinMotor`/`ServoMotor`/`BurstMotor`/`BurstPiston`/`CarSteering`, 2.5D NavGrid, geometry-validated Rumbles |
| **M3 – Combat** | Done | Ghidra-verified combat damage, surface-area armor & internal spill, exponential battery & linear air drain + status-card traffic lights, HP degradation & recursive detachment onto loose `Arenium` debris (with motor axle retention & axle-to-motor damage transfer), welded chassis denting & popup top-panel ballooning, particles, Rumble damage popups, crit electric arcs, UV-masked combat decals, dead-bot NavGrid avoidance, custom `.bot` `orientation` & `Axle_M` hinge alignment, live `Bindings.py`/`Teams.txt`/`AI/*.py` parser |
| **M4 – Sound & Audio** | Done | `AudioEngine` (raylib/`miniaudio`, 8-bit→16-bit WAV streaming fix, `--headless` bypass) + master-bus compressor/limiter, uniform-gain speed/battery `motorsound` loops, `firesound`, log-scaled `damagesounds` (with prominent chassis `_hit`/`_collision` SFX), fracture & crit SFX, 6-tier Crowd Director (`LoudCheer`-only chant/stomp), Priority Announcer Queue, 3-second pre-match countdown, skippable Arena Introductions, folder-alphabetical Menu Music playlists, KOTH per-10-pt scoring chime, uniform UI pips, `ESC` Pause Menu & Video/Audio Options (`openra2.cfg`, 4 independent 50%-default sliders), and hidden default Windows console (`--console` opt-in) |
| **M4.5 – Ghidra Pass** | Done | Verified & applied arena hinge axis/sign & torque scaling (`octagon`/`compressor`/`clawtop`), exact Bot Lab weight summing (`EMERGENCY` `795.8 kg`, `SaberTooth` `409.9 kg`, `ORA2_BOTCACHE_V5`), `Arena::vt[6]` / `SetSubMaterial[Sound]` (+ Compressor `Spike1_Zone..4` collisions), FlexTop dashpot (`200 * strength`), Cheatbot2 specs (implemented in M6), and remaining `.bot`/GMF fields |
| **M5 – Arena Play & Cameras** | Done | Embedded PocketPy `ArenaScriptRuntime` (`stock=12/12`, `dsl=10/10`), all mechanical/fire/electric hazards + `HazardsOn` ON/OFF, all 16 hazard SFX, playable Hammer/Flipper (`|gain| * 40`, `±13 rad/s` `Velocity` mode) & FlexTop (`1.4x` `strength * 280`, `0.38 rad` max tilt) tuning, Better Cameras (`F2`–`F7`, `F10` w/ multi-bot `deathY + 0.5f` & Rumble percentile framing), 512-bot Jolt & `64` debris/bot scaling, Green/Red `512`-cap damage popups, 7-Tier Weight Classes + persistent cache, install-selector count fix, popup upward chassis ballooning, axle retention & damage transfer, and prominent chassis hit audio |
| **M6 – Bot Lab & Team HQ** | **Done (6.0.1)** | Team HQ & 6-slot Robot Inventory, Exhibition `Teams` mode, full 6-tab Robot Workshop (`Overview`, `Chassis & Armor`, `Components`, `Wiring`, `Paint Shop`, `Test Robot`), **100% Stock RA2 v1.4 `.bot` round-trip parity**, Mirror X/Z, 3D Superstructure Transform Gizmos, Rule of 7, **800 kg Workshop mass cap**, chassis-only drop shadows, custom `openra2_logo.png` Main Menu logo (`ra2_logo.tga` fallback), Cheatbot2 (`Cannon`/`Flamethrower`/`Hovercraft`/`Magnet` + `"cheatbot2"` easter egg), `"component freedom"` easter egg, and `59/59` passing automated tests |
| **M7 – DSL Compatibility (`1.0` / `2.1` / `2.2` / `2.6`), Arenas & Optimization** | **Done (7.3)** | Full **`DSL 2.1`**, **`DSL 2.2`**, and **`DSL-IRL 2.6`** bot/component/physics/HUD/AI parity plus **`DSL 1.0` tested & working** (`48/48` AI bots on a merged install); distant attach points, custom `BurstMotor` & 4-bar linkages, custom `.cfz` overrides, tank tracks, wheel grip-mesh Magic Mobility, Stock `SpinMotor` torque + flat Havok drag, DSL `.gib` HUD + `ALERT` blink, clean-install AI audit (`Swarf`, `TopPusher`, `Arrowhead`, servo turrets, `EternalFlame`, `FBS_2`, `Flipper2`, crawlers, Mako unbound `"Spin"` fallback); arena fixes (`bbeans`/`bbeans2`, `drum`, `ocean`, `cave`, `cube`, `ice_arena`, `dsltourney`, `schoolyard`, `elbite`, `scai`, `rwarena`, `battlebox`); boot loading bar, `Allow Cheatbot2` toggle (default ON) & Exhibition thumbnails, per-install isolated Team HQ, expanded Workshop armor panel, widened `0.5–10.0 m` Rumble clearance, `F6` Cinematic dolly / `F7` Helicopter Cam / `F8` Auto-Rotate, `VSync` toggle & menu/unfocused 60 FPS cap; **Phases 1–3 + 7.2 optimization**: `.exe` **10.30 → 5.90 MB (-42.7%)**, 512-bot Infinity Arena **3.99 → 13.73 FPS (3.44×)**, contact-burst lagspike fixes (**−92.9%** worst frame in Box Arena); **7.3 fixes**: instant launcher window w/ async background metadata scan & index-only `.cfz` listing, horizontal flail spinner `1.0 kg` mass floor & opposing-yaw damping, `BurstMotor` Havok 60 Hz speed curve (`ra2EffectiveSpinSpeed`), Frenzy/Overkill/Beta hammer timing (`16 rad/s`), Bot Lab Test Drive `SpinMotor` torque parity (`40/70`), and **`118/118`** passing automated tests |
| **M8 – Robot Wars Mods (`RA2 RW2004` & `RWRA2 Mod+`)** | **Done (8.4)** | Solid-slab arena winding & Z-up normal rejection (`Abandoned Subway`, `RW2016`), `RW S7 Studio` wall normals & containment (`rwarena3`), `LittleMetalFriend`/`Srimech`/`razercrusher`, **Annihilator** mode, arena search bar & top-level `.py` catalog fix (`eb_games_australia`), `> 20s` `Sounds/` → Music bus routing + match-end fade-out (no final-10s countdown audio), `OmniMultiZone` AI (`Body Splash`, `Arnold`), anti-circle-dance AI, retail motor axis polarity (`S3`/`259`/`Vader`), Ghidra-verified `masterBody` weld fix (`De Bunker` + 8 RW2004 bots), uncompressed `.cfz` index & mount-compatible missing-component fallback (`Cassius 2`), unhosted attaching-body resolution (`Arnold A. Terminegger`), tank turn agility/no-drift balance (`259`/`Razer`/`Judge Shred 2`), COM-space render-pose interpolation eliminating off-center disc wobble (`S3`), Rumble right-click bot inspector, spaced arena-script module import fix (`Honey I Shrunk the Bots.py`), `--bench` countdown skip, low-risk load/frame polish (`sGmfCache`, `botMassCache`, splash throttle, deform upload cap, `thread_local` scratch, batched blend modes, `O(nTris)` UV island hash, direct `rlSetUniform`, `optimizeBroadPhase()`, `kOpaqueVs`, `findTexture()` cache), **8.1–8.3.5** (`Frame Cap` option, mixed-motor `Axle_M` drive fix, DSL countdown audio fix, Bot Lab candidate attach-point preview + BurstMotor rotation, 0:01 match-end clock fix, >240 FPS switch-key polling fix, Body2-local `0x00481450` motor axis fix restoring `Ripblade` / `Backyard Ripper` / `ztek1` / `ztek2` / `redbird1` / `anglemotor1` spin polarity, Magic Mobility eigenvalue-clamped angular brake/limiter fixing `Tempest` / `BW-Robokilase` launch explosions, `wheel_traction` center lever arm fix restoring `BW-True Love` / `AW-Terminus` turning, and `openra2bench_m8.md` results), **8.4** (single-EXE physics optimization pass — flat-hull `mInnerRadius` guard, hysteresis adaptive `LinearCast` CCD, 64 thread-local `ImpactShard`s, `64×64` atomic `ArenaPairFilter::fastMask`, lockless batched `applyMagicDrive()` — scaling Infinity Arena playable counts to `DSL-IRL 2.6` **321/185/115/80**, `RW2004` **439/280/176/145**, `DSL 2.1` **416/245/119/105**, `DSL 2.2` **416/240/122/105**, `Stock` **512/375/220/176** at 30/60/120/240 FPS in `docs/openra2bench_m9.md`; exact `ice_arena.gmf` grip check fixing DSL Test Robot ice physics; wider `F2` & Player Orbit initial camera distance; `+8%` BurstMotor torque; Bot Lab remembering last placed component/style & 3D ray-AABB attachment-point click priority; `Destroyer HP` co-wired Spin/Fire AI fix; zero-power `BurstMotor` lifeless-flop physics for skirt hinges; AutoWire & Bot Lab orientation/Forward-arrow drive polarity parity [`testbot5000`]; `max_sphere.gmf` Bot Lab size envelope [bypassed by `"component freedom"`] & boot-time Rumble clearance default; Robot Wars Series 1 [`robotwars1.gmf`] closed-manifold corner hazard collision fix; 1-second delayed match-start announcer callout; F10 Free Camera vs. match HUD button [`Follow Bot`/`Close`/`X`/`Speed`] priority; retail top-level `Components\*.txt` Bot Lab palette filtering fixing `DSL-IRL 2.6` `sledgehammercoloured` & `RW2004` `JDXReplicas` tab spam), and **`144/144`** passing automated tests |
| **M8.5 – Local Multiplayer, Controller Support & Bot Lab/Spinner Parity** | **Done (8.5)** | Per-slot `InputSource` (`Keyboard` shared across multiple players / `GP1`–`GP4` / `AI`) + native 1–4 player gamepad auto-mapping (`input_router.hpp/.cpp`: arcade w/ DIK polarity detection + tank fallback, stick deadzone/curve, Windows/GLFW `TriggerCalibration`, `Test Robot` KB+GP1, `P1`–`P4` HUD badges, multi-player `F1` overlay, `Start`/`Back`/`B` shortcuts); optional 2-way / 4-way split-screen viewports (`split_screen.hpp`, `SplitScreen=off|horizontal|vertical` in `openra2.cfg` + Options Video + Exhibition toggle + live **`F9`** hotkey, `F5` Driver / `F2` Orbit per viewport, 3P 2×2 w/ 4th Arena Overview quadrant); Bot Lab upgrades (cross-tab live preview actuation, Ghidra-verified retail directional attachment rules `FUN_0045c4c0` / `FUN_0042e650` overridden by **Component Freedom** / Attachment Hermaphroditism, always-visible `Component Freedom` checkbox [default OFF; `"component freedom"` easter egg preserved] w/ chassis-footprint mount containment + non-CF passthru Multi-Extender containment fix, scrollable Component Styles dropdown for 230+ options, BurstMotor arc raised to **`±180°`**); spinner physics & retail audio parity (`ra2EffectiveSpinSpeed()` `0.68` high-RPM slope, GMF per-subshape `elasticity` w/ Havok `sqrt(r1*r2)` combine & retail `0.2f` arena default, fast-spinner tangential friction cap `0.12f` at `>= 40 rad/s`, Ghidra-verified `SpinMotor::GetMotorSoundPitch` `0x004f5b50`: `0.50 + 0.50 * (omega / ratedMaxSpeed)`), BBEANS 2/4/6 8-match reference video calibration (`nanBodies=0`, zero Havok explosions), and **`152/152`** passing automated tests |
| **M9 – Front End, Campaign & Expanded Match Modes** | Planned | Campaign/events/leagues, Team HQ Standings / Schedule / History, **Multi-Team Match** (>2 teams), and **9 Match Types** (existing 6 + **Crown Chaos**, **Trials**, and **Race**), plus settings/Help polish |
| **M10 – Netcode & Replays** | Planned | Authoritative/rollback multiplayer, full match replays & Highlight Reels |

---

## Key Features (Today)

- **Robot Workshop (Bot Lab) & Team HQ:** Full 6-tab Workshop (`Overview`, `Chassis & Armor`, `Components`, `Wiring`, `Paint Shop`, `Test Robot`) plus isolated `Teams/` Team HQ with 6-slot Robot Inventory, `Robot Design/` import with thumbnails, and Exhibition `Teams` mode. Exports achieve **100% round-trip `.bot` parity** with Stock *Robot Arena 2 v1.4* (including custom `1°`/`5°` component angles and Paint Shop skins).
- **Modern Builder QoL & Easter Eggs:** Freeform/Circle/Rectangle chassis builder (up to 15 pts, green preview, direct X/Z coordinate editor, calibrated `tinybot`/`giantbot`/`wedgebot` limits, v1.4 armor `80/100/150/175` + untouched DSA `200` parity), **Mirror X/Z**, **3D Superstructure Transform Gizmos** & numeric X/Y/Z/Angle editor, **Rule of 7**, **800 kg Workshop mass cap** (with alert toast on overweight placement or armor swap), **retail directional attachment rules**, **cross-tab live preview actuation**, **`±180°` BurstMotor arc**, scrollable Component Styles dropdowns (230+ variants), chassis-only placement drop shadows, custom Main Menu logo (`ra2_simtest_data/openra2_logo.png` with `ra2_logo.tga` fallback), drag-and-drop 9-cell Wiring with 1-click **Auto-Wire** (`Forward`/`LeftRight` stock naming & `W/S`/`A/D` defaults, physically exact drive/steer polarity, `Switch` for weapon spinners) and live kinematic/audio preview, full-UV & per-panel Paint Shop with resizable Decals, `practice_arena.gmf` Test Robot (5 obstacle packs, Orbit-only cam), **Cheatbot2** (`Cannon`, `Flamethrower`, `Hovercraft`, `Magnet` unlocked via `"cheatbot2"`), and an always-visible **`Component Freedom`** toggle (default OFF; `"component freedom"` easter egg preserved) unlocking unrestricted attachment hermaphroditism while bypassing Rule of 7, 800 kg cap, collisions, and `max_sphere` (keeping chassis-footprint mount containment to prevent floating void parts).
- **Local Multiplayer, Gamepads & Split-Screen:** Supports 1–4 human players across a shared keyboard (e.g., WASD + Numpad) and/or up to 4 gamepads (`GP1`–`GP4`) with zero-config `.bot` auto-mapping (arcade w/ DIK polarity detection + tank drive fallback, stick deadzone/curve, trigger calibration, `P1`–`P4` HUD badges, multi-player `F1` Controls overlay) and optional 2-way / 4-way split-screen viewports (Options → Video, Exhibition `Split:` toggle, or live **`F9`** hotkey; 3P 2×2 with 4th Arena Overview quadrant).
- **No 4-Bot Limit & No Havok Explosions:** Powered by **Jolt Physics** (SSE2 baseline for Windows 7 SP1+ / older CPUs) with deterministic `240 Hz` substeps, Rumble support up to **512 bots** simultaneously, and `64` debris bodies per robot with priority eviction.
- **Live Arena Hazards & Scripting (PocketPy):** Embedded **PocketPy v2.2.1** (`ra2py`) executes stock (`12/12`) and custom/DSL (`10/10`) `Arenas/*.py` scripts directly — driving spikes, saws, hammers, flippers, compressors, trapdoors, Parking Lot cinderblocks, ClawTop claws, FlexTop spring table, flame jets, multi-bot Electric Arena lightning, and all 16 hazard SFX, with clean `HazardsOn` ON/OFF support.
- **Full DSL 2.1 / 2.2 / 2.6 & Arena Compatibility:** Supports bots, custom `.cfz` component overrides, distant attachment points, custom `BurstMotor` orientations & 4-bar linkages, tank tracks, wheel grip-mesh Magic Mobility, Stock `SpinMotor` torque (`|gain| * 40`) & flat Havok drag parity, DSL `.gib` HUD layouts (with `ALERT` blink), and fixed DSL/Stock arenas (`bbeans`/`bbeans2`, `drum`, `ocean`, `cave`, `cube`, `ice_arena`, `dsltourney`, `schoolyard`, `elbite`, `scai`, `rwarena`, `battlebox`) including >4-player Rumble hazard scaling.
- **High-Performance 512-Bot Rendering & Modular Engine:** Per-body merged opaque mesh batching (`OpaqueBodyBatch`) with state-sorted direct `rlgl` submission, 240 Hz render-pose interpolation, zero-alloc physics hot paths, and `/Gy /Gw /OPT:REF /OPT:ICF` shrinking `ra2_simtest.exe` from **10.30 → 5.90 MB (-42.7%)** while boosting 512-bot Infinity Arena performance from **3.99 → 13.73 FPS (3.44×)** (`draw_opaque` **12.1× faster**, `low1Fps` **9.0×**).
- **UI/UX, Cameras & Frame Pacing:** Boot loading bar, per-install isolated Team HQ, Exhibition bot thumbnails, **`Allow Cheatbot2`** toggle (default ON), expanded Workshop armor panel, widened `0.5–10.0 m` Rumble clearance radius, arena search bar, Rumble right-click bot inspector, Options **`VSync`** toggle (with 60 FPS menu/paused/unfocused cap), and **Better Cameras:** `F2` Orbit (player/winner auto-orbit, all-active-bot `deathY + 0.5f` framing with large-Rumble percentile cap, open-air stepped-surface collision fix), `F3` Static, `F4` Watch, `F5` Driver (mouse-orbit w/ re-press snap-back), `F6` Cinematic (dolly/rail tracking & action-driven cuts), `F7` Helicopter Cam, `F8` Auto-Rotate, and `F10` unbounded Free Cam (LMB mouselook toggle).
- **7-Tier Weight Classes:** Classifies bots into `Antweight`, `Beetleweight`, `Lightweight`, `Middleweight`, `Heavyweight`, `Superheavyweight`, and `Gigaheavyweight` using Ghidra-verified Bot Lab mass summing (`openra2_botcache.tsv`), alongside a `Stock` 3-class toggle.
- **Verified Combat Rules:** Reproduces closing-speed piercing + mass-capped concussion impact formulas, directional edge normals, `10 dmg` deadzone, Titanium/Steel/Aluminum/Plastic surface-area armor (`80/100/150/175 HP/m²`), `1 m` internal component spill, 50%-floor HP degradation, motor axle retention (with axle damage transferred to the parent motor), and `0 HP + 3 critical hits` control-board destruction.
- **Visual Damage & FX:** Welded 3D chassis denting & upward popup top-panel ballooning (pinned baseplate, Jolt hulls preserved), sparks/chips/smoke particle pool, procedural critical-hit electric arcs, Green (robot) / Red (arena) `512`-cap floating damage numbers, and UV-island-masked combat decals.
- **Sound, Audio & Options UI:** Lock-free master-bus compressor/soft-limiter (no hard voice cap for Mega-Rumbles), speed/battery-tracked motor loops, damage-scaled impact SFX (including prominent chassis `_hit`/`_collision` sounds alongside weapon hits), 6-tier crowd excitement director, priority announcer queue, pre-match 3s countdown & optional Arena Introductions, folder-alphabetical Menu Music playlists, stock-styled Options dialog (4 independent 50%-default sliders persisted to isolated `openra2.cfg`), and in-match `Esc` pause menu.
- **Live AI & Mod Script Support:** Directly parses `<assets>/AI/Teams.txt`, `<assets>/AI/Bindings.py` (including `math.pi` expressions, multi-line entries, and custom triggers), and declarative `AI/*.py` class hierarchies (`Omni`, `Frenzy`, `SwitchWep`, `Topknot`, `Dual`, `FBS`, `EcoOmni`, etc.).

---

## Installation (Prebuilt Release)

1. Download the latest release zip (e.g. `OpenRobotArena2_m8.0_301226.zip`) from **[Releases](https://github.com/Shima33/OpenRobotArena2/releases)**.
2. Create a new subfolder inside your existing *Robot Arena 2* directory (e.g. `Robot Arena 2\OpenRobotArena2\`) and extract all files from the zip into it so none of your original game files are overwritten.
   - Or extract anywhere and run with `OpenRobotArena2.exe --assets "<path-to-RA2-folder>"`.
3. Launch `OpenRobotArena2.exe` (or `ra2_jolt_smoke.exe` to run the automated physics/combat/audio smoke suite).

---

## Building from Source

### Windows (MSVC Build Tools + Ninja)
`Engine/build.cmd` configures and builds everything (`ra2core`, `ra2py`, `ra2sim`, `ra2_inspect`, `ra2_viewer`, `ra2_jolt_smoke`, `ra2_simtest`) in `Release` mode with static CRT (`/MT`), vendored **PocketPy v2.2.1** (`ra2py`), and FetchContent dependencies (`raylib 5.5`, `JoltPhysics v5.3.0`):

```bat
Engine\build.cmd
```

Or manually with CMake + Ninja:
```powershell
cmake -S Engine -B Engine/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build Engine/build
```

Run the automated test suite from the repo root (or pass any valid build output):
```powershell
Engine\build\ra2_jolt_smoke.exe
```

---

## In-Game Controls & CLI

- **Bot controls & gamepads:** Uses the bindings saved in each `.bot` file, supporting multiple players sharing the keyboard and/or 1–4 auto-mapped gamepads (`Start` Pause, `Back` Controls, `B` Back). Player bot controls take priority over debug shortcuts unless the debug HUD is open (`H`).
- `F1`: Show Controls transmitter overlay (player-only; pauses match)
- `F2` / `F3` / `F4`: Orbit (winner auto-orbit at match end) / Static / Watch cameras
- `F5` / `F6` / `F7` / `F8`: Driver camera / Cinematic dolly camera / Helicopter camera / Toggle auto-orbit
- `F9`: Cycle split-screen layout (`Off` → `Horizontal` → `Vertical` → `Off`)
- `F10`: Unbounded Free Camera (LMB toggles mouselook, scroll wheel flies forward/back)
- `H`: Cycle debug HUD (`off` → `concise` → `verbose`)
- `C`: Toggle chassis visibility (reveals internal batteries/control board)
- `M`: Debug collision mesh overlay
- `P`: Pause / resume simulation
- `-` / `+` / `Backspace`: Adjust / reset simulation time scale
- `0`, `1`–`9`, `N`: Camera focus overview / bot slot / next bot
- `Esc`: In-match Pause Menu (`Resume Game`, `End Match`, `Options`, `Quit`), or Setup back to Main Menu
- **Headless / Debug / Bench / Launcher CLI:** `ra2_simtest.exe --headless <seconds> --arena <arena>`, `--bench <seconds> [--bench-out <path>]`, or `--launcher` (console hidden on normal launch; pass `--console` or set `RA2_CONSOLE=1` for a live debug console)

---

## Documentation

Technical specs and format notes live under [`docs/`](docs/):
- [`docs/ENGINE_OVERVIEW.md`](docs/ENGINE_OVERVIEW.md) — Plain-English project roadmap and status
- [`docs/ENGINE_SPEC.md`](docs/ENGINE_SPEC.md) — Full C++ architecture, asset specs, combat math, and milestone plan
- [`docs/combat.md`](docs/combat.md) & [`docs/damage_formula_research.md`](docs/damage_formula_research.md) — Ghidra-verified combat formulas and calibration notes
- [`docs/spinner_physics_notes.md`](docs/spinner_physics_notes.md) — Ghidra-verified spinner physics, retail `0x004f5b50` pitch formula & BBEANS 2/4/6 calibration
- [`docs/openra2bench_m9.md`](docs/openra2bench_m9.md) — Post-M8.4 single-EXE physics optimization Infinity Arena scaling benchmarks
- [`docs/beetlebros_techniques_audit.md`](docs/beetlebros_techniques_audit.md) — Audit of classic *Robot Arena 2* building techniques & glitches vs. OpenRobotArena2
- [`docs/gmf_format.md`](docs/gmf_format.md), [`docs/bot_format.md`](docs/bot_format.md), [`docs/arena_format.md`](docs/arena_format.md), [`docs/cfz_format.md`](docs/cfz_format.md) — Verified binary & text asset formats

---

## License

Licensed under the **GNU General Public License v3.0 (GPL-3.0)** — see [`LICENSE`](LICENSE) for the full text.
