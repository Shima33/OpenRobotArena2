# OpenRobotArena2

An open-source, clean-room **C++20** engine reimplementation for *Robot Arena 2: Design & Destroy*, built from scratch on **Jolt Physics** and **raylib**.

> **Disclaimer:** *OpenRobotArena2* is an unofficial community engine rewrite and is not affiliated with or endorsed by the original copyright or trademark holders. This repository contains **zero** copyrighted game assets, original artwork, sound files, or original binaries — you must supply your own installation of *Robot Arena 2*.

> **Note on DSL (DSL 2.1):** **DSL 2.1 does not work at the moment.** Custom DSL components and DSL arenas are still incomplete/broken and are scheduled for a future milestone. Please test with **Stock Robot Arena 2** (or **Starcore**).

---

## Project Status (Milestone 3 Complete — 15 Dec 2026)

| Milestone | Status | Highlights |
|---|---|---|
| **M0 – Asset Loaders** | Done | Native C++ loaders for `.cfz`/`.cfl3`, `.gmf`, `.bot`, component `.txt`, and `.map` |
| **M1 – Viewer** | Done | Full arena & robot assembly renderer (`ra2_viewer`), multi-UV lightmaps, orbit/arena cameras |
| **M2 – Physics Sandbox** | Done | 240 Hz Jolt Physics world, Magic Mobility wheels, `SpinMotor`/`ServoMotor`/`BurstMotor`/`BurstPiston`/`CarSteering`, 2.5D NavGrid, geometry-validated Rumbles |
| **M3 – Combat** | **Done** | Ghidra-verified combat damage, surface-area armor & internal spill, exponential battery & linear air drain + status-card traffic lights, HP degradation & recursive detachment onto loose `Arenium` debris, welded chassis denting, particles, Rumble damage popups, crit electric arcs, UV-masked combat decals, dead-bot NavGrid avoidance, custom `.bot` `orientation` & `Axle_M` hinge alignment, live `Bindings.py`/`Teams.txt`/`AI/*.py` parser |
| **M4 – Sound & Audio** | Next | `miniaudio` `AudioEngine` with master-bus compressor/limiter + Custom Test Arena Generator |
| **M5 – Arena Play** | Planned | Arena hazards (`saw`, `spike`, `flame`, electricity), dynamic platforms (FlexTop tilt), Cheatbot2 weapons, DSL colliders |
| **M6 – Bot Lab** | Planned | Robot editor & `.bot` writer |
| **M7 – Front End** | Planned | Full menus, campaign/events, audio & settings UI |
| **M8 – Netcode & Replays** | Planned | Authoritative/rollback multiplayer and full match replay recording/playback |

---

## Key Features (Today)

- **No 4-Bot Limit & No Havok Explosions:** Powered by **Jolt Physics** (SSE2 baseline for Windows 7 SP1+ / older CPUs) with deterministic `240 Hz` substeps and Rumble support up to **512 bots** simultaneously.
- **Verified Combat Rules:** Reproduces closing-speed piercing + mass-capped concussion impact formulas, directional edge normals, `10 dmg` deadzone, Titanium/Steel/Aluminum/Plastic surface-area armor (`80/100/150/175 HP/m²`), `1 m` internal component spill, 50%-floor HP degradation, and `0 HP + 3 critical hits` control-board destruction.
- **Visual Damage & FX:** Welded 3D chassis denting (pinned baseplate, Jolt hulls preserved), sparks/chips/smoke particle pool, procedural critical-hit electric arcs, coalesced floating damage numbers, and UV-island-masked combat decals.
- **Live AI & Mod Script Support:** Directly parses `<assets>/AI/Teams.txt`, `<assets>/AI/Bindings.py` (including `math.pi` expressions, multi-line entries, and custom triggers), and declarative `AI/*.py` class hierarchies (`Omni`, `Frenzy`, `SwitchWep`, `Topknot`, `Dual`, `FBS`, `EcoOmni`, etc.).

---

## Installation (Prebuilt Release)

1. Download the latest release zip (e.g. `RA2_Simtest_151226.zip`) from **[Releases](https://github.com/Shima33/OpenRobotArena2/releases)**.
2. Create a new subfolder inside your existing *Robot Arena 2* directory (e.g. `Robot Arena 2\RA2_Simtest\`) and extract all files from the zip into it so none of your original game files are overwritten.
   - Or extract anywhere and run with `ra2_simtest.exe --assets "<path-to-RA2-folder>"`.
3. Launch `ra2_simtest.exe` (or `ra2_jolt_smoke.exe` to run the 28-check physics/combat smoke suite).

---

## Building from Source

### Windows (MSVC Build Tools + Ninja)
`Engine/build.cmd` configures and builds everything (`ra2core`, `ra2sim`, `ra2_inspect`, `ra2_viewer`, `ra2_jolt_smoke`, `ra2_simtest`) in `Release` mode with static CRT (`/MT`) and FetchContent dependencies (`raylib 5.5`, `JoltPhysics v5.3.0`):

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

- **Bot controls:** Uses the bindings saved in each `.bot` file. Player bot controls take priority over debug shortcuts unless the debug HUD is open (`H`).
- `F1`: Show Controls transmitter overlay (player-only; pauses match)
- `F2` / `F3` / `F4`: Orbit / Static / Watch cameras
- `H`: Cycle debug HUD (`off` → `concise` → `verbose`)
- `C`: Toggle chassis visibility (reveals internal batteries/control board)
- `M`: Debug collision mesh overlay
- `P`: Pause / resume simulation
- `Space`: Toggle auto-orbit (when unbound or `H` is active)
- `-` / `+` / `Backspace`: Adjust / reset simulation time scale
- `0`, `1`–`9`, `N`: Camera focus overview / bot slot / next bot
- `Esc`: Exhibition Setup / Main Menu
- **Headless simulation CLI:** `ra2_simtest.exe --headless <seconds> --map <arena>`

---

## Documentation

Technical specs and format notes live under [`docs/`](docs/):
- [`docs/ENGINE_OVERVIEW.md`](docs/ENGINE_OVERVIEW.md) — Plain-English project roadmap and status
- [`docs/ENGINE_SPEC.md`](docs/ENGINE_SPEC.md) — Full C++ architecture, asset specs, combat math, and milestone plan
- [`docs/combat.md`](docs/combat.md) & [`docs/damage_formula_research.md`](docs/damage_formula_research.md) — Ghidra-verified combat formulas and calibration notes
- [`docs/gmf_format.md`](docs/gmf_format.md), [`docs/bot_format.md`](docs/bot_format.md), [`docs/arena_format.md`](docs/arena_format.md), [`docs/cfz_format.md`](docs/cfz_format.md) — Verified binary & text asset formats

---

## License

Licensed under the **GNU General Public License v3.0 (GPL-3.0)** — see [`LICENSE`](LICENSE) for the full text.
