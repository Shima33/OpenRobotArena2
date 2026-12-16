# RA2 Engine Reconstruction – Technical Specification (draft 0.1)

Status: draft for review. Everything marked **[verified]** was derived from bytes/scripts and validated by a parser
in `Engine\tools`; **[inferred]** = deduced but untested; **[open]** = not yet reverse-engineered; **[proposal]** =
a design choice for the new engine, not something found in the original.

## 1. Goals / non-goals
Goals
* Standalone C++20 engine that loads the **user's own** Robot Arena 2 data (`.gmf`, `.bot`, `.cfz`, arenas, scripts-as-data).
* Jolt Physics replaces Havok. Fixes the "Havok explosion" instabilities; allows **more than 4 bots** per arena.
* Build order: (1) viewer, (2) combat, (3) Bot Lab.
* Semi-clean-room: the new code is written from this spec (format and behaviour docs), not copied from decompiled code.
  No original assets or binaries are redistributed.

Non-goals (for now): multiplayer/netcode parity, the Win32 UI toolkit (`.gib`/`.giff` GUI) 1:1, original Python 2.2 API compatibility.

## 2. Source of truth (what we already know)
| Area | Spec doc | Parser | Status |
|---|---|---|---|
| CFZ/CFL3 container | `cfz_format.md` | `cfz.py` | [verified] both stock + DSL archives |
| GMF binary model/physics | `gmf_format.md`, `gmf_format_raw.md`, `gmf_type_ids.md` | `gmf_parser.py` | [verified] 180/180 files parse to EOF; mesh matches `.gma` |
| GMF text (ASE-like) | the `RA2 Export Script.ms` (3ds Max exporter) | – | [verified] format; axis swap Y/Z |
| Components (`.txt`) | `component_txt_format.md`, `component_map.md`, `dsl_comparison.md` | `component_map.py`, `data\components.json` | [verified] all keys known except `frequency` |
| Armor | `Armor_Definitions.txt` (in `RA2.cfz`) | – | [verified] fields; material-id meaning [inferred] |
| Bots (`.bot`) | `bot_format.md` | `bot_parser.py` | [verified] 331/331 stock+DSL files parse to EOF |
| Arenas, `.map`, zones | `arena_format.md` | `arena_parser.py`, `data\arenas.json` | [verified] 12/12 maps; hazards' args [open] |
| Python scripts layer | `scripts_folder.md` | – | API surface catalogued; semantics read from source |
| Damage / combat formulas | `combat.md`, `damage_formula_research.md` | `combat.hpp/.cpp` | **[verified & implemented]** (M3 complete; `#4` hazards/Cheatbot2 in M5) |

## 3. Architecture
```
 +-----------------------------+
 | Game layer (state machine)  |  menus, match flow, rules (DM, Battle Royal, Team, Tabletop, KOTH)
 +--------------+--------------+
 | Sim          | Render | Audio | Input | UI
 +--------------+--------------+
 | World: Arena, Bot, Component, Hazard, Zone, Camera
 +-----------------------------+
 | Asset layer: CFZ vfs, GMF, BOT, TXT, MAP, TGA/BMP, WAV loaders
 +-----------------------------+
 | Platform: window, filesystem, timing
```
Modules (library targets): `ra2_assets`, `ra2_sim`, `ra2_render`, `ra2_audio`, `ra2_game`, `ra2_app`, plus CLI tools
(`ra2_convert`, `ra2_inspect`). [proposal] CMake, vcpkg for dependencies, C++20, no exceptions across module boundaries.

### Technology choices [proposal]
| Concern | Choice | Rationale |
|---|---|---|
| Physics | Jolt Physics | requested; stable solver, CCD, constraints (hinge, point, slider, vehicle/wheel) |
| Window/input | SDL3 | cross-platform, gamepad; maps from DirectInput scancodes (§6.3) |
| Rendering | **raylib** (chosen at the viewer milestone; the `Renderer` stays a thin layer) | original is fixed-function-era D3D; raylib was enough for M1 |
| Audio | raylib / miniaudio **[implemented]** | WAV + MP3, 8-bit→16-bit streaming upgrade, master-bus compressor (`AttachAudioMixedProcessor`) |
| UI | Dear ImGui for dev UI first; custom retained UI later | original `.gib` GUI is out of scope to copy |
| Scripting | none initially; arena/AI data converted to JSON/C++ (§8) | Python 2.2 originals are reference only |
| Math | glm (or Jolt's math) | |

## 4. Asset layer
### 4.1 Virtual file system
* Search order: loose files on disk override archives; then `Components.cfz`, `RA2.cfz` (CFL3). **[verified]**
* CFL3: `"CFL3"`, `u32 indexOffset`, `u32 indexUsize`; entries `u32 csize, u32 usize` + zlib stream (2-byte header, no Adler32 → inflate raw);
  index record `u32 usize, u32 entryOffset, u32 flag, u16 nameLen, name`. Case-insensitive paths, `\` and `/` both accepted.
* The engine **never writes** into the game folder; user data (saved bots, settings) goes in a separate profile directory.

### 4.2 GMF (models + physics) [verified]
Binary chunk stream; top level `version=3` then items (objects typed by id, see `gmf_type_ids.md`).
Needed by the engine: meshes (positions, normals, UVs, groups/materials), materials/textures, lights, attachment points
(`GMID_ATTACHMENTPT` with user-data strings such as `type = startpoint`, `id = N`), and the physics chunks
(SIMOBJECT, RBCOLLECTION/RIGIDBODY tree with box/sphere/cylinder/plane/mesh shapes, constraints: point-to-point, hinge, wheel,
prismatic, dashpot/spring, ragdoll, limited-pt-to-pt, disabled collision pairs).
Open: two extra RIGIDBODY fields (`+0x9c/+0xa0`) and semantics of spring/dashpot fields (layouts known).
Coordinate system: 3ds Max → RA2 swaps Y/Z and negates one axis (see exporter script); the loader must apply this once, centrally.
Math convention: row-vector matrices (`p' = p * M`, translation in row 3, `a * b` applies `a` first). The viewer (raylib, right-handed) draws models with Z scaled by −1.
**Winding & Two-Sided Flags [verified]:**
* All stock `.gmf` meshes have left-handed CW winding (`dot(cross(b - a, c - a), faceNormal) < 0` across arenas and components, with 0 negative-determinant `o.tm`), which becomes right-handed CCW front-facing after the `{1, 1, -1}` Z-mirror (`RL_CULL_FACE_BACK`).
* In contrast, `.bot` `RAW` chassis meshes have `dot(cross(b - a, c - a), avgNormal) > 0` (opposite `.gmf`) and must have triangle indices `1`/`2` swapped (when `dot > 0`) before uploading under `RL_CULL_FACE_BACK`.
* Two-sided polygons are marked via `mesh.backface == 0` (e.g. `compressor.gmf` `Fence`), `(mat.prop & 1) != 0` (`Bars`, `Fire Grate`, `orange_fence.tga`), or any translucent/cutout/`style == 6` opacity-mapped material.
**UV Channels, Materials & Vertex Colors [verified]:**
* Multi/Sub-Object sub-materials match face slot IDs (`faces[f][3]`) against `sub[i].ref` explicitly (not modulo array index).
* `textureList` records `style` (`1` = diffuse, `5` = lightmap, `6` = opacity, `9` = reflection), `type` (`1` = spherical env, `4` = UV), UV transforms (`uo`/`vo`/`ut`/`vt`/`angle`), and 1-based UV `channel` (`> 1` selects from `meshData`'s extra UV channels by matching `ch.no`). Several arenas (`bridge`, `clawtop`, `flextop`, `king`, `event_results`) bake texture atlases on **Channel 2** while leaving old tiled UVs on Channel 1.
* `meshData` `cverts`/`cfaces` (`ncv > 0`) store `0.0..1.0` float RGB vertex colors modulated on the mesh (`114` stock arena meshes).
**Parent transforms [verified]:** geometry objects (types 2/24) carry a named `parent`; the object's `tm` is relative to it, so
`world = tm * parentWorld`, resolved recursively (names may repeat – a child may share its parent's name – so an object is never its own parent;
cycle-guarded). Parents are matched among geometry objects only. Used by bridge, electric, flextop, half, hilltop, practice, skull (mudtire's parent is identity).
Ignoring it displaces spawn points, hammers, spikes and collision meshes. Implemented once in `resolveParents` (`gmf.cpp`).
**Rigid bodies [verified]:** a RIGIDBODY's `geometryProxyName` names the collision mesh it uses, and the body's `tm` places it. Several bodies may
share one proxy (Clawtop's two claws use `h_clawpipe`), so a proxy is placed once per body that references it, at that body's `tm`
(not the proxy object's own `tm`). The parser keeps body name/proxy/tm in `GmfModel::bodies`. Hinge constraints are kept in `GmfModel::hinges`; because `ztek1.gmf`, `ztek2.gmf`, and 34/67 DSL 2.1 motors export `Hinge01.axis` inverted relative to their outward `Axle_M` attach normal (`tm.m[2]`), `GmfModel::canonicalMotorAxis` aligns `SpinMotor`/`ServoMotor`/`AxleMount` hinge axes to `Axle_M` so human controls match `anglemotor`/`redbird`.

### 4.3 Component `.txt` [verified]
`key = value`, keys case-insensitive, split on first `=`, `#` starts a comment line. Full key list and semantics in
`component_txt_format.md` (name, dir, model, preview, type, base, styles, description, hitpoints, fracture, material, mass,
hidden, standard, passthru, alwaysvisible, sort, master, attaching, sounds, weapon fields piercing/concussion/normal/decal,
motor fields power/burst/torque/elecMaxInOutRate, piston fields prismatic/force/airMaxInOutRate, power fields
electotal/airtotal/…, wheel fields grip/resistance/contact, SmartZone/Steering bases). Unknown keys must be preserved, not rejected
(`frequency`, DSL typos). `base` is case-insensitive.

### 4.4 `.bot` [verified]
See `bot_format.md`. Versions 1.07, 1.08, 1.11, 1.12. Model in memory:
```
Bot { name, weightClass, orientation(rad), thumbnail?,
      components[]: {parent, parentMount, mount, pos, quat, angle, height, type, file, extras (burstLimits|zoneName|mesh)},
      chassis: {bottomPlate[], topPlate[], height, mesh?, skin TGA?, texture layout, armor{matId, weight, strength}, armorNodes[]},
      controls[]: {name, kind, bindings[{key(scancode)}]},
      links[]: {componentIndex, function, control, axis, invert} }
```
Nose direction: the original game fixes each stock/pack bot's facing via `AI\Bindings.py` (`'nose': <radians>`, absent = 0, e.g. `math.pi`, `-math.pi / 2`, `math.pi * 2.25`).
`AiData` (`src\game\ai_data.*`) parses `<assets>/AI/Bindings.py`, `<assets>/AI/Teams.txt`, and `<assets>/AI/*.py` live at startup (falling back to `Engine\data\*.tsv` if missing), and uses `.bot` `orientation` as the spawn nose fallback on custom imported bots that have no `Bindings.py` entry. Weight class = `Class:` (0 light, 1 middle, 2 heavy); random opponents
are drawn from the same class as slot 1.
Chassis is generated geometry (extruded plate polygon, 100 units per grid square) stored with the bot; the engine must be able to
(a) load the stored mesh and (b) regenerate it from plates (needed by Bot Lab). [open: exact regeneration algorithm]
Writer: must emit files the original game can still read (round-trip tests against all stock bots, byte-exact where possible).

### 4.5 Arena data [verified]
Per arena: `.gmf` (collision/display/zones/lights/start points), `.map` nav grid, script-defined parameters (§8).
`.map` = 1 m grid: `XX` wall, `!!` hazard, `..` empty, integer = floor depth below altitude in 0.1 m. Convert to a binary nav grid at load.

## 5. Simulation
### 5.1 Timestep and stability [proposal]
* Fixed step (e.g. 120 Hz physics, rendering interpolated), accumulator with a max-substep clamp (no spiral of death).
* Jolt `PhysicsSystem` with 2 broadphase layers (static/moving), object layers per team/component class for collision filtering
  (the GMF "disabled collision pairs" list maps to Jolt `GroupFilterTable` / `CollisionGroup`).
* Continuous collision (LinearCast) for fast weapons/projectiles; sleeping enabled for props, disabled for bots.
* "Explosion" mitigation: bounded velocities/angular velocities, mass-ratio clamp for constraint chains, per-component inertia floors,
  position-correction limits, validate NaNs and reset offending bodies.

### 5.2 Mapping GMF physics to Jolt [proposal]
| GMF | Jolt |
|---|---|
| RIGIDBODY (mass, friction, elasticity) | `Body` + `MotionProperties`; mass override, inertia from shape |
| BOX/SPHERE/CYLINDER/PLANE/MESH | Box/Sphere/Cylinder shapes, large static box/HeightField for plane, ConvexHull/Mesh for MESH (convex for dynamic) |
| rigid body children (`numChildren`) | compound shape or separate bodies with constraints (decide per component base) |
| HINGE / WHEEL | `HingeConstraint` (limits, motor); wheel = hinge + `SixDOF`/suspension or Jolt vehicle wheels (decision at M2) |
| PRISMATIC | `SliderConstraint` (limits, motor/force) |
| POINTTOPOINT / LIMITEDPTTOPT / RAGDOLL | `PointConstraint` / `SixDOFConstraint` / `SwingTwistConstraint` |
| DASHPOT / SPRING | `DistanceConstraint` with spring settings / custom spring |
| SIMOBJECT gravity, drag | `PhysicsSettings`, gravity vector, per-body linear/angular damping |

### 5.3 Bot assembly [verified structure, behaviour inferred]
1. Create chassis body from `.bot` chassis mesh (+ derived collision hull) with armor weight.
2. For each component (in file order, parent index < child): load component `.txt` → `.gmf`; place at parent attachment point
   `parentMount`, its own `mount` aligned, with `pos/quat/angle/height` offsets.
3. Create the component's constraints from its GMF (e.g. wheel suspension, hinge for spin motors, slider for pistons).
4. Apply per-component mass/hitpoints/material from `.txt`.
Components with `passthru` can overlap the chassis (collision exclusion).

### 5.4 Actuators / power [inferred from `.txt` keys + RA2 wiki]
* `SpinMotor` / `ServoMotor`: target speed (`power x`) with gain (`power y`), `torque` cap.
* `BurstMotor`: fires from `burstStart` to `burstEnd` using `burst = force speed gain`, holds `0.5 s` at `burstEnd`, then retracts at `<= 0.5x` burst using `power = speed gain` (cannot re-fire until back at `burstStart`). **[implemented]**
* `BurstPiston` / `ServoPiston`: `SliderConstraint` from `prismatic` + `tensor_scale` (`power` / `force`). **[implemented]**
* Battery & Air (`electotal`, `elecmaxinoutrate`, `airtotal`, `airmaxinoutrate`): **[implemented per Ghidra-verified `Robot Arena 2.exe`]**
  * Both `Battery` (`0x004b40c0`) and `AirTank` (`0x004b4470`) decay exponentially (`liveMaxOut = maxOut * charge / maxCharge`, floored at `1e-5 * maxCharge`, draining `min(demand, liveMaxOut) * dt`). `elecScale` is clamped to **`[0.25, 1.0]`** when `demand > 0` and battery charge remains, while `airScale` scales down to `0.0` (`Robot::Update` `0x004dc3f0`).
  * `SpinMotor` (`0x004f59c0`) and `Steering` (`0x004f6cd0`) both ignore `.txt` `elecMaxInOutRate` and drain `100` electricity/sec at full input (`Steering` split across steered hubs); `BurstMotor` (`0x00446d70`) drains full `elecMaxInOutRate` for its **`0.60s`** active burst window (`0` during retraction, matching `~62.5%` empirical cycle draw), and `BurstPiston` (`0x00448980`) drains full `airMaxInOutRate` for **`0.25s`** with unscaled retraction (`RA2_RAW_DRAIN=1` restores raw `.txt` rates for `SpinMotor`/`Steering`). Defer `FUN_0045fa90` HP-scaling until M3 component HP exists.
* Wheels: `grip`, `resistance`, `contact` zone; steering via `Steering` base (`power = gain`, `elec_rate` split across hubs).

### 5.5 Combat [implemented – M3]
Known inputs: component `hitpoints`, `fracture`, `material` (`metal(x)`/`rubber`/`arenium` with damage scale `x`), weapon `piercing`, `concussion`,
`normal` (directional sharp edge), `decal`, armor `strength`/`weight`. **All three M3 combat pipelines (`#1`, `#2`, `#3`) are now
Ghidra-verified in `Robot Arena 2.exe` and implemented in Engine** (see `docs\combat.md` & `docs\damage_formula_research.md`):
- **Impact damage (`#1`):** contact-point closing speed `v_close = |dot(v_ptA - v_ptB, n)|`, rigid-body effective impulse `J = 0.5 * v_close / denom`
  (`100` effective mass cap, `0.08` invMass for static/zero-mass), `baseDmg = (P * v_close * 10 + C * J) * matScale` (`Weapon` `matScale = 0.8`,
  `Metal = 0.1`, `Arenium = 0.5`, `Rubber = 0.0`, `.txt` `material = name(x)` overrides), `Weapon::vt[6]` directional edge `normal` dot-sum clamping
  to `<= 1.0`, and a **`10.0f`** minimum damage threshold (`FUN_00417330`) before dispatching `TakeDamage` (`+0x1c`), with a per-pair contact spam filter (`kMaxContactsPerPair` + `kPairCooldown`).
- **Armor & Chassis-vs-Component scaling (`#2`):** Armor does **not** apply a flat incoming damage multiplier; `FUN_0044d710` sums total 3D chassis mesh
  triangle surface area `A` (m², stored at `Chassis + 0x300`) and sets `chassisMass = armor.weight * A` (`8/12/16/20 kg/m²`) and
  `chassisMaxHp = (int)(armor.strength * A)` (`80/100/150/175 HP/m²`, or `200` if armor is unselected per `FUN_004227d0`). `Chassis::TakeDamage`
  (`0x0044f370`) leaves `curHp` unclamped and spills `spillDmg = (1 - curHp/maxHp) * dmg` into internal components (`comp->state == 1`) via
  `FUN_004df200` → `FUN_004e2540` with linear 1 m distance falloff `compDmg = max(0, 1 - dist) * spillDmg`. Visual chassis denting (`FUN_004503e0`)
  scales max dent depth inversely with armor strength (`0.4 m * (80 / armor.strength)` within `1.0 m`, normalized by `min(dmg, 100) / 100`, welded vertices, pinned baseplate, `3x` cumulative multiplier with Jolt hull unchanged, and internal power/control/ballast hidden unless `KEY_C` remove-chassis is active). There is
  **no** separate chassis-vs-component damage multiplier (`FUN_00417330`/`FUN_004175b0`/`FUN_00489620` send the same `dmg` to both, and `FUN_004178a0`
  scores `1 pt = 1 dmg`; `FUN_00417940` coalesces nearby floating damage popups, with Rumble popup opacity scaled from `12%` at `10` dmg to `100%` at `>= 500` dmg). `Chassis::vt[11]` (`0x0044dc60`) loads `chassis_plast/alum/steel/tit.txt`
  strictly for armor-specific `damagesounds` (M4 Sound hook).
- **Fracture, Detachment, HP Degradation, Visual FX & Control Board (`#3`):** Category defaults (`FUN_0045cf40`) set `maxHP`/`fracture` (`power`: `400 / 0`, `extenders`: `100 / 15`,
  `mechanics` & `mobility`: `400 / 20`, `weapons`: `1000 / 20`, `extras`: `1000 / 60`). Internal parts (`+0xe4 <= 1`) with `damageable = false` (`controlboard`,
  `ballast`, `anchor`, `caster`, `axle`) take `0` damage (`FUN_0045f390`). Attached parts degrade smoothly via `FUN_0045fa90` `ScaleByHP` down to **50% at `0` HP**
  and emit smoke at `<= 50%` HP (`FUN_0048e0d0`/`FUN_004f6dd0`), alongside sparks/chips/crit bursts (`ParticlePool`), procedural crit-hit electric arcs (`ElectricArcPool`), and UV-island-masked chassis combat decals (`Arenas\decals\*.tga`, 64-stamp cap, throttled GPU upload). External parts (`+0xe4 > 1`) detach (`FUN_0045f2b3..0x0045f30e` → `FUN_0045f4e0(1)` → `FUN_0045f710`)
  when HP reaches `<= 0` and damage exceeds fracture (tuned ~25% easier in `combat.hpp` via `kFractureHpRatio = 0.25f`, `kFractureDmgMult = 0.75f` without altering match points), recursively separating the root and all children onto one loose `Arenium` (`0.5f`) debris
  rigid body (`+20` crowd excitement). `controlboard.txt` (`type = power`, `damageable = false`) cannot take spill damage; instead, the status-card horizontal traffic lights
  (`FUN_004b3640`) track **`robot->critHits (+0xbc)`** (`0` = solid **green**, `1` = **yellow** blinking `0.4s` + sparks, `2` = **red** blinking `0.2s` + sparks,
  `3` = all dark & **`DESTROYED`** via `FUN_004df120` on `curHp <= 0 && dmg > 40.0f`, hidden in Rumbles / `>4` bots). Out-of-play robots also stamp soft detours into the 2.5D NavGrid so active Rumble bots steer around dead pileups, and eliminated HUD cards show their outcome badge greyed out with a recent-eliminations & top-5 Rumble ticker (`#4` Hazard & Cheatbot2 damage RE remains in **M5**).

### 5.6 Rules / match modes [from arena scripts]
DEATHMATCH, BATTLE ROYAL, TEAM MATCH, TABLETOP (fall-off arenas), KING OF THE HILL (`KingOfHill` with scoring zone).
Hazard toggle (`HazardsOn`), zones with enter/leave events, winners/announcer/music flow in `SuperArena.Winner`.

## 6. Input / controls
### 6.1 Control schema [verified]
Bot controls are named channels (`Forward`, `LeftRight`, `UpDown`, `Fire`, `Flip`, `Spin`, …) with key bindings (scancodes).
Links connect a channel to a component function (`Spin Clockwise`, `Spin Counter-clockwise`, `Fire`, `On/Off …`, `Forward/Backward/Left/Right`)
with axis index and invert flag. Analog axes combine a positive and negative key (e.g. W/S).
### 6.2 Devices
Keyboard first; gamepad axes mapped to the same channels [proposal].
### 6.3 Scancodes
Stored values are DirectInput scancodes (17 W, 31 S, 30 A, 32 D, 57 Space, 16 Q, 19 R, 33 F). Provide a DIK→SDL table; save back as DIK.

## 7. Rendering
* Meshes: indexed triangles per material group (explicit `sub[i].ref` lookup on Multi/Sub-Object materials); per-vertex normals, multi-channel UVs (`channel > 1` + `uo/vo/ut/vt/angle`), `0..1` float vertex colors (`cverts`, gated by `useVertexColor` so unbound meshes don't read black), and TGA/BMP textures (`.giff` fonts via RA2.cfz are UI-only).
* Lightmaps & transparency: `style == 5` textures bind to secondary UVs (`vertexTexCoord2` / `MATERIAL_MAP_OCCLUSION`) and replace synthetic lighting to avoid double-darkening; `style == 6` opacity maps, cutout-alpha `.tga` textures, `transp > 0`, `mesh.backface == 0`, `(mat.prop & 1) != 0`, and debug overlays render two-sided while fully opaque meshes use `RL_CULL_FACE_BACK`.
* Chassis skin: 256×256 32-bit TGA with texture layout rects/polygons (Bot Lab paint). Weapon decals (scratches) projected from `decal =` data.
* Lighting: GMF omni lights (1–3 per arena) + hand-authored shadow-receiver triangles (`AddShadowTriangle`) with a single shadow source;
  a modern shadow map can replace this but must look similar.
* Cameras: static (`AddStaticCamera` position, `(pitch, yaw)`, `fov` — cycled via `F3`), watch (`AddWatchCamera` fixed position tracking active bots with near/far FOV interpolation — cycled via `F4`), intro fly-through generator, user orbit camera (`F2` / `0` / `1-4`) with smooth opaque-only 5-ray spring-arm collision (excluding transparent/cutout textures). `Robot Arena 2.exe` exposes `ClearCameraBlockers()` / `AddCameraBlocker(name)` for `.py` scripts, though **0** stock or DSL 2.1 arenas call them (`simtest` honors them if present and otherwise collides against opaque arena meshes).
* Particles/decals: `Arenas\particles`, `decals` folders (formats [open]).

### 7.5 Audio & Configuration (`AudioEngine` — M4 **[implemented]**)
* **Mixing & safety:** Uses raylib/`miniaudio` (auto-skipped cleanly under `--headless`) with `LoadSoundAlias` voice pools for one-shots (`AudioBus::Sfx`, `AudioBus::Crowd`), seamless in-memory `Music` streams for loops (`MotorAudioPool` 16-voice grouped pool & `CrowdAudioPlayer`), and `AttachAudioMixedProcessor` driving a lock-free `MasterCompressor` (`6:1` compressor above `-6 dBFS` + `tanh` soft limiter at `0.95` ceiling) instead of a hard voice cap.
* **8-bit WAV streaming fix:** Raylib 5.5's `UpdateMusicStream()` skips 8-bit PCM WAV samples; `upgradeWav8To16IfNeeded()` converts 8-bit unsigned RIFF WAVs to 16-bit signed PCM once at cache load so 207+ stock WAVs stream cleanly.
* **Motors, weapons & impacts:** `computeMotorAudio()` uses a uniform base gain (`kBaseGain = 0.45f`) across drive and weapon `motorsound` loops with real angular-velocity pitch + battery/HP sag; `firesound` plays on burst actuation; `damagesounds` (including `chassis_plast/alum/steel/tit.txt`) scale logarithmically from `10` to `400+` dmg with `±2%` pitch variation; fracture uses `frc_generic1/2/4/5` (`frc_generic3.wav` omitted as unused in retail) plus `critical_hit.wav` & `zapped_1..3.wav`. `computeSpatial()` uses gentle arena-scale distance rolloff (`0.55 + 0.45 * atten`, outer 15% fade) with camera-relative stereo panning (`[0.05, 0.95]`).
* **Crowd, Announcer & Match Flow:** `CrowdAudioDirector` (`crowd_director.hpp`) transitions across 6 excitement tiers (`Bored` → `Normal` → `MildCheer` → `MedCheer` → `LoudCheer`, plus `Ohhh`), keeping `chant.wav` and `stompstompclap.wav` loops/bursts strictly gated inside `LoudCheer_Loop` and emitting bored heckling after `12 s` of inactivity. `AnnouncerQueue` (`announcer.hpp`) serializes `Low/Normal/High/Critical` voiceovers (`Arena_*`, `Intro_*`, `Ready_*`, `Begin_*`, `End_*`, leaving `Misc_*` combat callouts unused like retail and hazard lines for M5). Live matches run an optional skippable Arena Intro (`Sounds/intro_music/`) when `ArenaIntros=1`, a 3-second `"COMPETITORS READY!"` countdown (`match_countdown.wav` → `match_countdown_high.wav` → `Begin_*`), KOTH `start_scoring.wav` on each `+10` points tick (`stop_scoring.wav` omitted), and Menu Streaming Music (`Music/Main UI/Enter the Battlefield.mp3`).
* **Independent buses, `openra2.cfg` & release flags:** 4 independent gain/mute buses (`Sfx`, `Music`, `Crowd`, `Announcer`) using a `u^2.5` slider taper saved to isolated `openra2.cfg` next to the exe (`-2000` / 50% defaults for new installs; stock `ra2.cfg` is never touched). `ra2_simtest.exe` suppresses `INFO:` raylib trace logs by default (`RA2_RAYLIB_LOG=1` re-enables) and builds with `/SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup` to hide the console (`--console` / `RA2_CONSOLE=1` opens it on demand).

## 8. Arena/AI/script data
Original: embedded Python 2.2 (`Scripts\`, `Arenas\*.py`, `AI\*.py`). Strategy [proposal]:
1. A one-off converter (`ra2_convert`) extracts per-arena constants (extent, cameras, shadow triangles, zones, hazard placements, game types,
   descriptions) into `arena.json` (the `arena_parser.py` output is the seed).
2. Hazards (`Spikes, Saws, HellRaiser, PitSlider, Hammer, Smasher, TrapDoor, Flame, Electricity`) become native C++ classes with parameters from JSON.
   Their behaviour is read from `Hazards.py`. Dynamic arena platforms/constraints from `.gmf` rigid-body solvers also belong here — e.g. FlexTop's central tabletop (`floor_collision`, `mass = 400`, `dispproxy = "floor_display"`) pivoted to static `anchor03` via `CSolver01` (`Point-Point01`, type `53` ball-and-socket) and stabilized by two `Dashpot` spring-dampers (`Dashpot01`/`Dashpot02`, type `49`, `strength = 1000`, `damping = 0.08`) so the tabletop bends/tilts toward resting robot weight when hazards are on, and is locked static via `SetPinned("floor_collision", True)` when hazards are off.
3. Intro sequences (Python generators yielding delays) become small timeline scripts (JSON) or C++ coroutines.
4. AI (`AI\*.py`, `Tactics.py`, `Bindings.py`, `Teams.txt`): **[implemented in M3]** `AiData` + `botai::Brain` parse `<assets>/AI/Teams.txt`, `<assets>/AI/Bindings.py` (with math expressions, multi-line entries, duplicate-key handling, `triggers`/`trigger`/`zone`/`whip`/`reload`, plus `'weapons'` stored informational-only), and declarative `AI/*.py` class profiles + inheritance (`Omni`, `Frenzy`, `SwitchWep`, `Topknot`, `Dual`, `FBS`, `EcoOmni`, etc. — verified across Stock `45/45`, DSL 2.1 `125/125`, and Starcore `120/120` + `127` profiles). Custom bots without a `Bindings.py` entry fall back to `.bot` `orientation` for spawn nose alignment, and `GmfModel::canonicalMotorAxis` aligns `SpinMotor`/`ServoMotor`/`AxleMount` hinges to their outward `Axle_M` attach normal.
5. Optional: embed Python 3 (pybind11) later if mod-compat with ported scripts matters.
Start points: read all `startpoint` attachment points (stock = 4; **no hard limit in the new engine**).
Arena eligibility [implemented rule]: an arena `.gmf` with fewer than 2 start points (`event_results`, `practice_arena`) or that fails to parse is not selectable as a combat arena.

## 9. UI / front end
Original `.gib`/`.giff` GUI toolkit out of decompile scope; rebuilt in raylib using stock `UI\` art where helpful. **Implemented today (`M1–M4`):** Main Menu (`EXHIBITION`), Match Setup (`Game Settings` / `Arena` / `Robots`, up to 512 bots + rumble clearance slider), in-match `F1` transmitter Controls overlay (`F7` auto-rotate), `ESC` Pause Menu (`Resume Game`, `End Match`, `Options`, `Quit`), and stock-styled **Options** modal (`Video`: `Windowed`/`Borderless`, `Effects`, `Status Messages`, `Default Camera Type`; `Audio`: `Sound Effects`, `Music` with fading `droneloop.wav` preview, `Crowd Noise`, `Announcer` sliders/mutes + `Arena Introductions`), all with uniform `button_click.wav` pips under the Sound Effects slider. Event/campaign mode, Team HQ, and full Bot Lab screens are scheduled for `M6`/`M7`.

## 10. Milestones
| # | Milestone | Deliverable | Exit test |
|---|---|---|---|
| M0 | Asset pipeline **(done)** | C++ loaders for CFZ/GMF/BOT/TXT/MAP; `ra2_inspect` CLI | Load every stock/DSL file; compare to Python parsers (JSON diff) |
| M1 | Viewer **(done, raylib)** | Render arenas and bots; orbit camera; component/bot browser, menu, teams, weight-class randomizer, debug overlays | All stock arenas/bots visible; bots assemble correctly |
| M2 | Physics sandbox **(done)** | Jolt `240 Hz` world, Magic Mobility wheels + calibrated `.txt` `resistance`/`grip`/`attaching`/`contact`, `SpinMotor`/`AxleMount`, `ServoMotor` (`Whipper`), `BurstMotor` (with `BurstStart` locking), `BurstPiston`/`ServoPiston` (`Poker`, exterior pistons, `1 Hz` rate limit), `Steering` (`CarSteering` type `46` multi-hub, `Sentinel`, `BEAR`), 2.5D NavGrid (ramp-centerline & curb avoidance, drop threshold, hazard avoidance), geometry-validated Rumble spawns (`clearance >= 2`, `1.45 m` flat-patch, `hasStaticOverlapCylinder`, `3.0 m` spacing), Arena & `.bot` SmartZones, Exhibition UI & match modes (`DM`/`BR`/`Team`/`Tabletop`/`KOTH`/`Rumble`), `F1` Show Controls overlay, closed-shell wall-floor seam fix, immobility balancing | Stock bots drive and remain stable: passed `ra2_jolt_smoke` and full-capacity 10-min (`600 s`, `144,000` steps) **73-bot** Electric Arena soak (`421.77 s` wall-clock, `nanBodies=0`, `maxSpeed=22.11 m/s`; validated caps `27`–`73` across all 12 stock arenas; previously stressed to `101` bots cleanly before wider spawn clearance) |
| M3 | Combat **(done)** | Ghidra-verified impact damage, surface-area armor & internal spill, HP degradation (50% floor), ~25% tuned recursive fracture & `Arenium` debris, `critHits` traffic lights & destruction, exponential battery & linear air drain, visual chassis denting, particles, Rumble-scaled damage popups, crit electric arcs, UV-masked combat decals, dead-bot NavGrid avoidance, custom bot `.orientation` + `Axle_M` hinge canonicalization, and live `Bindings.py` / `Teams.txt` / `AI/*.py` parser | All **28/28** `ra2_jolt_smoke.exe` checks PASS (including Stock `45`, DSL `125`, and Starcore `120` / `127` profiles) |
| M4 | Sound & Audio **(done)** | `AudioEngine` via raylib/`miniaudio` (auto-upgrading 8-bit WAVs for streaming & bypassed in `--headless`), master-bus dynamic compressor/soft-limiter (`AttachAudioMixedProcessor`), uniform-gain speed/battery-linked `motorsound` loops, `firesound`, log-scaled `damagesounds` (±2% pitch, plus `chassis_*.txt`), `frc_generic1/2/4/5` + `critical_hit`/`zapped_1..3`, gentle arena-scale spatialization, 4 independent buses (`Sfx`/`Music`/`Crowd`/`Announcer`, `u^2.5` taper) & isolated `openra2.cfg` (50% `-2000` defaults) + Options Video/Audio (`droneloop.wav` fade preview) & `ESC` pause menu, 6-tier Crowd Director (`LoudCheer`-only `chant`/`stompstompclap`), Priority Announcer Queue (`Arena_*`/`Intro_*`/`Ready_*`/`Begin_*`/`End_*`, retail-unused `Misc_*` combat callouts omitted and hazard lines in M5), 3-second countdown (`match_countdown`→`match_countdown_high`), skippable Arena Introductions (`Sounds/intro_music/`), Menu Music (`Enter the Battlefield.mp3`), KOTH per-10-pt `start_scoring.wav` (`stop_scoring.wav` omitted), uniform `button_click` pips, and hidden Windows console (`/SUBSYSTEM:WINDOWS`, `--console` opt-in) | `ra2_jolt_smoke.exe` audio DSP, `ra2.cfg`, crowd director, and announcer queue checks PASS; headless `--headless 1` clean (`nanBodies=0`); interactive matches play cleanly with silent console and zero clipping |
| M5 | Arena play | Zones, hazards, Hazard & Cheatbot2 damage RE + implementation (`Arena::vt[6]` / `saw` / `spike` / `flame` / `Cannon` / `Flamethrower`), dynamic arena physics (including FlexTop's weight-reactive spring-mounted tilting platform, pinned when hazards are off), Cheatbot2 components (`Cannon`, `Flamethrower`, `Hovercraft`, `Magnet` — `hidden = 2` using shared M3 damage/power pools and M5 particles), Custom/Procedural Test Arena Generator (using stock textures for isolated AI, motor power/torque, and tire grip calibration), hazard & intro sound hooks into M4 `AudioEngine`, **Better Cameras** (`F2` Orbit targeting active player when player-controlled or all competitors otherwise, `F3` Static, `F4` Watch, `F5` Driver Camera tracking low behind the controlled/selected bot even when flipped, `F6` Cinematic Camera smash-cutting low close-ups to the biggest hits/action for chaotic Rumbles, `F7` Auto-Rotate, `F10` unbounded noclip Free Camera with mouse-look and scroll-wheel dolly), AI, match modes, >4 bots | Full match per game type |
| M6 | Bot Lab | Chassis editor (plus optional multi-layer sculpting baked into `.bot` `RAW` mesh), component placement with mirroring/snapping/alignment, armor, manual wiring + optional 1-click Auto-Wire (generating standard links from motor X-side & `Axle_M` normal), visual 3D `BurstMotor` `[burstStart, burstEnd]` swing-arc gizmos, `attachsound` hooks into M4 `AudioEngine`, save `.bot`, `"cheatbot2"` Robot Name easter egg (white flash unlocking `hidden = 2` parts) | Round-trip stock bots; original game opens saved bots |
| M7 | Front end | Menus, events/campaign/leagues, local multiplayer (up to 4 human slots with per-slot keyboard maps & gamepad support), audio volume/settings UI, polish | |
| M8 | Netcode & replays | Online multiplayer (authoritative/rollback or snapshot sync), lobbies, match replay recording & playback (free camera / slow-mo / scrubbing), auto-curated post-match Highlight Reels (driven by M3 damage/`critHits`/detachment/KO hype scores + Watch Camera + M4 announcer/crowd audio + captions) | Synchronized multi-client match + deterministic/clean replay & highlight playback |
Pre-M3 research task: `docs\combat.md` from Ghidra (headless scripting, per §5.5).

## 11. Testing and validation
* Golden tests: parse every stock/DSL file with C++ and compare with the Python tools' JSON.
* Round trips: `.bot` → model → `.bot` must be byte-identical (or semantically identical where whitespace differs).
* Physics soak tests (many bots, random impacts) with NaN/energy monitoring.
* Behaviour comparisons recorded from the original game (video/trace) for combat tuning.

## 12. Risks / open questions
1. M3 core combat formulas verified in Ghidra (§5.5); hazard/Cheatbot2 damage RE deferred to M5. 2. Wheel/steering fidelity vs Jolt vehicle model. 3. Chassis mesh regeneration for Bot Lab.
4. Unverified fields: `.bot` 1.12 header flag, `armor_extra`, control `kind`, regular-component `height`; GMF RIGIDBODY extras.
5. Legal: ship no original assets; user supplies their game folder. Check applicable law/EULA for reverse-engineering and distribution.
6. Rendering back-end choice. 7. AI port size (`AI\*.py`, `Tactics.py`).
