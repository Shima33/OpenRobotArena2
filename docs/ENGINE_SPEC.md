# RA2 Engine Reconstruction – Technical Specification (M8.4 complete — 2 Jan 2027)

Status: M0–M8.4 complete. Everything marked **[verified]** was derived from bytes/scripts and validated by a parser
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
| Bots (`.bot`) | `bot_format.md` | `bot_parser.py` | **[verified & implemented]** 331/331 stock+DSL files parse to EOF + C++ round-trip writer verified against Stock RA2 v1.4 |
| Arenas, `.map`, zones | `arena_format.md` | `arena_parser.py`, `data\arenas.json` | [verified] 12/12 maps; hazards' args [open] |
| Python scripts layer | `scripts_folder.md` | – | API surface catalogued; semantics read from source |
| Damage / combat formulas | `combat.md`, `damage_formula_research.md` | `combat.hpp/.cpp` | **[verified & implemented]** (M3/M4.5/M5/M6 — including Cheatbot2) |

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
| Window/input | **raylib** | cross-platform window/input handling; DirectInput scancodes mapped for `.bot` compatibility (§6.3) |
| Rendering | **raylib** (chosen at the viewer milestone; the `Renderer` stays a thin layer) | original is fixed-function-era D3D; raylib was enough for M1 |
| Audio | raylib / miniaudio **[implemented]** | WAV + MP3, 8-bit→16-bit streaming upgrade, master-bus compressor (`AttachAudioMixedProcessor`) |
| UI | Custom raylib UI using stock `UI\` art **[implemented M1–M6]** | original `.gib` GUI is out of scope to copy |
| Scripting | Embedded PocketPy v2.2.1 (`ra2py`) **[implemented]** | Live execution of stock & custom/DSL `Arenas/*.py` (`HazardsOn`, `ZoneEvent`, `Tick`) with `PK_ENABLE_OS=0` |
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
Chassis is generated geometry (extruded plate polygon, 100 units per grid square) stored with the bot; the engine can
(a) load the stored mesh and (b) regenerate it from plates **[implemented in M6: `chassis_builder.hpp/.cpp`, round-trip verified with Stock RA2 v1.4]**.
Writer: emits files the original game can read (round-trip parity verified against Stock RA2 v1.4 across chassis meshes, UVs, Paint Shop skins, custom `1°`/`5°` component angles, mirroring, subtree transforms, wiring, and thumbnails).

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
  `FUN_004df200` → `FUN_004e2540` with linear 1 m distance falloff `compDmg = max(0, 1 - dist) * spillDmg`. Visual chassis denting (`FUN_004503e0` + `FUN_0044b820`/`FUN_0044b970`)
  subdivides match-time chassis geometry (`subdivideChassisForDeform`), evaluates distance from vertex rest positions so underside popup hits balloon/puff the top panel upward,
  scales max dent depth inversely with armor strength (`0.4 m * (80 / armor.strength)` within `1.0 m`, normalized by `min(dmg, 100) / 100`, welded vertices, pinned baseplate, `3x` cumulative multiplier with Jolt hull unchanged, and internal power/control/ballast hidden unless `KEY_C` remove-chassis is active). There is
  **no** separate chassis-vs-component damage multiplier (`FUN_00417330`/`FUN_004175b0`/`FUN_00489620` send the same `dmg` to both, and `FUN_004178a0`
  scores `1 pt = 1 dmg`; `FUN_00417940` coalesces nearby floating damage popups, with Rumble popup opacity scaled from `12%` at `10` dmg to `100%` at `>= 500` dmg). `Chassis::vt[11]` (`0x0044dc60`) loads `chassis_plast/alum/steel/tit.txt`
  strictly for armor-specific `damagesounds` (M4 Sound hook).
- **Fracture, Detachment, HP Degradation, Visual FX & Control Board (`#3`):** Category defaults (`FUN_0045cf40`) set `maxHP`/`fracture` (`power`: `400 / 0`, `extenders`: `100 / 15`,
  `mechanics` & `mobility`: `400 / 20`, `weapons`: `1000 / 20`, `extras`: `1000 / 60`). Internal parts (`+0xe4 <= 1`) with `damageable = false` (`controlboard`,
  `ballast`, `anchor`, `caster`, `axle`) take `0` damage (`FUN_0045f390`). Attached parts degrade smoothly via `FUN_0045fa90` `ScaleByHP` down to **50% at `0` HP**
  and emit smoke at `<= 50%` HP (`FUN_0048e0d0`/`FUN_004f6dd0`), alongside sparks/chips/crit bursts (`ParticlePool`), procedural crit-hit electric arcs (`ElectricArcPool`), and UV-island-masked chassis combat decals (`Arenas\decals\*.tga`, 64-stamp cap, throttled GPU upload). External parts (`+0xe4 > 1`) detach (`FUN_0045f2b3..0x0045f30e` → `FUN_0045f4e0(1)` → `FUN_0045f710`)
  when HP reaches `<= 0` and damage exceeds fracture (tuned ~25% easier in `combat.hpp` via `kFractureHpRatio = 0.25f`, `kFractureDmgMult = 0.75f` without altering match points), recursively separating the root and all children onto one loose `Arenium` (`0.5f`) debris
  rigid body (`+20` crowd excitement); wheel-only detachment keeps motor axles attached to their parent motor (disabling only the wheel body) and transfers axle damage directly into the parent motor. `controlboard.txt` (`type = power`, `damageable = false`) cannot take spill damage; instead, the status-card horizontal traffic lights
  (`FUN_004b3640`) track **`robot->critHits (+0xbc)`** (`0` = solid **green**, `1` = **yellow** blinking `0.4s` + sparks, `2` = **red** blinking `0.2s` + sparks,
  `3` = all dark & **`DESTROYED`** via `FUN_004df120` on `curHp <= 0 && dmg > 40.0f`, hidden in Rumbles / `>4` bots). Out-of-play robots also stamp soft detours into the 2.5D NavGrid so active Rumble bots steer around dead pileups, and eliminated HUD cards show their outcome badge greyed out with a recent-eliminations & top-5 Rumble ticker (`#4` `Arena::vt[6]` hazards implemented in **M5**; Cheatbot2 components `Cannon`, `Flamethrower`, `Hovercraft`, and `Magnet` **implemented in M6**, reusing shared M3 impact/power/damage pools and M5 fire particles).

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
* Cameras: static (`AddStaticCamera` position, `(pitch, yaw)`, `fov` — cycled via `F3`), watch (`AddWatchCamera` fixed position tracking active bots above `deathY + 0.5f` with near/far FOV interpolation — cycled via `F4`), intro fly-through generator, user orbit camera (`F2` / `0` / `1-4`, auto-zooming & orbiting the winner at match end; `computeOrbitFrame` frames all active bots above `deathY + 0.5f` with a percentile-radius cap for large Rumbles) with smooth opaque-only 5-ray spring-arm collision (enclosed arenas & explicit camera blockers keep strict wall clamps; open-air stepped arenas like Pyramid skip flat step tops & backfaces), **Driver Camera** (`F5`, mouse-orbit with re-press snap-back), **Cinematic Camera** (`F6`, dolly/rail tracking with action-driven smash-cuts & roll), **Helicopter Camera** (`F7`, high overhead slow-pan focusing 1–2 active robots), **Auto-Rotate** (`F8`), and **Free Camera** (`F10`, unbounded noclip with LMB mouselook toggle and scroll-wheel dolly). `Robot Arena 2.exe` exposes `ClearCameraBlockers()` / `AddCameraBlocker(name)` for `.py` scripts, though **0** stock or DSL 2.1 arenas call them.
* Batching & Interpolation (**M7**): Per-body merged opaque geometry (`OpaqueBodyBatch`, `simtest/opaque_batcher.hpp/.cpp`) groups static opaque sub-meshes per `(texId, lmTexId, envMap, lightmap, twoSided, alphaCutout)` bucket, submits via a global state-sorted direct `rlgl` pass, rebuilds on fracture in `detachBotComponent()`, and renders with **240 Hz pose interpolation** (`PhysicsWorld::interpAlpha()` / `interpolatedPose()`). `ra2_simtest.exe` builds with `/Gy /Gw` and `/OPT:REF /OPT:ICF` (**10.30 → 5.90 MB**), pushing 512-bot Infinity Arena from **3.99 → 13.73 FPS** (`draw_opaque` **12.1× faster**).
* Particles/decals: `Arenas\particles`, `decals` folders (formats [open]).

### 7.5 Audio & Configuration (`AudioEngine` — M4 **[implemented]**)
* **Mixing & safety:** Uses raylib/`miniaudio` (auto-skipped cleanly under `--headless`) with `LoadSoundAlias` voice pools for one-shots (`AudioBus::Sfx`, `AudioBus::Crowd`), seamless in-memory `Music` streams for loops (`MotorAudioPool` 16-voice grouped pool & `CrowdAudioPlayer`), and `AttachAudioMixedProcessor` driving a lock-free `MasterCompressor` (`6:1` compressor above `-6 dBFS` + `tanh` soft limiter at `0.95` ceiling) instead of a hard voice cap.
* **8-bit WAV streaming fix:** Raylib 5.5's `UpdateMusicStream()` skips 8-bit PCM WAV samples; `upgradeWav8To16IfNeeded()` converts 8-bit unsigned RIFF WAVs to 16-bit signed PCM once at cache load so 207+ stock WAVs stream cleanly.
* **Motors, weapons & impacts:** `computeMotorAudio()` uses a uniform base gain (`kBaseGain = 0.45f`) across drive and weapon `motorsound` loops with real angular-velocity pitch + battery/HP sag; `firesound` plays on burst actuation; `damagesounds` (including `chassis_plast/alum/steel/tit.txt`, which play prominently alongside weapon hits via a dedicated `lastChassisSfxT` cooldown for `Chassis::vt[27]` parity) scale on a boosted logarithmic curve from `10` to `400+` dmg with `±2%` pitch variation; fracture uses `frc_generic1/2/4/5` (`frc_generic3.wav` omitted as unused in retail) plus `critical_hit.wav` & `zapped_1..3.wav`. `computeSpatial()` uses gentle arena-scale distance rolloff (`0.55 + 0.45 * atten`, outer 15% fade) with camera-relative stereo panning (`[0.05, 0.95]`).
* **Crowd, Announcer & Match Flow:** `CrowdAudioDirector` (`crowd_director.hpp`) transitions across 6 excitement tiers (`Bored` → `Normal` → `MildCheer` → `MedCheer` → `LoudCheer`, plus `Ohhh`), keeping `chant.wav` and `stompstompclap.wav` loops/bursts strictly gated inside `LoudCheer_Loop` and emitting bored heckling after `12 s` of inactivity. `AnnouncerQueue` (`announcer.hpp`) serializes `Low/Normal/High/Critical` voiceovers (`Arena_*`, `Intro_*`, `Ready_*`, `Begin_*`, `End_*`, leaving `Misc_*` combat callouts unused like retail and hazard lines for M5). Live matches run an optional skippable Arena Intro (`Sounds/intro_music/`) when `ArenaIntros=1`, a 3-second `"COMPETITORS READY!"` countdown (`match_countdown.wav` → `match_countdown_high.wav` → `Begin_*`), KOTH `start_scoring.wav` on each `+10` points tick (`stop_scoring.wav` omitted), and **folder-alphabetical streaming Music playlists** (`Music/<folder>/` — e.g. DSL `Main UI`, `Team HQ`). All 16 hazard SFX route through `AudioBus::Sfx` via `SimArenaScriptHost::updateLoops(...)`, honoring SFX volume/mute, pause, 3D spatialization, and slow-mo time scale.
* **Independent buses, `openra2.cfg` & release flags:** 4 independent gain/mute buses (`Sfx`, `Music`, `Crowd`, `Announcer`) using a `u^2.5` slider taper saved to isolated `openra2.cfg` next to the exe (`-2000` / 50% defaults for new installs; stock `ra2.cfg` is never touched), plus `VSync=0|1` (default ON; 60 FPS cap in menus/paused/unfocused, uncapped under `--bench`/`--shot`). `ra2_simtest.exe` suppresses `INFO:` raylib trace logs by default (`RA2_RAYLIB_LOG=1` re-enables) and builds with `/SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup` to hide the console (`--console` / `RA2_CONSOLE=1` opens it on demand).

## 8. Arena/AI/script data
Original: embedded Python 2.2 (`Scripts\`, `Arenas\*.py`, `AI\*.py`). **Implemented in M5 via embedded PocketPy v2.2.1 (`ra2py`, `arena_script.hpp/.cpp`):**
1. Stock and custom/DSL `Arenas/*.py` scripts (`HazardsOn`, `ZoneEvent`, `Tick`) execute live inside a sandboxed PocketPy VM (`PK_ENABLE_OS=0`) with Python 2→3 syntax normalization, eliminating a separate manual `.py` re-parser.
2. `SimArenaScriptHost` bridges `RegisterZone`, `SetSubMaterial[Sound]`, `AddPrismatic`, `GetHinge`, `SetActive`, `SetPinned`, `AddParticleEmitter`, `CreateLightning`/`SetLightning*`, and all mechanical/hazard classes (`Spikes`, `Saws`, `HellRaiser`, `PitSlider`, `Hammer`, `Smasher`, `TrapDoor` + Parking Lot's 25 cinderblocks, `ClawTop` claws, `Flame` jets, `Electricity` multi-bot grate with alive-only filtering, and DSL spinning hinges). Dynamic arena bodies (e.g. FlexTop's `floor_collision` on `Point-Point01` + `Dashpot01`/`02`) run separately from the static mesh when `Hazards enabled` is ON, and stay locked static when OFF.
3. Intro sequences (Python generators yielding delays) remain timeline/coroutine-driven.
4. AI (`AI\*.py`, `Tactics.py`, `Bindings.py`, `Teams.txt`): **[implemented in M3]** `AiData` + `botai::Brain` parse `<assets>/AI/Teams.txt`, `<assets>/AI/Bindings.py` (with math expressions, multi-line entries, duplicate-key handling, `triggers`/`trigger`/`zone`/`whip`/`reload`, plus `'weapons'` stored informational-only), and declarative `AI/*.py` class profiles + inheritance (`Omni`, `Frenzy`, `SwitchWep`, `Topknot`, `Dual`, `FBS`, `EcoOmni`, etc. — verified across Stock `45/45`, DSL 2.1 `125/125`, and Starcore `120/120` + `127` profiles). Custom bots without a `Bindings.py` entry fall back to `.bot` `orientation` for spawn nose alignment, and `GmfModel::canonicalMotorAxis` aligns `SpinMotor`/`ServoMotor`/`AxleMount` hinges to their outward `Axle_M` attach normal.
5. Rumble / Simulation Scaling & Weight Classes: **[implemented in M5]** Jolt caps raised to `65536` bodies / `262144` pairs & contact constraints (`128 MB` temp allocator) with null-checked `CreateBody`, progressive fallback spawn passes up to **512 bots**, priority debris eviction scaled to **`64` debris bodies per robot**, `512`-cap damage popups (**Green** robot / **Red** always-visible arena), and **7-Tier Weight Classes** (`weight_class.hpp`, `openra2_botcache.tsv` persistent cache, `7-Tier` / `Stock` toggle bar).
Start points: read all `startpoint` attachment points (stock = 4; **no hard limit in the new engine**).
Arena eligibility [implemented rule]: an arena `.gmf` with fewer than 2 start points (`event_results`, `practice_arena`) or that fails to parse is not selectable as a combat arena.

## 9. UI / front end
Original `.gib`/`.giff` GUI toolkit out of decompile scope (though `src/formats/gib.hpp/.cpp` parses DSL HUD `.gib` layouts and `ALERT` blink for in-match status cards); rebuilt in raylib using stock `UI\` art where helpful. **Implemented today (`M1–M7`):** Boot loading bar, Main Menu (`EXHIBITION`, `TEAM HQ`), Exhibition Match Setup (`Game Settings` / `Arena` / `Robots` with `Random`, `Choose`, `Custom` including OpenRA2 exports, and `Teams` from per-install isolated Team HQ, bot thumbnails, **`Allow Cheatbot2`** toggle enabled by default, up to 512 bots + widened `0.5–10.0 m` rumble clearance slider), Team HQ & 6-slot Robot Inventory (per-install isolated `Teams/` directory, team icon picker, `Robot Design/` import with thumbnails, fade-to-black menu transitions), full 6-tab **Robot Workshop** (`Overview`, `Chassis & Armor` with fullscreen-expanded armor panel, `Components`, `Wiring`, `Paint Shop`, `Test Robot`), in-match `F1` transmitter Controls overlay (`F6` Cinematic dolly, `F7` Helicopter Cam, `F8` Auto-Rotate), `ESC` Pause Menu (`Resume Game`, `End Match`, `Options`, `Quit`), and stock-styled **Options** modal (`Video`: `Windowed`/`Borderless`, `VSync`, `Effects`, `Status Messages`, `Default Camera Type`; `Audio`: `Sound Effects`, `Music` with fading `droneloop.wav` preview, `Crowd Noise`, `Announcer` sliders/mutes + `Arena Introductions`), all with uniform `button_click.wav` pips under the Sound Effects slider. Event/campaign mode, League Standings/Schedule/History, and expanded Multi-Team / 9 match types remain for `M9` (with local 4-player multiplayer and gamepad/controller support in `M8.5`).

## 10. Milestones
| # | Milestone | Deliverable | Exit test |
|---|---|---|---|
| M0 | Asset pipeline **(done)** | C++ loaders for CFZ/GMF/BOT/TXT/MAP; `ra2_inspect` CLI | Load every stock/DSL file; compare to Python parsers (JSON diff) |
| M1 | Viewer **(done, raylib)** | Render arenas and bots; orbit camera; component/bot browser, menu, teams, weight-class randomizer, debug overlays | All stock arenas/bots visible; bots assemble correctly |
| M2 | Physics sandbox **(done)** | Jolt `240 Hz` world, Magic Mobility wheels + calibrated `.txt` `resistance`/`grip`/`attaching`/`contact`, `SpinMotor`/`AxleMount`, `ServoMotor` (`Whipper`), `BurstMotor` (with `BurstStart` locking), `BurstPiston`/`ServoPiston` (`Poker`, exterior pistons, `1 Hz` rate limit), `Steering` (`CarSteering` type `46` multi-hub, `Sentinel`, `BEAR`), 2.5D NavGrid (ramp-centerline & curb avoidance, drop threshold, hazard avoidance), geometry-validated Rumble spawns (`clearance >= 2`, `1.45 m` flat-patch, `hasStaticOverlapCylinder`, `3.0 m` spacing), Arena & `.bot` SmartZones, Exhibition UI & match modes (`DM`/`BR`/`Team`/`Tabletop`/`KOTH`/`Rumble`), `F1` Show Controls overlay, closed-shell wall-floor seam fix, immobility balancing | Stock bots drive and remain stable: passed `ra2_jolt_smoke` and full-capacity 10-min (`600 s`, `144,000` steps) **73-bot** Electric Arena soak (`421.77 s` wall-clock, `nanBodies=0`, `maxSpeed=22.11 m/s`; validated caps `27`–`73` across all 12 stock arenas; previously stressed to `101` bots cleanly before wider spawn clearance) |
| M3 | Combat **(done)** | Ghidra-verified impact damage, surface-area armor & internal spill, HP degradation (50% floor), ~25% tuned recursive fracture & `Arenium` debris, `critHits` traffic lights & destruction, exponential battery & linear air drain, visual chassis denting, particles, Rumble-scaled damage popups, crit electric arcs, UV-masked combat decals, dead-bot NavGrid avoidance, custom bot `.orientation` + `Axle_M` hinge canonicalization, and live `Bindings.py` / `Teams.txt` / `AI/*.py` parser | All **28/28** `ra2_jolt_smoke.exe` checks PASS (including Stock `45`, DSL `125`, and Starcore `120` / `127` profiles) |
| M4 | Sound & Audio **(done)** | `AudioEngine` via raylib/`miniaudio` (auto-upgrading 8-bit WAVs for streaming & bypassed in `--headless`), master-bus dynamic compressor/soft-limiter (`AttachAudioMixedProcessor`), uniform-gain speed/battery-linked `motorsound` loops, `firesound`, log-scaled `damagesounds` (±2% pitch, plus `chassis_*.txt`), `frc_generic1/2/4/5` + `critical_hit`/`zapped_1..3`, gentle arena-scale spatialization, 4 independent buses (`Sfx`/`Music`/`Crowd`/`Announcer`, `u^2.5` taper) & isolated `openra2.cfg` (50% `-2000` defaults) + Options Video/Audio (`droneloop.wav` fade preview) & `ESC` pause menu, 6-tier Crowd Director (`LoudCheer`-only `chant`/`stompstompclap`), Priority Announcer Queue (`Arena_*`/`Intro_*`/`Ready_*`/`Begin_*`/`End_*`, retail-unused `Misc_*` combat callouts omitted and hazard lines in M5), 3-second countdown (`match_countdown`→`match_countdown_high`), skippable Arena Introductions (`Sounds/intro_music/`), Menu Music (`Enter the Battlefield.mp3`), KOTH per-10-pt `start_scoring.wav` (`stop_scoring.wav` omitted), uniform `button_click` pips, and hidden Windows console (`/SUBSYSTEM:WINDOWS`, `--console` opt-in) | `ra2_jolt_smoke.exe` audio DSP, `ra2.cfg`, crowd director, and announcer queue checks PASS; headless `--headless 1` clean (`nanBodies=0`); interactive matches play cleanly with silent console and zero clipping |
| M4.5 | Ghidra Verification Pass **(done)** | Verified and applied remaining stock RA2 math & conventions: **(1) Arena hinge axis/sign & `SetPowerSettings` torque scaling** (`HingeController::Step` `0x00481450` `axisB_local < -0.5` & `limit0 > limit1` rule + `FUN_00535a50` tracked-angle soft PD motor, fixing `clawtop` spin sign & `compressor` violence; striking limited hinges `|gain| < 8000` drive in `Velocity` mode at stock `|gain| * 40` / `±13 rad/s`); **(2) Bot Lab exact weight-summing function** (`Component::GetWeight` `0x004a6df0` sums all GMF rigid bodies, `comp.type == "Chassis"` guard, `ORA2_BOTCACHE_V5`: `EMERGENCY = 795.785 kg`, `SaberTooth = 409.923 kg`); **(3) Hazard & Cheatbot2 RE** (`Arena::vt[6]` `0x00405090`, `SetSubMaterial[Sound]` `0x00404b00`/`0x00404cc0`, **Compressor `Spike1_Zone..4` colliding static sub-bodies**, plus `Cannon`/`Flamethrower`/`Hovercraft`/`Magnet` documented for M6); **(4) FlexTop Dashpot (`0x0052cc00`, stock `200 * strength` / `damping`, tuned to playable `280 * strength` / `0.38 rad` max tilt in-engine) & `SetPinned`/`SetActive` (`0x00522520`/`0x00531ed0`)**; **(5) `.bot`/GMF fields** (`v1.12` `isStandardBot`, `armor_extra`, control `kind`, component `height`, `RIGIDBODY +0x9c/+0xa0`) | All 5 items verified in Ghidra and documented; physics fixes applied cleanly; `ra2_jolt_smoke.exe` + headless soaks (`compressor`, `clawtop`, `octagon`, `flextop`) PASS |
| M5 | Arena play **(done)** | Embedded PocketPy `ArenaScriptRuntime` (`stock=12/12`, `dsl=10/10`), all mechanical hazards + `HazardsOn` ON/OFF, reversed static-parent hinge fix (`parkinglot`), `disabledPairs` main-shell guard (`parkinglot` cinderblocks), Ghidra-verified `HingeController::Step` sign + hybrid motor split (`Velocity` at stock `|gain| * 40` / `±13 rad/s` for striking limited hinges `|gain| < 8000` like `half`/`octagon`, tracked-angle soft PD `Position` motor for high-gain clamps like `compressor`), separate colliding static hazard sub-bodies (`compressor` `Spike1_Zone..4`), FlexTop dashpot verified at stock `200 * strength` and tuned to playable `1.4x` (`280 * strength`, `0.38 rad` max tilt), shared `ParticleTex::Fire` flame jets (`0.25s` ray damage, internal spill, no-detach) + live `ElectricArcPool` grille lightning (multi-bot + alive-only), all 16 hazard SFX (`AudioBus::Sfx`, pause/mute/3D/time-scale), **Better Cameras** (`F2` player/winner auto-orbit, `computeOrbitFrame` all-active-bot `deathY + 0.5f` & Rumble percentile framing, open-air stepped-surface fix; `F3` Static; `F4` Watch `deathY + 0.5f`; `F5` Driver; `F6` Cinematic; `F7` Auto-Rotate; `F10` Free Cam w/ LMB mouselook toggle), 512-bot Jolt scaling (`65536` bodies, `64` debris/bot priority eviction), Green/Red `512`-cap damage popups, **7-Tier Weight Classes** (`weight_class.hpp` + `openra2_botcache.tsv` `ORA2_BOTCACHE_V5`), install-selector count fix, popup upward top-panel chassis ballooning, wheel-only detachment keeping motor axles attached (with axle-to-motor damage transfer), and prominent chassis `_hit`/`_collision` audio presence | Full match per game type; all 12 stock arenas pass `2s` headless soak (`EXIT=0`, `nanBodies=0`) |
| M6 | Bot Lab **(done)** | **Team HQ & 6-slot Robot Inventory** (`team_hq.hpp/.cpp`), isolated `Teams/` storage, team icon picker, `Robot Design/` import w/ thumbnails, Exhibition `Teams` mode & OpenRA2 custom bot discovery, name/motto/bot length caps (`kMaxBotNameLen = 30`), fade-to-black transitions; **Chassis Structure Design** (`chassis_builder.hpp/.cpp`): Freeform (up to 15 pts, green preview, RMB delete, invalid-geometry alerts, direct X/Z coordinate editing), Circle/Rectangle, Snap-to-Grid, calibrated `tinybot`/`giantbot`/`wedgebot` limits, rebuild-clear confirmation, v1.4 Armor (`80/100/150/175`, texture toggle, accurate Plastic shading, untouched default DSA `200` parity); **Components** (`component_placer.hpp/.cpp`): 6 categories, attachment-point selector & Styles dropdown, `baseplate_grid.bmp`, drop shadows, `10°` Angle Lock / `1°` free toggle, Mirror X/Z, motor-axle collision clearance, BurstMotor `135°` arc clamp & start/end visual preview, 3D Superstructure Transform Gizmos & numeric X/Y/Z/Angle editor (`computeSubtreeTransformPreview`), **Rule of 7** (`kMaxChainDepth = 7`), **800 kg Workshop mass cap** (`kMaxRobotMassKg = 800.f` across placement, mirror, and Armor swap with popup alert toast), chassis-only placement drop shadows (`shouldDrawPlacementDropShadow`), custom `openra2_logo.png` Main Menu logo (`ra2_logo.tga` fallback), and `attachsound`/`cmp_removal.wav`/`point_plotted.wav`/`snapshot.wav` hooks; **Wiring** (`wiring_editor.hpp/.cpp`): 9-cell drag-and-drop `Switch`/`Button`/`Analog` controller grid, per-component action wiring (incl. retail-exact Cheatbot2 actions), 1-click **Auto-Wire** (`Forward`/`LeftRight` stock naming & `W/S`/`A/D` DIK defaults, physically exact drive/steer polarity, `Switch` for weapon spinners, overwrite confirmation dialog), live kinematic + motor/burst audio preview (no collisions/power drain); **Paint Shop** (`paint_shop.hpp/.cpp`): Color Fill, Texture Fill, Surface Layers, Edge Lines, resizable Decals preview, stock full-UV `Paint Entire Chassis`, Export Paint Template / Import Custom Paint, Undo stack; **Test Robot** (`practice_arena.gmf`): 5 stock obstacle packs (`Crates`, `Blocks`, `Barrels`, `Cones`, `Ramps`) + prop SFX, Orbit-only camera, muted music, `RESET` & `POINTS: N/A` HUD; **Cheatbot2** (`Cannon`, `Flamethrower`, `Hovercraft`, `Magnet`) + `"cheatbot2"` easter egg (white flash + random `Misc_SinisterLaugh1..6.wav` + name restore unlocking `hidden = 2` parts) and **`"component freedom"`** easter egg (white flash + `Intro_PowerIsAtYourFingertips.wav` + name restore + bypass of Rule of 7, 800 kg cap, and collision/height checks) | All **59/59** `ra2_jolt_smoke.exe` checks PASS (16 Workshop tests) & 100% cross-game round-trip `.bot` parity verified in Stock RA2 v1.4 |
| M7 | DSL Compatibility (`DSL 2.1` / `2.2` / `2.6`), Arenas & Performance Optimization **(done — 7.0.1)** | Full cross-version `DSL 2.1`, `DSL 2.2 Reference`, and `DSL-IRL 2.6` bot/component/physics/HUD/AI compatibility (distant attach points, custom `BurstMotor` & 4-bar linkages, custom `.cfz` overrides, tank tracks, wheel grip-mesh Magic Mobility, Stock `SpinMotor` torque `|gain| * 40` + flat Havok drag, DSL `.gib` HUD + `ALERT` blink, clean-install AI audit: `Swarf`, `TopPusher`, `Arrowhead`, servo turrets, `EternalFlame`, `FBS_2`, `Flipper2`, crawlers); DSL & Stock arena fixes (`bbeans`/`bbeans2`, `drum`, `ocean`, `cave`, `cube`, `ice_arena`, `dsltourney`, `schoolyard`, `elbite`, `scai`, `rwarena`, `battlebox`); UI/UX & camera polish (boot loading bar, Exhibition `Allow Cheatbot2` & thumbnails, per-install isolated Team HQ, expanded Workshop armor panel, `0.5–10.0 m` Rumble clearance, `F6` Cinematic dolly, `F7` Helicopter Cam, `F8` Auto-Rotate, `VSync` toggle & frame pacing); **3-phase optimization & modularization** (`--bench` profiler, `/Gy /Gw /OPT:REF /OPT:ICF`, zero-alloc 240 Hz hot paths, `OpaqueBodyBatch` direct `rlgl` pass + 240 Hz pose interpolation, `simtest/main.cpp` split into 6 modules: `19,561 → 14,382` lines); **7.0.1 startup hardening** (`install_scan.hpp` UTF-16→UTF-8 scanner fixing `_HAS_EXCEPTIONS=0` aborts on Unicode paths, `%TEMP%` crashlog fallback + Win32 dialogs, raylib `LOG_FATAL` interception, MSAA/VSync-free OpenGL fallback, `--launcher`) | All **`112/112`** `ra2_jolt_smoke.exe` checks PASS; `ra2_simtest.exe` **10.30 → 5.90 MB (-42.7%)**; 512-bot Infinity Arena **3.99 → 13.73 FPS (3.44×)**, `low1Fps` **0.90 → 8.12 FPS (9.0×)**, `draw_opaque` **12.1× faster** |
| M8 | Robot Wars Mods (`RA2 RW2004` & `Robot Wars RA2 Mod+`) **(done — 8.4)** | `DSL 1.0` verified working (7.3). Closed solid-slab arena winding & Z-up normal rejection (`Abandoned Subway`, `RW2016`), `RW S7 Studio` wall normals & containment (`rwarena3`), `LittleMetalFriend` grabber AI + `Srimech` isolation + `razercrusher` hinge polarity, **Annihilator** mode, arena search bar & top-level `.py` catalog fix (`eb_games_australia`), `> 20s` `Sounds/` → Music bus routing + match-end fade-out (no final-10s countdown audio), `OmniMultiZone` AI (`Body Splash`, `Arnold A. Terminegger`), anti-circle-dance AI, retail `HingeController::Tick` motor axis polarity (`S3`, `259`, `Vader`), Ghidra-verified `masterBody` weld fix (`De Bunker` + 8 RW2004 bots), uncompressed `.cfz` index & mount-compatible missing-component fallback (`Cassius 2`), Rumble right-click bot inspector, unhosted attaching-body resolution (`Arnold A. Terminegger`), tank turn agility/no-drift balance (`259`, `Razer`, `Judge Shred 2`), COM-space render-pose interpolation eliminating off-center disc wobble (`S3`), spaced arena-script module import fix (`py_import`), `--bench` countdown skip, and low-risk load/frame polish (`sGmfCache`, `botMassCache`, splash throttle, deform upload cap, `thread_local` scratch, batched blend transitions, `O(nTris)` UV island hash, direct `rlSetUniform`); **8.1–8.4**: `Frame Cap` option, mixed-motor `Axle_M` drive fix, DSL countdown audio fix, Bot Lab candidate attach-point preview + BurstMotor rotation, 0:01 match-end clock fix, >240 FPS switch-key polling fix, Body2-local `0x00481450` motor axis fix (`Ripblade` / `Backyard Ripper` / `ztek` / `redbird1` / `anglemotor1`), Magic Mobility eigenvalue-clamped angular brake (`Tempest` / `BW-Robokilase`) & `wheel_traction` center lever arm (`BW-True Love` / `AW-Terminus`), single-EXE physics optimization pass (flat-hull `mInnerRadius` guard, hysteresis adaptive `LinearCast` CCD, 64 thread-local `ImpactShard`s, `64×64` atomic `ArenaPairFilter::fastMask`, lockless batched `applyMagicDrive()` — scaling Infinity Arena playable counts to `DSL-IRL 2.6` **321/185/115/80**, `RW2004` **439/280/176/145**, `DSL 2.1` **416/245/119/105**, `DSL 2.2` **416/240/122/105**, `Stock` **512/375/220/176** at 30/60/120/240 FPS in `docs/openra2bench_m9.md`), exact `ice_arena.gmf` grip check, wider `F2` & Player Orbit initial camera distance, `+8%` BurstMotor torque, Bot Lab remembering last placed component/style & 3D ray-AABB attachment-point click priority, `Destroyer HP` co-wired Spin/Fire AI fix, zero-power `BurstMotor` lifeless-flop physics (skirt hinges), AutoWire & Bot Lab orientation/Forward-arrow drive polarity parity (`testbot5000`), `max_sphere.gmf` Bot Lab size envelope (bypassed by `"component freedom"`) & boot-time Rumble clearance default, Robot Wars Series 1 (`robotwars1.gmf`) closed-manifold corner hazard collision fix, 1-second delayed match-start announcer callout, F10 Free Camera vs. match HUD button (`Follow Bot`/`Close`/`X`/`Speed`) priority, and retail top-level `Components\*.txt` Bot Lab palette filtering (fixing `DSL-IRL 2.6` `sledgehammercoloured` & `RW2004` `JDXReplicas` tab spam) | All **`144/144`** `ra2_jolt_smoke.exe` checks PASS; `RA2 RW2004` (`arena2_2`, `rwarena3`), `Robot Wars RA2 Mod+` (`boxarena`), and 512-bot `DSL-IRL 2.6` (`shrunken.gmf`) headless soaks PASS (`nanBodies=0`, 15/15 128-bot stress runs with `0` hangs); 512-bot `loadBotsMs` **14.85 → 12.86 s (-13.4%)**; manual spot-check verified |
| M8.5 | Local Multiplayer & Controller Support | Native 1–4 player gamepad/controller support (smart auto-mapping from `.bot` controls/links with true analog drive/steer + custom overrides in `openra2.cfg`/profile without breaking Stock RA2 `.bot` parity), per-slot `InputSource` (`Keyboard P1/P2` / `Gamepad 1–4` / `AI`) feeding normalized `cmdSignals` (prepping M10 netcode/replays), 2–4 player shared-screen local multiplayer (`P1`–`P4` HUD cards & multi-player `F1` Controls overlay), optional 2/4-way split-screen viewports; plus backlog goals: **retail component-to-component attachment rules** (verify retail RA2's parent-child component compatibility rules beyond GMF `Base_F`/`Generic`/`Axle` flags in Ghidra and enforce them in `findCompatibleHostSlots()` / `validateComponentPlacement()`, bypassed by `"component freedom"`), **cross-tab Bot Lab preview actuation** (spin wheels/spinmotors and fire burstmotors/pistons outside the Wiring tab to enable classic exotic placement techniques; components re-lock cleanly to attachment points on Test Robot / `.bot` round-trip), **spinner throwing force & stall resistance tuning** (calibrate dual perms and general spinners so they deliver retail throwing punch and don't stall out too easily on impact), and **BBEANS 2 / 4 / 6 reference video behavior calibration** (visually compare OpenRA2 physics & combat against match recordings from `https://beetlebros.gametechmods.com/bbeans/matches/` plus curated benchmark bouts) | 2–4 human slots (gamepads + keyboard) drive, fire, and finish matches cleanly with zero input conflicts |
| M9 | Front end, Campaign & Expanded Match Modes | Campaign/events/leagues (`Events.txt`, `event_results.gmf`), Team HQ League Standings / Event Schedule / Team History, audio/video settings & Help polish; **Multi-Team Match** supporting more than 2 teams; **9 Match Types** (existing 6 + **Crown Chaos** [King of the Hill with Rumble-level opponents], **Trials** [Robot Wars Seasons 1–2 style trials; requires custom maps], and **Race** [loop course with checkpoints & laps — first across the finish line wins; damage scores `0` pts but stays active so missing wheels/drive cripple opponents; requires custom maps]) | |
| M10 | Netcode & replays | Online multiplayer (authoritative/rollback or snapshot sync), lobbies, match replay recording & playback (free camera / slow-mo / scrubbing), auto-curated post-match Highlight Reels (driven by M3 damage/`critHits`/detachment/KO hype scores + Watch Camera + M4 announcer/crowd audio + captions) | Synchronized multi-client match + deterministic/clean replay & highlight playback |
Pre-M3 research task: `docs\combat.md` from Ghidra (headless scripting, per §5.5).

## 11. Testing and validation
* Golden tests: parse every stock/DSL file with C++ and compare with the Python tools' JSON.
* Round trips: `.bot` → model → `.bot` must be byte-identical (or semantically identical where whitespace differs).
* Physics soak tests (many bots, random impacts) with NaN/energy monitoring.
* Behaviour comparisons recorded from the original game (video/trace) for combat tuning.

## 12. Risks / open questions
1. M3 core combat formulas and M4.5 hazard/Cheatbot2/hinge/dashpot/weight RE are verified in Ghidra (§5.5, `docs\combat.md`). 2. Wheel/steering fidelity vs Jolt vehicle model. 3. Chassis mesh regeneration for Bot Lab is **resolved in M6** (`chassis_builder.hpp/.cpp`, round-trip verified in Stock RA2 v1.4).
4. `.bot` v1.12 header flag (`isStandardBot`), `armor_extra`, control `kind`, regular-component `height`, and GMF `RIGIDBODY +0x9c/+0xa0` are now verified in Ghidra (`docs\bot_format.md`, `docs\gmf_format.md`).
5. Legal: ship no original assets; user supplies their game folder. Check applicable law/EULA for reverse-engineering and distribution.
6. Rendering back-end: **resolved** (`raylib` 5.5). 7. AI port (`AI\*.py`, `Tactics.py`): **resolved in M3** (live `AiData` / `botai::Brain` parser).
