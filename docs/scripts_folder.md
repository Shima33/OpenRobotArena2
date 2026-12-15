# The `Scripts` folder and the embedded Python layer

## Short answer
RA2 embeds **Python 2.2** (`python22.dll`, shipped next to the exe). The `Scripts` folder is the interpreter's startup and library path. Arena logic, bot AI and the Python-side game rules run in that interpreter, and the C++ engine calls into it and exposes its own API to it. The sources are plain `.py` (with `.pyc` alongside), so no decompiling is needed.

## Folder contents (stock)
**`Scripts\`** (the game's own modules, 3 files):
- `Main.py` is the entry module the engine imports first.
  - It does `from plus import *`, then `import giScript`.
    - `plus` is the C++ API module for gameplay objects.
    - `giScript` is the C++ glue module (name suggests "Infogrames script").
  - It redirects `sys.stdout` and `sys.stderr` into the engine's debug window through `giScript.debug_stdout` and `giScript.debug_stderr`.
  - It imports `Arenas` and `AI`, and logs the error if either fails.
  - It defines `dispatchEvent` (an empty stub, registered with `giScript.register_function` so C++ can call it) and `cleanup`.
  - It defines `SetCompileFilename` and `Compile(code)`, which compile a string to bytecode so C++ can run snippets.
  - It defines `add_method`, a helper that adds a method to an object at runtime.
- `Gooey.py` is a tiny debug-GUI wrapper (`Plain` windows with text boxes) over `plus.addWindow` and `plus.addText`. The AI uses it to show watch windows when debugging is on.
- `Practice.py` is the Practice Arena class, with obstacles (crates, blocks, barrels, cones, ramps) loaded as extra `.gmf` models.

**`Scripts\Lib\`** is a trimmed Python 2.2 standard library: `os`, `string`, `random`, `traceback`, `weakref`, `types`, `site` and a few others.

**`AI\` (13 `.py` files):**
- `__init__.py` has `SuperAI`, the base class for every bot brain.
- `Bindings.py` is the table that assigns a brain to each stock bot (see below).
- `Tactics.py` (18.9 KB) holds the reusable behaviours (for example `Engage`).
- The strategy classes are `Chopper`, `Flipper`, `Spinner`, `Poker`, `Pusher`, `PusherPiston`, `Rammer`, `Whipper`, `SimpleWeapon`, `Other` and `nobrain`.
- The AI folder also holds bot preview images (`black_storm.bmp`, `dino.bmp` and others).

**`Arenas\` (15 `.py` files):**
- `__init__.py` has `SuperArena`, `Camera`, `StaticCamera` and `WatchCamera`, plus a registry (`Arenas.register`).
- Each arena is a subclass, one file each: `clawtop`, `hilltop`, `octagon`, `box`, `Bridge`, `compressor`, `electric`, `flextop`, `half`, `king`, `parkinglot`, `Skull`, and so on.
- `Hazards.py` holds the shared hazards (flames, saws, lightning).
- `event_results.py` handles event results.

## What the scripts do

### Arena scripts
Each arena class names a `.gmf` (`Arenas/tabletop/clawtop.gmf`) and sets metadata (`name`, `preview`, `game_types`, `extent`, `in_list`). In `__init__` it then:
- **Cameras:** `AddStaticCamera(name, pos, rot, fov)` and `AddWatchCamera(name, pos, fov_range)`.
- **Shadows:** `SetShadowSource` and many `AddShadowTriangle` calls (the shadow-receiving floor is hand-listed as triangles, hundreds per arena).
- **Collision and map:** `AddCollisionLine` (about 255 calls) for walls, plus `LoadMap` of a sibling `.map` file (the AI navigation map; `SetMapSize`, `SetMapWall`, `SetMapHeight` and similar).
- **Hazards:** `AddHazard`, `RegisterZone`, particle emitters, lightning (`CreateLightning`) and moving parts (`AddPrismatic`, `GetHinge`, e.g. clawtop's rotating claws), driven from `Tick`.
- **Sound and rules:** `SetSubMaterialSound` per surface, `plus.createSound`, `plus.playSound`, `loopSound`, `eliminatePlayer`, and `AddPOV` for camera points of view.
- **Intro:** an intro sequence is driven with `animateCamera`, `fadeFromBlack` and a coroutine (`from __future__ import generators`).

### AI scripts
- `Bindings.py` is a list of `(robot name from .bot, AI class, {parameters})`. For example `("BackSlash", "Flipper", {'nose': math.pi, 'topspeed': 9, 'throttle': 115, 'turn': 80, 'weapons': (16, 17)})`.
- The documented constructor parameters are `nose`, `invertible`, `topspeed`, `throttle`, `turnspeed`, `turn` and `radius`, plus per-class ones like `weapons`, `trigger(s)`, `zone`, `whip`.
- The AI drives bots through the same inputs a player gets: `Throttle`, `Turn`, `Input`, `GetInputStatus` and `DriveToLocation`.
- It senses through `RegisterSmartZone` and `sensors` (the SmartZone components), `GetNearestEnemy`, `GetDistanceTo`, `RayTest` and `IsUpsideDown`.
- It decides through a `tactics` list (such as `Tactics.Engage`).
- `'weapons'` lists `.bot` component IDs (`int` indices of the robot's damage-dealing parts). The developers' original intent was for the AI to stop attacking once all listed weapon components were lost, though that check never actually functioned in RA2 — kept here purely as documentation, not a behavior to implement.

## What the engine exposes to Python (counted from usage)

**`plus` module functions:**
- **Audio:** `createSound`, `playSound`, `loopSound`, `stopSound`, `removeSound`, `setVolume`, `fadeInToLoop`, `fadeOutLoop`.
- **Camera:** `animateCamera`, `setCameraPosition`, `setCameraRotation`, `setCameraFOV`, `setCameraFOVRange`, `setBackColor`, `fadeFromBlack`.
- **Game state:** `getPlayers`, `getLocation`, `getTimeElapsed`, `getGameType`, `isMatchOver`, `isMatchPaused`, `isDefeated`, `isEliminated`, `eliminatePlayer`, `introComplete`, `isHuman`, `isDebugMode`, `isUpsideDown`.
- **Combat and world:** `damage`, `zap`, `force`, `addPoints`, `rayTest`, `getWeight`, `AddParticleEmitter`.
- **Setup and GUI:** `setArena`, `enumArena`, `addWindow` and `addText`.

**Classes the scripts subclass:** `plus.Arena`, `plus.AI` and `plus.ArenaDetail`. The methods listed above under the arena and AI scripts (`AddShadowTriangle`, `AddCollisionLine`, `AddHazard`, `AddPrismatic`, `GetHinge` and the rest) are C++ methods on those base classes.

## Why this matters for the rebuild
- The Python layer defines the arena contents and bot behaviour. It sits between the `.gmf` and `.bot` data and the C++ engine, so a replacement engine must reproduce it, either by embedding a modern Python or by porting the scripts to C++.
- A clean option is to keep the Python (Python 3, with `plus` re-implemented as a binding) and port the Python 2 syntax: `print` statements, `iteritems`/`itervalues`, `apply` and `<>`. The scripts are small, so this is tractable.
- The API list above is the surface the engine would have to provide: roughly 45 `plus` functions plus about 60 base-class methods.

## DSL 2.1
DSL's `Scripts\` has the same 3 game files (`Gooey`, `Main`, `Practice`) as stock. Its `AI\` (171 files) and `Arenas\` (966 files) folders are much larger because they hold custom content. I haven't diffed them yet.

## Open questions
- Exact signatures and semantics for the C++ methods (`AddHazard`, `RegisterZone`, the weapon numbers). Ghidra can recover them from `giScript` and `plus`: the C-API method tables carry names and argument formats.
- The meaning of `dispatchEvent`, which is an empty stub (the engine registers it, but nothing in the scripts handles events).
- Where `Events.txt` and `Events_2Player.txt` fit in (event definitions that probably reference arenas and bots).
