# Component `.txt` format and CFZ contents

Sources: the GameTechMods wiki, the BeetleBros site, and a survey of the 135 real files extracted from `Components.cfz`. Extracted copies are in `data\cfz_extracted\`. The extractor is `Engine\tools\cfz.py <cfz> <outdir>`, and the container is described in `cfz_format.md`.

## Archive contents (verified by extraction)
- **Components.cfz:** 135 `.txt` files. Base components are in `Components\*.txt`. Style variants are in `Components\Styles\*.txt`.
- **RA2.cfz:** 32 files, matching the wiki: 9 `.giff` fonts, 20 `.bmp` UI images, 2 `.tga` images and `Armor_Definitions.txt`. This matches the wiki's counts exactly.

## File syntax
Each file is a list of `key = value` lines. Keys are case-insensitive and values are free text. A leading `#` comments a line out (for example `#normal = false -1 0 0`). Spaces around `=` are optional. Some keys are repeated across files, but within a file each key appears once.

## Keys seen in stock files (count = files using the key)
This list covers every key in the survey and agrees with the BeetleBros documentation.

**Required (131 files):** `name` (also in the 4 chassis files), `dir`, `model`, `preview`, `type`, `base`, `description`, `standard`.
- **`type` values:** `power`, `extenders`, `mechanics`, `mobility`, `weapons`, `extras`.
- **`base` classes seen:** Component 51, Weapon 31, Wheel 9, ServoPiston 8, SpinMotor 5, BurstPiston 4, SmartZone 3, ServoMotor 3, Steering 3, Battery 3, BurstMotor 3, AirTank 2, and Magnet, Hovercraft, Flamethrower, ControlBoard, Cannon and AxleMount 1 each.
  - `Steering` is not in the BeetleBros list.
  - `Chassis` is also documented there but is "not normally used" in stock files.

**General:**
- **`styles`** (53 files) is a list of display name and style file pairs (`60 cm, servopiston2.txt, 80 cm, ...`). `Default` means no variants. A style file repeats the base entry with `master =` pointing back at the base component.
- **`master`** (23) is the main body name in the `.gmf`.
- **`attaching`** (21) is the body that other parts attach to.
- **`passthru`** (90) lists parts that may pass through the chassis.
- **`attachsound`** (118) and **`damagesounds`** (46; a comma-separated list).
- **`hitpoints`** (9), **`fracture`** (8), **`material`** (5; `rubber(0)` etc.), **`mass`** (4; overrides the master body's mass only).
- **`hidden`** (13), **`sort`** (13), **`alwaysvisible`** (5), **`damageable`** (14).

**Weapons:**
- **`piercing`** and **`concussion`** (21 files each).
- **`normal`** (25) is `<bool> x y z [x y z]`. The stock files use `true`/`false` for the first field, not the documented `0`/`1`.
- **`decal`** (31) is `file.tga x y z sx sy type`.

**Motors and pistons:**
- **`power`** (27) is `speed gain`.
- **`burst`** (3) is `initial_force max_speed gain`.
- **`elecMaxInOutRate`** (19) is electricity use. It is negative for consumers.
- **`motorsound`** (8), **`firesound`** (11) and **`runsequence`** (3; spin-up, run and spin-down sounds).
- **`prismatic`** (12) is `body, shaft, x, y, z, start, end, tensor_scale`.
- **`airMaxInOutRate`** (17).
- **`frequency`** (7) is **not documented** by the wiki or BeetleBros (stock value 5, on pistons). Meaning unverified.

**Power sources:** `electotal` (3) and `airtotal` (2).

**Wheels (9 each):** `grip`, `resistance` and `contact` (the traction-zone body name in the `.gmf`).

**Chassis entries** (4 files, no `model`): only `name`, `damagesounds` and `standard`. The shape comes from the `.bot` file.

## `Armor_Definitions.txt` (RA2.cfz)
Each armor type takes 4 lines:
1. name
2. description
3. icon `.tga` path (`botlab\armor_*.tga`)
4. five numbers

| name | numbers |
|---|---|
| Plastic | 0 8 0 0 80 |
| Aluminum | 1 12 0 0 100 |
| Titanium | 3 16 0 0 150 |
| Steel | 2 20 0 0 175 |

**Field meaning (confirmed against the in-game Bot Lab armor list screenshot):**
- Number 1: material ID (Plastic 0, Aluminum 1, Steel 2, Titanium 3). The file order differs from the ID order. Inferred, not shown in game.
- Number 2: weight, the anvil icon in game (8, 12, 16, 20).
- Numbers 3 and 4: always 0. Purpose unknown.
- Number 5: armor strength, the starburst icon in game (80, 100, 150, 175). Likely hit points.

Only the exe's armor loader can settle what numbers 1, 3 and 4 do.

## How a component is built
1. The loader reads `base` and creates the matching engine class (`SpinMotor`, `Wheel` and so on).
2. It loads `Components\<dir>\<model>`, which is the `.gmf`. The `master` and `attaching` names are bodies in that file's rigid-body collection.
3. The `.gmf` supplies the geometry, collision proxies, attachment points, rigid bodies (mass, friction, elasticity) and constraints (hinge, wheel, point-to-point). The `.txt` supplies the gameplay values.
4. Motors, pistons and wheels bind to constraints in the `.gmf` by name (`prismatic`, `contact`, `passthru`).

The component-to-`.gmf` table is in `component_map.md`.

## Open questions
- Exact semantics of `frequency`, `tensor_scale`, `resistance` and `gain`.
- Whether the exe accepts keys beyond this list. Check the key-name string table in Ghidra.
- The armor numbers (above).
