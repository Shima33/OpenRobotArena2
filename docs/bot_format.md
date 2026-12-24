# `.bot` file format

Reference parser: `Engine\tools\bot_parser.py` (`python Engine\tools\bot_parser.py <files>`).
Validated: all 57 stock `.bot` files and 274 DSL 2.1 `.bot` files parse to exactly end-of-file.
Every component `.txt` referenced by stock bots exists in `data\cfz_extracted\`;
all link/parent indices are in range.

Mixed text + binary: ASCII lines (`\n`) with embedded raw TGA images. Read with a cursor, never by
splitting on newlines. Versions seen: 1.07, 1.08, 1.11, 1.12 (stock: 43 / 9 / 4 / 1 for 1.12 / 1.07 / 1.11 / 1.08).

## Layout

```
version                 "1.12"
Name: <text>
Class: <n>              weight class (0 = LW ...)
[flag]                  1.12 only, int: isStandardBot (1 = all parts have standard=1, 0 = contains custom/non-standard parts)
has_thumb               true/false
[thumb TGA]             128x128, 32bpp, 18-byte header + 65536 bytes
component_count         includes the chassis
<components> x count
<trailer>
```

### Component entry
```
parent                  index of parent component (-1 for chassis)
parent_mount            attachment point index on parent
mount                   attachment point index on this component (stock: 1, 2, 4 ...)
x y z
qx qy qz qw             usually 0.707107 0 0 0.707107
angle height            radians, then vertical offset
Type                    Chassis Component Weapon Wheel SpinMotor BurstMotor ServoMotor
                        BurstPiston AxleMount Battery AirTank ControlBoard SmartZone Steering
                        Cannon Flamethrower Hovercraft Magnet
File                    Components\x.txt or Components\Styles\y.txt  (blank for Chassis)
```
Extras after the file line:
* `BurstMotor`: one line, 2 floats (burst limits, e.g. `3.05433 1.15556`).
* `SmartZone`: one line, zone name (e.g. `whipzone`, `flip`).
* Any non-chassis component: optional `true` + a mesh block (see below) – used when a bot embeds custom geometry.

### Chassis (extra data after its `Chassis` line)
```
n_bottom, n x y lines     bottom plate points (100 units / grid square)
n_top,    n x y lines     top plate points
height  faces_hint
has_mesh                  true/false
 if true: mesh block
 has_tex                  true/false
 if true: skin TGA 256x256 32bpp (262162 bytes)
 [layout_flag]            optional true/false
 n_polys  { n, n x y }    texture polygons
 n_rects  { id x0 y0 x1 y1 }
 n_faces  { group a b c }
 n_corners{ id n idx... }
 armor line               matID weight 0 strength 0   (v1.4 values: 80/100/150/175; untouched default/pre-v1.1 Double-Strength Aluminum writes 200)
 armor_extra              5 floats (e.g. 0.2669 0.2669 0.19975 0.85 80) - per-armor visual/color tint & shine params (unused by physics/combat)
 [nodes]                  1.11/1.12 only: count, then {x y z / k / k ints} armor nodes
 if has_mesh false (empty template chassis): one `0` line, then armor line only; no extra/nodes
```

### Mesh block
```
flags verts indices faces
n_groups
group lines: idx_count face_count pt_count material
RAW
normals  (verts lines x y z)
uvs      (verts lines u v)
points   (verts lines x y z)
indices  (one int per line)
```

### Trailer (after the last component)
```
[trailer_flag]          1.11/1.12: "false" (omitted when the last component had an embedded mesh)
orientation             1.11/1.12: float, 3.14159 = built facing backwards (used by the new engine as the spawn nose fallback when a custom bot has no `AI/Bindings.py` entry)
n_controls
 control: "Name: X" / "kind a b c" / n_bindings / bindings
          binding: 1.07/1.08 "0 key 0"; 1.11/1.12 "0 0 key 0"   (key = DirectInput scancode:
          17 W, 31 S, 30 A, 32 D, 57 Space, 16 Q, 19 R, 33 F, 200 Up, 208 Down, 203 Left, 205 Right ...)
          Custom Bot Lab analog controls often retain the default `"New Analog"` label and rely on scancode order `(posKey, negKey)`.
n_links
 link:  component_index / function name / "control axis invert"
        functions: Spin Clockwise, Spin Counter-clockwise, Fire, On/Off Clockwise,
        On/Off Counter-clockwise, Forward, Backward, Left, Right
```
A `Spin Clockwise`/`Counter-clockwise` pair on one control drives a motor in both directions; `invert`
flips polarity; `Fire` triggers weapons (BurstMotor/pistons/SmartZone).

## Mapping to community notes
* "Line 3 weight class" = `Class:`. "Line 5/6 preview" = `has_thumb` + TGA (the "component count appended" is the count line right after it).
* "Line 108 skin" = chassis skin TGA; must be 256-multiple dimensions.
* "Line 153 shine" = `armor_extra` (visual/shine params, Ghidra `FUN_0044dbe0`).
* "Line 164 orientation", "line 165 wiring slots" = trailer orientation + `n_controls`.

## Verified in Ghidra (M4.5)
* **1.12 header `flag`** (`FUN_004dd8c0` → `FUN_004df560` → `comp+0x1e4`; read in `FUN_004dde50`): `isStandardBot` (`1` if every component has `standard = 1`, `0` otherwise; defaults `true` for `< 1.12` bots; ignored on load in `FUN_004de450`).
* **Control `kind`** (`FUN_004de450` → `FUN_00508ae0` → `FUN_00445680`): component control-action index (`0, 1, 2...` into the component's `0x14`-byte control-binding table), paired with `(group, slot)` via `FUN_00464650`.
* **`armor_extra`** (`FUN_0044dbe0`): visual/tint/shine parameters, unused by physics or combat mass.
* **Regular-component `height`** (`FUN_0045c740` `+0x38`): per-component mount-point vertical offset/elevation consumed during Bot Lab mount placement (`FUN_0045e510`).

## Verified in M6 (Cross-Game .bot Parity & Cheatbot2)
* **100% Stock RA2 v1.4 round-trip parity:** The C++ writer (`src/formats/bot.cpp`, `chassis_builder.cpp`, `wiring_editor.cpp`, `paint_shop.cpp`) emits `.bot` files that Stock *Robot Arena 2 v1.4* opens and edits cleanly — including generated chassis `RAW` meshes, UVs, Paint Shop skins, custom `1°`/`5°` component angles, Mirror X/Z placements, subtree transforms, wiring, and thumbnails.
* **Retail-exact Cheatbot2 wiring actions:** `Cannon` (`Button`: `Fire`), `Flamethrower` (`Button`/`Analog`: `Fire burst`), `Hovercraft` (`Analog`: `Forward`/`Backward`/`Left`/`Right`), `Magnet` (`Analog`: `Attract`/`Repel`; `Switch`: `Attract On/Off`/`Repel On/Off`; `Button`: `Attract On`/`Repel On`).

## Still unknown
* Exact meaning of `layout_flag` and minor 1.08 differences (only one sample).
* Exporter.exe (VB6 `.bot` editor) could not be run by the user, so no cross-check against it.
