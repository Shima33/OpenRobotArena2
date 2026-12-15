# DSL 2.1 vs stock RA2 v1.4 (component and armor comparison)

Method: both `Components.cfz` files were read with `Engine\tools\cfz.py` and compared key by key, case-insensitively, against the loose `.txt` files in `DSL 2.1\Components\` (829 `.txt` files). Differences are in values and keys, not whitespace.

## Where DSL gets its components
DSL uses both sources. Its `Components.cfz` has 128 entries (stock has 135). Loose `.txt` files in `Components\` are also loaded, and they are how the stock components are re-tuned.
- 58 names are in both `.cfz` files.
- 72 stock names also exist as loose DSL `.txt` files, and 40 of those are identical to stock.
- Most of the 58 names common to both `.cfz` files differ only by an added `hidden` or `sort` key. For example `hidden = 2` hides a component behind the cheat code, and `hidden = 1` removes it from the Bot Lab.

## Stock components DSL has re-tuned (loose `.txt` vs stock)

**Hit points:** DSL gives wheels and weapons `hitpoints` (stock mostly omits it, so the engine default applies). Its descriptions then state the value, such as "3500 hitpoints" or "1200 HP and 400 DP". "DP" is presumably damage points. That is a DSL description convention and not a key.
- Wheels get `hitpoints` of 1000 to 4000 (miniwheel 1000, night wheel 4000), plus `sort`.
- Weapons: bearclaw 1200, sawblades 2700 to 3600, polespikes 2600 to 4600, icepick 1600. A `fracture` key appears on the mud tire (500).

**Damage:**

| Component | piercing (stock → DSL) | concussion (stock → DSL) |
|---|---|---|
| bearclaw | .3 → 1.36 | .8 → 1.5 |
| blade2 | .3 → .6 | .8 → .6 |
| blade3 | .3 → .7 | .8 → .7 |
| blade4 | .3 → .8 | unchanged |
| icepick2 | .8 → 1.41 | .1 → .4 |
| sawblade2 to 5 | none → 2.18 | none → 0 |

**Wheels:**
- `grip` is raised: fatboy 1 → 1.3, wheel_slim 1 → 1.1, slipperbottom 1 → 1.3.
- Some wheels gain `mass` (miniwheel 10, rubber wheel 13).

**Motors and electrical:**
- carsteering1: `elecmaxinoutrate` -200 → -140.
- servo_motor2 and servo_motor3: `power` 4 40 → 10 4405, and `elecmaxinoutrate` -90 → -50.
- anglemotor `motorsound` changes to `motorloop3.wav`.

**Pistons:**
- burstpiston2 and burstpiston3: `airmaxinoutrate` -100 → -300 and -200.
- Servo pistons are replaced entirely. Name, model, directory, power and prismatic values all change: "VDMA Linear Actuator", `vdmaservo*.gmf`, `dir = pistons`, `force = 1000000`, `power = 40 40` and `airmaxinoutrate` of -16 to -20.

**Other:**
- smartzone: DSL adds a `smartzone4` size, `mass = .1` and `hidden = 2`.
- extender: the 140 cm style is dropped (styles end at 120 cm).
- DSL adds the passthru entry `anglemotor_collision`.
- ztek2 is marked `standard = 0`, with a description prefixed "bleh". This looks like a leftover debug edit.
- `damagesounds` changes on chassis_plast.

## Armor (not compared)
DSL uses a different armor set (16 entries, thicknesses 1/3/5/10, with the same 5-number line layout as stock). It is not comparable to stock and is excluded from analysis; the stock values in `component_txt_format.md` stand.

<!-- removed per user: armor comparison
## Armor (`RA2.cfz` → `Armor_Definitions.txt`)
All 20 `RA2.cfz` UI files differ in content from stock, but the key finding is `Armor_Definitions.txt`.
- Stock has 4 entries (the 5th number is the strength).
- DSL has 16 entries: each of the four materials in thicknesses 1, 3, 5 and 10, named e.g. "Steel 10", with icon `botlab\armor_steel10.tga`.

| Material | Layers | Weight | Strength |
|---|---|---|---|
| Plastic | 1, 3, 5, 10 | 3, 8, 14, 27 | 160, 480, 800, 1600 |
| Aluminum | 1, 3, 5, 10 | 4, 12, 19, 40 | 200, 600, 1000, 2000 |
| Titanium | 1, 3, 5, 10 | 5, 16, 25, 50 | 300, 900, 1500, 3000 |
| Steel | 1, 3, 5, 10 | 7, 20, 30, 65 | 350, 1050, 1750, 3500 |

**Reading the numbers:**
- Strength is roughly linear in layers and per-layer constant: plastic 160, aluminum 200, titanium 300, steel 350 per layer.
- Stock's single entry equals DSL's 3-layer entry for weight (8, 12, 16, 20). The strength differs by a factor of about 6 (stock steel 175, DSL "Steel 3" 1050).
- DSL rescaled hit points. It probably multiplies by a constant, or the engine does.
- Weight is sub-linear in layers (steel 7, 20, 30, 65).
- The first number is a material ID again (0, 1, 3, 2) and numbers 3 and 4 stay 0.

-->

## Other DSL details
- `RA2_Patch_V13.exe` is in `DSL 2.1`, alongside `Robot Arena 2.exe`.
- DSL has an `ra2.cfg` file of the form `[Begin Graphics Config]`.
- The DSL ReadMe says internal components become less effective as they take damage, based on distance from the hit.
