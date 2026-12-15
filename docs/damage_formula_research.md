# [Research] Cracked: `Robot Arena 2.exe`'s Real Impact Damage Formula (vs. BeetleBros' `183.9P + 100C`)

After 20+ years of treating BeetleBros' component numbers page as gospel, we finally pulled the actual impact damage pipeline straight out of `Robot Arena 2.exe` (`FUN_00489470`, `FUN_0045a5a0`, `Weapon::vt[6]` at `0x005032f0`, `CollisionInfo` `FUN_0045a430` / `FUN_0045a510`, and `FUN_00417330`).

The short version: the engine's math is way simpler than anyone expected—there are **no hidden "spinner vs. rammer" hacks**—and it explains almost every weird piece of RA2 combat folklore in one equation.

---

## The Actual Formula in `Robot Arena 2.exe`

Whenever two rigid bodies collide, the collision dispatcher (`0x00414d80`, registered by `FUN_00414cd0`) evaluates damage in **both directions** (`A` hitting `B`, and `B` hitting `A`) through `Component::vt[5]` (`0x004896b0`) → `Component::vt[6]` (`FUN_00489470`):

$$\text{baseDmg} = \left(10 \cdot P \cdot v_{\text{close}} \;+\; C \cdot J\right) \cdot \text{matScale}$$

Here is what every piece actually is under the hood:

* **$v_{\text{close}}$ (`FUN_0045a510` + `FUN_005207c0`):** The **contact-point closing speed** along the collision normal:
  $$\mathbf{v}_{\text{pt}} = \mathbf{v}_{\text{lin}}\;(+0\text{x}54) + \boldsymbol{\omega}\;(+0\text{x}64) \times (\mathbf{p}_{\text{contact}} - \mathbf{p}_{\text{COM}}\;(+0\text{x}30))$$
  $$v_{\text{close}} = |\text{dot}(\mathbf{v}_{\text{pt},A} - \mathbf{v}_{\text{pt},B},\; \mathbf{n})|$$
  Because it evaluates linear + angular velocity right at the point of contact, a spinning bar's tip speed counts directly—no separate RPM check needed.

* **$J$ (`FUN_0045a5a0`):** Half of the standard **rigid-body collision impulse**:
  $$\text{denom} = \text{invMass}_A + \text{invMass}_B + \text{dot}(\mathbf{r}_A \times \mathbf{n},\; I_A^{-1}(\mathbf{r}_A \times \mathbf{n})) + \text{dot}(\mathbf{r}_B \times \mathbf{n},\; I_B^{-1}(\mathbf{r}_B \times \mathbf{n}))$$
  $$J = 0.5 \cdot \frac{v_{\text{close}}}{\text{denom}} \qquad (\text{\_DAT\_006a55f0} = \texttt{0x3f000000} = 0.5)$$
  Two engine quirks are buried right inside `FUN_0045a5a0`:
  1. **Dynamic mass is capped at `100`:** `invMass = max(1/m, 0.01f)` (`_DAT_006a69cc = 0.01f`). Once a body exceeds 100 mass units, extra weight stops giving you more Concussion impulse.
  2. **Static/arena bodies use a hardcoded `invMass = 0.08f`** (`_DAT_006a6a0c = 0.08f`, effectively treating static geometry as a `12.5`-unit mass rather than infinite mass—almost certainly so slamming a wall didn't instakill bots).

* **$P$ and $C$ (`FUN_0045cf40`):** `piercing` (`+0x68`) and `concussion` (`+0x6c`) from the component `.txt`. Non-weapons aren't zeroed out—every base `MaterialObject` / `Component` (`FUN_00489110` / `FUN_00489250`) initializes **`P = 0.0`, `C = 1.0`** (`0x3f800000`).

* **$\text{matScale}$ (`MaterialObject` hierarchy, `&DAT_00715e00`):** Multiplied by the **attacker's** material scalar (`*(float *)(*(attacker + 0x64) + 4)`):
  * **Weapons (`FUN_00502e10`, `vt 0x006ab56c`):** **`0.8`** (`0x3f4ccccd`, hardcoded in `Weapon`'s constructor—8× higher than normal metal!)
  * **Arena walls/floor (`Arenium`, `FUN_00402c50`) & broken debris:** **`0.5`** (`0x3f000000`)
  * **Ram Plates (`ramplate1.txt: material = metal(.4)`):** **`0.4`** (4× a standard chassis hit)
  * **Standard Metal (`FUN_004891e0`; chassis, extenders, motors, etc.):** **`0.1`** (`0x3dcccccd`)
  * **Rubber (`FUN_004899e0`; `Wheel` `0x00507a50` & casters `material = rubber(0)`):** **`0.0`** (tires can never deal damage)
  * **Material guards in `FUN_00489470`:** `Arenium` hitting `Rubber` explicitly early-outs to `0.0` (arena floors/walls don't shred tires), and anything hitting `Arenium` always returns `0.0` (bots never damage the arena).

* **Directional Edge Normals (`Weapon::vt[6]` at `0x005032f0`):** If the weapon `.txt` defines `normal = <bool> x y z ...` entries (`+0x284`), the game transforms the collision normal into weapon-local space ($\text{Mat3}^T \mathbf{n}$, negated if `CollisionInfo->flipFlag` at `+0x34` is set), evaluates each edge vector:
  * `normal = false ...` (e.g. `axe.txt`, `blade1.txt`, `polespike1.txt`): `d = max(0.0, dot(localN, edgeNormal))` — hitting with the flat side or the dull back of a single-sided axe deals **0**.
  * `normal = true ...` (e.g. `battleaxe1.txt`, `fireaxe1.txt`, `mower_blade1.txt`): `d = fabs(dot(localN, edgeNormal))` — both sides of the edge cut (`Weapon` sets `+0x280 = 1` by default until parsed).
  * Multiple normals (e.g. `bearclaw1.txt`, `spikestrip1.txt`) are summed and capped at `1.0`:
    $$\text{finalDmg} = \text{baseDmg} \cdot \min\!\left(\sum d_i,\; 1.0\right)$$

* **The `< 10.0` Deadzone (`FUN_00417330`):** After all of the above, `FUN_00417330` compares damage against `_DAT_006a83b0 = 10.0f` (`0x41200000`). Hits with `dmg < 10.0f` are thrown away—**0 damage, 0 points** (only firing `target->vt[27:+0x6c]` spark/clank FX via `FUN_00417510`). Anything `>= 10.0f` enters `FUN_004175b0` → `FUN_00489620` → `target->vt[7:+0x1c]` (`TakeDamage`), awards match points (`FUN_004177e0`) in non-KOTH modes, and triggers crowd excitement tiers at **`50 / 100 / 300`** (`0x006a5840/44/48` → `5 / 10 / 20`).

* **Bonus Init Findings (`FUN_0045cf40`):**
  * Component `.txt` `mass = <float>` overrides rigid-body mass via `FUN_004b0c30` → `FUN_00520a40` (scaling inertia alongside mass—e.g. `sawblade2..5.txt` = `18, 20, 22, 24`).
  * Default class `maxHP` (`+0xe8`) / `fracture` (`+0xdc`) before `.txt` overrides (`switch(FUN_0049aa30())`): `case 1`: `400 / -`; `case 2`: `100 / 15.0f`; `case 3/4`: `400 / 20.0f`; `case 5`: `1000 / 20.0f`; `case 6`: `1000 / 60.0f`.

---

## Verdict: How Close Was BeetleBros' `D = 183.9P + 100C`?

**Shockingly close for a blind empirical test—and hilarious *why* it landed on `183.9`.**

Factor $v_{\text{close}}$ out of the real Weapon formula ($\text{matScale} = 0.8$):

$$\text{dmg} = (8 \cdot v_{\text{close}})\, P \;+\; \left(\frac{0.4 \cdot v_{\text{close}}}{\text{denom}}\right) C$$

Notice that **$v_{\text{close}}$ cancels completely** when you take the ratio of Piercing to Concussion:

$$\frac{\text{Piercing weight}}{\text{Concussion weight}} = \frac{8}{0.4 / \text{denom}} = 20 \cdot \text{denom} = \frac{20}{m_{\text{eff}}}$$

Plug in BeetleBros' exact test rig—*"a **10 kg weapon** on a 100 cm extender on a DDT Burst Motor hitting a chassis"*—and reverse-solve their `183.9 : 100` ratio:

* $20 \cdot \text{denom} = 1.839 \;\implies\; \text{denom} = 0.09195 \;\implies\; m_{\text{eff}} \approx \mathbf{10.88\text{ kg}}$!
* Even the absolute scale checks out: if `100C` was literally ~100 raw HP damage, $8 \cdot v_{\text{close}} = 183.9$ gives **$v_{\text{close}} \approx 22.99\text{ m/s}$** (~82.8 km/h tip speed on a 1 m DDT Burst Motor arm, which has `burst = 0 50 90`).

For that one specific `~10 kg` hammer rig, BeetleBros nailed the exe's math to within a few percent.

### Where `183.9P + 100C` Breaks Down (and Why Community Lore Got Confused)

Because they only measured at one fixed rig mass (~10.9 kg effective mass), they drew conclusions that turn out to be **false**:

1. **Myth: *"Mass is not used in the damage calculation."***
   * **Truth:** Mass and rotational inertia are literally the denominator of the Concussion term ($J$). Adding weight to a weapon on the same motor slows down its swing/spin ($v_{\text{close}}$ drops), which lowers the Piercing term and masks the extra impulse in $J$—and above `100`, the `invMass >= 0.01` clamp flattens chassis mass scaling anyway.
2. **Myth: *"Weapon mounting (spinner vs. static rammer) has a hidden `P` vs. `C` modifier."***
   * **Truth:** There is **zero** spinner-vs-rammer special casing anywhere in `Robot Arena 2.exe`. The `P : C` ratio is strictly $20 / m_{\text{eff}}$:
     * **Light ~4–5 kg spinner blade** ($m_{\text{eff}} \approx 5$): `P : C` is **`4.0 : 1`** (Piercing is **4× stronger** than Concussion—more than double what `183.9P + 100C` predicts). That is why Razor Tips and Pole Spikes (`P = 1, C = 0`) on high-RPM discs shred bots while high-`C` discs feel underwhelming.
     * **10 kg Burst-Motor Hammer** ($m_{\text{eff}} \approx 11$): `P : C` is **`~1.84 : 1`**—BeetleBros' `183.9P + 100C` sweet spot.
     * **Heavy 100 kg Rammer slamming a 100 kg Heavyweight** ($\text{invMass}_A = 0.01,\; \text{invMass}_B = 0.01 \implies m_{\text{eff}} \approx 50$): `P : C` flips to **`0.4 : 1`** (Concussion is **2.5× stronger** than Piercing). That is why a `metal(.4)` Ram Plate (`P = 0, C = 1`) or static Axe (`C = 0.9`) on a heavyweight brick hits like a freight train even at moderate drive speeds.
3. **Myth: *"Weapons with `normal` arbitrarily do less damage."***
   * **Truth:** There is no flat nerf on `normal` weapons—a dead-center edge strike (`dot = 1.0`) deals **100%** of `baseDmg`. Off-axis strikes simply scale by $\cos(\theta)$, and glancing hits drop below the **`10.0` damage cutoff** and register as zero.

---

## Update: Armor Mitigation & Chassis vs. Component Scaling (`#2`)

We just pulled the rest of the Armor & Chassis damage pipeline (`FUN_0044d710`, `FUN_004227d0`, `Chassis::TakeDamage` `0x0044f370`, `FUN_004df200` / `FUN_004e2540`, `FUN_004503e0`, `FUN_0044dc60`, and `FUN_004178a0` / `FUN_00417940`) from `Robot Arena 2.exe`:

1. **Armor is Surface-Area Mass + HP, Not a Flat Damage Multiplier (`FUN_0044d710`):**
   * On match load, the game sums the total 3D triangle surface area $A$ (m²) of the chassis mesh (`Chassis + 0x300`) and sets:
     $$\text{chassisMass} = \text{armor.weight} \cdot A \qquad (8 / 12 / 16 / 20\text{ kg/m}^2)$$
     $$\text{chassisMaxHp} = \lfloor \text{armor.strength} \cdot A \rfloor \qquad (80 / 100 / 150 / 175\text{ HP/m}^2)$$
   * **Unselected-armor glitch confirmed:** `Armor` ctor (`FUN_004227d0`, `vt 0x006a58a4`) initializes `id = 1`, `weight = 12.0f` (`0x41400000`), and `strength = 200.0f` (`0x43480000`), matching Starcore's documented `"Aluminum 2"` (`200`-strength) glitch.
   * `Chassis::vt[11]` (`0x0044dc60`) switches on `armorId (0..3)` to load `chassis_plast.txt`, `chassis_alum.txt`, `chassis_steel.txt`, or `chassis_tit.txt` strictly for armor-specific `damagesounds` (M4 Sound hook).

2. **Internal Component Spill Damage (`Chassis::TakeDamage` `0x0044f370` → `FUN_004e2540`):**
   * Before subtracting `dmg` from `curHp` (which goes negative—unclamped via `FUN_0044f4e0`), the chassis computes:
     $$\text{spillDmg} = \left(1 - \frac{\text{curHp}}{\text{maxHp}}\right) \cdot \text{dmg}$$
   * For every internal component (`comp->state == 1`) within `1.0 m` (`_DAT_006a5600`) of the impact point, it forwards:
     $$\text{compDmg} = \max(0,\; 1 - \text{dist}) \cdot \text{spillDmg}$$
     *(At `curHp <= 0`, `> 100%` of the hit spills straight into nearby batteries, motors, and control boards—while hitting `curHp <= 0` with `dmg > 40.0f` ticks `FUN_004df120` toward the 3-hit chassis destruction KO.)*

3. **Inverse-Strength Visual Denting (`FUN_004503e0`):**
   * Vertex displacement scales inversely with armor strength: $\text{maxDent} = 0.4\text{ m} \cdot (80 / \text{armor.strength})$ across a `1.0 m` radius, scaled by $\min(\text{dmg}, 100) / 100$.

4. **Myth Busted: *"Hitting components does more damage than hitting the chassis."***
   * **Truth:** `FUN_00417330` → `FUN_004175b0` → `FUN_00489620` dispatches the exact same `dmg` to both `Chassis::TakeDamage` and `Component::TakeDamage` (`FUN_004178a0` scores `1 pt = 1 dmg`; `FUN_00417940` only merges nearby floating damage numbers). The only reasons external components feel softer are lower max HP (`100`/`400`/`1000` vs. a large chassis surface-area pool) and `ramplate1.txt` (`material = metal(.4)`).

---

## Update: Fracture, Detachment, HP Degradation & Control Board (`#3`)

We finished the final piece of the core M3 combat puzzle in `Robot Arena 2.exe` (`FUN_0045cf40`, `FUN_0045f2b0`, `FUN_0045f4e0`, `FUN_0045f710`, `FUN_0045fa90`, `FUN_0048e0d0`, `FUN_004df120`, `FUN_004b3640`, `statusmeters.gib`):

1. **Component Category Defaults (`FUN_004622f0` → `FUN_0045cf40`):**
   * `type = power` (`1`): `400` HP, `fracture = 0` (never fractures/detaches)
   * `type = extenders` (`2`): `100` HP, `fracture = 15` (`disc*.txt` / `rotatorbar1.txt` override `500 / 20`)
   * `type = mechanics` (`3`) & `mobility` (`4`): `400` HP, `fracture = 20` (`caster*.txt` / `axle1.txt` set `damageable = false`)
   * `type = weapons` (`5`): `1000` HP, `fracture = 20` (`razortip1.txt` overrides `500`)
   * `type = extras` (`6`): `1000` HP, `fracture = 60` (`ramplate1.txt` `1000 / 40`, `flipper1.txt` `600 / 20`, `ballast*.txt` `damageable = false`)

2. **Exact 5-Condition Fracture Rule (`0x0045f2b3..0x0045f30e`):**
   * Evaluated **before** subtracting the current hit's damage, a component snaps off (`FUN_00417d70` → `FUN_0045f4e0(1)` → `FUN_0045f710`) **iff** all 5 hold:
     1. External (`mountZone > 1`) — internal parts never break off
     2. `curHp <= 0.0f` — **must already be at `0` HP from an earlier hit** (you cannot sever a full-HP part in a single blow)
     3. `fracture > 0.0f`
     4. `dmg > fracture`
     5. Not already detached (`detachState == 0`)
   * Detachment awards `+20` crowd excitement, creates **one** loose `Arenium` (`0.5×`) debris body, recursively sweeps every child component mounted to it, and notifies `Robot` so broken wheels/motors/weapons immediately go dead.

3. **HP Degradation (`FUN_0045fa90` `ScaleByHP`):**
   * Attached Batteries, Air Tanks, Motors, Pistons, and Steering units scale output/speed/force/torque by `0.5 + 0.5 * (curHp / maxHp)` down to a **50% floor at `0` HP**, and motors emit smoke (`FUN_0048e0b0(1)`) below `50%` HP.

4. **The Control Board / Traffic-Light Surprise (`FUN_004b3640`, `statusmeters.gib`):**
   * Community lore assumed the 3 traffic lights tracked Control Board HP—**false!** `controlboard.txt` actually has `damageable = false` (`type = power`, `fracture = 0`), so an internal Control Board takes **0 spill damage**.
   * Instead, `FUN_004b3640` drives the three status dots strictly from **`robot->critHits` (`0x0044f370` → `FUN_004df120`**, incremented whenever a `0` HP chassis takes a hit `> 40.0` damage):
     * **`critHits = 0`:** Solid **Green** dot
     * **`critHits = 1`:** Blinking **Yellow** dot (`0.4s`) + `critical_hit.wav` & sparks
     * **`critHits = 2`:** Fast-blinking **Red** dot (`0.2s`) + sparks
     * **`critHits >= 3`:** All dots dark, all actuators killed, robot eliminated (`DESTROYED`).


