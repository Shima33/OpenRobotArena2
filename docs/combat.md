# Combat, power and drive notes (community-sourced, UNVERIFIED against Robot Arena 2.exe)

Source: BeetleBros "exact component numbers" page (derived from Components.cfz text files).
Everything here is a hypothesis to confirm by Ghidra research on `Robot Arena 2.exe` before milestone M3.

## Damage
* Damage potential: `D = 183.9*P + 100*C` (P = `piercing`, C = `concussion`).
  Defined as damage dealt to a chassis by a 10 kg weapon on a 100 cm extender on a DDT burst motor at max power.
  It is a *relative* measure only.
* Actual damage varies with:
  * impact **speed** (faster = more damage);
  * weight only indirectly (heavier = slower = less damage). **Mass is not used in the damage calculation.**
  * target: hitting other components does more damage than hitting the chassis.
* Weapons with `normal` (directional edges) do less damage even when hitting correctly.
* P and C interact with mounting:
  * static (rammer/hammer) + concussion-heavy is strongest;
  * spinner + piercing-heavy is stronger than spinner + concussion or static + piercing.
* Default component hitpoints 1000; razor tips 500.

## Power
* Spin motors always drain 100 regardless of `elecMaxInOutRate` (bug). Burst motors drain ~62.5% of the txt value.
* Battery output should be >= motor input; battery drain is exponential (never reaches 0, motors slow down as it depletes).

## Drive ("Magic Mobility")
* Driving is NOT physical: force is applied directly to the chassis when a driven motor has a wheel touching the ground.
* Force depends on motor **power** (gain), not max speed. Max speed only matters for spinning weapons.
  Power sets how fast a weapon reaches max speed and how hard it is to stop.

## Engine implications
* Drive model: implement as a direct force on the chassis, gated on wheel contact (`contact` zone).
* Model the spin-motor 100 drain and burst 0.625 factor as defaults, optionally behind a "faithful" flag.
* Damage model: start with `speed * D`-style scaling, then replace with the exe's real formula once extracted.

## To verify in Robot Arena 2.exe
1. Constants 183.9 and 100 (search float immediates).
2. Per-hit damage function: inputs (relative speed, normal dot, material, target type).
3. Fracture/detach threshold logic and armor interaction.
4. Magic Mobility force formula; battery exponential curve.

## Ghidra-verified findings (Robot Arena 2.exe, x86, base 0x400000)
- Component `.txt` descriptor parser `FUN_004622f0`: `hitpoints` -> `int +0x98`; `fracture` -> `float +0xb4`; **`hidden` -> `int +0xec`** (descriptor struct, distinct from the runtime object's `+0xec`).
- Weapon `.txt` parser `FUN_0045cf40`: `piercing` -> `float +0x68` (`param_1[0x1a]`), `concussion` -> `float +0x6c` (`param_1[0x1b]`), via `FUN_00461550`.
- Core runtime damage handler `FUN_0045f2b0(this, float dmg, src)` (vtable slot 7 / `+0x1c` in 15 classes per `docs\re\combat\callers\0045f2b0\index.txt`):
  - Runtime HP fields: max `int +0xe8` (`FUN_00401780`), current `float +0xec` (`FUN_00401770`), state `int +0xe4`, `damageable`-like byte `+0x9c` (`FUN_0045f390`).
  - Note `_DAT_006a54c4` = **`0.0f`** (`0x00000000`, pooled in `.rdata` across unrelated functions).
  - Pre-check when `1 < *(int *)(this + 0xe4)`: if `curHp <= 0.0f && 0.0f < *(float *)(this + 0xdc) < dmg && *(int *)(this + 0xe0) == 0`, calls `FUN_00401dc0(this)` and `FUN_00417d70(this)`.
  - If `FUN_0045f390() != 0 || 1 < *(int *)(this + 0xe4)`: clamps `dmg <= curHp`, subtracts from `curHp`, and if `*(int *)(this + 0xf0) != 0 && 0.0f < dmg`, calls `FUN_004df4b0` (logs event/state fields at `+0xd8..+0xe8`).
- Verified virtual `TakeDamage` (`+0x1c`) wrappers + RTTI vtables:
  - `_DAT_006a55f0` = **`0.5f`** (`0x3f000000`): both `FUN_0048e0d0` and `FUN_004f6dd0` call `FUN_0045f2b0` first, then if `(float)curHp / (float)maxHp < 0.5f` and flag (`+0x284` in `FUN_0048e0d0`, `+0x290` in `FUN_004f6dd0`) is non-zero, call `FUN_0048e0b0(1)` (`*(+0x1d4) = 1; *(+0x324) = 1`).
  - `FUN_0048e0d0` sits at `+0x1c` for `.?AVBurstMotor@@` (vtable `0x006a679c`, COL `0x006bcc48`), `.?AVMotor@@` (`0x006a8504`, COL `0x006be3cc`), `.?AVServoMotor@@` (`0x006aafdc`, COL `0x006c3310`), and `.?AVSpinMotor@@` (`0x006ab214`, COL `0x006c3764`).
  - `FUN_004f6dd0` sits at `+0x1c` for `.?AVSteering@@` (vtable `0x006ab2dc`, COL `0x006c3894`).
  - `0x00503c00` (`Cannon::TakeDamage`, unanalyzed-header code in `ra2_decomp_ghidra.gpr`, slot 7 at `0x006ab600` in `.?AVCannon@@` vtable `0x006ab5e4`, COL `0x006c3b60`): checks `*(int *)(src + 0x38) == 0`; if zero, tail-jumps to `FUN_0045f2b0`, else returns `0.0f`.
- Verified `CollisionHandler` RTTI & vtable chain (for tracing impact callbacks next):
  - `TypeDescriptor`: `0x006f2298` (`.?AVCollisionHandler@@` at `+0x08 = 0x006f22a0`).
  - `CompleteObjectLocator`: **`0x006bd014`** (`{0, 0, 0, 0x006f2298, 0x006bd004}`).
  - Vtable at **`0x006a6a14`** (`0x006a6a10 -> 0x006bd014`): `[0]=0x0045ab00, [1]=0x0045a860, [2]=0x0049b870, [3]=0x0045a900, [4]=0x0045a8f0, [5]=0x0045ad10`, followed by `0x006a6a30` (`COL 0x006bd04c`).
- Constants 183.9 / 0.625 NOT literally present in exe (`f32:183.9` = 0 hits; empirical BeetleBros D formula is not literal code).
- **`Robot::Update` (`0x004dc3f0`), `Battery` (`vt 0x006a90b4`), `AirTank` (`vt 0x006a9134`), & Motor/Piston Power (`Robot Arena 2.exe`, VERIFIED):**
  - `Battery` (`FUN_004b3f30`) and `AirTank` (`0x004b42e0`) use identical structs: `+0x280 = totalCap` (`electotal` / `airtotal`), `+0x284 = curCharge`, `+0x28c = ratePerUnit = maxInOutRate / totalCap`, `+0x290 = curMaxRate`. Reset (`FUN_004b3d90`) sets `curCharge = totalCap` and `curMaxRate = totalCap * ratePerUnit`.
  - Match setup (`FUN_004dd110`) sums `robot->maxAir (+0x84)` via `vt[24:+0x60]` and `robot->maxElec (+0x88)` via `vt[25:+0x64]`. Every tick, `Robot::Update` sums `curAir (+0x8c)` / `curElec (+0x90)` (`Battery::GetCurrentElec` / `AirTank::GetCurrentAir` = `0x004b4270` -> `fld [ecx+0x284]`), and updates HUD bar fractions `+0xa4 = curAir / maxAir`, `+0xa8 = curElec / maxElec`.
  - Every tick, `Robot::Update` queries every component's `vt[23:+0x5c](dt, &outAir, &outElec)` (`val1` at `[esp+8]` = Air, `val2` at `[esp+0xc]` = Elec; `< 0` summed into demand, `> 0` into supply):
    - `Battery::vt[23]` (`0x004b40a0`) returns `outElec = ScaleByHP(dt * curMaxRate)`; `AirTank::vt[23]` (`0x004b4450`) returns `outAir = ScaleByHP(dt * curMaxRate)`.
    - **`ScaleByHP` (`FUN_0045fa90(val)`):** returns `0.5f * val` if `curHp < 0.0f`, else `((curHp / maxHp) * 0.5f + 0.5f) * val`.
  - When match power is active (`robot + 0x80 != 0`, set by `FUN_004dc5bc`):
    - **Air:** if `airSupply > 0 && airDemand > 0`: `airEff` (`DAT_00714a6c`) `= min(airSupply / airDemand, 1.0f)`, `airDrainLoad` (`_DAT_00714a74`) `= min(airDemand / airSupply, 1.0f)` (else both `0.0f`).
    - **Electricity:** if `elecSupply > 0 && elecDemand > 0`: `elecEff` (`_DAT_00714a70`) `= clamp(elecSupply / elecDemand, 0.25f, 1.0f)` (`0x3e800000 .. 0x3f800000`), `elecDrainLoad` (`_DAT_00714a78`) `= min(elecDemand / elecSupply, 1.0f)` (else both `0.0f`).
    - When `robot + 0x80 == 0`: `airEff = 1.0f`, `elecEff = 1.0f`, `airDrainLoad = 0.0f`, `elecDrainLoad = 0.0f`.
  - **Both `Battery::Update` (`0x004b40c0`) and `AirTank::Update` (`0x004b4470`) use the SAME Euler exponential decay** (contrary to the community "linear air" note below):
    - If `curCharge <= 0.0f`: `curCharge = 0.0f`, `curMaxRate = 0.0f`.
    - Else: `curDrainRate (+0x288) = (drainLoad == 0.0f ? 0.0f : drainLoad * curMaxRate)`; `curCharge -= dt * curDrainRate`; `curMaxRate = max(0.0f, curCharge * ratePerUnit)`.
  - **All Power/Air Consumer `vt[23:+0x5c]` Implementations (verified):**
    - **`SpinMotor` (`0x004f59c0`):** Ignores `.txt` `elecmaxinoutrate` (`+0x2a4`) completely — returns `outElec = -(float)abs(*(int *)(this + 0x298)) * dt` (`-100.0f * dt` at full throttle, `0` when stopped).
    - **`Steering` (`0x004f6cd0`):** **Also ignores `.txt` `elecmaxinoutrate` (`+0x2dc`) completely** — returns `outElec = -(float)abs(*(int *)(this + 0x2cc)) * dt` (`-100.0f * dt` at full lock). Note: `Steering` updates motor torque with `elecEff` and steer factor `0.7f` (`0x3f333333`) + `(pi/6)` in `0x004f6790`/`0x004f6850`.
    - **`BurstMotor` (`0x00446d70` + `0x00446dd0` + `0x00446670`):** Returns `outElec = min(1.0f, 1.0f) * elecMaxInOutRate * dt` only on trigger (`+0x288 != 0`) or while its `0.6s` extend timer (`+0x298 = 0x3f19999a` set in `FUN_00446810`) `> 0.0f`, and `0` during retraction (explaining the community's `~62.5%` average duty-cycle measurement vs a 1s fire interval!).
    - **`ServoMotor` (`0x004ed440` + `0x004ed470`):** When active speed `*(int *)(+0x2a8) != 0`, returns `outElec = dt * (float)abs(hpScaledSpeed) * 0.01f * elecMaxInOutRate` (`0x006a69cc = 0.01f`).
    - **`BurstPiston` (`0x00448980` + `0x004489e0` + `0x00448650`):** Uses `airMaxInOutRate (+0x290)`; drains `outAir = airMaxInOutRate * dt` on trigger (`+0x284 != 0`) or while its **`0.25s`** timer (`+0x294 = 0x3e800000` set in `FUN_00448750`) `> 0.0f`, and `0` during retraction.
    - **`ServoPiston` (`0x004edfe0` + `0x004ee010`):** When `*(int *)(+0x29c) != 0`, drains `outAir = dt * (float)abs(*(int *)(+0x29c)) * 0.01f * airMaxInOutRate`.
    - **Cheatbot2 components:** `Cannon` (`0x00503b70` / `0x00503bd0`: air while active/cooldown), `Flamethrower` (`0x00504c50`: both `outAir = dt * (+0x288)` and `outElec = dt * (+0x28c)`), `Hovercraft` (`0x00505ea0`: `outAir = dt * (+0x2b8)` when thrust != 0), `Magnet` (`0x00506920`: `outElec = dt * (+0x29c)` when active).
### Verified Impact Damage Pipeline (`#1`, `Robot Arena 2.exe`)
*(For the full write-up & mathematical comparison against BeetleBros' `D = 183.9P + 100C`, see [damage_formula_research.md](damage_formula_research.md).)*
- **Contact-Point Closing Speed (`FUN_0045a510` + `FUN_005207c0`, invoked by `CollisionInfo` ctor `FUN_0045a430`):**
  - Evaluates point velocity on each body: `v_pt = v_lin (+0x54) + omega (+0x64) x (contactPt - com (+0x30))`.
  - `closingSpeed (+0x00) = |dot(v_ptA - v_ptB, n)|`.
  - Rigid-body masses `mA`, `mB` (`+0x2c`, `+0x30`) read from `*(float *)(hkRigidBody + 0x190)` via `FUN_0045a500` (`DAT_006f2210 == 1`; `FUN_0045a4f0` at `+0x128` otherwise).
  - Normal vector is stored at `+0x04..+0x10`, contact point at `+0x14..+0x20`, body pointers at `+0x24`/`+0x28`, `flipFlag` at `byte +0x34`, and `validFlag` (`1`) at `byte +0x35`.
- **Rigid-Body Effective Impulse (`FUN_0045a5a0`):**
  - Returns `0.0f` if `!validFlag (+0x35)` or either rigid body pointer (`+0x24`, `+0x28`) is null.
  - `invMass = (m <= 0.0f) ? 0.08f : max(1.0f / m, 0.01f)` (`_DAT_006a6a0c = 0.08f`, `_DAT_006a69cc = 0.01f`, capping effective mass at `100` and treating static/zero-mass bodies as mass `12.5`).
  - `denom = invMassA + invMassB + dot(rA x n, I_A^-1 * (rA x n)) + dot(rB x n, I_B^-1 * (rB x n))` (world-space inverse inertia tensor `I^-1` at body `+0x10c` via `FUN_0045a7f0`/`FUN_0045a780`).
  - `J = (closingSpeed / denom) * 0.5f` (`_DAT_006a55f0 = 0.5f`).
- **Material Classes & Defaults (`MaterialObject` hierarchy, `&DAT_00715e00`):**
  - `Material` (`FUN_00402c70`, vt `0x006a5548`) & `Metal` (`FUN_004891e0`, vt `0x006a83dc`): default `damageScale (+0x04) = 0.1f` (`0x3dcccccd`).
  - `Weapon` ctor (`FUN_00502e10`, vt `0x006ab56c`): overrides its `Metal` `damageScale` to **`0.8f` (`0x3f4ccccd`)** (and sets `bothSides (+0x280) = 1`).
  - `Arenium` (`FUN_00402c50`, vt `0x006a5534`; `Arena` & detached debris): **`0.5f` (`0x3f000000`)**.
  - `Rubber` (`FUN_004899e0`, vt `0x006a83f0`; `Wheel` `0x00507a50` & casters): **`0.0f`**.
  - Component `.txt` `material = <name>(<float>)` overrides material type and `damageScale` in `FUN_0045cf40` (e.g. `ramplate1.txt`: `material = metal(.4)` -> `0.4f`; `caster.txt`: `material = rubber(0)` -> `0.0f`).
  - Base `MaterialObject` / `Component` ctor (`FUN_00489110` / `FUN_00489250`) defaults: `Material = Metal (0.1f)`, `piercing (+0x68) = 0.0f`, `concussion (+0x6c) = 1.0f`.
- **Base Impact Damage Formula (`Component::vt[6]` = `FUN_00489470`, tail-called by `Component::vt[5]` `0x004896b0`):**
  - Material guards: returns `0.0f` if `(attacker.mat == Arenium && target.mat == Rubber)` or `(target.mat == Arenium)`.
  - `baseDmg = (attacker.piercing * closingSpeed * 10.0f + attacker.concussion * J) * attacker.material.damageScale` (`_DAT_006a57a8 = 10.0f` / `0x41200000`).
  - *(Explains BeetleBros empirical notes: `piercing` scales purely with mass-independent `closingSpeed * 10.0f` favoring fast light spinners, whereas `concussion` scales with mass/inertia-weighted rigid-body impulse `J` favoring heavy rammers/hammers.)*
- **`Weapon::vt[6]` (`0x005032f0`) Directional Edge Normals (`normal = true|false x y z ...`):**
  - Computes `baseDmg = FUN_00489470(...)`; if `normals (+0x284)` is empty, returns `baseDmg`.
  - Transforms world collision normal `collisionInfo + 0x04` into weapon-local space (`Mat3^T * n` via `FUN_0051e6d0`, negated via `FUN_00450190` if `CollisionInfo->flipFlag (+0x34) != 0`).
  - Sums `d = dot(localN, wn)` over all edge normals (`fabs(d)` if `bothSides (+0x280) != 0`, else `max(0.0f, d)`), and returns `baseDmg * min(dotSum, 1.0f)`.
- **Minimum Damage Gate & Dispatch (`0x00414d80` -> `FUN_00417330` -> `FUN_004175b0`):**
  - `FUN_00417330` enforces minimum damage threshold `_DAT_006a83b0 = 10.0f` (`0x41200000`): hits with `dmg < 10.0f` apply **zero damage and zero score** (still run `target->vt[27:+0x6c]` hit FX via `FUN_00417510`).
  - Hits with `dmg >= 10.0f` call `FUN_004175b0` -> `FUN_00489620` -> `target->vt[7:+0x1c]` (`TakeDamage`), evaluate crowd excitement thresholds (`50.0f / 100.0f / 300.0f` at `0x006a5840/44/48` -> `5 / 10 / 20`), and award match points (`FUN_004177e0`) in non-KOTH modes.
  - Only 2 other `vt[6]` overrides exist in the binary (both M5 scope): `Arena::vt[6]` (`0x00405090`) for arena hazards/breakables and `Cannon::vt[6]` (`0x00503c30`) for `"ball"` projectile impacts (`2 * speed + 0.8f * J`); both fall back to `FUN_00489470`.
- **Component Default HP & Fracture Table (`FUN_0045cf40` `switch(FUN_0049aa30())`):**
  - `case 1`: `maxHP (+0xe8) = 400`; `case 2`: `maxHP = 100, fracture (+0xdc) = 15.0f` (`0x41700000`); `case 3/4`: `maxHP = 400, fracture = 20.0f` (`0x41a00000`); `case 5`: `maxHP = 1000, fracture = 20.0f`; `case 6`: `maxHP = 1000, fracture = 60.0f` (`0x42700000`) (overridden by `.txt` `hitpoints` / `fracture`).

### Verified Armor & Chassis-vs-Component Pipeline (`#2`, `Robot Arena 2.exe`)
- **Surface-Area Mass & Hitpoints (`FUN_0044d710`):**
  - Sums total 3D chassis mesh triangle surface area `A` (in m², stored at `Chassis + 0x300` via `0.5f * |cross(e1, e2)|` for each triangle in the chassis mesh).
  - Sets chassis Havok rigid-body mass (`FUN_00525090`) to `armor.weight (+0x38) * A` (`8 / 12 / 16 / 20 kg/m²`).
  - Sets `maxHp (+0xe8) = (int)(armor.strength (+0x40) * A)` (`80 / 100 / 150 / 175 HP/m²`) and `curHp (+0xec) = (float)maxHp` via `FUN_0044d8c0`.
  - **Unselected-armor glitch verified:** `Armor` ctor (`FUN_004227d0`, `vt 0x006a58a4`, embedded at `Chassis + 0x304`) initializes `id = 1`, `weight = 12.0f` (`0x41400000`), and `strength = 200.0f` (`0x43480000`), matching Starcore's documented `"Aluminum 2"` double-strength glitch.
- **Internal Component Spill Damage (`Chassis::TakeDamage` `0x0044f370` → `FUN_004df200` → `FUN_004e2500` → `FUN_004e2540`):**
  - `Chassis::TakeDamage` does **not** clamp `curHp` at `0` (`FUN_0044f4e0` writes `curHp - dmg` directly, so `curHp` goes negative).
  - Before subtracting `dmg`, computes `spillDmg = (1.0f - curHp / maxHp) * dmg` (`_DAT_006a5600 = 1.0f`).
  - For each internal component (`comp->state (+0xe4) == 1` via `FUN_0045ed20`) at 3D world distance `dist` (`FUN_0042d190`) from the impact point, deals `compDmg = max(0.0f, 1.0f - dist) * spillDmg` via `FUN_00489620` (`comp->TakeDamage`).
- **Chassis Destruction (`0x0044f370` → `FUN_004df120`):**
  - When `curHp <= 0.0f` and `dmg > 40.0f` (`_DAT_006a69f8 = 0x42200000`), increments `robot->critHits (+0xbc)` (`1, 2, 3`), calls `FUN_004df180(hits * 10, 1.0f)`, and destroys the robot on the 3rd hit (`2 < +0xbc`, `FUN_00417cc0`).
- **Visual Chassis Denting (`FUN_004503e0` + `FUN_0044b820`/`FUN_0044b970`):**
  - Match-time chassis subdivision (`FUN_0044b820` → `FUN_0044b970`) refines side walls (mid-height ring) and top panels (interior vertices) while keeping collision hulls on the original `.bot` `RAW` mesh.
  - Scales maximum dent depth inversely with armor strength: `maxDent = 0.4f * (80.0f / armor.strength)` (`_DAT_006f20d4 = 0.4f`, `_DAT_006a6a00 = 80.0f`), within `1.0 m` (`_DAT_006f20cc = 1.0f`) vertex radius, normalized by `min(dmg, 100.0f) / 100.0f` (`_DAT_006f20d0 = 100.0f`).
  - Evaluates distance from each vertex's **rest position** (`0x00450567`), so downward axe hits dent the top panel inward and upward underside popup hits repeatedly balloon/puff the top panel upward without stalling (with tall-chassis underside reach extended above chassis height in OpenRobotArena2).
- **Armor Collision Sounds (`Chassis::vt[11]` `0x0044dc60`):**
  - Switches on `armorId (0..3)` to load `chassis_plast.txt`, `chassis_alum.txt`, `chassis_steel.txt`, or `chassis_tit.txt` strictly for armor-specific `damagesounds` (M4 Sound hook).
- **No Chassis-vs-Component Damage Multiplier:**
  - `FUN_00417330` → `FUN_004175b0` → `FUN_00489620` passes the exact same `dmg` to both `Chassis::TakeDamage` (`0x0044f370`) and `Component::TakeDamage` (`0x0045f2b0`). `FUN_004178a0` scores `1 pt = 1 dmg`, and `FUN_00417940` only coalesces nearby floating damage popups.

### Verified Fracture, Detachment, HP Degradation & Control Board Pipeline (`#3`, `Robot Arena 2.exe`)
- **Component Category Defaults (`FUN_004622f0` `type =` → `desc + 0x24` → `FUN_0045cf40` `switch`):**
  - `1 = power` (`maxHP = 400`, `fracture = 0.0f` — never fractures/detaches; Batteries, Air Tanks, Control Board)
  - `2 = extenders` (`maxHP = 100`, `fracture = 15.0f`; `disc*.txt` & `rotatorbar1.txt` override `500 / 20`)
  - `3 = mechanics` (`maxHP = 400`, `fracture = 20.0f`; Spin/Servo/Burst motors, Pistons, Steering)
  - `4 = mobility` (`maxHP = 400`, `fracture = 20.0f`; Wheels; `caster*.txt` sets `damageable = false`)
  - `5 = weapons` (`maxHP = 1000`, `fracture = 20.0f`; `razortip1.txt` overrides `hitpoints = 500`)
  - `6 = extras` (`maxHP = 1000`, `fracture = 60.0f`; `ramplate1.txt`: `1000 / 40`, `flipper1.txt`: `600 / 20`, `ballast*.txt`: `damageable = false`)
- **Damageability Gate (`Component::TakeDamage` `FUN_0045f2b0`, `0x0045f317..0x0045f329`):**
  - Internal components (`mountZone (+0xe4) <= 1`) with `damageable = false` (`desc + 0x9c == 0` via `FUN_0045f390` — e.g. `controlboard.txt`, `ballast*.txt`, `anchor*.txt`, `caster*.txt`, `axle1.txt`) take **0 damage**. In OpenRobotArena2, axles remain attached to their parent motor on wheel-only detachment and transfer any damage taken into the parent motor.
  - All external components (`mountZone > 1`) and `damageable = true` internal components (Batteries, Air Tanks, internal Motors) take damage clamped to `curHp >= 0.0f` (`dmg = min(dmg, curHp)`).
- **HP Performance Degradation (`FUN_0045fa90` `ScaleByHP`, 14 callers) & Motor Smoke (`FUN_0048e0d0` / `FUN_004f6dd0` / `FUN_0048e020`):**
  - `ScaleByHP(val) = (curHp < 0.0f ? 0.5f : 0.5f + 0.5f * (curHp / maxHp)) * val` scales Battery/AirTank supply (`0x004b40ae`, `0x004b445e`) and all Motor/Piston/Steering speed/force/torque down to **50% at `0` HP** (attached components never shut off purely from `0` HP).
  - Motors (`FUN_0048e0d0`) and Steering (`FUN_004f6dd0`) enable their smoke/spark emitter (`FUN_0048e0b0(1)`) once `curHp / maxHp <= 0.5f`, turning it off (`FUN_0048e0b0(0)`) if detached (`FUN_0048e020`).
- **Exact Fracture & Detachment Rule (`0x0045f2b3..0x0045f30e` → `FUN_00417d70` → `0x00417dc0` → `FUN_0045f4e0(1)` → `FUN_0045f710`):**
  - Evaluated **before** subtracting the current hit's damage from `curHp`; triggers iff ALL 5 hold:
    1. `mountZone (+0xe4) > 1` (external — internal parts never detach)
    2. `curHp <= 0.0f` (already depleted to `0` HP by a prior hit — cannot break off on the same hit that first empties HP)
    3. `fracture (+0xdc) > 0.0f`
    4. `dmg > fracture`
    5. `detachState (+0xe0) == 0`
  - Deferred via `FUN_00417d70`, then `FUN_0045f4e0(1)` awards `+20` (`0x14`) crowd excitement, creates one loose `Arenium` (`damageScale = 0.5f`) debris rigid body, and `FUN_0045f710` recursively transfers the root (`detachState = 1`) and every attached child component (`detachState = 2`) onto that debris body, notifying `Robot` (`FUN_004df100` → `FUN_00417c70`) so detached wheels/motors/weapons/power stop operating.
- **Control Board (`0x006a6b3c`) & Traffic Lights (`FUN_004b3640`, `statusmeters.gib`) — Verified:**
  - `controlboard.txt` has `type = power` (`fracture = 0`) and `damageable = false`, so an internal Control Board **never takes spill damage**. `Robot` stores `ControlBoard*` at `+0x3c` (`FUN_004dbf40`), and input dispatchers (`FUN_004dd580` / `FUN_004dd5f0`) require `!robot->isDestroyed (+0xc0) && robot->controlBoard (+0x3c) != nullptr`.
  - The 3 status-card traffic lights (`red dot` `x=19`, `yellow dot` `x=24`, `green dot` `x=29` in `statusmeters.gib`) are driven by **`robot->critHits (+0xbc)`** (`FUN_004df120` → `FUN_00417d30` → `FUN_004b3640`), NOT Control Board HP:
    - `critHits == 0`: **Green dot ON** (solid, blink `0.0s`)
    - `critHits == 1`: **Yellow dot ON** (blinking at `0.4s` = `0x3ecccccd`) + `critical_hit.wav` & sparks (`FUN_004df180(10, 1.0f)`)
    - `critHits == 2`: **Red dot ON** (fast blink `0.2s` = `0x3e4ccccd`) + sparks (`FUN_004df180(20, 1.0f)`)
    - `critHits >= 3` (`FUN_00417cc0`): **All dots OFF**, `robot->isDestroyed (+0xc0) = 1` (`FUN_004df1a0(1)` shuts off all actuators via `LAB_00508c00`), eliminated as `DESTROYED`.
  - `FUN_004df4b0` is `Robot::RecordLastAttacker` (`+0xd8..+0xe8` time/dmg/attacker tracking), not a critical-hit handler.

### Remaining Ghidra RE Targets
- **M3:** **All core M3 Combat RE (`#1`, `#2`, `#3`) complete!** Ready for C++ implementation in `Engine`.
- **M5 (moved from M3):** `#4` `Arena::vt[6]` (`0x00405090`) and arena hazard controllers/scripts verified below and implemented in M5; `Cannon::vt[6]` (`0x00503c30`) and `Flamethrower` are verified in M4.5 Addendum §5 below (scheduled for M6 Bot Lab implementation).

---

## Arena Hazards & Scripted Damage (Milestone 5 Step 3 — Ghidra-Verified)

Source: Ghidra RE of `Robot Arena 2.exe` (`Arena::Arena` `0x00402990`, `Arena::vt[6]` `0x00405090`, `PrismaticController`, `HingeController`, `plus` bindings) and `Arenas/*.py` / `Hazards.py`.

- **Arena Tick Rate (`Arena::Arena()` `0x00402990`):**
  - Initializes `tickInterval (+0xb0) = 0.25f` (`0x3e800000`, **4 Hz**) and `bHazardsOn (+0xb4) = 1`.
  - In `Hazards.py`, `Flame` and `Electricity` advance timers by `+= 0.25` per tick (1x real-time), whereas `Spikes`, `HellRaiser`, `PitSlider`, `Hammer`, and `Smasher` increment `timer += 0.5` per tick — running at **2x real-time** relative to their raw counter values (e.g., `PitSlider(delay=45)` opens at **22.5 s**; `Spikes` fire **0.5 s** after zone entry and reset at **1.25 s**).
- **Arena Hazard Impact Damage (`Arena::vt[6]` `0x00405090`):**
  - `Arena::SetSubMaterial` (`0x00404b00`) and `Arena::SetSubMaterialSound` (`0x00404cc0`) populate a per-body table (`Arena+0xd8`) mapping named arena rigid bodies (and xtra props at `Arena+0xb8`) to `(material, damageScale, wavPath)` — e.g., spikes `0.7`, saws/hammers `0.8`, compressor arms `0.9`, cinderblocks `1.0`.
  - On collision with a registered arena body, `Arena::vt[6]` computes `dmg = FUN_0045a5a0(collInfo) * mat->damageScale (+0x04)`:
    - Bypasses `Component::vt[6]`'s `Arenium` vs `Rubber` immunity, so arena hazards damage rubber wheels.
    - Plays the registered `SetSubMaterialSound` WAV via `FUN_00419240` whenever **`dmg > 0.5f`** (`0x006a579c`).
    - Returns `dmg` into `FUN_00417330`'s standard `10.0f` gate for component/chassis HP damage and scoring.
  - Unregistered arena bodies fall back to `Component::vt[6]` (`Arenium`, `0.5f * J`, `0` vs `Rubber`).
- **`PrismaticController` (`Arena::AddPrismatic` `0x00404800`, vtable `0x006a91b8`):**
  - `AddPrismatic(body1, body2, ax, ay, az, minLimit, maxLimit, initialOffset)` creates a prismatic axis constraint between `body1` and `body2` with `[minLimit, maxLimit]` and translates `body2` by `initialOffset`.
  - `SetPowerSettings(maxVel, gain)` (`0x004b2af0`) stores `maxVel` at `+0x74` and `gain` at `+0x78`.
  - `ApplyForce(amount)` (`0x004b51b0`) applies a one-shot linear force along the prismatic axis via `FUN_004b0950` (used by `Spikes`, which retract under gravity).
  - `ApplyMotor` (`0x004b5240`): if `dir (+0x80) == 0` or the slider is within `0.05 m` (`0x006a91b0`) of the target limit, auto-locks when `autoLock (+0x7d)` is set; otherwise, if moving opposite `dir`, below `maxVel (+0x74)`, or sleeping, calls `ApplyForce(-(float)dir * gain)` — explaining `Saws`'s negative gain `SetPowerSettings(2.0, -2000)` with `dir = 1` (`-1 * -2000 = +2000 N` upward).
- **`HingeController` (`Arena::GetHinge` `0x004b93f0`):**
  - `SetPowerSettings(maxVel, gain)` (`0x004810e0`) stores `maxVel` at `+0xb0/+0xbc`, `gain` at `+0xb4`, and `maxTorque = gain * 40.0f` (`0x006a69f8`) at `+0xb8`.
  - `ApplyTorque(amount)` (`0x00481110`) applies a world-space torque along the hinge axis (`TrapDoor` one-shot `300`); `Lock(bool)` (`0x00480e20`) pins at the current angle or restores GMF limits.
- **Direct Script Hazard Calls (`plus` module):**
  - `plus.damage(bot, comp, amount, pos)` (`0x004cd320` -> `0x004148f0`) invokes `FUN_004175b0(-1, 0, bot, compPtr, amount, pos, {0,0,0}, 0)` directly — bypasses the `10.0f` impact gate, applies direct damage + internal chassis spill, awards `0` points (`attacker == -1`), and does not increment `critHits` on `25`-dmg `Flame`/`Electricity` ticks (`<= 40.0f`).
  - `plus.zap(bot, count, duration)` (`0x004cd3f0` -> `0x004df180`) triggers the chassis electric-arc visual effect (`Electricity` uses `(bot, 10, 3.0)`).
  - `plus.force(bot, fx, fy, fz)` (`0x004cd080` -> `0x004b0950`) wakes the robot chassis and applies world-space force `(fx, fy, fz)` directly (`Electricity` upward jolt `115 * weight`).

---

## Electricity & Pneumatics (Milestone 3, implemented in `Engine`)

Source: Ghidra-verified `Robot Arena 2.exe` (`Robot::Update` `0x004dc3f0`, `Battery::Update` `0x004b40c0`, `AirTank::Update` `0x004b4470`, Motor/Piston `vt[23]`, + `Engine/tools/export_component_stats.py`):

- **Exponential Battery & Air Model (`Battery`, `AirTank`):**
  - Total capacity = sum of `elecTotal` / `airTotal` (`airtank = 800`, `airtank_big1 = 2000`); rated max output/flow = sum of `elecMaxInOutRate` / `airMaxInOutRate`.
  - Both pools decay exponentially using live output `liveMaxOut = maxOut * (charge / maxCharge)`, clamped `>= 1e-5 * maxCharge`:
    - When `liveMaxOut >= demand`, motors/pistons run at `1.0x` and charge drops by `demand * dt`.
    - Once `liveMaxOut < demand`, actual draw caps at `liveMaxOut` and efficiency scales by `liveMaxOut / demand`—with **`elecScale` floored at `0.25`** (when `demand > 0` and battery charge remains) and **`airScale` floored at `0.0`** (matching `Robot::Update` `0x004dc6da`).
  - **Implemented Exe Consumer Rules (`RA2_RAW_DRAIN=1` restores raw `.txt` rates):**
    - `SpinMotor` (`0x004f59c0`) and `Steering` (`0x004f6cd0`) both ignore `.txt` `elecMaxInOutRate` and drain **`100`** electricity/sec at full throttle (`Steering` split across steered wheel hubs).
    - `BurstMotor` (`0x00446d70` / `0x00446810`) drains full `.txt` `elecMaxInOutRate` on trigger + during its **`0.60s`** active burst window (`0` during retraction once expired), matching Beetle Bros' `~62.5%` empirical cycle average without a fake `0.625` constant.
    - `BurstPiston` (`0x00448980` / `0x00448750`) drains full `.txt` `airMaxInOutRate` on trigger + during its **`0.25s`** extend window (`0` during retraction); retraction runs unscaled (`-100`) per exe.
    - `ServoMotor` (`0x004ed440`) and `ServoPiston` (`0x004edfe0`) scale rate linearly by throttle fraction `|vel / maxSpeed|`.
  - **Deferred M3 hook:** Scaling individual Battery/AirTank supply and motor mechanical torque by component health via `FUN_0045fa90` (`0.5 + 0.5 * curHp / maxHp`) waits on per-component HP/damage.

---

## Chassis Destruction, Armor & Control Board Rules (Milestone 3 Spec)

- **Armor Bar (Bottom Right of Status Card):** Represents chassis hitpoints (`Armor_Definitions.txt`: `floor(strength * surfaceArea)` with `Plastic 80`, `Aluminum 100`, `Titanium 150`, `Steel 175`, or `200` if armor is unselected; HUD currently displays `1.0` until M3 impact damage is wired).
- **`0 HP + 3 Hits` Chassis Destruction Rule (Ghidra-verified `0x0044f370` + `FUN_004df120`):**
  - When a robot's chassis hitpoints reach `0` (empty Armor bar), the robot is **NOT** immediately destroyed!
  - After reaching `0` HP, each chassis hit with `dmg > 40.0f` increments `robot->critHits` (`1, 2, 3`); on the **3rd hit (`critHits == 3`)**, the robot is eliminated with `reason=destroyed`.
- **Control Board Traffic Lights (Bottom Left of Status Card, Ghidra-verified `FUN_004b3640`):**
  - Horizontal 3-dot status indicator driven by **`robot->critHits`**: `critHits == 0` → **solid green dot** (`greendot.bmp`), `critHits == 1` → **yellow dot** (`yellowdot.bmp`, blinking `0.4s`), `critHits == 2` → **red dot** (`reddot.bmp`, fast-blinking `0.2s`), `critHits >= 3` / eliminated → **all dark**. (`controlboard.txt` itself is `damageable = false` and takes no spill damage.)
- **Corner Status Cards (`status_meters.tga`):** Displayed in the 4 screen corners for up to 4-bot matches (`Deathmatch`, `Battle Royal`, `Team Match`, `King of the Hill`, `<=4`-bot `Tabletop`), and **omitted in Rumbles** (`matchType == Rumble` or `>4` loaded bots) to keep the HUD unobstructed.

---

## Milestone 4.5 Ghidra Verification Addendum

Verified directly against `Robot Arena 2.exe` (x86, base `0x400000`) via GhidraMCP:

### 1. Arena Hinge Controller & Havok Motor (`0x004810e0`, `0x00481450`, `0x00535a50`)
- **`HingeController::SetPowerSettings(maxVel, gain)` (`0x004810e0`):** Stores `maxVel` and `maxTorque = gain * 40.0f` (`_DAT_006a69f8 = 40.0`).
- **`HingeController::Step()` (`0x00481450`):**
  - `vel = trunc(-(dir * 0.01f * maxVel))` (FCHS + `__ftol()`).
  - Flips sign if **any** component of body B's local hinge axis (`hkHinge+0x60..+0x68`) `< -0.5f` (`_DAT_006a7e88`).
  - Flips sign if `limit0 > limit1`.
  - Auto-lock angular tolerance: `0.05 rad` (`_DAT_006a7e38`).
  - Explains **ClawTop**'s opposite-spinning claws (`clawpipe` `axisB_local=(0,+1,0)` vs `clawpipe2` `axisB_local=(0,-1,0)`) and **Compressor**'s mirrored `-95`/`-12` script args on `hinge2`.
- **`hkHingeConstraint` motor solver (`0x00535a50`):** Integrates a tracked target angle `targetAngle += dt * targetAngVel` starting from `currentAngle`, applying a soft PD impulse `(0.8 * tau * invDt * angleErr - damp * relAngVel) / J_eff` clamped to `|impulse| * invDt <= maxTorque` with anti-windup. In OpenRobotArena2, high-gain clamps (`|gain| >= 8000`, e.g. Compressor) use this `6 Hz / 0.85` tracked-angle soft PD `Position` motor, while striking limited hinges (`|gain| < 8000`, e.g. Half-Circle Hammer, Octagon HellRaiser) drive in `Velocity` mode with stock `maxTorque = |gain| * 40.0f` and a `±13 rad/s` speed cap.

### 2. Bot Lab Exact Weight Summing (`0x004a6df0`, `0x004df0b0`, `0x004df080`)
- Stock weight-class cutoffs (`0x004df080`): `< 249.0 kg` (`0` LW), `< 399.0 kg` (`1` MW), `>= 399.0 kg` (`2` HW), hard cap `800.0 kg` (`0x006aa9a4`).
- `.txt` `mass =` keys are ignored by `Robot Arena 2.exe` (`FUN_004622f0`); component mass comes solely from GMF `*MASS` (`hkSubShape+0x128`).
- Chassis mass (`FUN_0044d710`): `armorWeight * sum(0.5 * |cross(e1, e2)|)`.
- **`Component::GetWeight` (`0x004a6df0`)** sums **all** GMF rigid body sub-shapes on the component (including motor axles, wheel traction sub-shapes, and SmartZones), matching stock Bot Lab displayed weights (`SaberTooth = 409.923 kg`, `EMERGENCY = 795.785 kg`, cached under `ORA2_BOTCACHE_V5`).
- **`Robot::GetWeight` (`0x004df0b0` → `0x004e23f0` → `0x004b1120(vec, 0, 1)`)** skips sub-shapes whose `flag58 != 0` (`*DISABLE_COLLISIONS != 0` or wheel `.txt` `contact` body; SmartZones only set `flag58` on match entry).

### 3. `Arena::vt[6]`, `SetSubMaterial[Sound]`, & Compressor Spikes (`0x00405090`, `0x00404b00`, `0x00404cc0`)
- `SetSubMaterial(bodyName, material, damageScale)` and `SetSubMaterialSound(..., wavPath)` look up the named `PhysicsBody` identically for dynamic and static bodies, registering `hkSubShape* -> (material, damageScale, wavPath)` in `Arena+0xd8`.
- `Arena::vt[6]` computes `dmg = J_calibrated * damageScale`, plays `wavPath` if set, and falls through to base `FUN_00489470`.
- In `compressor.gmf`, `Spike1_Zone..Spike4_Zone` are colliding static bodies (`mass=0`, `nc=0`, `u2=5`), not trigger zones; OpenRobotArena2 now keeps them colliding and splits named non-shell static colliders into separate static Jolt bodies so `SetSubMaterialSound` applies `0.7` metal spike damage + `hzd_spike_hit.wav` per body.

### 4. FlexTop `AngularDashpot` & `SetPinned`/`SetActive` (`0x0052cc00`, `0x00522520`, `0x00531ed0`, `0x00523230`)
- **`hkAngularDashpot::applyAction` (`0x0052cc00`):** Converts `q_target * inv(q_cur)` error (when `|q_err.xyz| > 0.001`) to axis-angle `rotErr` and applies `dL = (200 * dt) * (strength * rotErr - damping * omega_rel)` (`0x006ac0f0 = 200.0`). In OpenRobotArena2, FlexTop is tuned to `1.4x` stock stiffness (`280 * strength`, `0.38 rad` max tilt) for playability.
- **`Arena::SetPinned(name, pinned)` (`0x00405050` → `0x00522520` → `0x00531ed0`):** Zeroes linear/angular velocity and force/torque accumulators, updates Havok `PINNED` bit (`body+0x1c` bit 2), and calls `SetActive(!pinned, wake=1)`.
- **`Arena::SetActive(name, active)` (`0x00405010` → `0x00523230`):** Calls `hkRigidBody::vt[5](active, 1)`, resetting deactivation timers when waking.

### 5. Cheatbot2 Components (Documented for M6 Bot Lab)
- **`cheatbot2` easter egg (`0x0043b790`):** Exact robot name `"cheatbot2"` unlocks `hidden = 2` parts (`FUN_0043b880`), triggers screen flash (`FUN_005e5a30`), and plays `Sounds\announcers\Misc_SinisterLaugh...`.
- **`Cannon` (`vt 0x006ab5e4`):** `.txt` keys `ball`, `airmaxinoutrate`, `firesound`. `0x00503970` spawns/resets `ball` at `cannon_collision` local `(0, 0.4, -0.5)` with launch impulse `(0, 0, airSupply * -40000.0)` (`0x006ab654`). `Cannon::vt[6]` (`0x00503c30`) deals `J_calibrated * 0.8 + 2.0 * relSpeed`.
- **`Flamethrower` (`vt 0x006ab664`):** `.txt` keys `airmaxinoutrate`, `elecmaxinoutrate`, `firesound`. `0x005048e0` emits from `flamethrower_collision` local `(0, 0.176, -0.9)` inheriting chassis velocity; requires **both** air and electricity (`0x00504a70`), supports `Button` and `Analog` (`0.01` scale).
- **`Hovercraft` (`vt 0x006ab6f4`, action `0x00505820`):** `.txt` keys `airmaxinoutrate`, `firesound`. Raycasts downward from `hovercraft_collision`, applies mass-proportional cushion lift + horizontal thrust (`0.25`, `0.04`), driven via `Analog`.
- **`Magnet` (`vt 0x006ab78c`, `RA2::MagneticAction` `0x00506690`):** `.txt` keys `elecmaxinoutrate`, `firesound`. Iterates all dynamic non-unyielding bodies, checks cone angle (`acos`) and distance from `magnet_collision`, and applies attractive/repulsive impulse along the magnet axis; supports `Button`, `Switch`, and `Analog`.



