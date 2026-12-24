# Beetle Bros "RA2 Building Techniques" Audit vs. OpenRobotArena2

Audit of all **19** building techniques and glitches documented in [RA2 Building Techniques.html](https://beetlebros.gametechmods.com/) (mirror of `https://beetlebros.gametechmods.com/`) against the current **OpenRobotArena2** codebase (`Engine/src/` and `Engine/simtest/main.cpp`).

---

## Executive Summary

| # | Tier | Technique / Glitch | Stock Origin | Builder (Workshop) | Combat / Imported Bots | Notes |
|---|---|---|---|---|---|---|
| 1 | Basic | Selecting alternate attachment points | Design | **Yes** | **Yes** | Full `listAttachPoints` selector in preview window |
| 2 | Basic | Double-strength aluminum (DSA) | Builder glitch | **Yes** | **Yes** | Fixed: Workshop Armor tab now writes v1.4 strengths (`80/100/150/175`); untouched default chassis stays `str=200` (`2Ã—` Aluminum, stronger than Steel) |
| 3 | Basic | Minimize chassis size | Design | **Yes** | **Yes** | Snap toggle, freeform/circle/rect, X/Z editor, smooth height `0.338â€“1.32 m` |
| 4 | Basic | Build to the maximum | Design | **Yes** | **Yes** | Ghidra-verified `Component::GetWeight` (`ORA2_BOTCACHE_V5`), stock + 7-tier classes |
| 5 | Basic | Use effective components | Design | **Yes** | **Yes** | Uses stock `.txt` stats and GMF rigid-body masses verbatim |
| 6 | Basic | Using extenders effectively | Design | **Yes** | **Yes** | Stock 7-part chain depth limit (**Rule of 7**) is enforced by default; bypassed via `"component freedom"` |
| 7 | Advanced | Using wedges (BurstMotor wedges) | Havok quirk | **Partial** | **Partial** | Compatible `.bot` structure; Jolt's stiffer idle latch resists negative `burstStart` preload flexing |
| 8 | Advanced | Popups | Design / quirk | **Yes** | **Yes** | Non-self-collision inside chassis + upward top-panel ballooning implemented |
| 9 | Advanced | Stacking batteries & components | Builder glitch | **Via `"component freedom"`** | **Yes** | SAT OBB check (`0.008 m` shrink margin) blocks overlap by default; `"component freedom"` unlocks unrestricted stacking/placement |
| 10 | Advanced | Burst- & Servo-overlapping / enhancing | Havok glitch | **Partial** | **Partial** | Intra-bot non-collision allows overlapping motion, but **no** Havok free spin-speed boost |
| 11 | Advanced | Chaining spin motors | Design / physics | **Yes** | **Yes** | Nested dynamic bodies add `Ï‰â‚ + Ï‰â‚‚`, trade torque/spinup, don't boost drive wheels |
| 12 | Advanced | Caster armor | Design / quirk | **Yes** | **Yes** | `damageable = false`, `material = rubber(0)`, `passthru = caster_collision`, raisable |
| 13 | Advanced | Project Trinity glitch | Havok glitch | **No** | **No** | Jolt `SliderConstraint` enforces limits & energy; airless pistons blocked by `botCanFireAir` |
| 14 | Advanced | Chicken glitch | Havok glitch | **No** | **No** | Jolt enforces rated angular velocity and `minChildMass` stabilizes tiny inertias |
| 15 | Expert | Triple- & quadruple-stacking weapons | Builder glitch | **Via `"component freedom"`** | **Yes** | Blocked by default SAT OBB validation; `"component freedom"` unlocks stacked weapons (imported stacks always hit simultaneously) |
| 16 | Expert | eFFe glitch | Builder glitch | **No** | **No** | Workshop is deterministic/kinematic â€” no live spinning parts during placement |
| 17 | Expert | Rupt glitch | Havok glitch | **No** | **No** | Jolt `HingeConstraint` strictly enforces `[min, max]` sweep limits |
| 18 | Expert | Axle loading glitch | Builder glitch | **No** | **No** | No live physics impulse bug in Workshop when attaching motors/axles |
| 19 | Expert | Snapper loading glitch | Builder glitch | **No** | **No** | Same as Axle loading â€” Workshop parts are static/kinematic |

---

## Detailed Breakdown

### Basic Techniques

1. **Selecting alternate attachment points â€” YES**
   - In the Components tab, `ra2::placer::listAttachPoints` exposes all compatible attachment points (`compPreviewAps` / `compSelectedMountId`) in the preview viewport, so horizontal/vertical/alternate mounts work just like stock RA2.

2. **Double-strength aluminum armor (DSA) â€” YES (FIXED)**
   - **Combat math works:** [main.cpp](../Engine/simtest/main.cpp#L6932-L6934) computes `chassisMaxHp = comp.armorStrength * comp.surfaceArea`. Untouched/default DSA bots (`1 12 0 200 0` in `bot.cpp:180-182`, confirmed in `Teams\Team3\bot3.bot` and `AI\Team2\Bot1.bot`) correctly receive **2Ã— HP** compared to retail v1.4 Aluminum bots (`1 12 0 100 0`, seen in Starcore v1.4 exports).
   - **Fixed in Workshop Armor tab:** [main.cpp](../Engine/simtest/main.cpp#L15674-L15693) now uses stock v1.4 `kArmors` strength values (`Plastic: 80`, `Aluminum: 100`, `Titanium: 150`, `Steel: 175`), computes `estHp = floor(armorStrength * surfaceArea)` directly, and requires `std::fabs(ws.armorStrength - ac.strength) < 1.f` before highlighting an armor card so an untouched DSA bot (`armorId = 1, armorStrength = 200`) doesn't falsely highlight `Aluminum (100)`.

3. **Minimize chassis size â€” YES**
   - Snap-to-Grid toggle, freeform/circle/rectangle tools, direct X/Z point coordinate editor, and continuous height slider (`0.338182 m`â€“`1.32 m`, no "pixel click" forcing below minimum) are all implemented in `chassis_builder.cpp`.

4. **Build to the maximum â€” YES**
   - Uses Ghidra-verified `Component::GetWeight` summing (all GMF rigid bodies including axles, traction zones, and SmartZones; cached in `ORA2_BOTCACHE_V5`) alongside both Stock (`LW`/`MW`/`HW`) and 7-Tier weight class filters.

5. **Use effective components â€” YES**
   - Loads `.txt` component definitions and GMF rigid-body masses directly from the user's RA2 install/CFZ archive (HP Z-teks, Reversible Angle Motors, Shiny Hub Wheels, 20 cm round extenders, Razor Tips, etc.).

6. **Using extenders effectively â€” YES (Rule of 7 enforced by default)**
   - Side attachment points, top-mount 180Â° flips, 10Â° angle lock toggle (plus 1Â° free rotation), and Mirror X/Z work as expected.
   - `validateComponentPlacement` in [component_placer.cpp](../Engine/src/game/component_placer.cpp) enforces stock RA2's **Rule of 7** (`kMaxChainDepth = 7` components in a single parent-child chain off the chassis) by default. Typing **`"component freedom"`** in the Workshop Overview Robot Name field flashes the screen white, plays `Intro_PowerIsAtYourFingertips.wav`, restores the previous name, and unlocks a **Component Freedom** toggle that bypasses both the Rule of 7 and collision/bounds checks.

---

### Advanced Techniques

7. **Using wedges (BurstMotor wedges) â€” PARTIAL**
   - Structurally supported and `.bot`-compatible. However, stock RA2's "magic wedginess" from setting `burstStart` below the floor relies on Havok's soft idle constraint letting the chassis weight flex/preload the wedge downward. Jolt's stiffer idle `BurstMotor` latch holds the rest angle more rigidly, so pushing `burstStart` too far below the chassis is more likely to prop the nose up than in Havok.

8. **Popups â€” YES**
   - Intra-bot non-collision (`GroupFilterTable` per bot in `physics_world.cpp`) lets hidden weapons sit inside the chassis and swing upward cleanly on BurstMotor firing.
   - Upward hits on the chassis underside also trigger the stock **top-panel upward ballooning** deformation added earlier in M4.5/M5.

9. **Stacking batteries and other components â€” VIA `"component freedom"` (Builder) / YES (Imported)**
   - By default in the Workshop, `validateComponentPlacement` ([component_placer.cpp](../Engine/src/game/component_placer.cpp)) runs SAT OBB-vs-OBB overlap checks (`0.008 m` shrink margin, `0.022 m` vs parent), blocking intentional overlapping stacks of Supervolts, Control Boards, or baseplate anchors.
   - Unlocking **`"component freedom"`** (Overview Robot Name field) bypasses chassis bounds, height clamps, Rule of 7, and all component-vs-component / mirror overlap checks while still preserving structural sanity (single Control Board, compatible host attach points).
   - Imported stock/community `.bot` files that already contain stacked components load, simulate, and fight cleanly in Jolt.

10. **Burst- and Servo-overlapping / enhancing â€” SPLIT**
    - **Overlapping:** **Yes** in combat (same-bot components never collide with each other in Jolt, so Burst/Servo arms can swing directly through batteries/motors/chassis), and BurstMotors support custom `burstStart` angles.
    - **Enhancing (free spin-speed boost):** **No.** Jolt does not reproduce Havok's unintended angular-velocity boost when mounting a `SpinMotor` onto a `BurstMotor` or `ServoMotor`.

11. **Chaining spin motors â€” YES**
    - Each `SpinMotor` hinge creates a separate child rigid body (`axleIdx` in [main.cpp](../Engine/simtest/main.cpp#L6855-L6895)). Chaining two or three spin motors stacks their relative angular velocities (`Ï‰â‚ + Ï‰â‚‚`), increases spinup time / lowers effective impact torque, and does **not** increase Magic Mobility drive wheel speed (matching stock RA2 behavior).

12. **Caster armor â€” YES**
    - Stock `caster*.txt` (`caster.txt`, `caster2..4.txt`) defines `damageable = false`, `material = rubber(0)`, `passthru = caster_collision`, and `alwaysvisible = true`.
    - Baseplate-mounted casters get `mountZone = 1`, cannot take damage or detach (`combat.cpp:101-103`), stay visible externally, and can be raised inside the chassis height limit with `Ctrl` / Y-gizmo to shield edges and undersides.

13. **Project Trinity glitch â€” NO**
    - Jolt's `SliderConstraint` strictly enforces `[0, stroke]` limits and conserves energy â€” pistons cannot fly out of their sockets or create runaway rotational acceleration / helicopter flight.
    - `stepPowerPools()` / `botCanFireAir` in [physics_world.cpp](../Engine/src/sim/physics_world.cpp#L425-L433) also requires an AirTank with remaining charge to fire BurstPistons, blocking airless Trinity builds.
    - The mild powered single-piston "thwack-bot" extension (extending moment arm within normal slider limits) still works naturally.

14. **Chicken glitch â€” NO**
    - Jolt enforces the motor's rated angular velocity, and `minChildMass` (`max(1.0f, chassisMass * 0.05f)` at [main.cpp](../Engine/simtest/main.cpp#L6901-L6908)) prevents light child spikes from exploding the constraint solver.

---

### Expert Techniques

15. **Triple- and quadruple-stacking weapons â€” VIA `"component freedom"` (Builder) / YES (Imported)**
    - Blocked during interactive placement by default SAT OBB-vs-OBB checks in `validateComponentPlacement`, and unlocked when **Component Freedom** (`"component freedom"`) is enabled.
    - Pre-built community/stock bots using triple/quad-stacked spikes load cleanly and deal simultaneous multi-hit damage in combat.

16. **eFFe glitch â€” NO**
    - The Workshop viewport is deterministic/kinematic; rotating a weapon/spinner does not run live physics drift while hovering a new component to place.

17. **Rupt glitch â€” NO**
    - Jolt's `HingeConstraint` strictly enforces `[min, max]` angular limits regardless of side-mounted 60 cm extenders, so BurstMotors cannot snap past their sweep arc.

18. **Axle loading glitch â€” NO**
    - Attaching motors or axle mounts in the Workshop does not trigger live physics impulses on existing motor axles, so axles cannot be flung into space.

19. **Snapper loading glitch â€” NO**
    - Same as Axle loading â€” no live Workshop physics solver impulses to dislodge BurstMotor axles.

---

## Optional Follow-Ups Worth Considering

1. ~~**Fix Workshop Armor tab strength values (`main.cpp:15684`):**~~ **Done** â€” updated to stock v1.4 `80 / 100 / 150 / 175`, removed the `* 0.5f` factor from `estHp`, and prevented untouched DSA (`str = 200`) from falsely highlighting `Aluminum (100)`.
2. ~~**7-part chain depth limit (Rule of 7):**~~ **Done** â€” enforced by default (`kMaxChainDepth = 7`) in `validateComponentPlacement`, with the **`"component freedom"`** easter egg unlocking bypass of the Rule of 7 and collision checks.
3. ~~**"Allow Component Overlap (Stacking)" toggle:**~~ **Done** â€” unlocked via the **`"component freedom"`** Workshop easter egg (white flash + `Intro_PowerIsAtYourFingertips.wav`, restores previous name, exposes toggle in Components tab) while keeping Control Board uniqueness and `.bot` parity intact.
