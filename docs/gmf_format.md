# GMF physics chunk layouts

Sources: exe readers (`docs\re\gmf_readers`, condensed in `gmf_format_raw.md`) cross-checked against
`GMI2OBJ.py` field names. Little-endian. `str` = int32 length + bytes (NUL-terminated, length includes NUL).
`NodeTM` = the node-transform block read by the base virtual reader (see `GMI2OBJ.readObjectNodeTM`).
`bool` = 1 byte. In-memory base object: `+4/+8` name (len/ptr), `+0xC` type id, `+0x10` version, `+0x14` version2.

Reader primitives (exe): `FUN_005ce970(dest, elemSize, count)` = fread-style; `FUN_005ce6b0` = binary header reader;
`FUN_005be9c0` = type-ID factory; `FUN_005be7f0` = writes type+version. In the exe, `param_2+8 == 0` selects binary
mode; `== 1` is the text (`_txt.gmf`) path, which readers reject.

Every object starts: `int32 type, int32 version, int32 version2`, then (verified in the exe) `version`, `version2`
(only if version >= 2) and name `str`.

## Constraint base (`FUN_005c71a0`, shared by all constraints)
`name str`, `NodeTM`, `bodyA str`, `bodyB str`.

| Type | ID | Fields after base |
|---|---|---|
| POINTTOPOINT (`005c7a50`) | 53 | `float[3] pivotA`, `float[3] pivotB` |
| HINGE (`005c95f0`) | 47 | `float[3] point`, `float[3] axis`, `bool limited`, `float friction`, `float[2] angleLimits` |

*Motor axis note [verified]:* `ztek1.gmf`, `ztek2.gmf`, and 34/67 DSL 2.1 motors (`etek`, `npc-t64`, `wheelmotor`, etc.) store `HINGE.axis` pointing opposite (`dot < 0`) to their `Axle_M` attachment point's outward normal (`NodeTM` row 2), whereas `anglemotor`/`redbird` align with `Axle_M`. `GmfModel::canonicalMotorAxis` aligns `SpinMotor`/`ServoMotor`/`AxleMount` hinge axes to `Axle_M` so CW/CCW human bindings match across all motors.
| WHEEL (`005c9190`) | 46 | `float[3] point`, `float[3] spinAxis`, `float[3] suspensionAxis`, `float[2] suspensionLimits`, `float suspensionFriction`, `float angularSpeed`, `float gain` |
| LIMITEDPTTOPT (`005c8040`) | - | `float[12]`, `float[12]`, `float[2]`, `float[2]`, `float[2]` |
| RAGDOLL (`005c8590`) | - | `float[3]`, `float[3]`, `float[3]`, `float[2]`, `float[2]`, `float[2]` |
| PRISMATIC (`005c8920`) | - | `float`, `float[3]`, `float[2]` |

Dashpot family (`005ca1b0` base: version, version2, name, NodeTM, bodyA, bodyB):

| Type | ID | Fields |
|---|---|---|
| DASHPOT | - | `float strength`, `float damping`, `bool allowInterpenetration` |
| LINEAR_DASHPOT (`005ca650`) | 48 | dashpot base + `float[8]` (two quaternion-style points, 4 floats each) |
| ANGULAR_DASHPOT (`005ca940`) | 49 | dashpot base + `float[4]` quaternion |
| SPRING (`005c9c70`) | - | bodies, then 9 floats and a trailing `bool` (offsets 0x80..0xac) |

## Containers
- CONSTRAINTSOLVER (42, v3; `005c8c90`): `name str`, `float threshold`, `str rbCollectionName`, `int count`; if count > 0 a CONSTRAINT_LIST (44) object follows.
- CONSTRAINT_LIST (44, v2): `int count`, then `count` constraint objects (each with its own type/version header).
- RBCOLLECTION (31, v4; `005c65b0`): `name str`, `int disabledPairCount`, `int solverType`, RIGIDBODY_LIST (33) object, then a DIS_COLLISION_PAIRS (51) object if `disabledPairCount > 0`. (The exe reads extra fields only for `version > 2` / `> 3`.)
- RIGIDBODY_LIST (33, v2): `int count`, then rigid bodies.
- DIS_COLLISION_PAIRS (51, v2): `int count`, then `count` x (`str left`, `str right`).

## RIGIDBODY (32, v4; `005c6d10`)
`name str`, `float mass`, `float elasticity`, `float friction`, `float optimizationLevel`, `int unyielding`,
`int simulationGeometry`, `str geometryProxyName`, `bool useDisplayProxy`, `bool disableCollisions`, `bool inactive`,
`str displayProxyName`, `NodeTM`, `int geoType` (1 = plane, else standard), `int numChildren`. If `numChildren > 0`, a nested RIGIDBODY_LIST (type 33, v2 header, then `int count`, then rigid bodies, recursively) immediately follows the body. `GMI2OBJ` ignores this, so it stops early on wheel and steering components. Verified: all 180 binary .gmf files parse to EOF.
Placement: `geometryProxyName` refers to a mesh object (e.g. `h_clawpipe`); the proxy is positioned by this body's `NodeTM`, and multiple bodies may reference the same proxy.
Geometry objects (types 2/24) have a `parent` name after their own name; their `NodeTM` is relative to that parent (`world = tm * parentWorld`).
(Ghidra-verified in `0x005c6af0..0x005c6c80`: `+0x30` = `*UNYIELDING`, `+0x34` = `*SIMULATION_GEOMETRY`, `+0x40` = `*USE_DISPLAY_PROXY`, `+0x41` = `*DISABLE_COLLISIONS`, `+0x42` = `*INACTIVE`, `+0x9c` = `*HAVOK_GEO_TYPE` [`0` = `"Standard"`, `1` = `"Plane"`], `+0xa0` = `*NUMBER_OF_CHILDREN`.)

## SIMOBJECT (30, v2; `005c51d0`)
`name str`, `float[3] gravity`, `float worldScale`, `float simTolerance`, `int resolver`, `bool includeDrag`,
`float linearDrag`, `float angularDrag`, `bool includeDeactivator`, `float shortFreq`, `float longFreq`,
`bool useFastSubspace`, `float updatesPerTimestep`, `int numCollisionPairs`.

## Collision shapes (base `005c38f0`: version, version2, name; then type-specific)
BOX 25: `float[3]` half extents; SPHERE 26: `float` radius; CYLINDER 27: `float[2]`; PLANE 28: `float[2]`;
MESH 24: no extra fields (mesh data comes from the shared mesh reader).

## Verified in Ghidra (M4.5)
- `RIGIDBODY` `+0x9c` = `*HAVOK_GEO_TYPE` (`0` = `"Standard"`, `1` = `"Plane"`); `+0xa0` = `*NUMBER_OF_CHILDREN` (compound child RB count).
- `ANGULAR_DASHPOT` (`type 49`, `FUN_004a7340` → `FUN_0052c770`/`0052cb00`, solver `0x0052cc00`): `*STRENGTH` (`+0x80` → `dp+0x3c`), `*DAMPING` (`+0x84` → `dp+0x40`), target quaternion (`+0x8c..+0x98` → `dp+0x28..+0x38`); applies angular impulse `dL = (200 * dt) * (strength * rotErr - damping * omega_rel)` when `|q_err.xyz| > 0.001`.
- All 180 binary `.gmf` files validate cleanly to EOF in `gmf_parser.py` and `Engine/src/formats/gmf.cpp`.

## Still unverified / TODO
- The `GMI2OBJ` zero-byte skip loop after constraints and exact `SPRING` / `LIMITEDPTTOPT` runtime semantics (unused by stock arenas).
