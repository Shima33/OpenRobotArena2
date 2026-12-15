# GMF/GMI object type IDs

Sources: `GMI2OBJ.py` (decompiled from `Tools\GMI2OBJ.exe`, `work\gmi2obj\src`), PyRA2 `GMIModel/Import.py`,
and the `*GMID_*` string table in `Robot Arena 2.exe` (0x006eea44..0x006eeb..., stored in **descending ID order**).

Each object header is 3 little-endian int32: `type, version, version2` (printed by GMI2OBJ as `"1 2 52"`).
File header per PyRA2: `GMI` magic, version 3, model type 1, 0, 15.

## Graphics (confirmed by code)

| ID | Name | Versions seen |
|---|---|---|
| 1 | SCENE | 2 |
| 2 | GEOMOBJECT | 2, 4 |
| 24 | GEOMOBJECT variant (no parent/shade fields) | 2 |
| 4 | CAMERA | 2 |
| 5 | LIGHT | 2, 3 |
| 7 | MATERIAL_LIST | 2 |
| 8 | MATERIAL | 2 |
| 14 | TEXTURE_LIST | 2 |
| 15 | TEXTURE | 2, 4 |
| 16 | MESH | 2, 4 |
| 17 | NODE_TM | 2 |
| 18 | OBJECT_LIST | 2 |

## Physics / gameplay (GMID)

"Confirmed" = a GMI2OBJ/PyRA2 reader exists for that ID. "Inferred" = derived from the exe string order,
anchored by the confirmed IDs; not yet checked against a reader.

| ID | GMID name | Status |
|---|---|---|
| 21 | ATTACHMENTPT | confirmed |
| 22 | ATTACHMENTPTLIST | inferred |
| 23 | COLLISION_OBJECT | inferred |
| 24 | COLLISION_MESH | inferred (clashes with graphics ID 24 above, re-check) |
| 25 | COLLISION_BOX | confirmed |
| 26 | COLLISION_SPHERE | inferred |
| 27 | COLLISION_CYLINDER | inferred |
| 28 | COLLISION_PLANE | inferred |
| 29 | COLLISION_OBJECT_LIST | inferred |
| 30 | HAVOK_SIMOBJECT | confirmed |
| 31 | HAVOK_RBCOLLECTION | confirmed |
| 32 | HAVOK_RIGIDBODY | confirmed |
| 33 | HAVOK_RIGIDBODY_LIST | confirmed |
| 34 | HAVOK_FCCOLLECTION | inferred |
| 35 | HAVOK_FASTCLOTH | inferred |
| 36 | HAVOK_FSCOLLECTION | inferred |
| 37 | HAVOK_FASTSOFT | inferred |
| 38 | HAVOK_FRCOLLECTION | inferred |
| 39 | HAVOK_FASTROPE | inferred |
| 40 | HAVOK_DASHPOT | inferred |
| 41 | GENERIC_GROUPING | inferred |
| 42 | HAVOK_CONSTRAINTSOLVER | confirmed |
| 43 | HAVOK_CONSTRAINT | inferred |
| 44 | HAVOK_CONSTRAINT_LIST | confirmed |
| 45 | HAVOK_LIMITEDPTTOPT | inferred |
| 46 | HAVOK_WHEEL_CONSTRAINT | confirmed |
| 47 | HAVOK_HINGE_CONSTRAINT | confirmed |
| 48 | HAVOK_LINEAR_DASHPOT | confirmed |
| 49 | HAVOK_ANGULAR_DASHPOT | confirmed |
| 50 | HAVOK_COLLISION_PAIR | inferred |
| 51 | HAVOK_DIS_COLLISION_PAIRS | confirmed (child of rigid body) |
| 52 | DATA_TAG | inferred |
| 53 | HAVOK_POINTTOPOINT | confirmed |
| 54 | HAVOK_RAGDOLL | inferred |
| 55 | HAVOK_PRISMATIC_CONSTRAINT | inferred |
| 56 | HAVOK_SPRING | inferred |

RESOLVED: ID 24 is COLLISION_MESH. The exe factory `FUN_005be9c0` (docs\re\gmf_readers) has `case 0x18`
constructing a class whose base ctor sets type 0x17 (COLLISION_OBJECT) then 0x18; 0x19..0x1c are box/sphere/cylinder/plane.
GMI2OBJ's "geometry variant" reading of 24 is just a collision mesh sharing the mesh layout.
Factory-confirmed IDs: 2, 4, 5, 0x15, 0x18-0x1c, 0x1e, 0x1f, 0x2a, 0x30, 0x31, 0x34, 0x38 (reader/writer functions per
type are in docs\re\gmf_readers, see _index.txt).
