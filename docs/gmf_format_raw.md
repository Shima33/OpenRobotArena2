# GMF per-type reader sequences (auto-extracted from the exe)

`rd(dest, elemSize, count)` = `FUN_005ce970` (fread-style). `this+X` = destination field offset.
Conditions are kept verbatim from the decompile. `base()` = base-class reader called first.

## 0059f380  3334 ['ERROR READING GMOBJECTLIST', 'ERROR READING GM_MATERIALLIST', 'ERROR READING GM_SCENE']
```
COND if (param_2 == 0) {
rd(&param_2, 4, 1)
COND if (iVar2 == 0) {
COND if (param_2 == 1) {
local_10 = operator_new(0x40);
COND if (local_10 == (int *)0x0) {
COND if (iVar2 == 0) {
COND if ((undefined4 *)param_1[0x1e] != (undefined4 *)0x0) {
local_10 = operator_new(0x1c);
COND if (local_10 == (int *)0x0) {
COND if (iVar2 == 0) {
COND if ((undefined4 *)param_1[0x1c] != (undefined4 *)0x0) {
COND if (param_2 == 0x12) {
puVar4 = operator_new(0x1c);
COND if (puVar4 == (undefined4 *)0x0) {
COND if (iVar2 == 0) {
COND if ((undefined4 *)param_1[0xb] != (undefined4 *)0x0) {
```

## 005bf470  1326 ['Error Reading GM_Scene Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005bf57c;
rd(param_1 + 0x28, 4, 1)
rd(param_1 + 0x2c, 4, 1)
rd(param_1 + 0x30, 4, 1)
rd(param_1 + 0x34, 4, 1)
rd(param_1 + 0x38, 4, 1)
rd(param_1 + 0x3c, 4, 1)
```

## 005c0660  2153 ['ERROR Reading Material', 'Error Reading Material List']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 8), 4, 1)
COND if ((iVar2 == 0) ||
rd(local_14, 4, 1)
rd(&local_18, 4, 1)
COND if (0 < local_18) {
local_10 = operator_new(0xa0);
COND if (local_10 == (void *)0x0) {
COND if (iVar2 == 0) {
COND if (iVar2 == 0) {
```

## 005c16b0  2072 ['ERROR Reading Texture', 'Error Writing GM_TextureList Data']
```
COND if (param_2 == 0) {
rd(param_1 + 4, 4, 1)
rd((int *)(param_1 + 8), 4, 1)
rd(&local_4, 4, 1)
rd(&param_2, 4, 1)
COND if (param_2 < 1) {
pvVar3 = operator_new(0x98);
COND if (pvVar3 == (void *)0x0) {
COND if (iVar2 == 0) {
COND if (iVar2 == 0) {
```

## 005c37d0  1539 ['Error Reading GM_AttachmentPt Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c38a9;
rd(puVar1, 4, 1)
COND if (*puVar1 == 0) {
pvVar3 = operator_new(*puVar1);
```

## 005c38f0  1207 ['Error Reading CollisionObject Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c398b;
```

## 005c3a80  677 ['Error Reading CollisionMesh Data']
```
base() = FUN_005c38f0
```

## 005c3be0  856 ['Error Reading CollisionBox Data']
```
base() = FUN_005c38f0
rd(param_1 + 0x70, 4, 1)
rd(param_1 + 0x74, 4, 1)
rd(param_1 + 0x78, 4, 1)
```

## 005c3e10  657 ['Error Reading CollisionSphere Data']
```
base() = FUN_005c38f0
rd(param_1 + 0x70, 4, 1)
```

## 005c3f90  755 ['Error Reading CollisionCylinder Data']
```
base() = FUN_005c38f0
rd(param_1 + 0x70, 4, 1)
rd(param_1 + 0x74, 4, 1)
```

## 005c4160  754 ['Error Reading CollisionPlane Data']
```
base() = FUN_005c38f0
rd(param_1 + 0x70, 4, 1)
rd(param_1 + 0x74, 4, 1)
```

## 005c4960  2414 ['Error Reading GM_Light Data']
```
COND if (param_2 == 0) {
rd(piVar1, 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar2, 4, 1)
pvVar4 = operator_new(*puVar2);
COND if (iVar3 == 0) goto LAB_005c4b61;
rd((int *)(param_1 + 0xc0), 4, 1)
rd(param_1 + 0xc4, 4, 1)
rd(param_1 + 200, 4, 1)
rd(param_1 + 0xcc, 4, 1)
rd(param_1 + 0xd4, 4, 1)
rd(param_1 + 0xd8, 4, 1)
rd(param_1 + 0xdc, 4, 1)
rd(param_1 + 0xe0, 4, 1)
rd(param_1 + 0xe4, 4, 1)
rd(param_1 + 0xe8, 4, 1)
rd(param_1 + 0xec, 4, 1)
rd(param_1 + 0xf0, 4, 1)
COND if (*piVar1 < 3) {
rd(param_1 + 0xf4, 4, 1)
```

## 005c4ff0  1915 ['Error Reading GM_Camera Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c5162;
rd((int *)(param_1 + 0xc0), 4, 1)
rd(param_1 + 0xc4, 4, 1)
rd(param_1 + 200, 4, 1)
rd(param_1 + 0xcc, 4, 1)
rd(param_1 + 0xd0, 4, 1)
rd(param_1 + 0xd4, 4, 1)
rd(param_1 + 0xd8, 4, 1)
rd(param_1 + 0xdc, 4, 1)
```

## 005c56c0  2060 ['Error Reading GM_Camera Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c5870;
rd(param_1 + 0x20, 4, 3)
rd(param_1 + 0x2c, 4, 1)
rd(param_1 + 0x30, 4, 1)
rd(param_1 + 0x34, 4, 1)
rd(param_1 + 0x38, 1, 1)
rd(param_1 + 0x3c, 4, 1)
rd(param_1 + 0x40, 4, 1)
rd(param_1 + 0x44, 1, 1)
rd(param_1 + 0x48, 4, 1)
rd(param_1 + 0x4c, 4, 1)
rd(param_1 + 0x50, 1, 1)
rd(param_1 + 0x54, 4, 1)
rd(param_1 + 0x58, 4, 1)
```

## 005c5b20  2458 ['ERROR Reading Rigid Body', 'Error Reading RigidBody List']
```
COND if (param_2 == 0) {
COND if (*piVar4 == 1) {
COND if (*piVar4 == 0) {
rd(&local_18, 4, 1)
rd((int *)(param_1 + 8), 4, 1)
rd(local_14, 4, 1)
rd(&param_2, 4, 1)
COND if (0 < param_2) {
local_10 = operator_new(0xc0);
COND if (local_10 == (void *)0x0) {
COND if (iVar2 == 0) {
COND if (iVar2 == 0) {
```

## 005c5e70  1134 ['Error Reading GM_HavokCollisionPair Data']
```
COND if (param_2 == 0) {
COND if (uVar1 == 1) {
rd(&param_2, 4, 1)
pvVar3 = operator_new(param_2);
rd(pvVar3, 1, param_2)
COND if (iVar2 == 0) goto LAB_005c5f18;
rd(&param_2, 4, 1)
COND if (param_2 == 0) {
pvVar3 = operator_new(param_2);
rd(pvVar3, 1, param_2)
```

## 005c61b0  1945 ['ERROR Reading Rigid Body', 'Error Reading GM_HavokCollisionPairList']
```
COND if (param_2 == 0) {
COND if (*piVar4 == 1) {
rd(local_8 + 1, 4, 1)
rd((int *)(param_1 + 8), 4, 1)
rd(local_8, 4, 1)
rd(&param_2, 4, 1)
COND if (param_2 < 1) {
pvVar3 = operator_new(0x28);
COND if (pvVar3 == (void *)0x0) {
COND if (iVar2 == 0) {
COND if (iVar2 == 0) {
```

## 005c65b0  1562 ['Error Reading GM_HavokRBCollection Data']
```
COND if (param_2 == 0) {
rd(piVar1, 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar2, 4, 1)
COND if (iVar4 == 0) goto LAB_005c66bf;
pvVar5 = operator_new(*puVar2);
COND if (iVar4 == 0) goto LAB_005c66bf;
rd((int *)(param_1 + 0x20), 4, 1)
rd(param_1 + 0x24, 4, 1)
COND if (2 < *piVar1) {
rd(&param_2, 4, 1)
COND if (iVar4 == 0) goto LAB_005c66bf;
COND if (param_2 == 0) goto LAB_005c669f;
COND if ((3 < *piVar1) && (0 < *(int *)(param_1 + 0x20))) {
```

## 005c6d10  3166 ['Error Reading GM_RigidBody Data']
```
COND if (param_2 == 0) {
rd(param_1 + 0xc, 4, 1)
rd(piVar1, 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar2, 4, 1)
pvVar4 = operator_new(*puVar2);
COND if (iVar3 == 0) goto LAB_005c6f65;
rd(param_1 + 0x20, 4, 1)
rd(param_1 + 0x24, 4, 1)
rd(param_1 + 0x28, 4, 1)
rd(param_1 + 0x2c, 4, 1)
rd(param_1 + 0x30, 4, 1)
rd(param_1 + 0x34, 4, 1)
rd(puVar2, 4, 1)
pvVar4 = operator_new(*puVar2);
COND if (iVar3 == 0) goto LAB_005c6f65;
rd(param_1 + 0x40, 1, 1)
rd(param_1 + 0x41, 1, 1)
rd(param_1 + 0x42, 1, 1)
rd(puVar2, 4, 1)
pvVar4 = operator_new(*puVar2);
COND if (iVar3 == 0) goto LAB_005c6f65;
COND if (2 < *piVar1) {
rd(param_1 + 0x9c, 4, 1)
rd((int *)(param_1 + 0xa0), 4, 1)
base() = FUN_005c5b20
```

## 005c71a0  2022 ['Error Reading GM_HavokConstraint Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c72bb;
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c72bb;
rd(puVar1, 4, 1)
COND if (*puVar1 == 0) {
pvVar3 = operator_new(*puVar1);
```

## 005c7550  3973 ['ERROR Reading GM_HavokConstraintList', 'Error Reading GM_HavokConstraintList List']
```
COND if (param_2 == 0) {
rd(local_18 + 1, 4, 1)
rd((int *)(param_1 + 8), 4, 1)
rd(local_18, 4, 1)
rd(&local_20, 4, 1)
COND if (0 < local_20) {
rd(&local_1c, 4, 1)
COND if (iVar1 == 0) goto LAB_005c77c5;
local_10 = operator_new(0xf8);
COND if (local_10 == (void *)0x0) {
local_10 = operator_new(0xb8);
COND if (local_10 == (void *)0x0) goto LAB_005c7738;
local_10 = operator_new(0xb0);
COND if (local_10 == (void *)0x0) goto LAB_005c7738;
local_10 = operator_new(0x98);
COND if (local_10 == (void *)0x0) goto LAB_005c7738;
local_10 = operator_new(0xbc);
COND if (local_10 == (void *)0x0) goto LAB_005c7738;
local_10 = operator_new(0x9c);
COND if (local_10 == (void *)0x0) goto LAB_005c7738;
COND if ((piVar2 == (int *)0x0) || (iVar1 = (**(code **)(*piVar2 + 8))(param_2), iVar1 == 0))
COND if (iVar1 == 0) {
```

## 005c7a50  757 ['Error Reading GM_HavokPtToPt Data']
```
base() = FUN_005c71a0
rd(param_1 + 0x80, 4, 3)
rd(param_1 + 0x8c, 4, 3)
```

## 005c8040  1088 ['Error Reading GM_HavokLimitedPtToPt Data']
```
base() = FUN_005c71a0
rd(param_1 + 0x80, 4, 0xc)
rd(param_1 + 0xb0, 4, 0xc)
rd(param_1 + 0xe0, 4, 2)
rd(param_1 + 0xe8, 4, 2)
rd(param_1 + 0xf0, 4, 2)
```

## 005c8590  1205 ['Error Reading GM_HavokRagdoll Data']
```
base() = FUN_005c71a0
rd(param_1 + 0x80, 4, 3)
rd(param_1 + 0x8c, 4, 3)
rd(param_1 + 0x98, 4, 3)
rd(param_1 + 0xa4, 4, 2)
rd(param_1 + 0xac, 4, 2)
rd(param_1 + 0xb4, 4, 2)
```

## 005c8920  1087 ['Error Reading GM_HavokPrismaticConstraint Data']
```
COND if (param_2 == 0) {
base() = FUN_005c71a0
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c89be;
rd(param_1 + 0x88, 4, 3)
rd(param_1 + 0x94, 4, 2)
```

## 005c8c90  1908 ['Error Reading GM_HavokConstraintSolver Data']
```
COND if (param_2 == 0) {
rd(piVar1, 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar2, 4, 1)
pvVar5 = operator_new(*puVar2);
COND if (iVar4 == 0) goto LAB_005c8db2;
rd(param_1 + 0x20, 4, 1)
rd(puVar2, 4, 1)
pvVar5 = operator_new(*puVar2);
COND if (iVar4 == 0) goto LAB_005c8db2;
COND if (2 < *piVar1) {
rd(&param_2, 4, 1)
COND if (iVar4 == 0) goto LAB_005c8db2;
COND if (param_2 == 0) {
```

## 005c9190  1332 ['Error Reading GM_HavokWheelConstraint Data']
```
base() = FUN_005c71a0
rd(param_1 + 0x80, 4, 3)
rd(param_1 + 0x8c, 4, 3)
rd(param_1 + 0x98, 4, 3)
rd(param_1 + 0xa4, 4, 2)
rd(param_1 + 0xac, 4, 1)
rd(param_1 + 0xb0, 4, 1)
rd(param_1 + 0xb4, 4, 1)
```

## 005c95f0  1601 ['Error Reading GM_HavokHingeConstraint Data']
```
base() = FUN_005c71a0
rd(param_1 + 0x80, 4, 1)
rd(param_1 + 0x84, 4, 1)
rd(param_1 + 0x88, 4, 1)
rd(param_1 + 0x90, 4, 1)
rd(param_1 + 0x94, 4, 1)
rd(param_1 + 0x98, 4, 1)
rd(param_1 + 0xa0, 1, 1)
rd(param_1 + 0xa4, 4, 1)
rd(param_1 + 0xa8, 4, 2)
```

## 005c9c70  2818 ['Error Reading GM_HavokSpring Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c9e8b;
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c9e8b;
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005c9e8b;
rd(param_1 + 0x80, 4, 1)
rd(param_1 + 0x84, 4, 1)
rd(param_1 + 0x88, 4, 1)
rd(param_1 + 0x90, 4, 1)
rd(param_1 + 0x94, 4, 1)
rd(param_1 + 0x98, 4, 1)
rd(param_1 + 0xa0, 4, 1)
rd(param_1 + 0xa4, 4, 1)
rd(param_1 + 0xa8, 4, 1)
rd(param_1 + 0xac, 1, 1)
```

## 005ca1b0  2251 ['Error Reading GM_HavokDashpot Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005ca319;
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005ca319;
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005ca319;
rd(param_1 + 0x80, 4, 1)
rd(param_1 + 0x84, 4, 1)
rd(param_1 + 0x88, 1, 1)
```

## 005ca650  1465 ['Error Reading GM_HavokLinearDashpot Data']
```
base() = FUN_005ca1b0
rd(param_1 + 0x8c, 4, 1)
rd(param_1 + 0x90, 4, 1)
rd(param_1 + 0x94, 4, 1)
rd(param_1 + 0x98, 4, 1)
rd(param_1 + 0x9c, 4, 1)
rd(param_1 + 0xa0, 4, 1)
rd(param_1 + 0xa4, 4, 1)
rd(param_1 + 0xa8, 4, 1)
```

## 005ca940  660 ['Error Reading GM_HavokAngularDashpot Data']
```
base() = FUN_005ca1b0
rd(param_1 + 0x8c, 4, 4)
```

## 005cabb0  1536 ['Error Reading GM_DataTag Data']
```
COND if (param_2 == 0) {
rd((int *)(param_1 + 0x10), 4, 1)
rd(param_1 + 0x14, 4, 1)
rd(puVar1, 4, 1)
pvVar3 = operator_new(*puVar1);
COND if (iVar2 == 0) goto LAB_005cac89;
rd(puVar1, 4, 1)
COND if (*puVar1 == 0) {
pvVar3 = operator_new(*puVar1);
```

## 005ce6b0  3344 ['Error Reading Binary Header']
```
COND if (*(int *)(param_1 + 4) == 0) {
COND if (uVar5 == 0) break;
COND if (uVar6 == 0) break;
COND if (~uVar6 - 1 <= uVar5) {
COND if (iVar3 == 0) {
COND if (uVar5 == 0) break;
COND if (uVar6 == 0) break;
COND if (~uVar6 - 1 <= uVar5) {
COND if (iVar3 == 0) {
COND if (1 < local_4) {
COND if (iVar3 == 0) goto LAB_005ce811;
pvVar4 = operator_new(*puVar1);
COND if (uVar5 < *puVar1) goto LAB_005ce811;
COND if (uVar5 == 0) break;
COND if (uVar6 == 0) break;
```

## 005ce970  631 ['Error Reading Data']
```
COND if (*(int *)(param_1 + 4) == 0) {
COND if ((*(byte *)(*(int *)(param_1 + 4) + 0xc) & 0x20) == 0) {
```
