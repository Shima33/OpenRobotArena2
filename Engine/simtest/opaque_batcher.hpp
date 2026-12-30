#pragma once
// Per-body merged opaque mesh batching and state-sorted direct rlgl submission pass.
#include <cstdint>
#include <vector>

#include "raylib.h"
#include "sim_types.hpp"

std::uint64_t packOpaqueSortKey(bool twoSided, bool useEnvMap, bool useLightmap, bool alphaCutout,
                                unsigned int texId, unsigned int lmTexId);
void rebuildBodyOpaqueBatches(Slot& s, BotSimState& st, int bi, bool headless);
int submitOpaqueQueue(const Shader& shader, int vpLoc, int envLoc, int lmLoc, int vcLoc, int alphaCutLoc,
                      std::vector<OpaqueDrawCmd>& opaqueQueue);
