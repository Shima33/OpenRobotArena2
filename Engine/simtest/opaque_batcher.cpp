// Per-body merged opaque mesh batching and state-sorted direct rlgl submission pass.
#include "opaque_batcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>
#include <vector>

#include "raymath.h"
#include "rlgl.h"

std::uint64_t packOpaqueSortKey(bool twoSided, bool useEnvMap, bool useLightmap, bool alphaCutout,
                                unsigned int texId, unsigned int lmTexId) {
    return (static_cast<std::uint64_t>(twoSided ? 1 : 0) << 63) |
           (static_cast<std::uint64_t>(useEnvMap ? 1 : 0) << 62) |
           (static_cast<std::uint64_t>(useLightmap ? 1 : 0) << 61) |
           (static_cast<std::uint64_t>(alphaCutout ? 1 : 0) << 60) |
           ((static_cast<std::uint64_t>(texId) & 0xFFFFFFu) << 24) |
           (static_cast<std::uint64_t>(lmTexId) & 0xFFFFFFu);
}

void rebuildBodyOpaqueBatches(Slot& s, BotSimState& st, int bi, bool headless) {
    if (headless) return;
    if (bi < 0 || bi >= static_cast<int>(st.opaqueBatches.size()) ||
        bi >= static_cast<int>(st.opaqueUnmergedByBody.size()) ||
        bi >= static_cast<int>(st.opaqueByBody.size()))
        return;
    st.opaqueBatches[bi].clear();
    st.opaqueUnmergedByBody[bi].clear();
    if (st.opaqueByBody[bi].empty()) return;

    struct BucketKey {
        unsigned int texId = 0;
        unsigned int lmTexId = 0;
        bool useEnvMap = false;
        bool useLightmap = false;
        bool twoSided = false;
        bool alphaCutout = false;
        bool operator<(const BucketKey& o) const {
            return std::tie(twoSided, useEnvMap, useLightmap, alphaCutout, texId, lmTexId) <
                   std::tie(o.twoSided, o.useEnvMap, o.useLightmap, o.alphaCutout, o.texId, o.lmTexId);
        }
    };
    std::map<BucketKey, std::vector<int>> buckets;
    for (int gi : st.opaqueByBody[bi]) {
        if (gi < 0 || gi >= static_cast<int>(s.gpu.size())) continue;
        if (gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] != bi) continue;
        const GpuPart& g = s.gpu[gi];
        const bool isSteerRoll = (gi < static_cast<int>(st.partSteerRoll.size()) && st.partSteerRoll[gi] >= 0);
        if (g.isChassis || isSteerRoll || g.model.meshCount <= 0 || !g.model.meshes[0].vertices ||
            g.model.meshes[0].indices != nullptr || g.model.meshes[0].vertexCount <= 0 ||
            (g.model.meshes[0].vertexCount % 3) != 0) {
            st.opaqueUnmergedByBody[bi].push_back(gi);
            continue;
        }
        const unsigned int texId = g.model.materialCount > 0
                                       ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id
                                       : 0u;
        const unsigned int lmTexId = (g.useLightmap && g.model.materialCount > 0)
                                         ? g.model.materials[0].maps[MATERIAL_MAP_OCCLUSION].texture.id
                                         : 0u;
        BucketKey bk{texId, lmTexId, g.useEnvMap, g.useLightmap, g.twoSided, g.alphaCutout};
        buckets[bk].push_back(gi);
    }

    st.opaqueBatches[bi].reserve(buckets.size());
    for (const auto& [bk, gList] : buckets) {
        int totalVerts = 0;
        for (int gi : gList) totalVerts += s.gpu[gi].model.meshes[0].vertexCount;
        if (totalVerts <= 0) continue;

        Mesh bm{};
        bm.vertexCount = totalVerts;
        bm.triangleCount = totalVerts / 3;
        bm.vertices = static_cast<float*>(MemAlloc(static_cast<size_t>(totalVerts) * 3 * sizeof(float)));
        bm.normals = static_cast<float*>(MemAlloc(static_cast<size_t>(totalVerts) * 3 * sizeof(float)));
        bm.texcoords = static_cast<float*>(MemAlloc(static_cast<size_t>(totalVerts) * 2 * sizeof(float)));
        bm.colors = static_cast<unsigned char*>(MemAlloc(static_cast<size_t>(totalVerts) * 4));
        if (bk.useLightmap) {
            bm.texcoords2 = static_cast<float*>(MemAlloc(static_cast<size_t>(totalVerts) * 2 * sizeof(float)));
        }

        int vOff = 0;
        for (int gi : gList) {
            const GpuPart& g = s.gpu[gi];
            const Mesh& src = g.model.meshes[0];
            const Matrix& T = g.model.transform;
            const Color dc = g.model.materialCount > 0
                                 ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color
                                 : WHITE;
            for (int k = 0; k < src.vertexCount; ++k) {
                const int dst = vOff + k;
                const float vx = src.vertices[k * 3 + 0];
                const float vy = src.vertices[k * 3 + 1];
                const float vz = src.vertices[k * 3 + 2];
                const float px = T.m0 * vx + T.m4 * vy + T.m8 * vz + T.m12;
                const float py = T.m1 * vx + T.m5 * vy + T.m9 * vz + T.m13;
                const float pz = T.m2 * vx + T.m6 * vy + T.m10 * vz + T.m14;
                bm.vertices[dst * 3 + 0] = px - s.origin0.x;
                bm.vertices[dst * 3 + 1] = py - s.origin0.y;
                bm.vertices[dst * 3 + 2] = -pz - s.origin0.z;

                float nx = 0.f, ny = 1.f, nz = 0.f;
                if (src.normals) {
                    nx = src.normals[k * 3 + 0];
                    ny = src.normals[k * 3 + 1];
                    nz = src.normals[k * 3 + 2];
                }
                float rnx = T.m0 * nx + T.m4 * ny + T.m8 * nz;
                float rny = T.m1 * nx + T.m5 * ny + T.m9 * nz;
                float rnz = -(T.m2 * nx + T.m6 * ny + T.m10 * nz);
                const float nLen = std::sqrt(rnx * rnx + rny * rny + rnz * rnz);
                if (nLen > 1e-6f) { rnx /= nLen; rny /= nLen; rnz /= nLen; }
                else { rnx = 0.f; rny = 1.f; rnz = 0.f; }
                bm.normals[dst * 3 + 0] = rnx;
                bm.normals[dst * 3 + 1] = rny;
                bm.normals[dst * 3 + 2] = rnz;

                if (src.texcoords) {
                    bm.texcoords[dst * 2 + 0] = src.texcoords[k * 2 + 0];
                    bm.texcoords[dst * 2 + 1] = src.texcoords[k * 2 + 1];
                } else {
                    bm.texcoords[dst * 2 + 0] = 0.f;
                    bm.texcoords[dst * 2 + 1] = 0.f;
                }
                if (bm.texcoords2) {
                    if (src.texcoords2) {
                        bm.texcoords2[dst * 2 + 0] = src.texcoords2[k * 2 + 0];
                        bm.texcoords2[dst * 2 + 1] = src.texcoords2[k * 2 + 1];
                    } else {
                        bm.texcoords2[dst * 2 + 0] = 0.f;
                        bm.texcoords2[dst * 2 + 1] = 0.f;
                    }
                }
                if (g.useVertexColor && src.colors) {
                    bm.colors[dst * 4 + 0] = static_cast<unsigned char>((static_cast<int>(src.colors[k * 4 + 0]) * dc.r) / 255);
                    bm.colors[dst * 4 + 1] = static_cast<unsigned char>((static_cast<int>(src.colors[k * 4 + 1]) * dc.g) / 255);
                    bm.colors[dst * 4 + 2] = static_cast<unsigned char>((static_cast<int>(src.colors[k * 4 + 2]) * dc.b) / 255);
                    bm.colors[dst * 4 + 3] = 255;
                } else {
                    bm.colors[dst * 4 + 0] = dc.r;
                    bm.colors[dst * 4 + 1] = dc.g;
                    bm.colors[dst * 4 + 2] = dc.b;
                    bm.colors[dst * 4 + 3] = 255;
                }
            }
            vOff += src.vertexCount;
        }
        UploadMesh(&bm, false);
        BotSimState::OpaqueBodyBatch batch;
        batch.mesh = bm;
        batch.texId = bk.texId;
        batch.lmTexId = bk.lmTexId;
        batch.useEnvMap = bk.useEnvMap;
        batch.useLightmap = bk.useLightmap;
        batch.useVertexColor = true;
        batch.twoSided = bk.twoSided;
        batch.alphaCutout = bk.alphaCutout;
        batch.sortKey = packOpaqueSortKey(bk.twoSided, bk.useEnvMap, bk.useLightmap, bk.alphaCutout, bk.texId, bk.lmTexId);
        st.opaqueBatches[bi].push_back(std::move(batch));
    }
}

int submitOpaqueQueue(const Shader& shader, int envLoc, int lmLoc, int vcLoc, int alphaCutLoc,
                      std::vector<OpaqueDrawCmd>& opaqueQueue) {
    if (opaqueQueue.empty()) return 0;
    int drawCalls = 0;
    int curEv = -1, curLm = -1, curVc = -1, curTwoSided = -1;
    float curAlphaCut = -1.f;
    std::sort(opaqueQueue.begin(), opaqueQueue.end(), [](const OpaqueDrawCmd& a, const OpaqueDrawCmd& b) {
        return a.sortKey < b.sortKey;
    });
    rlDrawRenderBatchActive();
    const Matrix matView = rlGetMatrixModelview();
    const Matrix matProj = rlGetMatrixProjection();
    const Matrix matViewProj = MatrixMultiply(matView, matProj);
    rlEnableShader(shader.id);
    if (shader.locs[SHADER_LOC_MATRIX_VIEW] != -1)
        rlSetUniformMatrix(shader.locs[SHADER_LOC_MATRIX_VIEW], matView);
    const int slot0 = 0, slot1 = 1;
    if (shader.locs[SHADER_LOC_MAP_DIFFUSE] != -1)
        rlSetUniform(shader.locs[SHADER_LOC_MAP_DIFFUSE], &slot0, SHADER_UNIFORM_INT, 1);
    if (shader.locs[SHADER_LOC_MAP_OCCLUSION] != -1)
        rlSetUniform(shader.locs[SHADER_LOC_MAP_OCCLUSION], &slot1, SHADER_UNIFORM_INT, 1);
    const int modelLoc = shader.locs[SHADER_LOC_MATRIX_MODEL];
    const int mvpLoc = shader.locs[SHADER_LOC_MATRIX_MVP];
    const int colLoc = shader.locs[SHADER_LOC_COLOR_DIFFUSE];
    unsigned int curTex0 = 0, curTex1 = 0, curVao = 0;
    std::uint32_t curColPacked = 0u;
    bool hasCol = false;
    for (const OpaqueDrawCmd& cmd : opaqueQueue) {
        const int ev = cmd.useEnvMap ? 1 : 0;
        const int lm = cmd.useLightmap ? 1 : 0;
        const int vc = cmd.useVertexColor ? 1 : 0;
        const int ts = cmd.twoSided ? 1 : 0;
        const float ac = cmd.alphaCutout ? 0.45f : 0.01f;
        if (ev != curEv) { if (envLoc >= 0) rlSetUniform(envLoc, &ev, SHADER_UNIFORM_INT, 1); curEv = ev; }
        if (lm != curLm) { if (lmLoc >= 0) rlSetUniform(lmLoc, &lm, SHADER_UNIFORM_INT, 1); curLm = lm; }
        if (vc != curVc) { if (vcLoc >= 0) rlSetUniform(vcLoc, &vc, SHADER_UNIFORM_INT, 1); curVc = vc; }
        if (ac != curAlphaCut && alphaCutLoc >= 0) {
            rlSetUniform(alphaCutLoc, &ac, SHADER_UNIFORM_FLOAT, 1);
            curAlphaCut = ac;
        }
        if (ts != curTwoSided) {
            if (ts) rlDisableBackfaceCulling();
            else { rlEnableBackfaceCulling(); rlSetCullFace(RL_CULL_FACE_BACK); }
            curTwoSided = ts;
        }
        if (cmd.texId != curTex0) {
            rlActiveTextureSlot(0);
            rlEnableTexture(cmd.texId);
            curTex0 = cmd.texId;
        }
        if (cmd.useLightmap && cmd.lmTexId != curTex1) {
            rlActiveTextureSlot(1);
            rlEnableTexture(cmd.lmTexId);
            curTex1 = cmd.lmTexId;
        }
        const std::uint32_t packed = static_cast<std::uint32_t>(cmd.diffuse.r) |
                                     (static_cast<std::uint32_t>(cmd.diffuse.g) << 8) |
                                     (static_cast<std::uint32_t>(cmd.diffuse.b) << 16) |
                                     (static_cast<std::uint32_t>(cmd.diffuse.a) << 24);
        if (!hasCol || packed != curColPacked) {
            if (colLoc != -1) {
                const float cv[4] = {cmd.diffuse.r / 255.f, cmd.diffuse.g / 255.f,
                                     cmd.diffuse.b / 255.f, cmd.diffuse.a / 255.f};
                rlSetUniform(colLoc, cv, SHADER_UNIFORM_VEC4, 1);
            }
            curColPacked = packed;
            hasCol = true;
        }
        if (modelLoc != -1) rlSetUniformMatrix(modelLoc, cmd.matModel);
        if (mvpLoc != -1) rlSetUniformMatrix(mvpLoc, MatrixMultiply(cmd.matModel, matViewProj));
        if (cmd.mesh->vaoId != curVao) {
            rlEnableVertexArray(cmd.mesh->vaoId);
            curVao = cmd.mesh->vaoId;
        }
        rlDrawVertexArray(0, cmd.mesh->vertexCount);
        ++drawCalls;
    }
    rlDisableVertexArray();
    rlActiveTextureSlot(1);
    rlDisableTexture();
    rlActiveTextureSlot(0);
    rlDisableTexture();
    rlDisableShader();

    return drawCalls;
}
