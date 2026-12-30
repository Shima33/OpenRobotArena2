#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "core/math.hpp"

namespace ra2 {

struct GmfTexture {
    std::string bitmap;
    int style = 0;    // 1 = diffuse, 5 = lightmap/self-illum, 6 = opacity, 9 = reflection
    int type = 0;     // 1 = spherical/env, 4 = explicit UV
    int channel = 1;  // 1-based UV channel (1 = primary tverts/tfaces, >1 = mesh.uvChannels)
    float uo = 0.0f, vo = 0.0f;
    float ut = 1.0f, vt = 1.0f;
    float angle = 0.0f;
    bool isEnv() const { return style == 9 || type == 1; }
};

struct GmfUvChannel {
    int no = 0;  // explicit 1-based channel ID (e.g., 2)
    std::vector<Vec3> tverts;
    std::vector<std::array<int, 3>> tfaces;
};

struct GmfMaterial {
    int ref = 0;
    std::string name;
    uint8_t diffuse[3] = {150, 150, 150};
    float transp = 0.0f;
    int prop = 0;  // bit 0 (0x1) = two-sided
    std::vector<GmfTexture> textures;
    std::vector<GmfMaterial> sub;
    const GmfTexture* findDiffuse() const;
    const GmfTexture* findLightmap() const;
    bool hasOpacityMap() const;
    size_t subIndex(int faceMatId) const;
};

struct GmfMesh {
    int material = 0;
    int backface = 1;  // 1 = cull backfaces, 0 = two-sided
    std::vector<Vec3> verts;
    std::vector<std::array<int, 4>> faces;  // a, b, c, sub-material/smoothing
    std::vector<Vec3> tverts;
    std::vector<std::array<int, 3>> tfaces;
    std::vector<GmfUvChannel> uvChannels;
    std::vector<Vec3> cverts;
    std::vector<std::array<int, 3>> cfaces;
    std::vector<std::array<Vec3, 4>> normals;  // per face: face normal + 3 corner normals
    const GmfUvChannel* findUvChannel(int channelNo) const;
};

struct GmfObject {
    int type = 0;  // 2 = geometry, 24 = collision mesh, 21 = attachment point, ...
    std::string name;
    std::string parent;  // named parent object; tm below is already resolved to model space
    Mat4 localTm;  // raw nodeTm from file before resolveParents
    Mat4 tm;       // object -> model space
    GmfMesh mesh;
    int attachId = -1;  // from "ID = n" in attachment-point user data
    std::string attachHost;  // from "Host = name" in attachment-point user data
    std::string attachType;  // from "type = name" in attachment-point user data
    std::string attachKind;  // from "Attach = ..." in attachment-point user data (e.g. "Axle_M")
};

struct GmfHinge {
    std::string name;
    std::string b1, b2;
    Vec3 point, axis;
    bool isLimited = false;
    float friction = 0.0f;
    float minLimit = 0.0f;
    float maxLimit = 0.0f;
    float loLimit() const { return minLimit < maxLimit ? minLimit : maxLimit; }
    float hiLimit() const { return minLimit < maxLimit ? maxLimit : minLimit; }
};

struct GmfDisabledPair {
    std::string b1, b2;
};

struct GmfCarWheel {
    std::string b1, b2;
    Vec3 point, axis, susp;
};

struct GmfBody {
    std::string name, geoproxy;
    Mat4 tm;
    float mass = 0, elasticity = 0, friction = 0;
};

struct GmfBodyTm {
    std::string name;
    std::string geoproxy;
    std::string dispproxy;
    Mat4 tm;
    bool useDisp = false;
    bool noCollision = false;
    bool inactive = false;
    bool unyield = false;
    bool isInfinitePlane = false;
    bool isSubBody = false;  // true when nested inside another rigid body (depth > 0)
    int shapeType = 0;  // u2: 2=box/plane, 3=convex, 5=mesh
    float mass = 0, elasticity = 0, friction = 0;
};

struct GmfPointConstraint {
    std::string name;
    std::string b1, b2;
    Vec3 pivot1, pivot2;  // local to b1 / b2 in RA2 space
};

struct GmfDashpot {
    int type = 49;  // 48 = Spring, 49 = Dashpot
    std::string name;
    std::string b1, b2;
    float strength = 0.f;
    float damping = 0.f;
    bool flag = false;
    Mat4 tm;
};

struct GmfModel {
    std::vector<GmfBody> bodies;  // rigid bodies that reference a collision proxy mesh
    std::vector<GmfBodyTm> allBodies;
    std::vector<GmfMaterial> materials;
    std::vector<GmfObject> objects;
    std::vector<GmfHinge> hinges;
    std::vector<GmfCarWheel> carWheels;
    std::vector<GmfPointConstraint> pointConstraints;
    std::vector<GmfDashpot> dashpots;
    std::vector<GmfDisabledPair> disabledPairs;
    std::vector<std::string> collisionProxies;
    bool hasConstraints = false;
    const GmfObject* attachPoint(int id) const;
    const GmfMaterial* findMaterial(int ref) const;
    // Retail HingeController::Tick() (0x00481450) motor axis polarity: negates when any component
    // of the hinge axis in Body2's (hg.b2) local rigid-body frame is < -0.5f.
    Vec3 canonicalMotorAxis(const GmfHinge& hg) const;
    Vec3 canonicalMotorAxis(const GmfHinge& hg, bool mountedOnB2, const Mat4& partWorld) const;
    // Retail FUN_004afd30 / FUN_004b0650 / FUN_004031c0 rigid-body object transform:
    // overrides display/collision mesh OBJ2.tm with orthonormalized BODY.tm (root) or OBJ2[body.name].tm (sub-body).
    Mat4 resolveObjectTm(const GmfObject& o) const;
    // Returns true when o is a rigid body's underlying mesh overridden by useDisp=true with a different dispproxy.
    bool isHiddenBodyCollisionMesh(const GmfObject& o) const;
};

struct GmfVisualInstance {
    int objectIndex = -1;  // index into GmfModel::objects
    int bodyIndex = -1;    // index into GmfModel::allBodies (-1 for loose fallback OBJ2)
    Mat4 worldTm;          // resolved object -> model transform
};

// Resolves arena display instances using retail FUN_004afd30 / FUN_005b5fd0 RIGIDBODY-driven rules,
// supporting multi-instanced meshes (e.g. bbeans, electric2, DSLObsArena) and useDisp child hierarchies.
std::vector<GmfVisualInstance> resolveArenaVisualInstances(const GmfModel& model);

// Throws std::runtime_error on malformed input.
GmfModel loadGmf(const std::vector<uint8_t>& data);
GmfModel loadGmfFile(const std::string& path);

}  // namespace ra2
