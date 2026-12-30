#pragma once
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "formats/bot.hpp"
#include "formats/gmf.hpp"

namespace ra2 {

enum class MaterialKind : std::uint8_t { Metal = 0, Rubber = 1, Arenium = 2 };

struct StyleOption {
    std::string label;
    std::string canonicalFile;
};

struct ComponentStats {
    std::string base;
    float speed = 0, gain = 0;                       // `power = speed gain`
    float grip = 1, resistance = 0.2f;
    float burstForce = 0, burstSpeed = 0, burstGain = 0;  // `burst = force speed gain`
    std::string prismaticBody;                            // `prismatic = parentBody, movingBody, ax, ay, az, lo, hi, damp`
    float prismaticAxis[3] = {0, 0, 0};
    float prismaticLo = 0, prismaticHi = 0, prismaticDamp = 0;
    std::string attachingMesh, contactMesh;
    float elecTotal = 0, elecRate = 0;
    float airTotal = 0, airRate = 0;
    float massOverride = 0;
    std::string masterBody;

    // Ghidra-verified combat metadata (FUN_0045cf40 / FUN_004622f0 / FUN_00489470 / Weapon::vt[6])
    int category = 3;                 // type=: 1=power, 2=extenders, 3=mechanics, 4=mobility, 5=weapons, 6=extras
    float piercing = 0.f;             // Weapon::+0x68 (default 0.0)
    float concussion = 1.f;           // Weapon::+0x6c (default 1.0)
    MaterialKind material = MaterialKind::Metal;
    float damageScale = 0.1f;         // Metal=0.1, Weapon default=0.8, Rubber=0.0, Arenium=0.5, or material=name(scale)
    bool normalBothSides = true;      // normal = true|false ... (default true)
    std::vector<Vec3> edgeNormals;    // unit local-space edge normals from `normal =`
    float hitpoints = 400.f;          // Component::+0x98 (default from category, overridden by `hitpoints =`)
    float fracture = 20.f;            // Component::+0xb4 (default from category, overridden by `fracture =`)
    float hitFrequency = 1.0f;        // Weapon .txt `frequency =` (Hz, retail default 1.0)
    bool damageable = true;           // Component::damageable (default true; false for controlboard.txt etc.)
    bool hidden = false;              // Component .txt `hidden = true/1/2` (internal/hidden parts)
    std::string decalFile;            // Weapon .txt `decal = file.tga x y z sx sy type`
    float decalSx = 0.f, decalSy = 0.f;
    std::string motorSound;                // Component .txt `motorsound = sounds\motorloop.wav`
    std::string fireSound;                 // Component .txt `firesound = sounds\burst_trigger.wav`
    std::vector<std::string> damageSounds; // Component .txt `damagesounds = a.wav,b.wav`

    // Workshop UI & placement metadata
    std::string displayName;               // `name =`
    std::string description;               // `description =`
    std::string previewImage;              // `dir/preview` forward-slashed relative to Components/
    std::string attachSound;               // `attachsound =`
    std::string canonicalFile;             // original-case `Components\...` path for retail .bot export
    float sortOrder = 0.f;                 // `sort =`
    int hiddenLevel = 0;                   // 0 = visible, 1/2 = hidden (hidden = true/1/2)
    bool isStyleVariant = false;           // true if under `\styles\`
    std::vector<std::string> passthruMeshes; // lowercase mesh names from `passthru =`
    std::vector<StyleOption> styleOptions; // populated from `styles =`

    bool hasPrismatic() const { return !prismaticBody.empty() && std::fabs(prismaticHi - prismaticLo) > 1e-4f; }
};

// Maps a component .txt path (as written in .bot files) to its .gmf and gameplay/combat stats.
class ComponentCatalog {
public:
    void loadTsv(const std::string& path);
    // Returns "dir/model.gmf" or empty if unknown.
    std::string modelFor(const std::string& componentFile) const;
    // Returns the declared `master` rigid body name (if any) for this component.
    std::string masterFor(const std::string& componentFile) const;
    // Per-component gameplay values from component_stats.tsv (fallback when no .cfz/.txt is present).
    void loadStatsTsv(const std::string& path);
    // Load components directly from a CFL3 Components.cfz archive. Returns false if file is absent or unreadable.
    bool loadCfz(const std::string& cfzPath);
    // Load Components.cfz plus any other top-level *.cfz component archives (excluding RA2.cfz) in deterministic order.
    size_t loadAllCfz(const std::string& assetsRoot);
    // Optional live override from loose Components/*.txt (layering on top of Components.cfz).
    void loadStatsDir(const std::string& componentsDir);
    // Ingest an in-memory .txt definition (for tests or programmatic overrides) and rebuild resolved stats.
    void loadTxtMemory(const std::string& relPath, std::string_view text);
    const ComponentStats* statsFor(const std::string& componentFile) const;
    struct CatalogItem {
        std::string key;
        std::string canonicalFile;
        const ComponentStats* stats = nullptr;
    };
    // Visible top-level catalog items for Workshop category 1..6, sorted by (sortOrder, name, key).
    std::vector<CatalogItem> catalogItemsForCategory(int category, bool includeCheatbot2 = false) const;
    // Returns preserved original-case `Components\...` path (or normalized input if unknown).
    std::string canonicalFileFor(const std::string& componentFile) const;
    // Returns deterministically ordered canonical fallback component paths matching `baseType`
    // (stock TSV entries first, then non-style variants, then stem token overlap, then key order).
    std::vector<std::string> fallbackCandidatesFor(const std::string& baseType, const std::string& missingFile) const;
private:
    struct RawTxt {
        std::map<std::string, std::string> kv;
        std::string stem;
        std::string origPath;
    };
    void ingestTxt(const std::string& relPath, std::string_view text);
    void rebuildFromRawTxts();

    std::map<std::string, RawTxt> rawTxts_;
    std::map<std::string, std::string> stemToKey_;
    std::map<std::string, std::string> models_;
    std::map<std::string, std::string> masters_;
    std::map<std::string, ComponentStats> stats_;
    std::set<std::string> stockKeys_;
};

struct PlacedPart {
    int componentIndex = 0;
    std::string resolvedFile;             // non-empty only when missing c.file fell back to a compatible part
    std::string modelPath;                // absolute path of the .gmf ("" for the chassis)
    std::shared_ptr<const GmfModel> model;  // null for the chassis
    Mat4 world;                           // model space -> bot space
    std::string hingeHost;                // non-empty if a child sub-object (e.g. bmotor_axle) is rotated
    Mat4 hingeDelta;                      // local transform applied to hingeHost and its hosted attach points

    static bool ieq(const std::string& a, const std::string& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
        return true;
    }

    Mat4 objectWorld(const GmfObject& o) const {
        const Mat4 objTm = model ? model->resolveObjectTm(o) : o.tm;
        bool onHinge = !hingeHost.empty() && (ieq(o.name, hingeHost) || ieq(o.parent, hingeHost));
        if (!onHinge && !hingeHost.empty() && model) {
            for (const GmfBodyTm& b : model->allBodies) {
                if (ieq(b.name, hingeHost) &&
                    ((!b.geoproxy.empty() && ieq(b.geoproxy, o.name)) ||
                     (!b.dispproxy.empty() && ieq(b.dispproxy, o.name)))) {
                    onHinge = true;
                    break;
                }
            }
        }
        if (!onHinge && !hingeHost.empty() && o.type == 21 && !o.attachHost.empty() && ieq(o.attachHost, hingeHost)) {
            onHinge = true;
        }
        return (onHinge ? objTm * hingeDelta : objTm) * world;
    }
};

struct AssembledBot {
    std::vector<PlacedPart> parts;
    std::vector<std::string> warnings;
};

// Places every component that has a model. `componentsDir` is ".../Components".
AssembledBot assembleBot(const Bot& bot, const ComponentCatalog& catalog, const std::string& componentsDir);

// Returns the orthonormalized rigid transform (preserving translation) of the component's master
// rigid body (or its single root body when masterName is empty/unmatched). Optionally writes the resolved body name.
Mat4 masterBodyTmFor(const GmfModel& model, const std::string& masterName, std::string* outBodyName = nullptr);

// Computes the model-space mount frame for `own`, matching retail Robot Arena 2 FUN_0045d940 / FUN_0045e510 / FUN_004a8a10.
Mat4 computeOwnMountFrame(const GmfModel& model, const std::string& masterName, const GmfObject* own);

// Computes the model-space hingeDelta for a BurstMotor's initial axle pose at `burstStart`,
// matching retail Robot Arena 2 FUN_00525830 + FUN_004808a0.
Mat4 computeBurstHingeDelta(const GmfModel& model, const GmfHinge& h, const Mat4& motorWorld, float burstStart);

// Computes the deterministic gravity-equilibrium hingeDelta for a limited non-locked SpinMotor
// whose unloaded axle body has an off-center COM perpendicular to a non-vertical hinge axis,
// matching retail Bot::Load (FUN_004ded60 + FUN_00480330 HingeController::ReplaceBody).
// Returns true and writes `outDelta` only when a non-trivial gravity rotation applies.
bool computeLimitedMotorGravityDelta(const GmfModel& model, const GmfHinge& h,
                                     const Mat4& motorWorld, Mat4& outDelta);

// Retail-accurate component mass (FUN_0045cf40 + FUN_004b0c30 + FUN_004a6df0):
// groups GMF allBodies into root rigid bodies (summing compound sub-bodies into their root),
// replaces ONLY the master root body's mass with `massOverride` when > 0, and sums all roots.
float computeComponentMassKg(const GmfModel& model, const std::string& masterName, float massOverride);

// Returns true iff attach point `mountId` on `model` rides on `movingBody`
// (e.g. a hinge's b2 axle or a piston's prismaticBody) rather than the stationary housing.
// When `mountId` has no explicit `Host =` and `defaultAttachingBody` is non-empty,
// matches retail FUN_0045ebd0 / FUN_0045d690 by welding unhosted points to `attaching =`.
bool isAttachPointOnMovingBody(const GmfModel& model, int mountId, const std::string& movingBody,
                               const std::string& defaultAttachingBody = {});

// Returns true when a 2-body hinged component's retail `master =` body (FUN_0045cf40 /
// FUN_0045d680, always welded to the parent by FUN_0045ebd0) is hg.b2 rather than hg.b1,
// making hg.b2 the parent-welded body and hg.b1 the free/spinning body.
bool isHingedComponentMountedOnB2(const GmfModel& model, const std::string& masterBody,
                                  const GmfHinge& hg);

// Returns true iff attach point `childParentMountId` on a 2-body hinged component rides on
// the free/moving side of `hg` (hg.b2 normally, or hg.b1 when `masterBody` is hg.b2).
bool isAttachPointOnFreeHingeBody(const GmfModel& model, const std::string& masterBody,
                                  int childParentMountId, const GmfHinge& hg,
                                  const std::string& defaultAttachingBody = {});

// Computes the parent-local attach frame for `pp`, applying `parentHingeDelta` on hinged hosts
// or `masterBodyTmFor` on unhosted attach points (leaving explicit non-hinged hosts raw).
Mat4 computeParentAttachTm(const GmfModel& parentModel,
                           const std::string& parentMasterName,
                           const GmfObject* pp,
                           const std::string& parentHingeHost,
                           const Mat4& parentHingeDelta);

// Computes the bot-space target transform for a non-chassis child component mounted on `pp`,
// applying retail FUN_004de450 / FUN_0045e510 additive bot-space `childPos` and `childQuat` offsets.
Mat4 computeChildTargetTm(const GmfModel& parentModel,
                          const std::string& parentMasterName,
                          const GmfObject* pp,
                          const std::string& parentHingeHost,
                          const Mat4& parentHingeDelta,
                          const Mat4& parentWorld,
                          const Vec3& childPos,
                          const float childQuat[4]);

}  // namespace ra2
