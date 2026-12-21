// RA2 physics sandbox: the viewer front end (main menu, four-slot match setup) plus a Jolt physics world.
// Standalone: shares no files or runtime state with ra2_viewer. Press P in a match to drop placeholder bodies.
// Usage: ra2_simtest [file.bot] [--assets DIR] [--data DIR] [--arena FILE] [--shot out.png] [--yaw DEG] [--pitch DEG] [--dist M] [--drop]
// With no bot argument the main menu opens; with a bot (or --shot) it opens that bot directly in the viewer.
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <typeinfo>
#include <vector>

#include "raylib.h"
#include "rlgl.h"
#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "audio/audio_engine.hpp"
#include "audio/crowd_director.hpp"
#include "audio/announcer.hpp"
#include "game/ai_data.hpp"
#include "game/arena_script.hpp"
#include "game/combat.hpp"
#include "game/camera_director.hpp"
#include "game/ra2_config.hpp"
#include "game/weight_class.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/physics_world.hpp"
#include "sim/arena_hulls.hpp"
#include "bot_ai.hpp"
#include "chassis_decals.hpp"
#include "chassis_deform.hpp"
#include "particles.hpp"
#include "arena_catalog.hpp"
#include "crash_dump.hpp"

namespace fs = std::filesystem;
using namespace ra2;

static const char* kVs = R"(#version 330
in vec3 vertexPosition; in vec2 vertexTexCoord; in vec2 vertexTexCoord2; in vec3 vertexNormal; in vec4 vertexColor;
uniform mat4 mvp; uniform mat4 matModel; uniform mat4 matView;
out vec2 uv; out vec2 uv2; out vec3 n; out vec3 vPos; out vec3 vNorm; out vec4 vCol;
void main(){
  uv = vertexTexCoord;
  uv2 = vertexTexCoord2;
  vCol = vertexColor;
  n = normalize(mat3(matModel) * vertexNormal);
  vec4 vp = matView * matModel * vec4(vertexPosition, 1.0);
  vPos = vp.xyz;
  vNorm = normalize(mat3(matView * matModel) * vertexNormal);
  gl_Position = mvp * vec4(vertexPosition, 1.0);
})";

static const char* kFs = R"(#version 330
in vec2 uv; in vec2 uv2; in vec3 n; in vec3 vPos; in vec3 vNorm; in vec4 vCol; out vec4 outColor;
uniform sampler2D texture0; uniform sampler2D textureLm; uniform vec4 colDiffuse;
uniform int useEnvMap; uniform int useLightmap; uniform int useVertexColor; uniform float alphaCutoff;
void main(){
  vec2 texUv = uv;
  vec3 N = normalize(n);
  vec3 V = normalize(-vPos);
  vec3 VN = normalize(vNorm);
  if (dot(VN, V) < 0.0) { VN = -VN; N = -N; }
  vec3 lightColor = vec3(1.0);
  vec3 spec = vec3(0.0);
  if (useEnvMap != 0) {
    vec3 r = reflect(-V, VN);
    float m = 2.0 * sqrt(r.x * r.x + r.y * r.y + (r.z + 1.0) * (r.z + 1.0));
    texUv = vec2(r.x / m + 0.5, 0.5 - r.y / m);
  } else if (useLightmap != 0) {
    lightColor = texture(textureLm, uv2).rgb;
  } else {
    vec3 hemi = mix(vec3(0.20, 0.22, 0.26), vec3(0.42, 0.44, 0.48), 0.5 + 0.5 * N.y);
    vec3 L1 = normalize(vec3(0.45, 0.85, 0.35));
    vec3 L2 = normalize(vec3(-0.55, 0.35, -0.60));
    float d1 = max(dot(N, L1), 0.0);
    float d2 = max(dot(N, L2), 0.0);
    lightColor = hemi + vec3(0.72, 0.70, 0.66) * d1 + vec3(0.22, 0.26, 0.34) * d2;
    vec3 Lv = normalize(vec3(0.35, 0.75, 0.55));
    vec3 H = normalize(Lv + V);
    spec = vec3(0.20) * pow(max(dot(VN, H), 0.0), 28.0);
  }
  vec4 t = texture(texture0, texUv);
  if (t.a < alphaCutoff) discard;
  vec3 vc = (useVertexColor != 0) ? vCol.rgb : vec3(1.0);
  outColor = vec4(t.rgb * colDiffuse.rgb * vc * lightColor + spec, t.a * colDiffuse.a);
})";

struct GpuPart {
    Model model{};
    Texture2D tex{};
    bool ownsTex = false;
    bool isChassis = false;
    bool isInternalHidden = false;
    bool translucent = false;
    bool alphaCutout = false;
    bool useEnvMap = false;
    bool useLightmap = false;
    bool useVertexColor = false;
    bool twoSided = false;
    Vec3 drawCenter{};
    int kind = 0;  // 0 visual, 1 smartzone, 2 wheel grip zone, 3 collision mesh; non-visual kinds only draw in "show meshes" mode
    int comp = 0;          // owning bot component (bots only)
    bool onAxle = false;   // belongs to the moving part of a hinged component (e.g. a motor's axle)
    int steerHub = -1;     // CarSteering hub index (0/1) when component is a Steering unit
    std::string name;
    int zoneIdx = -1;
    int arenaDynBodyIdx = -1;
};

// A convex collision hull of a bot, tagged with what it belongs to so it can be assigned to a physics body.
struct SimHull : ra2::sim::PhysicsWorld::HullPart {
    int comp = 0;
    bool onAxle = false;
    bool isChassis = false;
    int steerHub = -1;
};

// A spin motor's hinge, in the bot's body-local draw space (relative to the spawn origin).
struct AxleDef {
    int comp = 0;
    ra2::sim::V3 point{}, axis{};
    float speed = 0, gain = 0, grip = 1, resistance = 0.2f;
    bool isWheel = false;
    bool freewheel = false;  // a released spin motor coasts instead of holding position (servos hold)
    bool isServo = false;
    bool isBurst = false;
    float burstSweep = 0.f;  // signed Jolt target angle (rad) from rest pose 0
    float burstForce = 0.f, burstSpeed = 0.f, burstGain = 0.f;
    bool isSlider = false;
    bool isBurstPiston = false;
    bool isServoPiston = false;
    float stroke = 0.f;      // positive linear stroke (m) along `axis`
    float slideDamp = 0.f;
    bool isSteering = false;
    int steerHub = -1;
    int mountId = -1;
    ra2::sim::V3 steerAxis{0, 1, 0};
    float elecRate = 0.f;
    float airRate = 0.f;
    std::string motorSound;
    std::string fireSound;
};

struct BotZoneDef {
    std::string name;
    int comp = 0;
    std::vector<float> xyz;  // body-local points (draw/physics space, z negated)
    int gpuIdx = -1;
};
constexpr float kRolledWheelFriction = 0.05f;
constexpr float kMotorPowerFrac = 0.44f;  // fraction of gain*torqueScale that a non-wheel motor gets (tuning)

// DirectInput scancode (as stored in .bot control bindings) -> raylib key.
static int diToRaylib(int sc) {
    static const std::map<int, int> kMap = {
        {2, KEY_ONE}, {3, KEY_TWO}, {4, KEY_THREE}, {5, KEY_FOUR}, {6, KEY_FIVE}, {7, KEY_SIX}, {8, KEY_SEVEN},
        {9, KEY_EIGHT}, {10, KEY_NINE}, {11, KEY_ZERO},
        {12, KEY_MINUS}, {13, KEY_EQUAL}, {14, KEY_BACKSPACE}, {15, KEY_TAB},
        {16, KEY_Q}, {17, KEY_W}, {18, KEY_E}, {19, KEY_R}, {20, KEY_T}, {21, KEY_Y}, {22, KEY_U}, {23, KEY_I},
        {24, KEY_O}, {25, KEY_P}, {26, KEY_LEFT_BRACKET}, {27, KEY_RIGHT_BRACKET}, {28, KEY_ENTER}, {29, KEY_LEFT_CONTROL},
        {30, KEY_A}, {31, KEY_S}, {32, KEY_D}, {33, KEY_F}, {34, KEY_G}, {35, KEY_H}, {36, KEY_J}, {37, KEY_K}, {38, KEY_L},
        {39, KEY_SEMICOLON}, {40, KEY_APOSTROPHE}, {42, KEY_LEFT_SHIFT}, {43, KEY_BACKSLASH},
        {44, KEY_Z}, {45, KEY_X}, {46, KEY_C}, {47, KEY_V}, {48, KEY_B}, {49, KEY_N}, {50, KEY_M},
        {51, KEY_COMMA}, {52, KEY_PERIOD}, {53, KEY_SLASH}, {54, KEY_RIGHT_SHIFT}, {55, KEY_KP_MULTIPLY}, {56, KEY_LEFT_ALT},
        {57, KEY_SPACE},
        {71, KEY_KP_7}, {72, KEY_KP_8}, {73, KEY_KP_9}, {74, KEY_KP_SUBTRACT},
        {75, KEY_KP_4}, {76, KEY_KP_5}, {77, KEY_KP_6}, {78, KEY_KP_ADD},
        {79, KEY_KP_1}, {80, KEY_KP_2}, {81, KEY_KP_3}, {82, KEY_KP_0}, {83, KEY_KP_DECIMAL},
        {156, KEY_KP_ENTER}, {157, KEY_RIGHT_CONTROL}, {181, KEY_KP_DIVIDE}, {184, KEY_RIGHT_ALT},
        {199, KEY_HOME}, {200, KEY_UP}, {201, KEY_PAGE_UP}, {203, KEY_LEFT}, {205, KEY_RIGHT},
        {207, KEY_END}, {208, KEY_DOWN}, {209, KEY_PAGE_DOWN}, {210, KEY_INSERT}, {211, KEY_DELETE}};
    auto it = kMap.find(sc);
    return it == kMap.end() ? KEY_NULL : it->second;
}

static const char* diKeyName(int sc) {
    switch (sc) {
        case 2: return "1"; case 3: return "2"; case 4: return "3"; case 5: return "4"; case 6: return "5";
        case 7: return "6"; case 8: return "7"; case 9: return "8"; case 10: return "9"; case 11: return "0";
        case 12: return "-"; case 13: return "="; case 14: return "BKSP"; case 15: return "TAB";
        case 16: return "Q"; case 17: return "W"; case 18: return "E"; case 19: return "R"; case 20: return "T";
        case 21: return "Y"; case 22: return "U"; case 23: return "I"; case 24: return "O"; case 25: return "P";
        case 26: return "["; case 27: return "]"; case 28: return "ENTER"; case 29: return "LCTRL";
        case 30: return "A"; case 31: return "S"; case 32: return "D"; case 33: return "F"; case 34: return "G";
        case 35: return "H"; case 36: return "J"; case 37: return "K"; case 38: return "L"; case 39: return ";";
        case 40: return "'"; case 42: return "LSHFT"; case 43: return "\\";
        case 44: return "Z"; case 45: return "X"; case 46: return "C"; case 47: return "V"; case 48: return "B";
        case 49: return "N"; case 50: return "M"; case 51: return ","; case 52: return "."; case 53: return "/";
        case 54: return "RSHFT"; case 55: return "NUM*"; case 56: return "LALT"; case 57: return "SPACE";
        case 71: return "NUM7"; case 72: return "NUM8"; case 73: return "NUM9"; case 74: return "NUM-";
        case 75: return "NUM4"; case 76: return "NUM5"; case 77: return "NUM6"; case 78: return "NUM+";
        case 79: return "NUM1"; case 80: return "NUM2"; case 81: return "NUM3"; case 82: return "NUM0";
        case 83: return "NUM."; case 156: return "NUMENT"; case 157: return "RCTRL"; case 181: return "NUM/";
        case 184: return "RALT"; case 199: return "HOME"; case 200: return "UP"; case 201: return "PGUP";
        case 203: return "LEFT"; case 205: return "RIGHT"; case 207: return "END"; case 208: return "DOWN";
        case 209: return "PGDN"; case 210: return "INS"; case 211: return "DEL";
        default: return "?";
    }
}

// True if `o` is the object of body `bodyName`, or hangs under it in the object hierarchy.
static bool ieqName(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
    return true;
}

static bool underBody(const GmfModel& model, const GmfObject& o, const std::string& bodyName) {
    std::string geo;
    for (const GmfBody& b : model.bodies) if (ieqName(b.name, bodyName)) geo = b.geoproxy;
    const GmfObject* cur = &o;
    for (int depth = 0; cur && depth < 16; ++depth) {
        if (ieqName(cur->name, bodyName) || (!geo.empty() && ieqName(cur->name, geo))) return true;
        const GmfObject* next = nullptr;
        if (!cur->parent.empty())
            for (const GmfObject& p : model.objects) if (p.name == cur->parent) { next = &p; break; }
        cur = next;
    }
    return false;
}

static int debugKind(const GmfModel& model, const GmfObject& o, const std::string& lname, bool arena = false,
                     const std::string& contactMesh = {}) {
    // Arenas also mark Havok hull meshes with an "h_" prefix, even when no rigid body references them.
    bool isProxy = false;
    for (const std::string& p : model.collisionProxies) {
        if (ieqName(p, o.name)) { isProxy = true; break; }
    }
    if (o.type == 24 || lname.find("collision") != std::string::npos ||
        (arena && lname.rfind("h_", 0) == 0) || isProxy) return 3;
    if (lname.find("traction") != std::string::npos || (!contactMesh.empty() && lname == contactMesh)) return 2;
    if (arena && lname.find("zone") != std::string::npos) {
        for (const GmfBodyTm& b : model.allBodies) {
            if (!b.noCollision && (ieqName(b.name, o.name) || (!b.geoproxy.empty() && ieqName(b.geoproxy, o.name))))
                return 3;
        }
    }
    if (lname.find("zone") != std::string::npos || lname.find("_sim") != std::string::npos) return 1;
    return 0;
}

static Matrix toRaylib(const Mat4& m) {
    Matrix r;
    // raylib's Matrix fields are named column-major (m<row + 4*col>), and the game's matrices are row-vector, so transpose.
    r.m0 = m.m[0][0]; r.m4 = m.m[1][0]; r.m8 = m.m[2][0]; r.m12 = m.m[3][0];
    r.m1 = m.m[0][1]; r.m5 = m.m[1][1]; r.m9 = m.m[2][1]; r.m13 = m.m[3][1];
    r.m2 = m.m[0][2]; r.m6 = m.m[1][2]; r.m10 = m.m[2][2]; r.m14 = m.m[3][2];
    r.m3 = m.m[0][3]; r.m7 = m.m[1][3]; r.m11 = m.m[2][3]; r.m15 = m.m[3][3];
    return r;
}

static Mesh newMesh(int triangles) {
    Mesh m{};
    m.triangleCount = triangles;
    m.vertexCount = triangles * 3;
    m.vertices = static_cast<float*>(MemAlloc(m.vertexCount * 3 * sizeof(float)));
    m.normals = static_cast<float*>(MemAlloc(m.vertexCount * 3 * sizeof(float)));
    m.texcoords = static_cast<float*>(MemAlloc(m.vertexCount * 2 * sizeof(float)));
    return m;
}

static std::string findTexture(const std::string& bitmap, const std::string& modelDir, const std::string& assets) {
    std::string base = bitmap;
    size_t s = base.find_last_of("/\\");
    if (s != std::string::npos) base = base.substr(s + 1);
    for (const fs::path& p : {fs::path(modelDir) / "maps" / base, fs::path(modelDir) / base,
                              fs::path(assets) / "Texture Library" / base})
        if (fs::exists(p)) return p.string();
    return {};
}

struct CachedTex {
    Texture2D tex{};
    bool hasAlpha = false;
    bool hasAnyAlpha = false;
};

static std::map<std::string, CachedTex> gTextures;

// Decodes an uncompressed 24/32-bit TGA (the .bot chassis skin or alpha-mapped textures) without relying on raylib's TGA support.
static Texture2D textureFromTga(const std::vector<uint8_t>& d, bool forceOpaque, bool* outHasAlpha = nullptr, bool* outAnyAlpha = nullptr) {
    int w = d[12] | (d[13] << 8), h = d[14] | (d[15] << 8), bpp = d[16], bytes = bpp / 8;
    bool topDown = (d[17] & 0x20) != 0;
    uint8_t* px = static_cast<uint8_t*>(MemAlloc(w * h * 4));
    const uint8_t* src = d.data() + 18 + d[0];
    int semiAlpha = 0, opaqueOrSemi = 0;
    bool anyAlpha = false;
    for (int y = 0; y < h; ++y) {
        int dy = topDown ? y : h - 1 - y;
        for (int x = 0; x < w; ++x) {
            const uint8_t* s = src + (static_cast<size_t>(y) * w + x) * bytes;
            uint8_t* o = px + (static_cast<size_t>(dy) * w + x) * 4;
            uint8_t a = (!forceOpaque && bytes == 4) ? s[3] : 255;
            if (a >= 16) ++opaqueOrSemi;
            if (a >= 16 && a <= 240) ++semiAlpha;
            if (a < 250) anyAlpha = true;
            o[0] = s[2]; o[1] = s[1]; o[2] = s[0]; o[3] = a;
        }
    }
    // Only mark as blended-translucent if semi-transparent pixels exceed cutout anti-aliasing edge borders (>10%).
    const bool hasAlpha = (semiAlpha > 16) && (semiAlpha * 10 > opaqueOrSemi);
    if (outHasAlpha) *outHasAlpha = hasAlpha;
    if (outAnyAlpha) *outAnyAlpha = anyAlpha;
    Image img{px, w, h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
    Texture2D t = LoadTextureFromImage(img);
    UnloadImage(img);
    return t;
}
static CachedTex loadTex(const std::string& path) {
    auto it = gTextures.find(path);
    if (it != gTextures.end()) return it->second;
    CachedTex ct{};
    std::string ext = fs::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
    if (ext == ".tga") {
        std::ifstream f(path, std::ios::binary);
        if (f) {
            std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            if (d.size() >= 18 && d[2] == 2 && (d[16] == 24 || d[16] == 32))
                ct.tex = textureFromTga(d, false, &ct.hasAlpha, &ct.hasAnyAlpha);
        }
    }
    if (!ct.tex.id) ct.tex = LoadTexture(path.c_str());
    if (ct.tex.id) { SetTextureFilter(ct.tex, TEXTURE_FILTER_BILINEAR); }
    gTextures[path] = ct;
    return ct;
}

struct BotEntry {
    std::string path;
    std::string label;
    std::string name;
    int cls = -1;     // stock weight class: 0 light, 1 middle, 2 heavy
    int team = -1;    // stock AI team index, -1 if outside the stock layout
    int bot = -1;
    float massKg = 0.f;
    int tier7 = -1;   // 7-tier mass classification (0..7)
};

static AiData gAi;
static std::map<int, Texture2D> gLogos;

static Texture2D logoFor(int team, const std::string& assets) {
    auto it = gLogos.find(team);
    if (it != gLogos.end()) return it->second;
    Texture2D t{};
    if (const TeamInfo* ti = gAi.team(team)) {
        const std::string p = assets + "/" + ti->logo;
        if (fs::exists(p)) t = LoadTexture(p.c_str());
    }
    gLogos[team] = t;
    return t;
}

static int readBotClass(const fs::path& p) {
    std::ifstream f(p);
    std::string line;
    std::getline(f, line);
    std::getline(f, line);
    if (!std::getline(f, line)) return -1;
    size_t c = line.find(':');
    return c == std::string::npos ? -1 : std::atoi(line.c_str() + c + 1);
}

static int classOf(const std::string& path) {
    static std::map<std::string, int> cache;
    auto it = cache.find(path);
    if (it != cache.end()) return it->second;
    return cache[path] = readBotClass(path);
}

static const char* className(int c) { return stockWeightName(c); }
static Color classColor(int c) {
    return c == 0 ? Color{120, 220, 140, 255} : c == 1 ? Color{240, 200, 90, 255} : c == 2 ? Color{240, 110, 100, 255} : GRAY;
}
static Color tier7Color(int t) {
    switch (t) {
        case 0: return Color{170, 225, 255, 255};  // Antweight
        case 1: return Color{110, 230, 205, 255};  // Beetleweight
        case 2: return Color{120, 220, 140, 255};  // Lightweight
        case 3: return Color{240, 200, 90, 255};   // Middleweight
        case 4: return Color{245, 140, 85, 255};   // Heavyweight
        case 5: return Color{240, 95, 95, 255};    // Superheavyweight
        case 6: return Color{215, 115, 245, 255};  // Gigaheavyweight
        case 7: return Color{255, 190, 220, 255};  // Unlimited
        default: return GRAY;
    }
}
static int entryClassKey(const BotEntry& b, bool useWeight7) {
    if (useWeight7) return b.tier7 >= 0 ? b.tier7 : b.cls;
    return b.cls;
}
static float gmfBodyMassCached(const std::string& fullGmfPath,
                               std::map<std::string, float>& gmfMassCache) {
    auto it = gmfMassCache.find(fullGmfPath);
    if (it != gmfMassCache.end()) return it->second;
    float total = 0.f;
    try {
        const GmfModel m = loadGmfFile(fullGmfPath);
        for (const GmfBodyTm& b : m.allBodies) {
            // Ghidra-verified: stock Component::GetWeight (FUN_004a6df0) sums every GMF rigid body
            // sub-shape, including axles, wheel traction bodies, and SmartZones.
            if (b.mass > 0.f) total += b.mass;
        }
        if (total <= 0.f) {
            for (const GmfBody& b : m.bodies) {
                if (b.mass > 0.f) total += b.mass;
            }
        }
    } catch (...) {
        total = 0.f;
    }
    gmfMassCache[fullGmfPath] = total;
    return total;
}
static float computeBotMassKg(const fs::path& botPath, const ComponentCatalog& catalog, const std::string& assets,
                              std::map<std::string, float>& gmfMassCache) {
    try {
        const Bot b = loadBotFile(botPath.string());
        float total = 0.f;
        for (const BotComponent& comp : b.components) {
            if (comp.type == "Chassis") {
                total += (comp.armorWeight > 0.f && comp.surfaceArea > 0.f) ? (comp.armorWeight * comp.surfaceArea) : 30.f;
                continue;
            }
            const std::string relGmf = catalog.modelFor(comp.file);
            if (!relGmf.empty()) {
                total += gmfBodyMassCached((fs::path(assets) / "Components" / relGmf).string(), gmfMassCache);
            }
        }
        return total;
    } catch (...) {
        return 0.f;
    }
}

static std::string readBotName(const fs::path& p) {
    std::ifstream f(p);
    std::string line;
    std::getline(f, line);
    if (!std::getline(f, line)) return {};
    size_t c = line.find(':');
    std::string v = c == std::string::npos ? line : line.substr(c + 1);
    while (!v.empty() && (v.back() == '\r' || v.back() == ' ' || v.back() == '\t')) v.pop_back();
    size_t b = v.find_first_not_of(" \t");
    return b == std::string::npos ? std::string() : v.substr(b);
}

static std::vector<BotEntry> scanAiBots(const std::string& assets, const char* sub = "AI",
                                        const ComponentCatalog* catalog = nullptr,
                                        std::unordered_map<std::string, BotMetaCacheEntry>* metaCache = nullptr,
                                        bool* cacheDirty = nullptr) {
    std::vector<BotEntry> out;
    std::map<std::string, float> gmfMassCache;
    std::error_code ec;
    fs::path aiDir = fs::path(assets) / sub;
    if (!fs::exists(aiDir, ec)) return out;
    for (const auto& entry : fs::recursive_directory_iterator(aiDir, ec)) {
        try {
            if (!entry.is_regular_file(ec) || ec) continue;
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
            if (ext != ".bot") continue;
            const std::string fullPath = entry.path().string();
            std::string rel = fs::relative(entry.path(), aiDir, ec).generic_string();
            const std::uint64_t fsize = static_cast<std::uint64_t>(entry.file_size(ec));
            const auto ftime = entry.last_write_time(ec);
            const std::int64_t mtimeSec = ec ? 0 : static_cast<std::int64_t>(ftime.time_since_epoch().count() / 10000000);
            const std::string key = normalizeBotCacheKey(fullPath);

            std::string name;
            int stockCls = -1;
            float massKg = 0.f;
            int tier7 = -1;
            bool cacheHit = false;
            if (metaCache) {
                auto it = metaCache->find(key);
                if (it != metaCache->end() && it->second.fileSize == fsize && it->second.mtimeSec == mtimeSec &&
                    it->second.tier7 >= 0) {
                    name = it->second.name;
                    stockCls = it->second.stockClass;
                    massKg = it->second.massKg;
                    tier7 = it->second.tier7;
                    cacheHit = true;
                }
            }
            if (!cacheHit) {
                name = readBotName(entry.path());
                stockCls = readBotClass(entry.path());
                if (catalog) {
                    massKg = computeBotMassKg(entry.path(), *catalog, assets, gmfMassCache);
                    if (massKg > 0.f) tier7 = classifyMass7(massKg);
                }
                if (tier7 < 0) tier7 = (stockCls == 0) ? 2 : (stockCls == 1) ? 3 : (stockCls == 2) ? 4 : -1;
                if (metaCache) {
                    (*metaCache)[key] = {fsize, mtimeSec, name, stockCls, massKg, tier7};
                    if (cacheDirty) *cacheDirty = true;
                }
            }
            std::string label = name.empty() ? rel : (rel + "  (" + name + ")");
            BotEntry e{fullPath, label, name, stockCls, -1, -1, massKg, tier7};
            AiData::parseBotPath(e.path, e.team, e.bot);
            out.push_back(std::move(e));
        } catch (const std::exception&) {
            continue;
        } catch (...) {
            continue;
        }
    }
    std::sort(out.begin(), out.end(), [](const BotEntry& a, const BotEntry& b) {
        return std::tie(a.team, a.bot, a.label) < std::tie(b.team, b.bot, b.label);
    });
    return out;
}

static std::vector<BotEntry> scanArenas(const std::string& arenaPath, const std::string& assets) {
    std::vector<BotEntry> out;
    std::error_code ec;
    fs::path root = fs::path(assets) / "Arenas";
    if (!fs::exists(root, ec) && !arenaPath.empty() && arenaPath != "none")
        root = fs::path(arenaPath).parent_path().parent_path();
    if (!fs::exists(root, ec)) return out;
    static const char* const kSkipDirs[] = {"barrels", "cinderblocks", "cones", "crates", "decals", "event_results", "particles", "ramps"};
    for (const auto& entry : fs::recursive_directory_iterator(root, ec)) {
        try {
            if (!entry.is_regular_file(ec) || ec) continue;
            std::string fullPath = entry.path().string();
            setCrashFile(fullPath.c_str());
            std::string fn = entry.path().filename().string();
            std::string low = fn;
            std::transform(low.begin(), low.end(), low.begin(), [](unsigned char c) { return std::tolower(c); });
            if (low.size() < 4 || low.substr(low.size() - 4) != ".gmf") continue;
            if (low.size() >= 8 && low.substr(low.size() - 8) == "_txt.gmf") continue;
            std::string dir = entry.path().parent_path().filename().string();
            std::transform(dir.begin(), dir.end(), dir.begin(), [](unsigned char c) { return std::tolower(c); });
            bool skip = false;
            for (const char* s : kSkipDirs) if (dir == s) { skip = true; break; }
            if (skip) continue;
            // A combat arena needs a spawn point per opponent; single-spawn scenes are not arenas.
            GmfModel m = loadGmfFile(fullPath);
            int starts = 0;
            for (const GmfObject& o : m.objects)
                if (o.type == 21 && ieqName(o.attachType, "startpoint")) ++starts;
            if (starts < 2) continue;
            std::string rel = fs::relative(entry.path(), root, ec).generic_string();
            out.push_back({std::move(fullPath), std::move(rel)});
        } catch (const std::exception&) {
            continue;
        } catch (...) {
            continue;
        }
    }
    std::sort(out.begin(), out.end(), [](const BotEntry& a, const BotEntry& b) { return a.label < b.label; });
    return out;
}

static void drawTextOutlined(const char* text, int x, int y, int fontSize, Color color) {
    const Color outline{0, 0, 0, 220};
    DrawText(text, x - 1, y, fontSize, outline);
    DrawText(text, x + 1, y, fontSize, outline);
    DrawText(text, x, y - 1, fontSize, outline);
    DrawText(text, x, y + 1, fontSize, outline);
    DrawText(text, x, y, fontSize, color);
}

static void unloadGpuParts(std::vector<GpuPart>& gpu) {
    for (GpuPart& g : gpu) {
        if (!g.ownsTex) g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = Texture2D{};
        g.model.materials[0].maps[MATERIAL_MAP_OCCLUSION].texture = Texture2D{};
        UnloadModel(g.model);
    }
    gpu.clear();
}

static bool sampleUv(const GmfMesh& mesh, size_t f, int c, const GmfTexture* tex, float& outU, float& outV) {
    const std::vector<Vec3>* tverts = &mesh.tverts;
    const std::vector<std::array<int, 3>>* tfaces = &mesh.tfaces;
    if (tex && tex->channel > 1) {
        if (const GmfUvChannel* ch = mesh.findUvChannel(tex->channel)) {
            if (f < ch->tfaces.size() && !ch->tverts.empty()) {
                tverts = &ch->tverts;
                tfaces = &ch->tfaces;
            }
        }
    }
    if (f >= tfaces->size() || tverts->empty()) return false;
    const int idx = (*tfaces)[f][c];
    if (idx < 0 || idx >= static_cast<int>(tverts->size())) return false;
    float u = (*tverts)[idx].x;
    float v = (*tverts)[idx].y;
    if (tex) {
        const float ut = (std::abs(tex->ut) > 1e-6f) ? tex->ut : 1.0f;
        const float vt = (std::abs(tex->vt) > 1e-6f) ? tex->vt : 1.0f;
        u = (u - 0.5f) * ut + 0.5f + tex->uo;
        v = (v - 0.5f) * vt + 0.5f + tex->vo;
        if (std::abs(tex->angle) > 1e-6f) {
            const float ca = std::cos(tex->angle), sa = std::sin(tex->angle);
            const float du = u - 0.5f, dv = v - 0.5f;
            u = 0.5f + du * ca - dv * sa;
            v = 0.5f + du * sa + dv * ca;
        }
    }
    outU = u;
    outV = 1.0f - v;
    return true;
}

static Vec3 transformPt(const Mat4& m, const Vec3& v) {
    return {
        v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0],
        v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1],
        v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2],
    };
}

static bool raycastFloorDown(const GmfModel& model, float x, float startY, float z, float& outY) {
    bool hit = false;
    float bestY = -1e9f;
    for (const GmfObject& o : model.objects) {
        if ((o.type != 2 && o.type != 24) || o.mesh.faces.empty()) continue;
        std::string lname = o.name;
        std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return std::tolower(c); });
        if (lname.find("collision") != std::string::npos || lname.find("zone") != std::string::npos ||
            lname.find("_sim") != std::string::npos) continue;
        for (const auto& f : o.mesh.faces) {
            Vec3 a = transformPt(o.tm, o.mesh.verts[f[0]]);
            Vec3 b = transformPt(o.tm, o.mesh.verts[f[1]]);
            Vec3 c = transformPt(o.tm, o.mesh.verts[f[2]]);
            float ex1 = b.x - a.x, ez1 = b.z - a.z;
            float ex2 = c.x - a.x, ez2 = c.z - a.z;
            float det = ex1 * ez2 - ex2 * ez1;
            if (std::abs(det) < 1e-6f) continue;
            float px = x - a.x, pz = z - a.z;
            float u = (px * ez2 - ex2 * pz) / det;
            float v = (ex1 * pz - px * ez1) / det;
            if (u >= -1e-4f && v >= -1e-4f && u + v <= 1.0001f) {
                float y = a.y + u * (b.y - a.y) + v * (c.y - a.y);
                if (y <= startY && (!hit || y > bestY)) {
                    bestY = y;
                    hit = true;
                }
            }
        }
    }
    if (hit) outY = bestY;
    return hit;
}

struct CamTri { Vec3 a, b, c; bool twoSided = false; };
struct CamMesh { Vec3 lo, hi; size_t first = 0, count = 0; std::string name; };

static void appendArenaColMesh(const GmfObject& o, const Mat4& w, const std::vector<Mat4>* arenaSpawns,
                               std::vector<float>& colVerts, std::vector<std::uint32_t>& colIdx,
                               std::vector<float>* staticOnlyVerts = nullptr, std::vector<std::uint32_t>* staticOnlyIdx = nullptr,
                               bool emitToStaticOnly = true) {
    if (o.mesh.verts.empty() || o.mesh.faces.empty()) return;
    const std::uint32_t base = static_cast<std::uint32_t>(colVerts.size() / 3);
    std::vector<Vec3> pv;
    pv.reserve(o.mesh.verts.size());
    Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    for (const Vec3& v : o.mesh.verts) {
        Vec3 p = transformPt(w, v);
        p.z = -p.z;
        pv.push_back(p);
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
        colVerts.insert(colVerts.end(), {p.x, p.y, p.z});
    }
    const Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
    std::vector<std::array<std::uint32_t, 3>> proxyTris;
    proxyTris.reserve(o.mesh.faces.size());
    for (size_t fi = 0; fi < o.mesh.faces.size(); ++fi) {
        const auto& f = o.mesh.faces[fi];
        std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
        std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
        std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
        if (i0 >= pv.size() || i1 >= pv.size() || i2 >= pv.size()) continue;
        const Vec3 &a = pv[i0], &b = pv[i1], &c = pv[i2];
        const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
        const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
        const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;  // degenerate
        if (fi < o.mesh.normals.size()) {
            const Vec3& fn0 = o.mesh.normals[fi][0];
            const Vec3 fn{
                fn0.x * w.m[0][0] + fn0.y * w.m[1][0] + fn0.z * w.m[2][0],
                fn0.x * w.m[0][1] + fn0.y * w.m[1][1] + fn0.z * w.m[2][1],
                -(fn0.x * w.m[0][2] + fn0.y * w.m[1][2] + fn0.z * w.m[2][2]),
            };
            if (fn.x * fn.x + fn.y * fn.y + fn.z * fn.z > 1e-12f && (cx * fn.x + cy * fn.y + cz * fn.z) < 0.f)
                std::swap(i1, i2);
        }
        proxyTris.push_back({i0, i1, i2});
    }
    double vol6 = 0.0;
    for (const auto& t : proxyTris) {
        const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
        const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
        const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
        const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
        vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    }
    // Outward-wound enclosing room shells have vol > 0 and contain every bot spawn; flip inward.
    bool flipInward = arenaSpawns && !arenaSpawns->empty() && vol6 > 0.0;
    if (flipInward) {
        for (const Mat4& sp : *arenaSpawns) {
            const float sx = sp.m[3][0], sy = sp.m[3][1], sz = -sp.m[3][2];
            if (sx < lo.x || sx > hi.x || sy < lo.y || sy > hi.y || sz < lo.z || sz > hi.z) {
                flipInward = false;
                break;
            }
        }
    }
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> edgeCnt;
    for (const auto& t : proxyTris) {
        for (int e = 0; e < 3; ++e) {
            std::uint32_t u = t[e], v = t[(e + 1) % 3];
            if (u > v) std::swap(u, v);
            ++edgeCnt[{u, v}];
        }
    }
    int openEdges = 0;
    for (const auto& kv : edgeCnt) if (kv.second == 1) ++openEdges;
    // Only genuinely thin 0-thickness open sheets (fences/barriers) need two-sided vertical walls;
    // closed/volumetric meshes keep single-sided winding so wall-floor seams never snag thin forks/wedges.
    const bool thinOpenSheet = (openEdges > 0) && !flipInward && (std::fabs(vol6) < 1e-2);
    if (std::getenv("RA2_DBGARENA"))
        std::fprintf(stderr, "  colproxy '%s' vol %.1f openE=%d%s%s%s\n", o.name.c_str(), vol6 / 6.0, openEdges,
                     flipInward ? " [flipped inward]" : "", thinOpenSheet ? " [double-sided walls]" : "",
                     emitToStaticOnly ? "" : " [dynamic]");
    const std::uint32_t sBase = (emitToStaticOnly && staticOnlyVerts && staticOnlyIdx)
                                ? static_cast<std::uint32_t>(staticOnlyVerts->size() / 3) : 0u;
    if (emitToStaticOnly && staticOnlyVerts && staticOnlyIdx) {
        for (const Vec3& p : pv) staticOnlyVerts->insert(staticOnlyVerts->end(), {p.x, p.y, p.z});
    }
    for (auto& t : proxyTris) {
        if (flipInward) std::swap(t[1], t[2]);
        colIdx.insert(colIdx.end(), {base + t[0], base + t[1], base + t[2]});
        if (emitToStaticOnly && staticOnlyIdx)
            staticOnlyIdx->insert(staticOnlyIdx->end(), {sBase + t[0], sBase + t[1], sBase + t[2]});
        if (thinOpenSheet) {
            const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
            const float cx = (pb.y - pa.y) * (pc.z - pa.z) - (pb.z - pa.z) * (pc.y - pa.y);
            const float cy = (pb.z - pa.z) * (pc.x - pa.x) - (pb.x - pa.x) * (pc.z - pa.z);
            const float cz = (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
            const float lenSq = cx * cx + cy * cy + cz * cz;
            if (lenSq > 1e-12f && (cy * cy) <= 0.25f * lenSq) {
                colIdx.insert(colIdx.end(), {base + t[0], base + t[2], base + t[1]});
                if (emitToStaticOnly && staticOnlyIdx)
                    staticOnlyIdx->insert(staticOnlyIdx->end(), {sBase + t[0], sBase + t[2], sBase + t[1]});
            }
        }
    }
}

static void uploadGmfModel(const GmfModel& model, const std::string& modelDir, const std::string& assets,
                           Shader shader, const Mat4& worldTm, std::vector<GpuPart>& gpu,
                           float* minY = nullptr, const PlacedPart* part = nullptr,
                           std::vector<float>* colVerts = nullptr, std::vector<std::uint32_t>* colIdx = nullptr,
                           std::vector<SimHull>* hulls = nullptr, bool hullFromVisual = false,
                           std::vector<CamTri>* camTris = nullptr, std::vector<CamMesh>* camMeshes = nullptr,
                           const std::string& extraMovingBody = {},
                           const std::vector<Mat4>* arenaSpawns = nullptr,
                           const std::string& attachingMesh = {},
                           const std::string& contactMesh = {},
                           std::vector<float>* staticOnlyColVerts = nullptr,
                           std::vector<std::uint32_t>* staticOnlyColIdx = nullptr,
                           const std::set<std::string>* dynBodyNamesLower = nullptr) {
    const std::string axleBody = (part && !model.hinges.empty()) ? model.hinges[0].b2
                               : (part && !extraMovingBody.empty()) ? extraMovingBody
                               : (part ? attachingMesh : std::string());
    // Some components (wedges, extenders) ship no collision proxy; their visible meshes stand in for one.
    bool hasProxy = false;
    for (const GmfObject& o : model.objects) {
        std::string ln = o.name;
        std::transform(ln.begin(), ln.end(), ln.begin(), [](unsigned char c) { return std::tolower(c); });
        if (!o.mesh.faces.empty() && debugKind(model, o, ln, !part, contactMesh) == 3) hasProxy = true;
    }
    for (const GmfObject& o : model.objects) {
        if ((o.type != 2 && o.type != 24) || o.mesh.faces.empty()) continue;
        std::string lname = o.name;
        std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return std::tolower(c); });
        const int kind = debugKind(model, o, lname, !part, contactMesh);
        if (std::getenv("RA2_DBGOBJ") && part) {
            const Mat4 dw = part->objectWorld(o);
            Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
            for (const Vec3& v : o.mesh.verts) {
                const Vec3 p = transformPt(dw, v);
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
            }
            std::fprintf(stderr, "  obj comp %d '%s' kind %d faces %zu bounds (%.2f %.2f %.2f)-(%.2f %.2f %.2f)\n", part->componentIndex,
                         o.name.c_str(), kind, o.mesh.faces.size(), lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
        }
        // A wheel's wheel_traction proxy is an oversized grip zone (the mini wheel's is 0.15 taller than its tyre), so wheels collide as their visible tyre.
        const bool useTraction = kind == 2 && !hullFromVisual;
        if ((kind == 3 || useTraction || (kind == 0 && hullFromVisual && !hasProxy)) && part && hulls) {
            // Component collision proxy -> one convex hull in bot space (RA2 coords), weighted by its rigid body's mass.
            SimHull h;
            h.comp = part->componentIndex;
            h.compIndex = h.comp;
            const Mat4 w = part->objectWorld(o);
            for (const Vec3& v : o.mesh.verts) {
                const Vec3 p = transformPt(w, v);
                h.xyz.insert(h.xyz.end(), {p.x, p.y, p.z});
            }
            bool matchedBody = false;
            std::string hullBodyName;
            for (const GmfBody& b : model.bodies)
                if (b.geoproxy == o.name) {
                    matchedBody = true;
                    hullBodyName = b.name;
                    h.mass = b.mass;
                    if (b.friction > 0.f) h.friction = b.friction;
                    h.onAxle = !axleBody.empty() && ieqName(b.name, axleBody);
                    std::fprintf(stderr, "  hull comp %d obj '%s' body '%s' mass %.2f fric %.2f%s\n", h.comp, o.name.c_str(),
                                 b.name.c_str(), b.mass, b.friction, h.onAxle ? " [axle]" : "");
                }
            if (!matchedBody) {
                auto applyBody = [&](const GmfBodyTm& b) {
                    matchedBody = true;
                    hullBodyName = b.name;
                    h.mass = b.mass;
                    if (b.friction > 0.f) h.friction = b.friction;
                    h.onAxle = !axleBody.empty() && ieqName(b.name, axleBody);
                    std::fprintf(stderr, "  hull comp %d obj '%s' body '%s' mass %.2f fric %.2f%s\n", h.comp, o.name.c_str(),
                                 b.name.c_str(), b.mass, b.friction, h.onAxle ? " [axle]" : "");
                };
                for (const GmfBodyTm& b : model.allBodies)
                    if (!b.noCollision && b.mass > 0.f && b.name == o.name) { applyBody(b); break; }
                if (!matchedBody) {
                    for (const GmfBodyTm& b : model.allBodies) {
                        if (b.noCollision || b.mass <= 0.f) continue;
                        std::string bn = b.name;
                        std::transform(bn.begin(), bn.end(), bn.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        if (bn == lname) { applyBody(b); break; }
                    }
                }
            }
            if (!attachingMesh.empty() && (lname == attachingMesh || ieqName(hullBodyName, attachingMesh)))
                h.onAxle = true;
            if (!model.carWheels.empty() && !hullBodyName.empty()) {
                for (size_t k = 0; k < model.carWheels.size(); ++k) {
                    if (ieqName(hullBodyName, model.carWheels[k].b2)) {
                        h.steerHub = static_cast<int>(k);
                        h.onAxle = true;
                        break;
                    }
                }
            }
            // Wheel grip proxies carry no rigid body in the stock files, so no mass either: placeholder until recovered.
            if (kind == 2 && h.mass <= 0.f) h.mass = 5.f;
            if (kind == 0 && h.mass <= 0.f) h.mass = 4.f;
            hulls->push_back(std::move(h));
        }

        std::vector<Mat4> worlds;
        if (kind == 3 && !part) {
            // A rigid body places its collision proxy with the body's own transform.
            for (const GmfBody& b : model.bodies)
                if (ieqName(b.geoproxy, o.name)) worlds.push_back(b.tm * worldTm);
            if (worlds.empty()) {
                for (const GmfBodyTm& b : model.allBodies)
                    if (!b.noCollision && b.geoproxy.empty() && ieqName(b.name, o.name))
                        worlds.push_back(b.tm * worldTm);
            }
        }
        if (worlds.empty()) worlds.push_back(part ? part->objectWorld(o) : o.tm * worldTm);
        const Mat4 objWorld0 = worlds[0];
        if (!part && colVerts && colIdx && kind != 1 && kind != 2) {
            struct ColInstance {
                Mat4 tm;
                bool isDyn = false;
            };
            std::vector<ColInstance> colInstances;
            auto isNameDyn = [&](const std::string& nm) {
                if (!dynBodyNamesLower || dynBodyNamesLower->empty()) return false;
                std::string ln = nm;
                std::transform(ln.begin(), ln.end(), ln.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                return dynBodyNamesLower->count(ln) > 0;
            };
            if (kind == 3) {
                for (const GmfBody& b : model.bodies) {
                    if (ieqName(b.geoproxy, o.name)) colInstances.push_back({b.tm * worldTm, isNameDyn(b.name) || isNameDyn(o.name)});
                }
                if (colInstances.empty()) {
                    for (const GmfBodyTm& b : model.allBodies) {
                        if (!b.noCollision && b.geoproxy.empty() && ieqName(b.name, o.name))
                            colInstances.push_back({b.tm * worldTm, isNameDyn(b.name) || isNameDyn(o.name)});
                    }
                }
                if (colInstances.empty()) colInstances.push_back({objWorld0, isNameDyn(o.name)});
            } else if (kind == 0) {
                // Self-colliding visual mesh (custom / DSL / Starcore arenas where body.geoproxy is empty or <none>).
                for (const GmfBodyTm& b : model.allBodies) {
                    if (!b.noCollision && b.geoproxy.empty() && ieqName(b.name, o.name))
                        colInstances.push_back({b.tm * worldTm, isNameDyn(b.name) || isNameDyn(o.name)});
                }
            }
            if (!colInstances.empty()) {
                if (std::getenv("RA2_DBGARENA")) {
                    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
                    for (const Vec3& v : o.mesh.verts) {
                        const Vec3 p = transformPt(colInstances[0].tm, v);
                        lo[0] = std::min(lo[0], p.x); lo[1] = std::min(lo[1], p.y); lo[2] = std::min(lo[2], p.z);
                        hi[0] = std::max(hi[0], p.x); hi[1] = std::max(hi[1], p.y); hi[2] = std::max(hi[2], p.z);
                    }
                    std::fprintf(stderr, "  col '%s' (kind %d) instances %zu bounds (%.1f %.1f %.1f)-(%.1f %.1f %.1f)\n",
                                 o.name.c_str(), kind, colInstances.size(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
                }
                for (const ColInstance& ci : colInstances) {
                    appendArenaColMesh(o, ci.tm, arenaSpawns, *colVerts, *colIdx,
                                       staticOnlyColVerts, staticOnlyColIdx, !ci.isDyn);
                }
            }
        }
        if (minY && kind == 0) {
            for (const Vec3& v : o.mesh.verts) {
                Vec3 wv = transformPt(objWorld0, v);
                if (wv.y < *minY) *minY = wv.y;
            }
        }
        if (shader.id != 0) for (const Mat4& objWorld : worlds) {
        const GmfMaterial* rootMat = model.findMaterial(o.mesh.material);
        const size_t subCount = (rootMat && !rootMat->sub.empty()) ? rootMat->sub.size() : 1;
        std::vector<std::vector<size_t>> buckets(subCount);
        for (size_t f = 0; f < o.mesh.faces.size(); ++f) {
            size_t s = (rootMat && !rootMat->sub.empty()) ? rootMat->subIndex(o.mesh.faces[f][3]) : 0;
            buckets[s].push_back(f);
        }
        const bool hasVCol = (kind == 0 && !o.mesh.cverts.empty() && o.mesh.cfaces.size() == o.mesh.faces.size());
        for (size_t s = 0; s < subCount; ++s) {
            if (buckets[s].empty()) continue;
            const GmfMaterial* mat = (rootMat && !rootMat->sub.empty()) ? &rootMat->sub[s] : rootMat;
            const GmfTexture* diffTex = (mat && kind == 0) ? mat->findDiffuse() : nullptr;
            const GmfTexture* lmTex = (mat && kind == 0) ? mat->findLightmap() : nullptr;
            Mesh m = newMesh(static_cast<int>(buckets[s].size()));
            if (lmTex) m.texcoords2 = static_cast<float*>(MemAlloc(m.vertexCount * 2 * sizeof(float)));
            if (hasVCol) m.colors = static_cast<unsigned char*>(MemAlloc(m.vertexCount * 4));
            Vec3 drawLo{1e9f, 1e9f, 1e9f}, drawHi{-1e9f, -1e9f, -1e9f};
            for (size_t bi = 0; bi < buckets[s].size(); ++bi) {
                size_t f = buckets[s][bi];
                for (int c = 0; c < 3; ++c) {
                    size_t k = bi * 3 + c;
                    const Vec3& v = o.mesh.verts[o.mesh.faces[f][c]];
                    const Vec3 dv = transformPt(objWorld, v);
                    drawLo.x = std::min(drawLo.x, dv.x);  drawHi.x = std::max(drawHi.x, dv.x);
                    drawLo.y = std::min(drawLo.y, dv.y);  drawHi.y = std::max(drawHi.y, dv.y);
                    drawLo.z = std::min(drawLo.z, -dv.z); drawHi.z = std::max(drawHi.z, -dv.z);
                    m.vertices[k * 3] = v.x; m.vertices[k * 3 + 1] = v.y; m.vertices[k * 3 + 2] = v.z;
                    Vec3 n = f < o.mesh.normals.size() ? o.mesh.normals[f][1 + c] : Vec3{0, 1, 0};
                    m.normals[k * 3] = n.x; m.normals[k * 3 + 1] = n.y; m.normals[k * 3 + 2] = n.z;
                    float u = 0.0f, vcoord = 0.0f;
                    if (sampleUv(o.mesh, f, c, diffTex, u, vcoord)) {
                        m.texcoords[k * 2] = u; m.texcoords[k * 2 + 1] = vcoord;
                    }
                    if (m.texcoords2) {
                        float u2 = 0.0f, v2 = 0.0f;
                        if (sampleUv(o.mesh, f, c, lmTex, u2, v2)) {
                            m.texcoords2[k * 2] = u2; m.texcoords2[k * 2 + 1] = v2;
                        }
                    }
                    if (m.colors) {
                        const int ci = o.mesh.cfaces[f][c];
                        if (ci >= 0 && ci < static_cast<int>(o.mesh.cverts.size())) {
                            const Vec3& cv = o.mesh.cverts[ci];
                            m.colors[k * 4 + 0] = static_cast<unsigned char>(std::clamp(cv.x, 0.0f, 1.0f) * 255.0f);
                            m.colors[k * 4 + 1] = static_cast<unsigned char>(std::clamp(cv.y, 0.0f, 1.0f) * 255.0f);
                            m.colors[k * 4 + 2] = static_cast<unsigned char>(std::clamp(cv.z, 0.0f, 1.0f) * 255.0f);
                            m.colors[k * 4 + 3] = 255;
                        } else {
                            m.colors[k * 4 + 0] = 255; m.colors[k * 4 + 1] = 255;
                            m.colors[k * 4 + 2] = 255; m.colors[k * 4 + 3] = 255;
                        }
                    }
                }
            }
            UploadMesh(&m, false);
            GpuPart g;
            g.model = LoadModelFromMesh(m);
            g.model.materials[0].shader = shader;
            g.model.transform = toRaylib(objWorld);
            if (drawLo.x <= drawHi.x)
                g.drawCenter = {(drawLo.x + drawHi.x) * 0.5f, (drawLo.y + drawHi.y) * 0.5f, (drawLo.z + drawHi.z) * 0.5f};
            Color tint = WHITE;
            bool diffAnyAlpha = false;
            if (mat) {
                if (diffTex && !std::getenv("RA2_NOTEX")) {
                    std::string tp = findTexture(diffTex->bitmap, modelDir, assets);
                    if (!tp.empty()) {
                        CachedTex ct = loadTex(tp);
                        if (ct.tex.id) {
                            g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = ct.tex;
                            if (ct.hasAlpha) g.translucent = true;
                            diffAnyAlpha = ct.hasAnyAlpha;
                        }
                        else std::fprintf(stderr, "texture failed: %s\n", tp.c_str());
                    }
                }
                if (lmTex && m.texcoords2 && !std::getenv("RA2_NOTEX")) {
                    std::string tp = findTexture(lmTex->bitmap, modelDir, assets);
                    if (!tp.empty()) {
                        CachedTex lct = loadTex(tp);
                        if (lct.tex.id) {
                            g.model.materials[0].maps[MATERIAL_MAP_OCCLUSION].texture = lct.tex;
                            g.useLightmap = true;
                        }
                    }
                }
                if (g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id == rlGetTextureIdDefault())
                    tint = Color{mat->diffuse[0], mat->diffuse[1], mat->diffuse[2], 255};
                if (mat->transp > 0.01f) {
                    tint.a = static_cast<unsigned char>(std::clamp(1.0f - mat->transp, 0.0f, 1.0f) * 255.0f);
                    g.translucent = true;
                }
                g.useEnvMap = (diffTex != nullptr && diffTex->isEnv());
            }
            g.useVertexColor = (m.colors != nullptr);
            g.twoSided = (o.mesh.backface == 0) || (mat && (mat->prop & 1) != 0) ||
                         g.translucent || diffAnyAlpha || (mat && mat->hasOpacityMap());
            g.alphaCutout = !g.translucent && (diffAnyAlpha || (mat && mat->hasOpacityMap()));
            g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = tint;
            if (kind != 0) {  // flat translucent overlay instead of the model's own material
                static const Color kKindColor[] = {WHITE, Color{255, 150, 0, 90}, Color{60, 220, 90, 90}, Color{80, 140, 255, 70}};
                g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = Texture2D{rlGetTextureIdDefault(), 1, 1, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
                g.model.materials[0].maps[MATERIAL_MAP_OCCLUSION].texture = Texture2D{};
                g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = kKindColor[kind];
                g.translucent = true;
                g.useEnvMap = false;
                g.useLightmap = false;
                g.useVertexColor = false;
                g.twoSided = true;
                g.kind = kind;
            }
            if (part) {
                g.comp = part->componentIndex;
                g.onAxle = (!axleBody.empty() && underBody(model, o, axleBody)) ||
                           (!attachingMesh.empty() && (lname == attachingMesh || underBody(model, o, attachingMesh)));
                for (size_t k = 0; k < model.carWheels.size(); ++k) {
                    if (underBody(model, o, model.carWheels[k].b2)) {
                        g.steerHub = static_cast<int>(k);
                        g.onAxle = true;
                        break;
                    }
                }
            }
            g.name = o.name;
            if (kind == 0 && !part && camTris && camMeshes) {
                const bool camOpaque = !g.translucent && !diffAnyAlpha && !(mat && mat->hasOpacityMap());
                if (camOpaque) {
                    const size_t first = camTris->size();
                    Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
                    std::vector<Vec3> pv(o.mesh.verts.size());
                    for (size_t vi = 0; vi < o.mesh.verts.size(); ++vi) {
                        Vec3 p = transformPt(objWorld, o.mesh.verts[vi]);
                        p.z = -p.z;
                        pv[vi] = p;
                    }
                    for (size_t bi = 0; bi < buckets[s].size(); ++bi) {
                        const auto& f = o.mesh.faces[buckets[s][bi]];
                        const Vec3 &a = pv[f[0]], &b = pv[f[1]], &c = pv[f[2]];
                        const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
                        const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
                        const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                        if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;
                        camTris->push_back({a, b, c, g.twoSided});
                        for (const Vec3& p : {a, b, c}) {
                            lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y); lo.z = std::min(lo.z, p.z);
                            hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.y); hi.z = std::max(hi.z, p.z);
                        }
                    }
                    if (camTris->size() > first) camMeshes->push_back({lo, hi, first, camTris->size() - first, o.name});
                }
            }
            gpu.push_back(g);
        }
        }
    }
}

struct ArenaScene {
    struct ArenaZoneDef {
        std::string name;
        int callbackId = -1;
        std::vector<float> xyz;
        int gpuIdx = -1;
    };
    struct StaticCamDef {
        std::string name;
        Vec3 pos;          // draw space (x, y, -z_ra2)
        float pitch = 0.f; // RA2 pitch (rad, + = look down)
        float yaw = 0.f;   // RA2 yaw (rad)
        float fovDeg = 45.f;
    };
    struct WatchCamDef {
        std::string name;
        Vec3 pos;          // draw space (x, y, -z_ra2)
        float dNear = 2.f, dFar = 30.f;
        float fovNearDeg = 60.f, fovFarDeg = 30.f;
    };
    struct ArenaDynBodyDef {
        std::string name;
        std::string dispproxy;
        Mat4 gmfTm{};
        ra2::sim::V3 origin0{};
        float mass = 400.f;
        float friction = 0.4f;
        float restitution = 0.3f;
        bool noCollision = false;
        bool inactive = false;
        bool allowSleeping = false;
        bool hasPivot = false;
        ra2::sim::V3 worldPivot{};
        float dashpotStiffness = 0.f;
        float dashpotDampingRatio = 0.45f;
        std::vector<ra2::sim::PhysicsWorld::HullPart> hulls;
    };
    struct ArenaStaticSubBodyDef {
        std::string name;
        std::vector<float> verts;
        std::vector<std::uint32_t> idx;
    };
    std::string sourcePath;
    std::vector<GpuPart> gpu;
    std::vector<Mat4> startPoints;
    std::vector<float> startFloorY;
    std::vector<bool> startHasFloor;
    std::vector<Mat4> stockStartPoints;
    std::vector<float> stockStartFloorY;
    std::vector<bool> stockStartHasFloor;
    std::vector<float> colVerts;           // collision proxies as a triangle soup, in draw space
    std::vector<std::uint32_t> colIdx;
    size_t finiteColVertCount = 0;         // prefix of colVerts excluding synthetic +-200m infinite plane quads
    std::vector<float> staticOnlyColVerts; // static arena subset excluding dynamic arena platforms (e.g. FlexTop)
    std::vector<std::uint32_t> staticOnlyColIdx;
    std::vector<ArenaDynBodyDef> dynBodies;
    std::vector<ArenaStaticSubBodyDef> staticSubBodies;
    std::vector<GmfHinge> hinges;
    std::vector<GmfDisabledPair> disabledPairs;
    std::vector<CamTri> camTris;           // opaque visual arena triangles for spring-arm camera raycasting
    std::vector<CamMesh> camMeshes;
    std::vector<ArenaZoneDef> zones;
    std::vector<StaticCamDef> staticCams;
    std::vector<WatchCamDef> watchCams;
    float deathY = -10.f;
    float floorY = 0.f;
    bool hasFloorY = false;
    bool hasExplicitDeathY = false;
    bool hasExplicitCamBlockers = false;
    bool isEnclosedArena = false;
    std::vector<int> opaqueOrder;
};

static float raycastCamMeshes(const ArenaScene& arena, Vector3 origin, Vector3 dir, float maxDist,
                              bool ignoreFlatSteps = false) {
    float best = maxDist;
    for (const CamMesh& cm : arena.camMeshes) {
        float tmin = 0.f, tmax = best;
        auto slab = [&](float o, float d, float lo, float hi) {
            if (std::abs(d) < 1e-8f) return o >= lo && o <= hi;
            float inv = 1.f / d;
            float t0 = (lo - o) * inv, t1 = (hi - o) * inv;
            if (t0 > t1) std::swap(t0, t1);
            tmin = std::max(tmin, t0);
            tmax = std::min(tmax, t1);
            return tmin <= tmax;
        };
        if (!slab(origin.x, dir.x, cm.lo.x, cm.hi.x)) continue;
        if (!slab(origin.y, dir.y, cm.lo.y, cm.hi.y)) continue;
        if (!slab(origin.z, dir.z, cm.lo.z, cm.hi.z)) continue;
        for (size_t i = cm.first; i < cm.first + cm.count; ++i) {
            const CamTri& tri = arena.camTris[i];
            const float e1x = tri.b.x - tri.a.x, e1y = tri.b.y - tri.a.y, e1z = tri.b.z - tri.a.z;
            const float e2x = tri.c.x - tri.a.x, e2y = tri.c.y - tri.a.y, e2z = tri.c.z - tri.a.z;
            const float hx = dir.y * e2z - dir.z * e2y;
            const float hy = dir.z * e2x - dir.x * e2z;
            const float hz = dir.x * e2y - dir.y * e2x;
            const float det = e1x * hx + e1y * hy + e1z * hz;
            if (!tri.twoSided || ignoreFlatSteps) {
                if (det < 1e-7f) continue;  // ignore back faces (matches RL_CULL_FACE_BACK)
            } else {
                if (std::abs(det) < 1e-7f) continue;
            }
            if (ignoreFlatSteps) {
                const float nx = e1y * e2z - e1z * e2y;
                const float ny = e1z * e2x - e1x * e2z;
                const float nz = e1x * e2y - e1y * e2x;
                const float nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nLen > 1e-6f && std::abs(ny) / nLen > 0.65f) continue;
            }
            const float invDet = 1.f / det;
            const float sx = origin.x - tri.a.x, sy = origin.y - tri.a.y, sz = origin.z - tri.a.z;
            const float u = (sx * hx + sy * hy + sz * hz) * invDet;
            if (u < 0.f || u > 1.f) continue;
            const float qx = sy * e1z - sz * e1y;
            const float qy = sz * e1x - sx * e1z;
            const float qz = sx * e1y - sy * e1x;
            const float v = (dir.x * qx + dir.y * qy + dir.z * qz) * invDet;
            if (v < 0.f || u + v > 1.f) continue;
            const float t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            if (t > 0.05f && t < best) best = t;
        }
    }
    return best;
}

static bool evalPyExpr(const std::string& expr, const std::map<std::string, float>& vars, float& outVal) {
    struct Parser {
        const std::string& s;
        const std::map<std::string, float>& vars;
        size_t pos = 0;
        bool ok = true;
        void skipWs() { while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos]))) ++pos; }
        float parseExpr() {
            float v = parseTerm();
            while (ok) {
                skipWs();
                if (pos < s.size() && (s[pos] == '+' || s[pos] == '-')) {
                    char op = s[pos++];
                    float r = parseTerm();
                    v = (op == '+') ? (v + r) : (v - r);
                } else break;
            }
            return v;
        }
        float parseTerm() {
            float v = parseFactor();
            while (ok) {
                skipWs();
                if (pos < s.size() && (s[pos] == '*' || s[pos] == '/')) {
                    char op = s[pos++];
                    float r = parseFactor();
                    if (op == '*') v *= r;
                    else if (std::abs(r) > 1e-12f) v /= r;
                    else { ok = false; return 0.f; }
                } else break;
            }
            return v;
        }
        float parseFactor() {
            skipWs();
            if (pos >= s.size()) { ok = false; return 0.f; }
            if (s[pos] == '+') { ++pos; return parseFactor(); }
            if (s[pos] == '-') { ++pos; return -parseFactor(); }
            if (s[pos] == '(') {
                ++pos;
                float v = parseExpr();
                skipWs();
                if (pos < s.size() && s[pos] == ')') ++pos; else ok = false;
                return v;
            }
            if (std::isdigit(static_cast<unsigned char>(s[pos])) || s[pos] == '.') {
                char* end = nullptr;
                float v = std::strtof(s.c_str() + pos, &end);
                if (end == s.c_str() + pos) { ok = false; return 0.f; }
                pos = static_cast<size_t>(end - s.c_str());
                return v;
            }
            if (std::isalpha(static_cast<unsigned char>(s[pos])) || s[pos] == '_') {
                size_t start = pos;
                while (pos < s.size() && (std::isalnum(static_cast<unsigned char>(s[pos])) || s[pos] == '_' || s[pos] == '.')) ++pos;
                std::string id = s.substr(start, pos - start);
                for (char& ch : id) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                if (id == "math.pi" || id == "pi") return 3.14159265f;
                auto it = vars.find(id);
                if (it != vars.end()) return it->second;
                ok = false;
                return 0.f;
            }
            ok = false;
            return 0.f;
        }
    };
    Parser p{expr, vars};
    float v = p.parseExpr();
    p.skipWs();
    if (!p.ok || p.pos != expr.size()) return false;
    outVal = v;
    return true;
}

static bool loadArenaScene(const std::string& arenaPath, const std::string& assets, Shader shader, ArenaScene& out) {
    setCrashStage("loadArenaScene");
    setCrashFile(arenaPath.c_str());
    setCrashArena(arenaPath.c_str());
    unloadGpuParts(out.gpu);
    out.startPoints.clear();
    out.startFloorY.clear();
    out.startHasFloor.clear();
    out.stockStartPoints.clear();
    out.stockStartFloorY.clear();
    out.stockStartHasFloor.clear();
    out.colVerts.clear();
    out.colIdx.clear();
    out.finiteColVertCount = 0;
    out.staticOnlyColVerts.clear();
    out.staticOnlyColIdx.clear();
    out.dynBodies.clear();
    out.staticSubBodies.clear();
    out.hinges.clear();
    out.disabledPairs.clear();
    out.camTris.clear();
    out.camMeshes.clear();
    out.zones.clear();
    out.staticCams.clear();
    out.watchCams.clear();
    out.hasExplicitCamBlockers = false;
    out.isEnclosedArena = false;
    out.opaqueOrder.clear();
    out.hasExplicitDeathY = false;
    out.sourcePath = arenaPath;
    if (arenaPath.empty() || arenaPath == "none") return true;
    GmfModel model;
    try {
        model = loadGmfFile(arenaPath);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "failed to load arena %s: %s\n", arenaPath.c_str(), e.what());
        return false;
    }
    out.hinges = model.hinges;
    out.disabledPairs = model.disabledPairs;
    for (const GmfObject& o : model.objects) {
        if (o.type == 21 && ieqName(o.attachType, "startpoint")) {
            out.startPoints.push_back(o.tm);
            out.stockStartPoints.push_back(o.tm);
            float fy = o.tm.m[3][1];
            bool hasFloor = raycastFloorDown(model, o.tm.m[3][0], o.tm.m[3][1] + 0.5f, o.tm.m[3][2], fy);
            out.startFloorY.push_back(fy);
            out.startHasFloor.push_back(hasFloor);
            out.stockStartFloorY.push_back(fy);
            out.stockStartHasFloor.push_back(hasFloor);
        }
    }
    auto lowArenaStr = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    std::set<std::string> dynBodyNamesLower;
    for (const GmfBodyTm& b : model.allBodies) {
        if (b.isInfinitePlane) continue;
        bool hasDynConstraint = false;
        for (const GmfPointConstraint& pc : model.pointConstraints) {
            if (ieqName(pc.b1, b.name) || ieqName(pc.b2, b.name)) { hasDynConstraint = true; break; }
        }
        if (!hasDynConstraint) {
            for (const GmfDashpot& dp : model.dashpots) {
                if (ieqName(dp.b1, b.name) || ieqName(dp.b2, b.name)) { hasDynConstraint = true; break; }
            }
        }
        bool isHingeChild = false;
        bool isHingeParent = false;
        for (const GmfHinge& hg : model.hinges) {
            if (ieqName(hg.b2, b.name)) {
                // Reversed GMF hinges (e.g. parkinglot.gmf trapdoor1 -> main_collision) put the dynamic body in b1
                // and the static arena shell in b2. Keep b2 static when b1 is dynamic.
                bool b1IsDyn = false;
                for (const GmfBodyTm& ob : model.allBodies) {
                    if (ieqName(ob.name, hg.b1) && ob.mass > 0.f) { b1IsDyn = true; break; }
                }
                if (b.mass > 0.f || !b1IsDyn) isHingeChild = true;
                else isHingeParent = true;
            }
            if (ieqName(hg.b1, b.name)) isHingeParent = true;
        }
        const bool isMovable = (b.mass > 0.f) || b.inactive || hasDynConstraint || isHingeChild;
        const bool wantDyn = isMovable && (!b.noCollision || hasDynConstraint || isHingeChild || (isHingeParent && b.mass > 0.f));
        if (!wantDyn) continue;

        const GmfObject* colObj = nullptr;
        if (!b.geoproxy.empty()) {
            for (const GmfObject& o : model.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieqName(o.name, b.geoproxy)) {
                    colObj = &o;
                    break;
                }
            }
        }
        if (!colObj) {
            for (const GmfObject& o : model.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieqName(o.name, b.name)) {
                    colObj = &o;
                    break;
                }
            }
        }

        ArenaScene::ArenaDynBodyDef def;
        def.name = b.name;
        def.dispproxy = b.dispproxy;
        def.gmfTm = b.tm;
        def.origin0 = {b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
        def.mass = b.mass > 0.f ? b.mass : 50.f;
        def.friction = b.friction > 0.f ? b.friction : 0.4f;
        def.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
        def.noCollision = b.noCollision;
        def.inactive = b.inactive;
        def.allowSleeping = b.inactive;
        if (colObj) {
            const bool hollowShell = (b.shapeType == 5);
            def.hulls = ra2::sim::buildDynamicArenaHulls(*colObj, b.tm, def.origin0, def.friction, hollowShell);
        }
        if (def.hulls.empty() && (b.noCollision || isHingeChild || isHingeParent)) {
            // Invisible intermediate hinge hub (e.g. Battlebox spinner/arm anchor) needs a minimal inertial hull.
            ra2::sim::PhysicsWorld::HullPart hp;
            hp.mass = def.mass;
            hp.friction = def.friction;
            const float r = 0.08f;
            hp.xyz = {-r,-r,-r, r,-r,-r, r,r,-r, -r,r,-r, -r,-r,r, r,-r,r, r,r,r, -r,r,r};
            def.hulls.push_back(std::move(hp));
            def.noCollision = true;
        }
        if (def.hulls.empty()) continue;

        for (const GmfPointConstraint& pc : model.pointConstraints) {
            if (ieqName(pc.b1, b.name) || ieqName(pc.b2, b.name)) {
                const Vec3 localP = ieqName(pc.b2, b.name) ? pc.pivot2 : pc.pivot1;
                const Vec3 wRa2 = transformPt(b.tm, localP);
                def.worldPivot = {wRa2.x, wRa2.y, -wRa2.z};
                def.hasPivot = true;
                break;
            }
        }
        float strengthSum = 0.f;
        float dampingSum = 0.f;
        for (const GmfDashpot& dp : model.dashpots) {
            if (ieqName(dp.b1, b.name) || ieqName(dp.b2, b.name)) {
                strengthSum += std::max(0.f, dp.strength);
                dampingSum += std::max(0.f, dp.damping);
            }
        }
        if (strengthSum > 0.f) {
            // Tuned at 1.4x stock stiffness (strength * 280) as a playable midpoint between stock (200) and too-tight (400).
            def.dashpotStiffness = strengthSum * 280.0f;
            def.dashpotDampingRatio = std::clamp(dampingSum * 1.2f, 0.18f, 0.45f);
        }
        dynBodyNamesLower.insert(lowArenaStr(b.name));
        out.dynBodies.push_back(std::move(def));
    }

    // Separate named non-shell static colliders (e.g. compressor Spike1_Zone..4) so SetSubMaterial[Sound]
    // attaches per-body hazard damage & sound without turning the entire arena floor into spikes.
    for (const GmfBodyTm& b : model.allBodies) {
        if (b.isInfinitePlane || b.noCollision) continue;
        const std::string sl = lowArenaStr(b.name);
        if (dynBodyNamesLower.count(sl) > 0) continue;
        if (sl == "main_collision" || sl == "collision box" || sl == "floor_collision") continue;
        const GmfObject* colObj = nullptr;
        if (!b.geoproxy.empty()) {
            for (const GmfObject& o : model.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieqName(o.name, b.geoproxy)) {
                    colObj = &o;
                    break;
                }
            }
        }
        if (!colObj) {
            for (const GmfObject& o : model.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieqName(o.name, b.name)) {
                    colObj = &o;
                    break;
                }
            }
        }
        if (!colObj) continue;
        ArenaScene::ArenaStaticSubBodyDef sb;
        sb.name = b.name;
        appendArenaColMesh(*colObj, b.tm, &out.startPoints, sb.verts, sb.idx, nullptr, nullptr, false);
        if (!sb.idx.empty()) {
            dynBodyNamesLower.insert(sl);
            out.staticSubBodies.push_back(std::move(sb));
        }
    }

    const std::string modelDir = fs::path(arenaPath).parent_path().string();
    uploadGmfModel(model, modelDir, assets, shader, Mat4{}, out.gpu, nullptr, nullptr, &out.colVerts, &out.colIdx,
                   nullptr, false, &out.camTris, &out.camMeshes, {}, &out.startPoints, {}, {},
                   &out.staticOnlyColVerts, &out.staticOnlyColIdx, &dynBodyNamesLower);
    out.finiteColVertCount = out.colVerts.size();

    // Infinite ground / ceiling planes (Plane01 in infinity/flextop, Plane06 in clawtop, topplane_collision in octagon).
    float maxSpawnY = -1e9f;
    for (const Mat4& sp : out.startPoints) maxSpawnY = std::max(maxSpawnY, sp.m[3][1]);
    for (const GmfBodyTm& b : model.allBodies) {
        if (b.noCollision || !b.isInfinitePlane || !b.geoproxy.empty()) continue;
        bool hasMesh = false;
        for (const GmfObject& o : model.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieqName(o.name, b.name)) {
                hasMesh = true;
                break;
            }
        }
        if (hasMesh) continue;
        const float px = b.tm.m[3][0], py = b.tm.m[3][1], pz = -b.tm.m[3][2];
        const bool isCeiling = !out.startPoints.empty() && py > maxSpawnY + 2.0f;
        const float H = 200.f;
        const std::array<float, 12> qv = {
            px - H, py, pz - H,
            px + H, py, pz - H,
            px + H, py, pz + H,
            px - H, py, pz + H
        };
        auto emitQuad = [&](std::vector<float>& cv, std::vector<std::uint32_t>& ci) {
            const std::uint32_t base = static_cast<std::uint32_t>(cv.size() / 3);
            cv.insert(cv.end(), qv.begin(), qv.end());
            if (!isCeiling) {
                ci.insert(ci.end(), {base + 0, base + 3, base + 2, base + 0, base + 2, base + 1});
            } else {
                ci.insert(ci.end(), {base + 0, base + 2, base + 3, base + 0, base + 1, base + 2});
            }
        };
        emitQuad(out.colVerts, out.colIdx);
        emitQuad(out.staticOnlyColVerts, out.staticOnlyColIdx);
        if (!isCeiling) {
            for (size_t i = 0; i < out.startPoints.size(); ++i) {
                if (py <= out.startPoints[i].m[3][1] + 0.5f && (!out.startHasFloor[i] || py > out.startFloorY[i])) {
                    out.startFloorY[i] = py;
                    out.startHasFloor[i] = true;
                    out.stockStartFloorY[i] = py;
                    out.stockStartHasFloor[i] = true;
                }
            }
        }
    }

    // Zero-collider fallback: custom arenas with neither collision proxies nor colliding rigid bodies use visual geometry.
    if (out.colIdx.empty()) {
        for (const GmfObject& o : model.objects) {
            if ((o.type != 2 && o.type != 24) || o.mesh.faces.empty()) continue;
            if (debugKind(model, o, lowArenaStr(o.name), true) != 0) continue;
            appendArenaColMesh(o, o.tm, &out.startPoints, out.colVerts, out.colIdx,
                               &out.staticOnlyColVerts, &out.staticOnlyColIdx, true);
        }
        out.finiteColVertCount = out.colVerts.size();
    }

    // Tag arena visual & debug meshes that belong to dynamic arena rigid bodies (e.g. FlexTop floor_display children).
    if (!out.dynBodies.empty()) {
        auto isUnderObject = [&](const std::string& objName, const std::string& targetName) -> bool {
            if (ieqName(objName, targetName)) return true;
            const GmfObject* cur = nullptr;
            for (const GmfObject& o : model.objects) {
                if (ieqName(o.name, objName)) { cur = &o; break; }
            }
            for (int depth = 0; cur && depth < 16; ++depth) {
                if (ieqName(cur->name, targetName)) return true;
                if (cur->parent.empty()) break;
                const GmfObject* next = nullptr;
                for (const GmfObject& p : model.objects) {
                    if (ieqName(p.name, cur->parent)) { next = &p; break; }
                }
                cur = next;
            }
            return false;
        };
        for (GpuPart& g : out.gpu) {
            for (size_t di = 0; di < out.dynBodies.size(); ++di) {
                const auto& d = out.dynBodies[di];
                if (ieqName(g.name, d.name) ||
                    (!d.dispproxy.empty() && isUnderObject(g.name, d.dispproxy)) ||
                    isUnderObject(g.name, d.name)) {
                    g.arenaDynBodyIdx = static_cast<int>(di);
                    break;
                }
            }
        }
    }
    if (std::getenv("RA2_DBGARENA")) {
        float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
        for (size_t i = 0; i + 2 < out.colVerts.size(); i += 3)
            for (int k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], out.colVerts[i + k]); hi[k] = std::max(hi[k], out.colVerts[i + k]); }
        std::fprintf(stderr, "arena col tris %zu bounds (%.1f %.1f %.1f)-(%.1f %.1f %.1f)\n", out.colIdx.size() / 3, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        for (const GmfObject& o : model.objects)
            std::fprintf(stderr, "  arena obj '%s' type %d faces %zu\n", o.name.c_str(), o.type, o.mesh.faces.size());
        for (const GmfBody& b : model.bodies) std::fprintf(stderr, "  arena body '%s' geoproxy '%s'\n", b.name.c_str(), b.geoproxy.c_str());
        std::fprintf(stderr, "  proxies:"); for (const auto& p : model.collisionProxies) std::fprintf(stderr, " '%s'", p.c_str());
        std::fprintf(stderr, "\n");
    }
    float minFloorY = 0.f;
    bool hasAnyFloor = false;
    for (size_t i = 0; i < out.startFloorY.size(); ++i) {
        if (!out.startHasFloor[i]) continue;
        minFloorY = hasAnyFloor ? std::min(minFloorY, out.startFloorY[i]) : out.startFloorY[i];
        hasAnyFloor = true;
    }
    out.deathY = minFloorY - 3.0f;
    out.floorY = minFloorY;
    out.hasFloorY = hasAnyFloor;
    // Match the arena's .py script (if present) for deathY, RegisterZone, AddStaticCamera/AddWatchCamera, and CameraBlockers.
    std::map<std::string, int> regZones;
    bool clearedBlockers = false;
    std::set<std::string> blockerNames;
    auto lowStr = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    auto trimStr = [](std::string s) {
        size_t a = 0;
        while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
        size_t b = s.size();
        while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
        return s.substr(a, b - a);
    };
    auto toFovDeg = [](float v) {
        float deg = (v > 3.1f) ? v : (v * RAD2DEG);
        return std::clamp(deg, 15.f, 110.f);
    };
    std::error_code ec;
    const fs::path arenaP(arenaPath);
    const fs::path arenasDir = arenaP.parent_path().parent_path();
    const std::string gmfLow = lowStr(arenaP.filename().string());
    const std::string relGmfLow = lowStr(arenaP.parent_path().filename().string()) + "/" + gmfLow;
    std::string matchedPy;
    for (int pass = 0; pass < 2 && matchedPy.empty(); ++pass) {
        const std::string& needle = (pass == 0) ? relGmfLow : gmfLow;
        for (const auto& entry : fs::directory_iterator(arenasDir, ec)) {
            if (!entry.is_regular_file(ec) || ec) continue;
            if (lowStr(entry.path().extension().string()) != ".py") continue;
            std::ifstream pf(entry.path());
            std::string py((std::istreambuf_iterator<char>(pf)), std::istreambuf_iterator<char>());
            std::string pyLow = lowStr(py);
            std::replace(pyLow.begin(), pyLow.end(), '\\', '/');
            if (pyLow.find(needle) != std::string::npos) { matchedPy = std::move(py); break; }
        }
    }
    if (!matchedPy.empty()) {
        std::string pyLow = lowStr(matchedPy);
        size_t gp = pyLow.find("getlocation");
        while (gp != std::string::npos) {
            size_t lt = pyLow.find("[1] <", gp);
            if (lt == std::string::npos) lt = pyLow.find("[1]<", gp);
            if (lt != std::string::npos && lt - gp < 48) {
                size_t num = pyLow.find('<', lt) + 1;
                out.deathY = static_cast<float>(std::atof(matchedPy.c_str() + num));
                out.hasExplicitDeathY = true;
                break;
            }
            gp = pyLow.find("getlocation", gp + 1);
        }
        std::map<std::string, float> pyVars{
            {"fov", 0.015f}, {"fmod", 0.015f}, {"degrad", 3.14159265f / 180.f}
        };
        auto splitArgs = [](const std::string& s) {
            std::vector<std::string> parts;
            int depth = 0;
            bool inStr = false;
            char qch = 0;
            size_t start = 0;
            for (size_t i = 0; i < s.size(); ++i) {
                char c = s[i];
                if (inStr) { if (c == qch) inStr = false; continue; }
                if (c == '"' || c == '\'') { inStr = true; qch = c; continue; }
                if (c == '(' || c == '[') ++depth;
                else if (c == ')' || c == ']') --depth;
                else if (c == ',' && depth == 0) { parts.push_back(s.substr(start, i - start)); start = i + 1; }
            }
            parts.push_back(s.substr(start));
            return parts;
        };
        auto extractQuoted = [&](std::string s, std::string& outName) {
            s = trimStr(std::move(s));
            if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
                outName = trimStr(s.substr(1, s.size() - 2));
                return true;
            }
            return false;
        };
        auto parseTuple = [&](std::string s, int expected, std::vector<float>& vals) {
            s = trimStr(std::move(s));
            if (s.size() >= 2 && s.front() == '(' && s.back() == ')') s = s.substr(1, s.size() - 2);
            auto elems = splitArgs(s);
            if (static_cast<int>(elems.size()) != expected) return false;
            vals.resize(expected);
            for (int i = 0; i < expected; ++i) {
                if (!evalPyExpr(trimStr(elems[i]), pyVars, vals[i])) return false;
            }
            return true;
        };
        std::istringstream pstream(matchedPy);
        std::string pline;
        while (std::getline(pstream, pline)) {
            const size_t hash = pline.find('#');
            if (hash != std::string::npos) pline.resize(hash);
            std::string trimmed = trimStr(pline);
            if (trimmed.empty()) continue;
            // Capture numeric variable definitions like "fov = .015", "degrad = math.pi / 180"
            if (trimmed.find('(') == std::string::npos) {
                size_t eq = trimmed.find('=');
                if (eq != std::string::npos && eq + 1 < trimmed.size() && trimmed[eq + 1] != '=') {
                    std::string lhs = lowStr(trimStr(trimmed.substr(0, eq)));
                    std::string rhs = trimStr(trimmed.substr(eq + 1));
                    float v = 0.f;
                    if (!lhs.empty() && evalPyExpr(rhs, pyVars, v)) pyVars[lhs] = v;
                }
            }
            size_t rz = trimmed.find("RegisterZone");
            if (rz != std::string::npos) {
                size_t lp = trimmed.find('(', rz);
                size_t rp = trimmed.rfind(')');
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    auto args = splitArgs(trimmed.substr(lp + 1, rp - lp - 1));
                    std::string zname;
                    if (args.size() >= 2 && extractQuoted(args[0], zname)) {
                        regZones[lowStr(zname)] = std::atoi(trimStr(args[1]).c_str());
                    }
                }
            }
            if (trimmed.find("ClearCameraBlockers") != std::string::npos) {
                clearedBlockers = true;
                blockerNames.clear();
            }
            size_t acb = trimmed.find("AddCameraBlocker");
            if (acb != std::string::npos) {
                size_t lp = trimmed.find('(', acb);
                size_t rp = trimmed.rfind(')');
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    std::string bname;
                    if (extractQuoted(trimmed.substr(lp + 1, rp - lp - 1), bname) && !bname.empty())
                        blockerNames.insert(lowStr(bname));
                }
            }
            size_t asc = trimmed.find("AddStaticCamera");
            if (asc != std::string::npos) {
                size_t lp = trimmed.find('(', asc);
                size_t rp = trimmed.rfind(')');
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    auto args = splitArgs(trimmed.substr(lp + 1, rp - lp - 1));
                    std::string cname;
                    std::vector<float> posV, rotV;
                    float fovV = 0.675f;
                    if (args.size() >= 4 && extractQuoted(args[0], cname) &&
                        parseTuple(args[1], 3, posV) && parseTuple(args[2], 2, rotV) &&
                        evalPyExpr(trimStr(args[3]), pyVars, fovV)) {
                        out.staticCams.push_back({cname, {posV[0], posV[1], -posV[2]}, rotV[0], rotV[1], toFovDeg(fovV)});
                    }
                }
            }
            size_t awc = trimmed.find("AddWatchCamera");
            if (awc != std::string::npos) {
                size_t lp = trimmed.find('(', awc);
                size_t rp = trimmed.rfind(')');
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    auto args = splitArgs(trimmed.substr(lp + 1, rp - lp - 1));
                    std::string cname;
                    std::vector<float> posV, rngV;
                    if (args.size() >= 3 && extractQuoted(args[0], cname) &&
                        parseTuple(args[1], 3, posV) && parseTuple(args[2], 4, rngV)) {
                        out.watchCams.push_back({cname, {posV[0], posV[1], -posV[2]}, rngV[0], rngV[1],
                                                 toFovDeg(rngV[2]), toFovDeg(rngV[3])});
                    }
                }
            }
        }
    }
    if (clearedBlockers || !blockerNames.empty()) {
        out.camTris.clear();
        out.camMeshes.clear();
        for (const GmfObject& o : model.objects) {
            if (o.type != 2 || o.mesh.faces.empty()) continue;
            if (blockerNames.find(lowStr(o.name)) == blockerNames.end()) continue;
            std::vector<Mat4> worlds;
            for (const GmfBody& b : model.bodies)
                if (b.geoproxy == o.name) worlds.push_back(b.tm);
            if (worlds.empty()) worlds.push_back(o.tm);
            for (const Mat4& w : worlds) {
                const size_t first = out.camTris.size();
                Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
                std::vector<Vec3> pv(o.mesh.verts.size());
                for (size_t vi = 0; vi < o.mesh.verts.size(); ++vi) {
                    Vec3 p = transformPt(w, o.mesh.verts[vi]);
                    p.z = -p.z;
                    pv[vi] = p;
                }
                for (const auto& f : o.mesh.faces) {
                    const Vec3 &a = pv[f[0]], &b = pv[f[1]], &c = pv[f[2]];
                    const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
                    const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
                    const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;
                    out.camTris.push_back({a, b, c, o.mesh.backface == 0});
                    for (const Vec3& p : {a, b, c}) {
                        lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y); lo.z = std::min(lo.z, p.z);
                        hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.y); hi.z = std::max(hi.z, p.z);
                    }
                }
                if (out.camTris.size() > first) out.camMeshes.push_back({lo, hi, first, out.camTris.size() - first, o.name});
            }
        }
    }
    for (const GmfObject& o : model.objects) {
        if (o.type != 2 || o.mesh.verts.empty()) continue;
        std::string zlow = lowStr(o.name);
        auto rzIt = regZones.find(zlow);
        bool isNoCollBody = false;
        for (const GmfBodyTm& b : model.allBodies) {
            if (b.noCollision && lowStr(b.name) == zlow) { isNoCollBody = true; break; }
        }
        if (rzIt == regZones.end() && !isNoCollBody) continue;
        ArenaScene::ArenaZoneDef zd;
        zd.name = o.name;
        zd.callbackId = (rzIt != regZones.end()) ? rzIt->second : -1;
        zd.xyz.reserve(o.mesh.verts.size() * 3);
        for (const Vec3& v : o.mesh.verts) {
            Vec3 p = transformPt(o.tm, v);
            p.z = -p.z;
            zd.xyz.push_back(p.x);
            zd.xyz.push_back(p.y);
            zd.xyz.push_back(p.z);
        }
        const int zoneIdx = static_cast<int>(out.zones.size());
        for (size_t gi = 0; gi < out.gpu.size(); ++gi) {
            if (lowStr(out.gpu[gi].name) == zlow) {
                GpuPart& gpPart = out.gpu[gi];
                gpPart.zoneIdx = zoneIdx;
                zd.gpuIdx = static_cast<int>(gi);
                if (gpPart.kind == 0) {
                    gpPart.kind = 1;
                    gpPart.translucent = true;
                    gpPart.useEnvMap = false;
                    gpPart.twoSided = true;
                    if (gpPart.model.materialCount > 0) {
                        gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture =
                            Texture2D{rlGetTextureIdDefault(), 1, 1, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
                        gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = Color{255, 150, 0, 90};
                    }
                }
                break;
            }
        }
        out.zones.push_back(std::move(zd));
    }
    out.hasExplicitCamBlockers = (clearedBlockers || !blockerNames.empty());
    out.isEnclosedArena = false;
    if (!out.camMeshes.empty() && !out.startPoints.empty()) {
        float sx = 0.f, sy = 0.f, sz = 0.f;
        for (const Mat4& sp : out.startPoints) {
            sx += sp.m[3][0];
            sy += sp.m[3][1];
            sz += -sp.m[3][2];
        }
        const float invN = 1.f / static_cast<float>(out.startPoints.size());
        const Vector3 probeOrg{sx * invN, sy * invN + 0.5f, sz * invN};
        const float upHit = raycastCamMeshes(out, probeOrg, {0.f, 1.f, 0.f}, 30.f, false);
        out.isEnclosedArena = (upHit < 29.5f);
    }
    out.opaqueOrder.clear();
    for (int i = 0; i < static_cast<int>(out.gpu.size()); ++i) {
        if (!out.gpu[i].translucent && out.gpu[i].kind == 0) out.opaqueOrder.push_back(i);
    }
    auto texIdOf = [](const GpuPart& g) -> unsigned int {
        return g.model.materialCount > 0 ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id : 0u;
    };
    std::sort(out.opaqueOrder.begin(), out.opaqueOrder.end(), [&](int a, int b) {
        const GpuPart& ga = out.gpu[a];
        const GpuPart& gb = out.gpu[b];
        return std::make_tuple(ga.twoSided, ga.useEnvMap, ga.useLightmap, ga.useVertexColor, texIdOf(ga)) <
               std::make_tuple(gb.twoSided, gb.useEnvMap, gb.useLightmap, gb.useVertexColor, texIdOf(gb));
    });
    return true;
}

struct CompCombatGeom {
    Vec3 localPos{};
    std::vector<Vec3> edgeNormals;
};

static bool loadBotScene(const std::string& botPath, const ComponentCatalog& catalog, const std::string& assets,
                         Shader shader, const ArenaScene& arena, int spawnIdx,
                         std::vector<GpuPart>& gpu, Bot& outBot, float& outChassisHeight, Vector3& outTarget,
                         Vector3& outHalf, float& outYaw, std::vector<SimHull>& outHulls,
                         Vector3& outOrigin, std::vector<AxleDef>& outAxles,
                         std::vector<BotZoneDef>& outZones,
                         std::vector<CompCombatGeom>* outCombatGeom = nullptr,
                         ra2fx::ChassisDeform* outChassisDeform = nullptr,
                         int* outChassisGpuIdx = nullptr,
                         Mat4* outChassisInvRot = nullptr,
                         Mat4* outChassisRot = nullptr,
                         ra2fx::ChassisDecals* outChassisDecals = nullptr) {
    if (outChassisDeform) outChassisDeform->clear();
    if (outChassisGpuIdx) *outChassisGpuIdx = -1;
    if (outChassisInvRot) *outChassisInvRot = Mat4{};
    if (outChassisRot) *outChassisRot = Mat4{};
    if (outChassisDecals) outChassisDecals->clear();
    std::vector<SimHull> hulls;
    std::vector<AxleDef> axles;
    std::vector<BotZoneDef> zones;
    Bot bot;
    AssembledBot assembled;
    try {
        bot = loadBotFile(botPath);
        assembled = assembleBot(bot, catalog, assets + "/Components");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "failed to load %s: %s\n", botPath.c_str(), e.what());
        return false;
    } catch (...) {
        std::fprintf(stderr, "failed to load %s: unknown exception\n", botPath.c_str());
        return false;
    }
    for (const auto& w : assembled.warnings) std::fprintf(stderr, "warning: %s\n", w.c_str());

    unloadGpuParts(gpu);
    float chassisHeight = 0.5f;
    float botMinY = 1e9f;
    Vec3 bbMin{1e9f, 1e9f, 1e9f}, bbMax{-1e9f, -1e9f, -1e9f};
    std::vector<Mat4> partLocalWorlds;
    for (const PlacedPart& p : assembled.parts) {
        const BotComponent& comp = bot.components[p.componentIndex];
        if (!p.model) {  // chassis
            if (!comp.hasMesh) continue;
            const BotMesh& bm = comp.mesh;
            {
                // Chassis mass = armor weight * total 3D mesh surface area (FUN_0044d710).
                SimHull h;
                h.comp = p.componentIndex;
                h.compIndex = h.comp;
                h.isChassis = true;
                h.mass = (comp.armorWeight > 0.f && comp.surfaceArea > 0.f) ? (comp.armorWeight * comp.surfaceArea) : 30.f;
                for (const Vec3& v : bm.points) h.xyz.insert(h.xyz.end(), {v.x, v.y, v.z});
                hulls.push_back(std::move(h));
            }
            for (const Vec3& v : bm.points) {
                if (v.y < botMinY) botMinY = v.y;
                bbMin = {std::min(bbMin.x, v.x), std::min(bbMin.y, v.y), std::min(bbMin.z, v.z)};
                bbMax = {std::max(bbMax.x, v.x), std::max(bbMax.y, v.y), std::max(bbMax.z, v.z)};
            }
            chassisHeight = comp.height > 0 ? comp.height : chassisHeight;
            if (shader.id == 0) continue;
            const int rawTriCount = static_cast<int>(bm.indices.size() / 3);
            std::vector<float> rawVerts(static_cast<size_t>(rawTriCount) * 9u);
            std::vector<float> rawNorms(static_cast<size_t>(rawTriCount) * 9u);
            std::vector<float> rawUvs(static_cast<size_t>(rawTriCount) * 6u);
            for (size_t tri = 0; tri + 2 < bm.indices.size(); tri += 3) {
                int idx[3] = {bm.indices[tri], bm.indices[tri + 1], bm.indices[tri + 2]};
                const Vec3 &p0 = bm.points[idx[0]], &p1 = bm.points[idx[1]], &p2 = bm.points[idx[2]];
                const Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
                const Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
                const Vec3 cr{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                const Vec3 &n0 = bm.normals[idx[0]], &n1 = bm.normals[idx[1]], &n2 = bm.normals[idx[2]];
                const Vec3 navg{n0.x + n1.x + n2.x, n0.y + n1.y + n2.y, n0.z + n1.z + n2.z};
                if (cr.x * navg.x + cr.y * navg.y + cr.z * navg.z > 0.f) std::swap(idx[1], idx[2]);
                for (int c = 0; c < 3; ++c) {
                    const size_t k = tri + c;
                    const int v = idx[c];
                    rawVerts[k * 3] = bm.points[v].x; rawVerts[k * 3 + 1] = bm.points[v].y; rawVerts[k * 3 + 2] = bm.points[v].z;
                    rawNorms[k * 3] = bm.normals[v].x; rawNorms[k * 3 + 1] = bm.normals[v].y; rawNorms[k * 3 + 2] = bm.normals[v].z;
                    rawUvs[k * 2] = bm.uvs[v * 2]; rawUvs[k * 2 + 1] = bm.uvs[v * 2 + 1];
                }
            }
            std::vector<float> subVerts, subNorms, subUvs;
            ra2fx::subdivideChassisForDeform(rawVerts, rawNorms, rawUvs, subVerts, subNorms, subUvs);
            Mesh m = newMesh(static_cast<int>(subVerts.size() / 9));
            std::copy(subVerts.begin(), subVerts.end(), m.vertices);
            std::copy(subNorms.begin(), subNorms.end(), m.normals);
            std::copy(subUvs.begin(), subUvs.end(), m.texcoords);
            UploadMesh(&m, true);
            GpuPart g;
            g.model = LoadModelFromMesh(m);
            g.model.materials[0].shader = shader;
            if (!comp.chassisTga.empty()) {
                g.tex = textureFromTga(comp.chassisTga, true);
                g.ownsTex = true;
                g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = g.tex;
            }
            chassisHeight = comp.height > 0 ? comp.height : chassisHeight;
            g.isChassis = true;
            if (outChassisGpuIdx) *outChassisGpuIdx = static_cast<int>(gpu.size());
            if (outChassisDeform) {
                const Mesh& dm = g.model.meshes[0];
                outChassisDeform->initFromTriangles(dm.vertices, dm.normals, dm.vertexCount, comp.armorStrength);
            }
            if (outChassisDecals && !comp.chassisTga.empty() && g.tex.id != 0) {
                // Keep decal island construction on unsubdivided raw triangles (identical UV layout, avoids O(n^2) cost).
                outChassisDecals->initFromMesh(rawVerts.data(), rawUvs.data(),
                                               static_cast<int>(rawVerts.size() / 3), g.tex.width, g.tex.height);
            }
            gpu.push_back(g);
            partLocalWorlds.push_back(Mat4{});
            continue;
        }
        const std::string modelDir = fs::path(p.modelPath).parent_path().string();
        size_t before = gpu.size();
        const ComponentStats* ust = catalog.statsFor(comp.file);
        const bool isSmartZone = comp.type == "SmartZone" || (ust && ust->base == "SmartZone");
        {
            const bool solid = !isSmartZone;
            uploadGmfModel(*p.model, modelDir, assets, shader, p.world, gpu,
                           isSmartZone ? nullptr : &botMinY, &p, nullptr, nullptr,
                           isSmartZone ? nullptr : &hulls, solid, nullptr, nullptr,
                           ust ? ust->prismaticBody : std::string(), nullptr,
                           ust ? ust->attachingMesh : std::string(),
                           ust ? ust->contactMesh : std::string());
        }
        const std::string compFileLow = [&]() {
            std::string s = comp.file;
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }();
        const bool hideInternal = (comp.parent <= 0) &&
            ((ust && (ust->hidden || ust->base == "Battery" || ust->base == "AirTank" || ust->base == "ControlBoard")) ||
             comp.type == "Battery" || comp.type == "AirTank" || comp.type == "ControlBoard" ||
             compFileLow.find("ballast") != std::string::npos);
        for (size_t k = before; k < gpu.size(); ++k) {
            partLocalWorlds.push_back(Mat4{});  // already baked into g.model.transform
            if (hideInternal && gpu[k].kind == 0) gpu[k].isInternalHidden = true;
        }
        if (isSmartZone) {
            BotZoneDef zd;
            zd.name = comp.smartZoneName.empty() ? "smartzone" : comp.smartZoneName;
            zd.comp = p.componentIndex;
            if (p.model) {
                for (const GmfObject& o : p.model->objects) {
                    if (o.type != 2 || o.mesh.verts.empty()) continue;
                    const Mat4 ow = p.objectWorld(o);
                    for (const Vec3& v : o.mesh.verts) {
                        const Vec3 wp = transformPt(ow, v);
                        zd.xyz.insert(zd.xyz.end(), {wp.x, wp.y, wp.z});
                    }
                }
            }
            const int zIdx = static_cast<int>(zones.size());
            for (size_t gi = before; gi < gpu.size(); ++gi) {
                GpuPart& gpPart = gpu[gi];
                if (gpPart.kind != 1) {
                    gpPart.kind = 1;
                    gpPart.translucent = true;
                    gpPart.useEnvMap = false;
                    if (gpPart.model.materialCount > 0) {
                        gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture =
                            Texture2D{rlGetTextureIdDefault(), 1, 1, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
                        gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = Color{255, 150, 0, 90};
                    }
                }
                gpPart.zoneIdx = zIdx;
                if (zd.gpuIdx < 0) zd.gpuIdx = static_cast<int>(gi);
            }
            if (zd.xyz.size() >= 9) zones.push_back(std::move(zd));
        }
        {
            // Wheels carry their grip; spin motors with a hinge become driven axles (bot space for now).
            const ComponentStats* st = catalog.statsFor(comp.file);
            if (st && st->base == "Wheel")
                for (auto& h : hulls) if (h.comp == p.componentIndex) h.friction = st->grip;
            if (st && st->massOverride > 0.f) {
                float totM = 0.f;
                int cnt = 0;
                for (const auto& h : hulls) {
                    if (h.comp == p.componentIndex) {
                        ++cnt;
                        if (h.mass > 0.f) totM += h.mass;
                    }
                }
                if (totM > 0.f) {
                    const float mScale = st->massOverride / totM;
                    for (auto& h : hulls) if (h.comp == p.componentIndex && h.mass > 0.f) h.mass *= mScale;
                } else if (cnt > 0) {
                    const float perHull = st->massOverride / static_cast<float>(cnt);
                    for (auto& h : hulls) if (h.comp == p.componentIndex) h.mass = perHull;
                }
            }
            const bool rawDrain = (std::getenv("RA2_RAW_DRAIN") != nullptr);
            const bool isBurstMotor = st && st->base == "BurstMotor";
            const bool isMotorHinge = st && (st->base == "SpinMotor" || st->base == "AxleMount" || st->base == "ServoMotor" || isBurstMotor) && (st->speed > 0.f || st->base == "AxleMount" || isBurstMotor);
            const bool isCasterWheel = st && st->base == "Wheel";
            if ((isMotorHinge || isCasterWheel) && !p.model->hinges.empty()) {
                const GmfHinge& hg = p.model->hinges[0];
                AxleDef a;
                a.comp = p.componentIndex;
                const Vec3 pt = transformPt(p.world, hg.point);
                Mat4 wr = p.world;
                wr.m[3][0] = wr.m[3][1] = wr.m[3][2] = 0.f;
                const Vec3 localAxis = (!isBurstMotor && !isCasterWheel) ? p.model->canonicalMotorAxis(hg) : hg.axis;
                const Vec3 ax = transformPt(wr, localAxis);
                a.point = {pt.x, pt.y, pt.z};
                a.axis = {ax.x, ax.y, ax.z};
                a.speed = isCasterWheel ? 0.f : st->speed;
                a.gain = isCasterWheel ? 0.f : st->gain;
                a.isServo = (!isCasterWheel && st && st->base == "ServoMotor");
                a.freewheel = isCasterWheel || (st && (st->base == "SpinMotor" || st->base == "AxleMount"));
                a.isBurst = isBurstMotor;
                // RA2 model space uses rotationAxisAngle(h.axis, +burstEnd) around the hinge axis;
                // negating Z (improper reflection, det = -1) flips rotation sign in Jolt space -> -comp.burstEnd.
                a.burstSweep = (isBurstMotor && comp.hasBurstLimits) ? -comp.burstEnd : 0.f;
                a.burstForce = isBurstMotor ? st->burstForce : 0.f;
                a.burstSpeed = isBurstMotor ? st->burstSpeed : 0.f;
                a.burstGain = isBurstMotor ? st->burstGain : 0.f;
                if (st->base == "SpinMotor") a.elecRate = rawDrain ? std::fabs(st->elecRate) : 100.f;
                else if (isBurstMotor || st->base == "ServoMotor") a.elecRate = std::fabs(st->elecRate);
                if (!isCasterWheel && !isBurstMotor) a.motorSound = st->motorSound;
                if (isBurstMotor) a.fireSound = st->fireSound;
                axles.push_back(a);
            }
            const bool isBurstPiston = st && st->base == "BurstPiston";
            const bool isServoPiston = st && st->base == "ServoPiston";
            if ((isBurstPiston || isServoPiston) && st->hasPrismatic()) {
                AxleDef a;
                a.comp = p.componentIndex;
                // GMF prismatic stores negative `hi` (-0.6) when the shaft extends along -Z in component local space.
                const float extSign = (st->prismaticHi < st->prismaticLo) ? -1.f : 1.f;
                Mat4 wr = p.world;
                wr.m[3][0] = wr.m[3][1] = wr.m[3][2] = 0.f;
                const Vec3 ax = transformPt(wr, Vec3{st->prismaticAxis[0] * extSign,
                                                     st->prismaticAxis[1] * extSign,
                                                     st->prismaticAxis[2] * extSign});
                a.axis = {ax.x, ax.y, ax.z};
                a.speed = st->speed;
                a.gain = st->gain;
                a.isSlider = true;
                a.isBurstPiston = isBurstPiston;
                a.isServoPiston = isServoPiston;
                a.stroke = std::fabs(st->prismaticHi - st->prismaticLo);
                a.slideDamp = st->prismaticDamp;
                a.airRate = std::fabs(st->airRate);
                if (isBurstPiston) a.fireSound = st->fireSound;
                axles.push_back(a);
            }
            if (st && st->base == "Steering" && !p.model->carWheels.empty()) {
                // RA2 Steering::vt[23] (0x4f6cd0) ignores elecMaxInOutRate (-200) and drains 100/s at full input.
                const float steerRate = rawDrain ? std::fabs(st->elecRate) : 100.f;
                const float hubElec = steerRate / static_cast<float>(std::max<size_t>(1, p.model->carWheels.size()));
                for (size_t k = 0; k < p.model->carWheels.size(); ++k) {
                    const GmfCarWheel& cw = p.model->carWheels[k];
                    int mountId = -1;
                    for (const GmfObject& ao : p.model->objects) {
                        if (ao.attachId >= 0 && ieqName(ao.attachHost, cw.b2)) {
                            mountId = ao.attachId;
                            break;
                        }
                    }
                    AxleDef a;
                    a.comp = p.componentIndex;
                    const Vec3 pt = transformPt(p.world, cw.point);
                    Mat4 wr = p.world;
                    wr.m[3][0] = wr.m[3][1] = wr.m[3][2] = 0.f;
                    const Vec3 ax = transformPt(wr, cw.axis);
                    const Vec3 sax = transformPt(wr, cw.susp);
                    a.point = {pt.x, pt.y, pt.z};
                    a.axis = {ax.x, ax.y, ax.z};
                    a.steerAxis = {sax.x, sax.y, sax.z};
                    a.speed = 28.f;
                    a.gain = (st->gain > 0.f) ? st->gain : (st->speed > 0.f ? st->speed : 14.f);
                    a.freewheel = true;
                    a.isSteering = true;
                    a.steerHub = static_cast<int>(k);
                    a.mountId = mountId;
                    a.elecRate = hubElec;
                    a.motorSound = st->motorSound;
                    axles.push_back(a);
                }
            }
        }
    }

    Mat4 spawnTm;
    float baseFloorY = 0.0f;
    if (!arena.startPoints.empty()) {
        int idx = std::clamp(spawnIdx, 0, static_cast<int>(arena.startPoints.size()) - 1);
        spawnTm = arena.startPoints[idx];
        if (arena.startHasFloor[idx] && botMinY < 1e8f) {
            baseFloorY = arena.startFloorY[idx];
            spawnTm.m[3][1] = baseFloorY - botMinY + 0.005f;
        } else {
            baseFloorY = spawnTm.m[3][1];
        }
    }
    // The binding's nose (or bot.orientation from the .bot file when no binding exists, e.g. custom bots) is the robot's forward direction in model space; turn it to face the start point's heading.
    const BotBinding* binding = gAi.bindingFor(botPath, bot.name);
    const AiClassProfile* prof = binding ? gAi.profileFor(binding->ai) : nullptr;
    std::vector<Mat4> zoneScale;
    if (binding && (binding->ai == "Whipper" || (prof && prof->isWhipper)) && !zones.empty()) {
        auto toLow = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        };
        std::string targetZone = !binding->zone.empty() ? toLow(binding->zone) : "";
        if (targetZone.empty()) {
            auto zn = binding->extra.find("zone");
            targetZone = (zn != binding->extra.end() && !zn->second.empty()) ? toLow(zn->second) : (prof && !prof->whipZone.empty() ? prof->whipZone : "whipzone");
        }
        bool hasMatch = false;
        for (const BotZoneDef& z : zones) if (toLow(z.name) == targetZone) { hasMatch = true; break; }
        zoneScale.resize(zones.size());
        constexpr float kWhipZoneScale = 1.25f;
        for (size_t zi = 0; zi < zones.size(); ++zi) {
            if (hasMatch && toLow(zones[zi].name) != targetZone) continue;
            if (zones[zi].xyz.size() < 9) continue;
            Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
            for (size_t k = 0; k + 2 < zones[zi].xyz.size(); k += 3) {
                lo.x = std::min(lo.x, zones[zi].xyz[k]);
                lo.y = std::min(lo.y, zones[zi].xyz[k + 1]);
                lo.z = std::min(lo.z, zones[zi].xyz[k + 2]);
                hi.x = std::max(hi.x, zones[zi].xyz[k]);
                hi.y = std::max(hi.y, zones[zi].xyz[k + 1]);
                hi.z = std::max(hi.z, zones[zi].xyz[k + 2]);
            }
            const Vec3 c{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
            for (size_t k = 0; k + 2 < zones[zi].xyz.size(); k += 3) {
                zones[zi].xyz[k]     = c.x + (zones[zi].xyz[k] - c.x) * kWhipZoneScale;
                zones[zi].xyz[k + 1] = c.y + (zones[zi].xyz[k + 1] - c.y) * kWhipZoneScale;
                zones[zi].xyz[k + 2] = c.z + (zones[zi].xyz[k + 2] - c.z) * kWhipZoneScale;
            }
            Mat4 sc;
            sc.m[0][0] = sc.m[1][1] = sc.m[2][2] = kWhipZoneScale;
            sc.m[3][0] = c.x * (1.f - kWhipZoneScale);
            sc.m[3][1] = c.y * (1.f - kWhipZoneScale);
            sc.m[3][2] = c.z * (1.f - kWhipZoneScale);
            zoneScale[zi] = sc;
        }
    }
    const float noseRad = binding ? binding->nose : bot.orientation;
    const Mat4 noseTm = rotationAxisAngle({0, 1, 0}, -noseRad);  // negated: RA2 is left-handed
    for (size_t i = 0; i < gpu.size(); ++i) {
        // Transpose raylib's column-major transform back? Better: multiply in Mat4!
        Matrix rm = gpu[i].model.transform;
        Mat4 local;
        local.m[0][0] = rm.m0; local.m[1][0] = rm.m4; local.m[2][0] = rm.m8;  local.m[3][0] = rm.m12;
        local.m[0][1] = rm.m1; local.m[1][1] = rm.m5; local.m[2][1] = rm.m9;  local.m[3][1] = rm.m13;
        local.m[0][2] = rm.m2; local.m[1][2] = rm.m6; local.m[2][2] = rm.m10; local.m[3][2] = rm.m14;
        local.m[0][3] = rm.m3; local.m[1][3] = rm.m7; local.m[2][3] = rm.m11; local.m[3][3] = rm.m15;
        if (gpu[i].zoneIdx >= 0 && gpu[i].zoneIdx < static_cast<int>(zoneScale.size()))
            local = local * zoneScale[gpu[i].zoneIdx];
        gpu[i].model.transform = toRaylib(local * noseTm * spawnTm);
    }

    // Hulls and bot SmartZones into the body's local frame: rotate by nose*spawn (no translation), then negate z (draw space).
    Mat4 rot = noseTm * spawnTm;
    rot.m[3][0] = rot.m[3][1] = rot.m[3][2] = 0.f;
    if (outChassisInvRot) *outChassisInvRot = inverseAffine(rot);
    if (outChassisRot) *outChassisRot = rot;
    for (auto& h : hulls)
        for (size_t i = 0; i + 2 < h.xyz.size(); i += 3) {
            const Vec3 p = transformPt(rot, Vec3{h.xyz[i], h.xyz[i + 1], h.xyz[i + 2]});
            h.xyz[i] = p.x; h.xyz[i + 1] = p.y; h.xyz[i + 2] = -p.z;
        }
    for (auto& z : zones)
        for (size_t i = 0; i + 2 < z.xyz.size(); i += 3) {
            const Vec3 p = transformPt(rot, Vec3{z.xyz[i], z.xyz[i + 1], z.xyz[i + 2]});
            z.xyz[i] = p.x; z.xyz[i + 1] = p.y; z.xyz[i + 2] = -p.z;
        }
    if (outCombatGeom) {
        outCombatGeom->assign(bot.components.size(), CompCombatGeom{});
        for (const PlacedPart& p : assembled.parts) {
            const int ci = p.componentIndex;
            if (ci < 0 || ci >= static_cast<int>(bot.components.size())) continue;
            if (!p.model) {
                (*outCombatGeom)[ci].localPos = {0.f, 0.f, 0.f};
                continue;
            }
            const Vec3 lp = transformPt(rot, Vec3{p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]});
            (*outCombatGeom)[ci].localPos = {lp.x, lp.y, -lp.z};
            const ComponentStats* st = catalog.statsFor(bot.components[ci].file);
            if (st && !st->edgeNormals.empty()) {
                Mat4 pwRot = p.world;
                pwRot.m[3][0] = pwRot.m[3][1] = pwRot.m[3][2] = 0.f;
                for (const Vec3& en : st->edgeNormals) {
                    Vec3 v = transformPt(rot, transformPt(pwRot, en));
                    v.z = -v.z;
                    const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                    if (len > 1e-6f) (*outCombatGeom)[ci].edgeNormals.push_back({v.x / len, v.y / len, v.z / len});
                }
            }
        }
    }
    outZones = std::move(zones);
    // Wheels riding on a driven axle get their grip from the Magic Mobility grip model, so their rigid-body friction stays low.
    for (AxleDef& a : axles) {
        if (a.isSlider) continue;
        a.grip = 0.f;
        float resSum = 0.f;
        int resCnt = 0;
        for (size_t c = 0; c < bot.components.size(); ++c) {
            const ComponentStats* st = catalog.statsFor(bot.components[c].file);
            if (!st || st->base != "Wheel") continue;
            // Only wheels mounted directly on a powered motor axle (or matching Steering hub mount) get Magic Mobility drive/grip.
            if (a.isSteering) {
                if (bot.components[c].parent != a.comp) continue;
                if (a.mountId >= 0 && bot.components[c].parentMount != a.mountId) continue;
            } else if (static_cast<int>(c) != a.comp && bot.components[c].parent != a.comp) {
                continue;
            }
            a.grip = std::max(a.grip, st->grip);
            resSum += st->resistance;
            ++resCnt;
            for (auto& h : hulls) if (h.comp == static_cast<int>(c)) h.friction = kRolledWheelFriction;
        }
        a.isWheel = a.grip > 0.f;
        if (a.grip <= 0.f) a.grip = 1.f;
        a.resistance = resCnt > 0 ? (resSum / static_cast<float>(resCnt)) : 0.2f;
    }
    // Wheels on a steering mount roll freely until the steering actuator exists (Phase 5), instead of dragging as fixed pads.
    for (size_t c = 0; c < bot.components.size(); ++c) {
        const ComponentStats* st = catalog.statsFor(bot.components[c].file);
        if (!st || st->base != "Wheel") continue;
        int cur = bot.components[c].parent;
        for (int depth = 0; depth < 32 && cur >= 0 && cur < static_cast<int>(bot.components.size()); ++depth) {
            const ComponentStats* ps = catalog.statsFor(bot.components[cur].file);
            if (ps && ps->base == "Steering") {
                for (auto& h : hulls) if (h.comp == static_cast<int>(c)) h.friction = kRolledWheelFriction;
                break;
            }
            cur = bot.components[cur].parent;
        }
    }
    outHulls = std::move(hulls);
    for (AxleDef& a : axles) {
        const Vec3 p = transformPt(rot, Vec3{a.point.x, a.point.y, a.point.z});
        const Vec3 d = transformPt(rot, Vec3{a.axis.x, a.axis.y, a.axis.z});
        const Vec3 sa = transformPt(rot, Vec3{a.steerAxis.x, a.steerAxis.y, a.steerAxis.z});
        a.point = {p.x, p.y, -p.z};
        a.axis = {d.x, d.y, -d.z};
        a.steerAxis = {sa.x, sa.y, -sa.z};
    }
    outAxles = std::move(axles);
    outOrigin = {spawnTm.m[3][0], spawnTm.m[3][1], -spawnTm.m[3][2]};
    outBot = std::move(bot);
    outChassisHeight = chassisHeight;
    outTarget = {spawnTm.m[3][0], baseFloorY + chassisHeight * 0.5f, -spawnTm.m[3][2]};
    outHalf = bbMax.x > bbMin.x ? Vector3{(bbMax.x - bbMin.x) * 0.5f, (bbMax.y - bbMin.y) * 0.5f, (bbMax.z - bbMin.z) * 0.5f}
                                : Vector3{0.3f, chassisHeight * 0.5f, 0.3f};
    outYaw = std::atan2(spawnTm.m[0][2], spawnTm.m[0][0]);
    return true;
}

// One opponent slot of a match (unlimited count in Rumble/Tabletop).
struct Slot {
    int mode = 0;  // 0 empty, 1 random AI bot, 2 chosen bot, 3 custom bot
    std::string path;
    std::string displayName;
    int displayCls = -1;
    int displayTier7 = -1;
    float displayMassKg = 0.f;
    int team = 0;
    bool isAi = true;
    int spawn = 0;
    std::vector<GpuPart> gpu;
    Bot bot;
    float chassisHeight = 0.5f;
    Vector3 target{0, 0.25f, 0};
    Vector3 half{0.3f, 0.15f, 0.3f};  // chassis bounding half-extents, for the physics drop test
    float yaw = 0.f;
    std::vector<SimHull> hulls;  // body-local convex hulls (draw space)
    std::vector<AxleDef> axles;
    std::vector<BotZoneDef> zones;
    std::vector<CompCombatGeom> compCombatGeom;
    ra2fx::ChassisDeform chassisDeform;
    ra2fx::ChassisDecals chassisDecals;
    int chassisGpuIdx = -1;
    Mat4 chassisInvRot{};
    Mat4 chassisRot{};
    Vector3 origin0{0, 0, 0};                             // spawn origin in draw space
    float boundRadius = 1.8f;
    bool loaded = false;
};

static bool gUiInputBlocked = false;
static ra2::audio::AudioEngine* gUiAudio = nullptr;
static void playUiClick(float vol = 0.60f, float pitch = 1.0f) {
    if (gUiAudio && gUiAudio->isEnabled() && gUiAudio->effectiveSfxGain() > 1e-4f) {
        gUiAudio->play2D("sounds\\button_click.wav", vol, pitch, ra2::audio::AudioBus::Sfx);
    }
}

static bool uiButton(Rectangle r, const char* label, bool selected = false, bool enabled = true, int fontSize = 18) {
    const bool hov = !gUiInputBlocked && enabled && CheckCollisionPointRec(GetMousePosition(), r);
    Color bg = !enabled ? Color{30, 34, 42, 200} : selected ? Color{50, 110, 190, 240} : hov ? Color{60, 80, 115, 240} : Color{38, 48, 66, 235};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.f, selected ? Color{140, 190, 255, 255} : Color{90, 105, 130, 255});
    const int tw = MeasureText(label, fontSize);
    DrawText(label, static_cast<int>(r.x + (r.width - tw) / 2), static_cast<int>(r.y + (r.height - fontSize) / 2), fontSize,
             enabled ? RAYWHITE : GRAY);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

static std::string fitText(const std::string& s, int maxW, int fontSize) {
    if (MeasureText(s.c_str(), fontSize) <= maxW) return s;
    std::string t = s;
    while (t.size() > 3 && MeasureText((t + "...").c_str(), fontSize) > maxW) t.pop_back();
    return t + "...";
}

static bool samePath(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty() || a == "none" || b == "none") return false;
    std::error_code ec;
    return fs::equivalent(fs::path(a), fs::path(b), ec);
}

// Scrollable pick list; returns the clicked item index or -1.
static int uiPickList(Rectangle r, const char* title, const std::vector<BotEntry>& items, int& scroll, const std::string& current) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{18, 22, 28, 240});
    DrawRectangleLinesEx(r, 1.f, Color{90, 105, 130, 255});
    drawTextOutlined(title, static_cast<int>(r.x) + 10, static_cast<int>(r.y) + 8, 16, SKYBLUE);
    const int rowH = 26, top = static_cast<int>(r.y) + 34;
    const int rows = std::max(1, (static_cast<int>(r.height) - 42) / rowH);
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - static_cast<int>(GetMouseWheelMove()), 0, std::max(0, static_cast<int>(items.size()) - rows));
    if (items.empty()) drawTextOutlined("Nothing found", static_cast<int>(r.x) + 10, top + 6, 16, LIGHTGRAY);
    int clicked = -1;
    const int end = std::min(static_cast<int>(items.size()), scroll + rows);
    for (int i = scroll; i < end; ++i) {
        Rectangle row{r.x + 6, static_cast<float>(top + (i - scroll) * rowH), r.width - 12, static_cast<float>(rowH - 2)};
        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row);
        if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
        else if (samePath(items[i].path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
        drawTextOutlined(fitText(items[i].label, static_cast<int>(row.width) - 12, 15).c_str(), static_cast<int>(row.x) + 6,
                         static_cast<int>(row.y) + 4, 15, hov ? WHITE : RAYWHITE);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            clicked = i;
            playUiClick();
        }
    }
    return clicked;
}

// Bot picker grouped by team: logo, team name and catchphrase headers, then one row per robot.
static int uiBotList(Rectangle r, const char* title, const std::vector<BotEntry>& items, float& scroll, const std::string& current,
                     const std::string& assets, int anchorClass, bool useWeight7 = true) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{18, 22, 28, 240});
    DrawRectangleLinesEx(r, 1.f, Color{90, 105, 130, 255});
    drawTextOutlined(title, static_cast<int>(r.x) + 10, static_cast<int>(r.y) + 8, 16, SKYBLUE);
    const float hdrH = 56.f, rowH = 30.f;
    const Rectangle view{r.x + 1, r.y + 34, r.width - 2, r.height - 36};
    float total = 0.f;
    for (size_t i = 0; i < items.size(); ++i) total += (i == 0 || items[i].team != items[i - 1].team) ? hdrH + rowH : rowH;
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - GetMouseWheelMove() * 48.f, 0.f, std::max(0.f, total - view.height));
    int clicked = -1;
    BeginScissorMode(static_cast<int>(view.x), static_cast<int>(view.y), static_cast<int>(view.width), static_cast<int>(view.height));
    float y = view.y - scroll;
    for (size_t i = 0; i < items.size(); ++i) {
        const BotEntry& e = items[i];
        if (i == 0 || e.team != items[i - 1].team) {
            if (y + hdrH >= view.y && y <= view.y + view.height) {
                DrawRectangle(static_cast<int>(view.x), static_cast<int>(y) + 4, static_cast<int>(view.width), static_cast<int>(hdrH) - 6, Color{30, 40, 58, 255});
                const TeamInfo* ti = gAi.team(e.team);
                Texture2D lg = e.team >= 0 ? logoFor(e.team, assets) : Texture2D{};
                if (lg.id) DrawTexturePro(lg, {0, 0, static_cast<float>(lg.width), static_cast<float>(lg.height)},
                                          {view.x + 8, y + 6, 44, 44}, {0, 0}, 0.f, WHITE);
                const int tx = static_cast<int>(view.x) + 62, tw = static_cast<int>(view.width) - 72;
                drawTextOutlined(fitText(ti ? ti->name : "Other", tw, 18).c_str(), tx, static_cast<int>(y) + 9, 18, GOLD);
                if (ti) drawTextOutlined(fitText("\"" + ti->catchphrase + "\"", tw, 14).c_str(), tx, static_cast<int>(y) + 33, 14, LIGHTGRAY);
            }
            y += hdrH;
        }
        Rectangle row{view.x + 14, y, view.width - 28, rowH - 2};
        if (y + rowH >= view.y && y <= view.y + view.height) {
            const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, view);
            const bool mismatch = anchorClass >= 0 && e.cls != anchorClass;
            if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
            else if (samePath(e.path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
            const int key = entryClassKey(e, useWeight7);
            const char* cn = useWeight7
                ? (e.massKg > 0.f ? TextFormat("%s (%.0fkg)", weightTier7Short(e.tier7), e.massKg) : weightTier7Name(e.tier7))
                : className(e.cls);
            const Color cc = useWeight7 ? tier7Color(e.tier7) : classColor(e.cls);
            const int cw = MeasureText(cn, 14);
            drawTextOutlined(fitText(e.name.empty() ? e.label : e.name, static_cast<int>(row.width) - cw - 28, 17).c_str(),
                             static_cast<int>(row.x) + 8, static_cast<int>(row.y) + 5, 17, mismatch ? GRAY : WHITE);
            drawTextOutlined(cn, static_cast<int>(row.x + row.width) - cw - 8, static_cast<int>(row.y) + 7, 14, cc);
            (void)key;
            if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) clicked = static_cast<int>(i);
        }
        y += rowH;
    }
    EndScissorMode();
    // Scroll bar: drag the thumb or click the track to jump.
    const float maxScroll = std::max(0.f, total - view.height);
    if (maxScroll > 0.f) {
        const Rectangle track{r.x + r.width - 9, view.y + 2, 6, view.height - 4};
        const float thumbH = std::max(30.f, track.height * view.height / total);
        const float thumbY = track.y + (track.height - thumbH) * (scroll / maxScroll);
        DrawRectangleRec(track, Color{30, 36, 46, 255});
        DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{120, 150, 200, 255});
        static bool dragging = false;
        const Rectangle hit{track.x - 8, track.y, track.width + 16, track.height};
        if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, hit)) dragging = true;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = false;
        if (dragging) {
            const float t = std::clamp((mouse.y - track.y - thumbH * 0.5f) / (track.height - thumbH), 0.f, 1.f);
            scroll = t * maxScroll;
            clicked = -1;
        }
    }
    if (clicked >= 0) playUiClick();
    return clicked;
}

static std::string findUiFile(const fs::path& exeDir, const std::string& assets, const std::string& rel) {
    std::error_code ec;
    fs::path p1 = fs::path(assets) / "UI" / rel;
    if (fs::exists(p1, ec)) return p1.string();
    for (fs::path start : {exeDir, fs::current_path(ec)}) {
        fs::path d = start;
        for (int up = 0; up < 6 && !d.empty(); ++up) {
            fs::path a = d / "UI" / rel;
            if (fs::exists(a, ec)) return a.string();
            fs::path b = d / "Robot Arena 2 Decompiled" / "UI" / rel;
            if (fs::exists(b, ec)) return b.string();
            fs::path p = d.parent_path();
            if (p == d) break;
            d = p;
        }
    }
    return {};
}

static Texture2D uiTex(const fs::path& exeDir, const std::string& assets, const std::string& rel) {
    const std::string p = findUiFile(exeDir, assets, rel);
    return p.empty() ? Texture2D{} : loadTex(p).tex;
}

static std::vector<BotEntry> filteredBots(const std::vector<BotEntry>& src, int weightFilter, bool useWeight7 = true) {
    if (weightFilter < 0) return src;
    std::vector<BotEntry> out;
    for (const BotEntry& b : src) if (entryClassKey(b, useWeight7) == weightFilter) out.push_back(b);
    return out;
}

static void drawCementBg(Texture2D bg, float sw, float sh) {
    ClearBackground(Color{42, 44, 48, 255});
    if (bg.id) {
        DrawTexturePro(bg, {0, 0, static_cast<float>(bg.width), static_cast<float>(bg.height)},
                       {0.f, 0.f, sw, sh}, {0, 0}, 0.f, Color{215, 215, 220, 255});
    }
    DrawRectangle(0, 0, static_cast<int>(sw), 66, Color{0, 0, 0, 55});
    DrawRectangle(0, static_cast<int>(sh) - 52, static_cast<int>(sw), 52, Color{0, 0, 0, 65});
}

static bool uiRa2Button(Rectangle r, const char* label, bool selected = false, bool enabled = true, int fontSize = 18) {
    const bool hov = !gUiInputBlocked && enabled && CheckCollisionPointRec(GetMousePosition(), r);
    const Color bg = !enabled  ? Color{46, 48, 52, 225}
                   : selected  ? Color{102, 84, 184, 245}
                   : hov       ? Color{92, 96, 108, 245}
                               : Color{70, 72, 78, 240};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.f, selected ? Color{195, 185, 255, 255} : Color{26, 28, 32, 255});
    DrawLine(static_cast<int>(r.x) + 1, static_cast<int>(r.y) + 1,
             static_cast<int>(r.x + r.width) - 1, static_cast<int>(r.y) + 1,
             enabled ? Color{150, 152, 160, 140} : Color{85, 88, 92, 80});
    const int tw = MeasureText(label, fontSize);
    DrawText(label, static_cast<int>(r.x + (r.width - tw) * 0.5f), static_cast<int>(r.y + (r.height - fontSize) * 0.5f),
             fontSize, enabled ? WHITE : Color{130, 134, 140, 220});
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

static void uiCheckbox(Rectangle hit, const char* label, bool& val, Texture2D texOn, Texture2D texOff, int fontSize = 16, bool clickSfx = true) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, hit);
    const float sz = 16.f;
    const float cy = hit.y + (hit.height - sz) * 0.5f;
    Texture2D tx = val ? texOn : texOff;
    if (tx.id) {
        DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                       {hit.x, cy, sz, sz}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangle(static_cast<int>(hit.x), static_cast<int>(cy), static_cast<int>(sz), static_cast<int>(sz), Color{28, 30, 34, 255});
        DrawRectangleLines(static_cast<int>(hit.x), static_cast<int>(cy), static_cast<int>(sz), static_cast<int>(sz), hov ? WHITE : LIGHTGRAY);
        if (val) DrawText("X", static_cast<int>(hit.x) + 4, static_cast<int>(cy) + 1, 14, WHITE);
    }
    drawTextOutlined(label, static_cast<int>(hit.x + sz + 8.f), static_cast<int>(hit.y + (hit.height - fontSize) * 0.5f),
                     fontSize, hov ? WHITE : RAYWHITE);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        val = !val;
        if (clickSfx) playUiClick();
    }
}

static void drawTiledDialogBg(Texture2D pat, Rectangle r) {
    DrawRectangleRec(r, Color{58, 60, 64, 248});
    if (pat.id) {
        BeginScissorMode(static_cast<int>(r.x), static_cast<int>(r.y),
                         static_cast<int>(r.width), static_cast<int>(r.height));
        const float tw = static_cast<float>(std::max(1, pat.width));
        const float th = static_cast<float>(std::max(1, pat.height));
        for (float y = r.y; y < r.y + r.height; y += th) {
            for (float x = r.x; x < r.x + r.width; x += tw) {
                DrawTexture(pat, static_cast<int>(x), static_cast<int>(y), WHITE);
            }
        }
        EndScissorMode();
    }
    DrawRectangleLinesEx(r, 1.f, Color{12, 14, 16, 255});
    DrawRectangleLinesEx({r.x + 1.f, r.y + 1.f, r.width - 2.f, r.height - 2.f}, 1.f, Color{135, 138, 146, 175});
}

static bool uiRadio(Rectangle hit, const char* label, bool selected, Texture2D texOn, Texture2D texOff, int fontSize = 16) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, hit);
    const float sz = 16.f;
    const float cy = hit.y + (hit.height - sz) * 0.5f;
    Texture2D tx = selected ? texOn : texOff;
    if (tx.id) {
        DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                       {hit.x, cy, sz, sz}, {0, 0}, 0.f, WHITE);
    } else {
        DrawCircle(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 8.f, Color{36, 38, 42, 255});
        DrawCircleLines(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 8.f, hov ? WHITE : LIGHTGRAY);
        if (selected) DrawCircle(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 4.f, WHITE);
    }
    drawTextOutlined(label, static_cast<int>(hit.x + sz + 8.f), static_cast<int>(hit.y + (hit.height - fontSize) * 0.5f),
                     fontSize, hov ? WHITE : RAYWHITE);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

static bool uiHorizSlider(Rectangle trackHit, float& val01, bool& dragging, bool& releasedNow, Texture2D knobTex) {
    val01 = std::clamp(val01, 0.f, 1.f);
    releasedNow = false;
    const Vector2 m = GetMousePosition();
    if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, trackHit)) {
        dragging = true;
    }
    if (dragging && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        dragging = false;
        releasedNow = true;
    }
    bool changed = false;
    const float pad = 8.f;
    const float span = std::max(1.f, trackHit.width - 2.f * pad);
    if (dragging) {
        const float nv = std::clamp((m.x - (trackHit.x + pad)) / span, 0.f, 1.f);
        if (std::fabs(nv - val01) > 1e-4f) {
            val01 = nv;
            changed = true;
        }
    }
    const float ty = trackHit.y + trackHit.height * 0.5f - 3.f;
    DrawRectangleRec({trackHit.x + pad, ty, span, 6.f}, Color{16, 18, 20, 255});
    const float kx = trackHit.x + pad + val01 * span;
    if (knobTex.id) {
        DrawTexturePro(knobTex, {0, 0, static_cast<float>(knobTex.width), static_cast<float>(knobTex.height)},
                       {kx - 8.f, trackHit.y + trackHit.height * 0.5f - 14.f, 16.f, 28.f}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 12.f, 14.f, 24.f},
                         dragging ? Color{170, 174, 184, 255} : Color{135, 138, 146, 255});
        DrawRectangleLinesEx({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 12.f, 14.f, 24.f}, 1.f, BLACK);
    }
    return changed;
}

static bool uiDropdownButton(Rectangle r, const char* text, Texture2D texDown, bool open) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, r);
    DrawRectangleRec(r, Color{8, 10, 12, 250});
    DrawRectangleLinesEx(r, 1.f, (open || hov) ? Color{210, 215, 224, 255} : Color{130, 134, 142, 255});
    DrawText(text, static_cast<int>(r.x) + 8, static_cast<int>(r.y + (r.height - 15) * 0.5f), 15, Color{245, 145, 45, 255});
    const float aw = r.height - 4.f;
    const Rectangle ar{r.x + r.width - aw - 2.f, r.y + 2.f, aw, aw};
    if (texDown.id) {
        DrawTexturePro(texDown, {0, 0, static_cast<float>(texDown.width), static_cast<float>(texDown.height)},
                       ar, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec(ar, Color{90, 94, 102, 255});
        DrawRectangleLinesEx(ar, 1.f, BLACK);
        DrawText("v", static_cast<int>(ar.x + aw * 0.3f), static_cast<int>(ar.y + 1.f), 14, BLACK);
    }
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

static bool uiIntSlider(Rectangle trackHit, int& val, int minVal, int maxVal, int& dragId, int myId, Texture2D knobTex) {
    maxVal = std::max(minVal, maxVal);
    val = std::clamp(val, minVal, maxVal);
    const Vector2 m = GetMousePosition();
    if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, trackHit)) dragId = myId;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) && dragId == myId) dragId = -1;
    bool changed = false;
    const float pad = 8.f;
    const float span = std::max(1.f, trackHit.width - 2.f * pad);
    if (dragId == myId && maxVal > minVal) {
        const float t = std::clamp((m.x - (trackHit.x + pad)) / span, 0.f, 1.f);
        const int nv = minVal + static_cast<int>(std::lround(t * (maxVal - minVal)));
        if (nv != val) { val = nv; changed = true; }
    }
    const float ty = trackHit.y + trackHit.height * 0.5f - 3.f;
    DrawRectangleRec({trackHit.x + pad, ty, span, 6.f}, Color{18, 20, 24, 255});
    DrawRectangleLinesEx({trackHit.x + pad, ty, span, 6.f}, 1.f, Color{95, 100, 110, 255});
    const float frac = (maxVal > minVal) ? static_cast<float>(val - minVal) / (maxVal - minVal) : 0.f;
    const float kx = trackHit.x + pad + frac * span;
    DrawRectangleRec({trackHit.x + pad, ty, frac * span, 6.f}, Color{102, 84, 184, 220});
    if (knobTex.id) {
        DrawTexturePro(knobTex, {0, 0, static_cast<float>(knobTex.width), static_cast<float>(knobTex.height)},
                       {kx - 9.f, trackHit.y + trackHit.height * 0.5f - 10.f, 18.f, 20.f}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 10.f, 14.f, 20.f},
                         dragId == myId ? Color{160, 140, 255, 255} : Color{200, 204, 212, 255});
        DrawRectangleLinesEx({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 10.f, 14.f, 20.f}, 1.f, BLACK);
    }
    return changed;
}

static int uiArenaList(Rectangle r, const std::vector<ArenaEntry>& allArenas, const std::vector<int>& indices,
                       int currentArenaIdx, float& scroll) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{4, 5, 7, 250});
    DrawRectangleLinesEx(r, 1.f, Color{130, 134, 142, 255});
    const float rowH = 26.f;
    const float total = static_cast<float>(indices.size()) * rowH;
    const Rectangle view{r.x + 2, r.y + 4, r.width - 14, r.height - 8};
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - GetMouseWheelMove() * 44.f, 0.f, std::max(0.f, total - view.height));
    int clicked = -1;
    BeginScissorMode(static_cast<int>(view.x), static_cast<int>(view.y), static_cast<int>(view.width), static_cast<int>(view.height));
    for (size_t i = 0; i < indices.size(); ++i) {
        const int aIdx = indices[i];
        const float y = view.y + i * rowH - scroll;
        if (y + rowH < view.y || y > view.y + view.height) continue;
        Rectangle row{view.x + 2, y, view.width - 4, rowH - 2};
        const bool sel = (aIdx == currentArenaIdx);
        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, view);
        if (sel) DrawRectangleRec(row, Color{48, 52, 168, 255});
        else if (hov) DrawRectangleRec(row, Color{38, 42, 72, 220});
        DrawText(fitText(allArenas[aIdx].name, static_cast<int>(row.width) - 12, 16).c_str(),
                 static_cast<int>(row.x) + 6, static_cast<int>(row.y) + 4, 16, WHITE);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            clicked = aIdx;
            playUiClick();
        }
    }
    EndScissorMode();
    const float maxScroll = std::max(0.f, total - view.height);
    if (maxScroll > 0.f) {
        const Rectangle track{r.x + r.width - 10, view.y, 7, view.height};
        const float thumbH = std::max(26.f, track.height * view.height / total);
        const float thumbY = track.y + (track.height - thumbH) * (scroll / maxScroll);
        DrawRectangleRec(track, Color{24, 26, 32, 255});
        DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{110, 120, 145, 255});
    }
    return clicked;
}

static void drawWrappedText(const std::string& text, Rectangle area, int fontSize, Color col) {
    if (text.empty()) return;
    std::istringstream iss(text);
    std::string word, line;
    int y = static_cast<int>(area.y);
    const int lineStep = fontSize + 4;
    while (iss >> word) {
        std::string cand = line.empty() ? word : (line + " " + word);
        if (MeasureText(cand.c_str(), fontSize) > static_cast<int>(area.width) && !line.empty()) {
            if (y + fontSize > static_cast<int>(area.y + area.height)) break;
            drawTextOutlined(line.c_str(), static_cast<int>(area.x), y, fontSize, col);
            y += lineStep;
            line = word;
        } else {
            line = std::move(cand);
        }
    }
    if (!line.empty() && y + fontSize <= static_cast<int>(area.y + area.height)) {
        drawTextOutlined(line.c_str(), static_cast<int>(area.x), y, fontSize, col);
    }
}

static int drawBottomNav(float sw, float sh, Texture2D gearTex, const char* b0, bool e0,
                         const char* b1, bool e1, const char* b2, bool e2) {
    const float bw = 74.f, bh = 26.f, gap = 4.f;
    const float totalW = bw * 3.f + gap * 2.f;
    const float bx = (sw - totalW) * 0.5f;
    const float by = sh - 38.f;
    if (gearTex.id) {
        DrawTexture(gearTex, static_cast<int>(bx - gearTex.width - 6.f), static_cast<int>(by + (bh - gearTex.height) * 0.5f), WHITE);
        DrawTexture(gearTex, static_cast<int>(bx + totalW + 6.f), static_cast<int>(by + (bh - gearTex.height) * 0.5f), WHITE);
    }
    if (uiRa2Button({bx, by, bw, bh}, b0, false, e0, 15)) return 0;
    if (uiRa2Button({bx + bw + gap, by, bw, bh}, b1, false, e1, 15)) return 1;
    if (uiRa2Button({bx + 2.f * (bw + gap), by, bw, bh}, b2, false, e2, 15)) return 2;
    return -1;
}

// Locations are discovered at run time so the same build works from any folder: the viewer can sit in the
// Robot Arena 2 folder itself or in a sub-folder of it (or anywhere, with --assets).
static bool looksLikeGameRoot(const fs::path& d) {
    std::error_code ec;
    return fs::is_directory(d / "Components", ec) && fs::is_directory(d / "AI", ec) && fs::is_directory(d / "Arenas", ec);
}

struct Install {
    std::string path;
    int teams = 0, components = 0;
};

static std::string installsFile(const fs::path& exeDir) { return (exeDir / "ra2_simtest_installs.txt").string(); }

static std::vector<std::string> loadSavedInstalls(const fs::path& exeDir) {
    std::vector<std::string> out;
    std::ifstream in(installsFile(exeDir));
    for (std::string l; std::getline(in, l);) {
        while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
        if (!l.empty()) out.push_back(l);
    }
    return out;
}

static void saveInstalls(const fs::path& exeDir, const std::vector<Install>& all, const std::vector<std::string>& autoFound) {
    std::ofstream out(installsFile(exeDir));
    for (const Install& i : all)
        if (std::find(autoFound.begin(), autoFound.end(), i.path) == autoFound.end()) out << i.path << "\n";
}

// Teams = AI/Teams.txt entry count (falling back to unique AI/TeamN or Teams/TeamN folders).
// Components = unique .txt definitions across Components.cfz and loose Components/**/*.txt (falling back to subfolders).
static Install describeInstall(const fs::path& root) {
    Install in;
    in.path = root.string();
    std::error_code ec;

    // 1. Teams
    AiData tmpAi;
    const fs::path aiTeamsTxt = root / "AI" / "Teams.txt";
    if (fs::exists(aiTeamsTxt, ec) && tmpAi.loadTeamsTxt(aiTeamsTxt.string()) && !tmpAi.teams().empty()) {
        in.teams = static_cast<int>(tmpAi.teams().size());
    } else {
        auto countTeamDirs = [&](const fs::path& dir) {
            std::set<int> ids;
            for (const auto& e : fs::directory_iterator(dir, ec)) {
                if (!e.is_directory(ec)) continue;
                std::string n = e.path().filename().string();
                if (n.size() > 4 && (n.compare(0, 4, "Team") == 0 || n.compare(0, 4, "team") == 0) &&
                    std::all_of(n.begin() + 4, n.end(), [](unsigned char c) { return std::isdigit(c); })) {
                    ids.insert(std::atoi(n.c_str() + 4));
                }
            }
            return static_cast<int>(ids.size());
        };
        in.teams = countTeamDirs(root / "AI");
        if (in.teams == 0) in.teams = countTeamDirs(root / "Teams");
    }

    // 2. Components (unique normalized .txt paths across Components.cfz and loose Components/**/*.txt)
    std::set<std::string> compKeys;
    auto addCompKey = [&](std::string k) {
        for (char& c : k) {
            if (c == '/') c = '\\';
            else c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        if (k.size() >= 4 && k.compare(k.size() - 4, 4, ".txt") == 0) compKeys.insert(std::move(k));
    };
    const fs::path cfzPath = root / "Components.cfz";
    if (fs::exists(cfzPath, ec)) {
        try {
            for (const CfzEntry& ce : loadCfzFile(cfzPath.string())) addCompKey(ce.name);
        } catch (...) {
        }
    }
    const fs::path compDir = root / "Components";
    if (fs::exists(compDir, ec)) {
        for (const auto& e : fs::recursive_directory_iterator(compDir, fs::directory_options::skip_permission_denied, ec)) {
            if (!e.is_regular_file(ec)) continue;
            const std::string rel = fs::relative(e.path(), compDir, ec).generic_string();
            if (!ec) addCompKey(rel);
        }
    }
    if (!compKeys.empty()) {
        in.components = static_cast<int>(compKeys.size());
    } else if (fs::exists(compDir, ec)) {
        for (const auto& e : fs::directory_iterator(compDir, ec)) {
            if (!e.is_directory(ec)) continue;
            std::string fn = e.path().filename().string();
            std::transform(fn.begin(), fn.end(), fn.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (fn != "styles") ++in.components;
        }
    }
    return in;
}

// Every game folder we can see: the ancestors of the exe/cwd (nearest first), their immediate sub-folders (so
// side-by-side copies and mods are found), and any folders remembered from earlier drag-and-drops.
static std::vector<Install> findGameInstalls(const fs::path& exeDir, std::vector<std::string>& autoFound) {
    std::error_code ec;
    std::vector<Install> out;
    auto add = [&](const fs::path& p) {
        std::error_code e2;
        fs::path c = fs::weakly_canonical(p, e2);
        if (e2) c = p;
        std::string s = c.string();
        for (const Install& i : out) if (i.path == s) return;
        if (looksLikeGameRoot(c)) out.push_back(describeInstall(c));
    };
    for (fs::path start : {exeDir, fs::current_path(ec)}) {
        fs::path d = start;
        for (int up = 0; up < 6 && !d.empty(); ++up) {
            add(d);
            fs::path p = d.parent_path();
            if (p == d) break;
            d = p;
        }
    }
    for (fs::path start : {exeDir, fs::current_path(ec)}) {
        fs::path d = start;
        for (int up = 0; up < 4 && !d.empty(); ++up) {
            for (const auto& e : fs::directory_iterator(d, fs::directory_options::skip_permission_denied, ec))
                if (e.is_directory(ec)) add(e.path());
            fs::path p = d.parent_path();
            if (p == d) break;
            d = p;
        }
    }
    for (const Install& i : out) autoFound.push_back(i.path);
    for (const std::string& s : loadSavedInstalls(exeDir)) add(s);
    return out;
}

// Separate start-up window: choose which Robot Arena 2 install (or mod) to load. Returns the chosen path, or "" if closed.
static std::string pickInstall(std::vector<Install>& installs, const std::vector<std::string>& autoFound, const fs::path& exeDir) {
    InitWindow(960, 560, "RA2 simtest - choose a game folder");
    SetTargetFPS(60);
    int sel = 0;
    float scroll = 0;
    std::string chosen;
    const int rowH = 72, top = 90, bottom = 60;
    while (!WindowShouldClose()) {
        if (IsFileDropped()) {
            FilePathList f = LoadDroppedFiles();
            for (unsigned i = 0; i < f.count; ++i) {
                fs::path p = f.paths[i];
                std::error_code ec;
                if (!fs::is_directory(p, ec)) p = p.parent_path();
                if (looksLikeGameRoot(p)) {
                    std::string s = fs::weakly_canonical(p, ec).string();
                    auto it = std::find_if(installs.begin(), installs.end(), [&](const Install& x) { return x.path == s; });
                    if (it == installs.end()) { installs.push_back(describeInstall(s)); sel = static_cast<int>(installs.size()) - 1; }
                    else sel = static_cast<int>(it - installs.begin());
                    saveInstalls(exeDir, installs, autoFound);
                }
            }
            UnloadDroppedFiles(f);
        }
        const int viewH = GetScreenHeight() - top - bottom;
        const float maxScroll = std::max(0.f, static_cast<float>(installs.size()) * rowH - viewH);
        scroll = std::clamp(scroll - GetMouseWheelMove() * 40.f, 0.f, maxScroll);
        const Vector2 m = GetMousePosition();
        bool launch = IsKeyPressed(KEY_ENTER);
        if (IsKeyPressed(KEY_DOWN)) sel = std::min(sel + 1, static_cast<int>(installs.size()) - 1);
        if (IsKeyPressed(KEY_UP)) sel = std::max(sel - 1, 0);
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && m.y >= top && m.y < top + viewH) {
            int idx = static_cast<int>((m.y - top + scroll) / rowH);
            if (idx >= 0 && idx < static_cast<int>(installs.size())) {
                static double lastClick = 0; static int lastIdx = -1;
                if (idx == lastIdx && GetTime() - lastClick < 0.4) launch = true;
                lastClick = GetTime(); lastIdx = idx; sel = idx;
            }
        }
        const Rectangle btn{static_cast<float>(GetScreenWidth()) - 200.f, static_cast<float>(GetScreenHeight()) - 50.f, 180.f, 38.f};
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, btn)) launch = true;
        if (launch && sel >= 0 && sel < static_cast<int>(installs.size())) { chosen = installs[sel].path; break; }
        BeginDrawing();
        ClearBackground(Color{20, 22, 28, 255});
        DrawText("Multiple Robot Arena 2 folders found", 24, 18, 26, WHITE);
        DrawText("Pick one to load. Drag another game folder onto this window to add it.", 24, 54, 16, LIGHTGRAY);
        BeginScissorMode(0, top, GetScreenWidth(), viewH);
        for (int i = 0; i < static_cast<int>(installs.size()); ++i) {
            const float y = top + i * rowH - scroll;
            const Rectangle r{16, y + 4, static_cast<float>(GetScreenWidth()) - 32.f, rowH - 8.f};
            const bool hot = CheckCollisionPointRec(m, r);
            DrawRectangleRec(r, i == sel ? Color{40, 70, 120, 255} : (hot ? Color{36, 40, 52, 255} : Color{28, 31, 40, 255}));
            const fs::path p = installs[i].path;
            std::string name = p.filename().string();
            if (name.empty()) name = installs[i].path;
            DrawText(name.c_str(), 30, static_cast<int>(y) + 10, 22, WHITE);
            DrawText(TextFormat("%d teams   %d components", installs[i].teams, installs[i].components), 30, static_cast<int>(y) + 40, 16, Color{140, 200, 255, 255});
            const int w = MeasureText(installs[i].path.c_str(), 14);
            DrawText(installs[i].path.c_str(), std::max(300, GetScreenWidth() - 36 - w), static_cast<int>(y) + 42, 14, GRAY);
        }
        EndScissorMode();
        DrawRectangleRec(btn, Color{50, 120, 200, 255});
        DrawText("Load (Enter)", static_cast<int>(btn.x) + 36, static_cast<int>(btn.y) + 10, 18, WHITE);
        DrawText("Up/Down or click to select, double-click to load", 24, GetScreenHeight() - 40, 16, GRAY);
        EndDrawing();
    }
    CloseWindow();
    return chosen;
}

static std::string findDataDir(const fs::path& exeDir) {
    std::error_code ec;
    fs::path d = exeDir;
    for (int up = 0; up < 6 && !d.empty(); ++up) {
        for (const char* name : {"ra2_simtest_data"})
            if (fs::exists(d / name / "teams.tsv", ec)) return (d / name).string();
        fs::path p = d.parent_path();
        if (p == d) break;
        d = p;
    }
    return {};
}

// Shown when the game folder can't be found, instead of exiting silently.
static void showFatal(const std::string& line1, const std::string& line2) {
    InitWindow(900, 220, "RA2 simtest");
    SetTargetFPS(30);
    while (!WindowShouldClose()) {
        BeginDrawing();
        ClearBackground(Color{20, 22, 28, 255});
        DrawText(line1.c_str(), 24, 40, 22, WHITE);
        DrawText(line2.c_str(), 24, 90, 18, LIGHTGRAY);
        DrawText("Close this window to exit.", 24, 170, 16, GRAY);
        EndDrawing();
    }
    CloseWindow();
}

int main(int argc, char** argv) {
    bool wantConsoleAlloc = (std::getenv("RA2_CONSOLE") != nullptr);
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--console") == 0) wantConsoleAlloc = true;
    }
    if (wantConsoleAlloc || argc > 1) {
        attachOrAllocConsole(wantConsoleAlloc);
    }
    installCrashHandler();
    setCrashStage("init");
    if (!std::getenv("RA2_RAYLIB_LOG")) SetTraceLogLevel(LOG_WARNING);
    try {
    std::string botPath, arenaPath, assets, data, shot, outPath, cliMode;
    std::vector<std::string> botPaths;
    float shotDist = 0.f;
    float shotYaw = 35, shotPitch = 25;
    int spawnIdx = 0, headlessRuns = 1, shotStatic = 0, shotWatch = 0, cliBots = 0;
    float headlessSecs = 3.f;
    bool noChassis = false, explicitBot = false, menuShot = false, setupShot = false, setupArenaShot = false, setupRobotsShot = false;
    bool chooseShot = false, meshesShot = false, overviewShot = false, ghostShot = false, fourShot = false, dropShot = false, headless = false, untilOver = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--assets" && i + 1 < argc) assets = argv[++i];
        else if (a == "--data" && i + 1 < argc) data = argv[++i];
        else if (a == "--arena" && i + 1 < argc) arenaPath = argv[++i];
        else if (a == "--mode" && i + 1 < argc) cliMode = argv[++i];
        else if (a == "--bots" && i + 1 < argc) cliBots = std::max(2, std::atoi(argv[++i]));
        else if (a == "--spawn" && i + 1 < argc) spawnIdx = std::max(0, std::atoi(argv[++i]) - 1);
        else if (a == "--nochassis") noChassis = true;
        else if (a == "--shot" && i + 1 < argc) shot = argv[++i];
        else if (a == "--yaw" && i + 1 < argc) shotYaw = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--pitch" && i + 1 < argc) shotPitch = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--dist" && i + 1 < argc) shotDist = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--static" && i + 1 < argc) shotStatic = std::max(0, std::atoi(argv[++i]));
        else if (a == "--watch" && i + 1 < argc) shotWatch = std::max(0, std::atoi(argv[++i]));
        else if (a == "--ghost") ghostShot = true;
        else if (a == "--four") fourShot = true;
        else if (a == "--overview") overviewShot = true;
        else if (a == "--drop") dropShot = true;
        else if (a == "--headless") {
            headless = true; dropShot = true;
            if (i + 1 < argc && std::isdigit(static_cast<unsigned char>(argv[i + 1][0])))
                headlessSecs = std::max(0.1f, static_cast<float>(std::atof(argv[++i])));
        }
        else if (a == "--runs" && i + 1 < argc) headlessRuns = std::max(1, std::atoi(argv[++i]));
        else if (a == "--until-over") untilOver = true;
        else if (a == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (a == "--console") {}
        else if (a == "--meshes") meshesShot = true;
        else if (a == "--menu") menuShot = true;
        else if (a == "--setup") { menuShot = true; setupShot = true; }
        else if (a == "--setup-arena") { menuShot = true; setupShot = true; setupArenaShot = true; }
        else if (a == "--setup-robots") { menuShot = true; setupShot = true; setupRobotsShot = true; }
        else if (a == "--choose") { menuShot = true; setupShot = true; setupRobotsShot = true; chooseShot = true; }
        else { if (botPath.empty()) botPath = a; botPaths.push_back(a); explicitBot = true; }
    }

    const char* benchEnv = std::getenv("RA2_BENCH_SECS");
    const float benchSecs = benchEnv ? std::max(0.5f, static_cast<float>(std::atof(benchEnv))) : 0.f;
    if (benchSecs > 0.f) dropShot = true;
    const fs::path exeDir = fs::path(GetApplicationDirectory());
    if (assets.empty()) {
        setCrashStage("findGameInstalls");
        std::vector<std::string> autoFound;
        std::vector<Install> installs = findGameInstalls(exeDir, autoFound);
        if (installs.size() == 1 || (!installs.empty() && (!shot.empty() || headless))) assets = installs[0].path;
        else if (installs.size() > 1) {
            setCrashStage("pickInstall");
            assets = pickInstall(installs, autoFound, exeDir);
            if (assets.empty()) return 0;
        }
    }
    setCrashFile(assets.c_str());
    if (data.empty()) data = findDataDir(exeDir);
    if (assets.empty() || !looksLikeGameRoot(assets)) {
        const char* msg1 = "Couldn't find the Robot Arena 2 folder.";
        const char* msg2 = "Put this program inside your Robot Arena 2 folder (or a sub-folder of it), or run it with --assets \"<folder>\".";
        if (headless) std::fprintf(stderr, "%s\n%s\n", msg1, msg2);
        else showFatal(msg1, msg2);
        return 1;
    }
    if (data.empty()) {
        const char* msg1 = "Couldn't find the ra2_simtest_data folder.";
        const char* msg2 = "Keep the ra2_simtest_data folder next to ra2_simtest.exe.";
        if (headless) std::fprintf(stderr, "%s\n%s\n", msg1, msg2);
        else showFatal(msg1, msg2);
        return 1;
    }

    const bool direct = (explicitBot || !shot.empty() || headless || benchSecs > 0.f) && !menuShot;
    const std::string cfgPath = (exeDir / "openra2.cfg").string();
    ra2::RA2Config ra2Cfg = ra2::loadRA2ConfigFile(cfgPath);
    if (!headless) {
        std::error_code cfgEc;
        if (!fs::exists(cfgPath, cfgEc)) ra2::saveRA2ConfigFile(cfgPath, ra2Cfg);
    }
    auto applyScreenMode = [&](bool borderless) {
        if (headless) return;
        if (IsWindowState(FLAG_BORDERLESS_WINDOWED_MODE) != borderless) {
            ToggleBorderlessWindowed();
        }
    };

    Shader shader{};
    int envLoc = -1, lmLoc = -1, vcLoc = -1, alphaCutLoc = -1;
    Texture2D texSplash{};
    bool splashActive = !headless;
    if (!headless) {
        SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
        InitWindow(1280, 720, "RA2 simtest (physics)");
        SetTargetFPS(1000);
        applyScreenMode(ra2Cfg.borderless);
        shader = LoadShaderFromMemory(kVs, kFs);
        shader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(shader, "matModel");
        shader.locs[SHADER_LOC_MATRIX_VIEW] = GetShaderLocation(shader, "matView");
        shader.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(shader, "colDiffuse");
        shader.locs[SHADER_LOC_MAP_DIFFUSE] = GetShaderLocation(shader, "texture0");
        shader.locs[SHADER_LOC_MAP_OCCLUSION] = GetShaderLocation(shader, "textureLm");
        envLoc = GetShaderLocation(shader, "useEnvMap");
        lmLoc = GetShaderLocation(shader, "useLightmap");
        vcLoc = GetShaderLocation(shader, "useVertexColor");
        alphaCutLoc = GetShaderLocation(shader, "alphaCutoff");
        SetExitKey(KEY_NULL);
        texSplash = uiTex(exeDir, assets, "splash.bmp");
        if (!texSplash.id) {
            std::error_code spEc;
            const fs::path rootSplash = fs::path(assets) / "splash.bmp";
            if (fs::exists(rootSplash, spEc)) texSplash = loadTex(rootSplash.string()).tex;
        }
        if (texSplash.id) {
            SetTextureFilter(texSplash, TEXTURE_FILTER_BILINEAR);
            SetTextureWrap(texSplash, TEXTURE_WRAP_CLAMP);
        }
    }

    ra2::audio::AudioEngine audio;
    auto lastSplashSwap = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
    auto drawSplashFrame = [&](bool force) {
        if (!splashActive) return;
        if (audio.isEnabled()) audio.update(0.016f);
        const auto now = std::chrono::steady_clock::now();
        if (!force && (now - lastSplashSwap) < std::chrono::milliseconds(16)) return;
        lastSplashSwap = now;
        const float sw = static_cast<float>(GetScreenWidth());
        const float sh = static_cast<float>(GetScreenHeight());
        BeginDrawing();
        ClearBackground(BLACK);
        if (texSplash.id) {
            const float tw = static_cast<float>(texSplash.width);
            const float th = static_cast<float>(texSplash.height);
            const float scale = std::min((sw * 0.92f) / std::max(1.f, tw), (sh * 0.92f) / std::max(1.f, th));
            const float dw = std::round(tw * scale);
            const float dh = std::round(th * scale);
            DrawTexturePro(texSplash, {0.f, 0.f, tw, th},
                           {std::floor((sw - dw) * 0.5f), std::floor((sh - dh) * 0.5f), dw, dh},
                           {0.f, 0.f}, 0.f, WHITE);
        }
        EndDrawing();
    };
    drawSplashFrame(true);

    audio.init(assets, headless);
    gUiAudio = &audio;
    auto applyAudioConfig = [&](const ra2::RA2Config& c) {
        audio.setSfxGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.soundVolumeDb)));
        audio.setSfxMuted(c.soundMuted);
        audio.setMusicGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.musicVolumeDb)));
        audio.setMusicMuted(c.musicMuted);
        audio.setCrowdGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.crowdVolumeDb)));
        audio.setCrowdMuted(c.crowdMuted);
        audio.setAnnouncerGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.announcerVolumeDb)));
        audio.setAnnouncerMuted(c.announcerMuted);
    };
    applyAudioConfig(ra2Cfg);
    if (!headless && audio.isEnabled() && !direct && !ra2Cfg.musicMuted) {
        audio.playMusicFolder("Main UI", 0.42f);
    }
    drawSplashFrame(true);

    auto runWithSplash = [&](auto&& fn) {
        if (!splashActive) {
            fn();
            return;
        }
        std::atomic<bool> done{false};
        std::exception_ptr eptr;
        std::thread worker([&]() {
            try {
                fn();
            } catch (...) {
                eptr = std::current_exception();
            }
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            drawSplashFrame(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        worker.join();
        if (eptr) std::rethrow_exception(eptr);
    };

    ComponentCatalog catalog;
    setCrashStage("boot_catalog_and_ai");
    setCrashFile(assets.c_str());
    runWithSplash([&]() {
        catalog.loadTsv(data + "/component_models.tsv");
        catalog.loadStatsTsv(data + "/component_stats.tsv");
        catalog.loadCfz(assets + "/Components.cfz");
        catalog.loadStatsDir(assets + "/Components");
        try {
            if (!gAi.loadTeamsTxt(assets + "/AI/Teams.txt"))
                gAi.loadTeams(data + "/teams.tsv");
            gAi.loadBindings(data + "/bot_bindings.tsv");
            gAi.loadBindingsPy(assets + "/AI/Bindings.py");
            gAi.loadAiScripts(assets + "/AI");
        } catch (const std::exception& e) {
            std::fprintf(stderr, "warning: %s\n", e.what());
        }
    });
    if (audio.isEnabled()) {
        static constexpr const char* kPreloadCombatSfx[] = {
            "sounds\\burst_trigger.wav", "sounds\\burstmotor_fire.wav", "sounds\\air_trigger.wav",
            "sounds\\frc_generic1.wav", "sounds\\frc_generic2.wav",
            "sounds\\frc_generic4.wav", "sounds\\frc_generic5.wav",
            "sounds\\critical_hit.wav", "sounds\\zapped_1.wav", "sounds\\zapped_2.wav", "sounds\\zapped_3.wav",
            "sounds\\plastic_collision.wav",
            "sounds\\aluminum_collision.wav", "sounds\\aluminum_collision2.wav", "sounds\\aluminum_collision3.wav",
            "sounds\\steel_collision.wav", "sounds\\steel_collision2.wav",
            "sounds\\titanium_hit.wav", "sounds\\titanium_hit2.wav",
            "sounds\\rubber_collision.wav", "sounds\\rubber_collision2.wav",
            "sounds\\metal_collision_light.wav", "sounds\\button_click.wav",
            "sounds\\crowd\\med_burstcheer.wav", "sounds\\crowd\\loud_burstcheer.wav",
            "sounds\\crowd\\hitemagain.wav", "sounds\\crowd\\waytogo.wav",
            "sounds\\crowd\\boo.wav", "sounds\\crowd\\comeon.wav", "sounds\\crowd\\youmakemesick.wav",
            "sounds\\crowd\\chant.wav", "sounds\\crowd\\stompstompclap.wav",
            "sounds\\match_countdown.wav", "sounds\\match_countdown_high.wav",
            "sounds\\immobile_countdown.wav", "sounds\\start_scoring.wav"
        };
        for (const char* sfx : kPreloadCombatSfx) {
            audio.preload(sfx, 8);
            drawSplashFrame(false);
        }
    }
    ArenaScene arena;
    setCrashStage("scan_bots_and_arenas");
    setCrashFile(assets.c_str());
    std::vector<BotEntry> aiBots;
    std::vector<ArenaEntry> arenaEntries;
    std::vector<BotEntry> customBots;
    runWithSplash([&]() {
        const fs::path botCachePath = exeDir / "openra2_botcache.tsv";
        auto metaCache = loadBotMetaCache(botCachePath);
        bool cacheDirty = false;
        aiBots = scanAiBots(assets, "AI", &catalog, &metaCache, &cacheDirty);
        arenaEntries = scanArenaEntries(arenaPath, assets);
        customBots = scanAiBots(assets, "Robot Designs", &catalog, &metaCache, &cacheDirty);
        for (BotEntry& b : customBots) b.team = -1;
        if (cacheDirty) saveBotMetaCache(botCachePath, metaCache);
    });

    enum class MatchType { Deathmatch, BattleRoyal, TeamMatch, Tabletop, KingOfTheHill, Rumble };
    enum class SetupTab { GameSettings, Arena, Robots };
    MatchType matchType = MatchType::Deathmatch;
    SetupTab setupTab = SetupTab::GameSettings;
    int weightFilter = -1;
    bool useWeight7 = true;
    bool hazardsEnabled = true;
    int rumbleCount = 8;
    int maxRumbleSpawns = 8;
    int rumbleClearanceTenths = 15;
    float rumbleClearanceRadius = 1.5f;
    static constexpr int kKothLimits[] = {0, 100, 200, 300, 500};
    static constexpr const char* kKothLabels[] = {"No Limit", "100 Points", "200 Points", "300 Points", "500 Points"};
    int kothLimitIdx = 2;
    int kingZoneIdx = -1;
    botai::Vec kingZoneCenter{0.f, 0.f};
    float kingZoneY = 0.f;
    float kingZoneRadius = 2.0f;
    int kothSoleKing = -1;
    bool kothContested = false;
    float kothScoreAccum = 0.f;
    int winnerTeam = -1;

    auto lowerStr = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    const bool explicitArenaArg = !arenaPath.empty();
    if (!cliMode.empty()) {
        std::string m = lowerStr(cliMode);
        if (m == "dm" || m == "deathmatch") matchType = MatchType::Deathmatch;
        else if (m == "br" || m == "battleroyal" || m == "battle_royal") matchType = MatchType::BattleRoyal;
        else if (m == "team" || m == "teammatch" || m == "team_match") matchType = MatchType::TeamMatch;
        else if (m == "tabletop" || m == "top") matchType = MatchType::Tabletop;
        else if (m == "koth" || m == "king" || m == "kingofthehill") matchType = MatchType::KingOfTheHill;
        else if (m == "rumble") matchType = MatchType::Rumble;
    }
    auto filteredArenaIndices = [&](MatchType mt) {
        std::vector<int> out;
        for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i) {
            const ArenaEntry& a = arenaEntries[i];
            if (mt == MatchType::Tabletop && a.isTabletop) out.push_back(i);
            else if (mt == MatchType::KingOfTheHill && a.hasKingZone) out.push_back(i);
            else if ((mt == MatchType::Deathmatch || mt == MatchType::BattleRoyal || mt == MatchType::TeamMatch) && a.isDeathmatch)
                out.push_back(i);
            else if (mt == MatchType::Rumble) out.push_back(i);
        }
        if (out.empty()) for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i) out.push_back(i);
        return out;
    };
    if (arenaPath.empty() && !arenaEntries.empty()) {
        const auto idxs = filteredArenaIndices(matchType);
        arenaPath = arenaEntries[idxs[0]].path;
    } else if (!arenaPath.empty() && arenaPath != "none") {
        auto resolveArenaPath = [&](const std::string& p) {
            std::error_code ec;
            if (fs::is_regular_file(p, ec)) return p;
            fs::path cand = fs::path(assets) / p;
            if (fs::is_regular_file(cand, ec)) return cand.string();
            if (p.rfind("..\\", 0) == 0 || p.rfind("../", 0) == 0) {
                fs::path stripped = fs::path(assets) / p.substr(3);
                if (fs::is_regular_file(stripped, ec)) return stripped.string();
            }
            fs::path inArenas = fs::path(assets) / "Arenas" / p;
            if (fs::is_regular_file(inArenas, ec)) return inArenas.string();
            const std::string lp = lowerStr(p);
            for (const ArenaEntry& a : arenaEntries) {
                const fs::path ap(a.path);
                if (lowerStr(ap.filename().string()) == lp || lowerStr(ap.stem().string()) == lp) return a.path;
            }
            return p;
        };
        arenaPath = resolveArenaPath(arenaPath);
    }
    drawSplashFrame(false);
    loadArenaScene(arenaPath, assets, shader, arena);
    drawSplashFrame(false);

    botai::NavGrid arenaNavGrid;
    std::unique_ptr<ra2::sim::PhysicsWorld> arenaStaticWorld;
    std::vector<botai::NavPoint> arenaNavSpawns;
    std::vector<botai::NavGrid::DynamicObstacle> dynNavObsScratch;
    float nextDynNavStampT = -1.f;
    int lastDynElimCount = -1;
    std::atomic<int> frameRepathBudget{0};
    float arenaSpawnCx = 0.f, arenaSpawnCzDraw = 0.f;
    auto rebuildRumbleSpawns = [&]() {
        arena.startPoints = arena.stockStartPoints;
        arena.startFloorY = arena.stockStartFloorY;
        arena.startHasFloor = arena.stockStartHasFloor;
        if (!arena.colVerts.empty() && arenaStaticWorld) {
            const float clearanceR = rumbleClearanceRadius;
            constexpr float rumbleMaxR = 48.f;
            std::vector<botai::NavPoint> seeded = arenaNavSpawns;
            const struct Pass { float spacing; float flatR; } passes[] = {
                {2.50f, clearanceR},
                {2.15f, std::max(1.15f, clearanceR * 0.85f)},
                {1.85f, std::max(1.00f, clearanceR * 0.72f)},
            };
            for (const Pass& ps : passes) {
                if (seeded.size() >= 512) break;
                const auto extraSpawns = arenaNavGrid.computeRumbleSpawns(
                    seeded, ps.spacing, ps.flatR,
                    [&](float x, float y, float z) {
                        // Cylinder [y + 0.20m .. y + 1.05m], radius `ps.flatR` must not clip any wall, fence, rim bumper, or overhang.
                        return !arenaStaticWorld->hasStaticOverlapCylinder({x, y + 0.625f, z}, ps.flatR, 0.425f);
                    },
                    rumbleMaxR);
                if (extraSpawns.size() > seeded.size()) seeded = extraSpawns;
            }
            for (size_t k = arenaNavSpawns.size(); k < seeded.size() && arena.startPoints.size() < 512; ++k) {
                const auto& np = seeded[k];
                const float dx = arenaSpawnCx - np.x, dz = arenaSpawnCzDraw - np.z;
                const float ang = (dx * dx + dz * dz > 1e-4f) ? std::atan2(dx, -dz) : 0.f;
                Mat4 tm = rotationAxisAngle({0, 1, 0}, ang);
                tm.m[3][0] = np.x;
                tm.m[3][1] = np.y;
                tm.m[3][2] = -np.z;
                arena.startPoints.push_back(tm);
                arena.startFloorY.push_back(np.y);
                arena.startHasFloor.push_back(true);
            }
        }
        maxRumbleSpawns = std::clamp(static_cast<int>(arena.startPoints.size()), 2, 512);
        rumbleCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
        if (std::getenv("RA2_DBGNAV")) {
            std::fprintf(stderr, "[NAV] stockSpawns=%zu rumbleCap=%d clearance=%.1fm\n",
                         arena.stockStartPoints.size(), maxRumbleSpawns, rumbleClearanceRadius);
        }
    };
    auto buildArenaNavAndSpawns = [&]() {
        arena.startPoints = arena.stockStartPoints;
        arena.startFloorY = arena.stockStartFloorY;
        arena.startHasFloor = arena.stockStartHasFloor;
        arenaNavGrid.clear();
        arenaStaticWorld.reset();
        arenaNavSpawns.clear();
        arenaSpawnCx = 0.f;
        arenaSpawnCzDraw = 0.f;
        kingZoneIdx = -1;
        kingZoneCenter = {0.f, 0.f};
        kingZoneY = arena.hasFloorY ? arena.floorY : 0.f;
        kingZoneRadius = 2.0f;
        for (size_t zi = 0; zi < arena.zones.size(); ++zi) {
            const auto& z = arena.zones[zi];
            if (lowerStr(z.name).find("king") == std::string::npos || z.xyz.size() < 9) continue;
            float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
            for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                x0 = std::min(x0, z.xyz[k]);     x1 = std::max(x1, z.xyz[k]);
                y0 = std::min(y0, z.xyz[k + 1]); y1 = std::max(y1, z.xyz[k + 1]);
                z0 = std::min(z0, z.xyz[k + 2]); z1 = std::max(z1, z.xyz[k + 2]);
            }
            kingZoneIdx = static_cast<int>(zi);
            kingZoneCenter = {(x0 + x1) * 0.5f, (z0 + z1) * 0.5f};
            kingZoneY = y0;
            kingZoneRadius = std::max(1.2f, 0.5f * std::max(x1 - x0, z1 - z0));
            break;
        }
        if (!arena.colVerts.empty()) {
            arenaStaticWorld = std::make_unique<ra2::sim::PhysicsWorld>();
            arenaStaticWorld->addStaticMesh(arena.colVerts, arena.colIdx);
            arenaNavSpawns.reserve(arena.stockStartPoints.size());
            for (size_t i = 0; i < arena.stockStartPoints.size(); ++i) {
                const Mat4& sp = arena.stockStartPoints[i];
                const float fy = (i < arena.stockStartFloorY.size() && arena.stockStartHasFloor[i])
                                 ? arena.stockStartFloorY[i] : sp.m[3][1];
                arenaNavSpawns.push_back({sp.m[3][0], fy, -sp.m[3][2]});
                arenaSpawnCx += sp.m[3][0];
                arenaSpawnCzDraw += -sp.m[3][2];
            }
            if (!arenaNavSpawns.empty()) { arenaSpawnCx /= arenaNavSpawns.size(); arenaSpawnCzDraw /= arenaNavSpawns.size(); }
            float minX = 1e9f, minY = 1e9f, minZ = 1e9f, maxX = -1e9f, maxY = -1e9f, maxZ = -1e9f;
            if (arena.finiteColVertCount >= 9) {
                const size_t lim = std::min(arena.finiteColVertCount, arena.colVerts.size());
                for (size_t k = 0; k + 2 < lim; k += 3) {
                    minX = std::min(minX, arena.colVerts[k]);
                    maxX = std::max(maxX, arena.colVerts[k]);
                    minY = std::min(minY, arena.colVerts[k + 1]);
                    maxY = std::max(maxY, arena.colVerts[k + 1]);
                    minZ = std::min(minZ, arena.colVerts[k + 2]);
                    maxZ = std::max(maxZ, arena.colVerts[k + 2]);
                }
            } else {
                for (size_t k = 0; k + 2 < arena.colVerts.size(); k += 3) {
                    minY = std::min(minY, arena.colVerts[k + 1]);
                    maxY = std::max(maxY, arena.colVerts[k + 1]);
                }
                if (!arenaNavSpawns.empty()) {
                    for (const auto& sp : arenaNavSpawns) {
                        minX = std::min(minX, sp.x);
                        maxX = std::max(maxX, sp.x);
                        minZ = std::min(minZ, sp.z);
                        maxZ = std::max(maxZ, sp.z);
                    }
                    minX -= 25.f; maxX += 25.f;
                    minZ -= 25.f; maxZ += 25.f;
                } else {
                    minX = -25.f; maxX = 25.f;
                    minZ = -25.f; maxZ = 25.f;
                }
            }
            if (!arenaNavSpawns.empty()) {
                float maxStockR = 0.f;
                for (const auto& sp : arenaNavSpawns) {
                    maxStockR = std::max(maxStockR, std::hypot(sp.x - arenaSpawnCx, sp.z - arenaSpawnCzDraw));
                }
                const float navHalf = std::max(60.f, maxStockR + 25.f);
                minX = std::max(minX, arenaSpawnCx - navHalf);
                maxX = std::min(maxX, arenaSpawnCx + navHalf);
                minZ = std::max(minZ, arenaSpawnCzDraw - navHalf);
                maxZ = std::min(maxZ, arenaSpawnCzDraw + navHalf);
                if (maxX <= minX) { minX = arenaSpawnCx - 25.f; maxX = arenaSpawnCx + 25.f; }
                if (maxZ <= minZ) { minZ = arenaSpawnCzDraw - 25.f; maxZ = arenaSpawnCzDraw + 25.f; }
            }
            std::vector<botai::HazardBox3D> navHazards;
            if (hazardsEnabled) {
                for (const auto& z : arena.zones) {
                    if (lowerStr(z.name).find("king") != std::string::npos) continue;
                    if (z.xyz.size() < 9) continue;
                    float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
                    for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                        x0 = std::min(x0, z.xyz[k]);     x1 = std::max(x1, z.xyz[k]);
                        y0 = std::min(y0, z.xyz[k + 1]); y1 = std::max(y1, z.xyz[k + 1]);
                        z0 = std::min(z0, z.xyz[k + 2]); z1 = std::max(z1, z.xyz[k + 2]);
                    }
                    if (x1 <= x0 || z1 <= z0) continue;
                    bool coversAllSpawns = arena.stockStartPoints.size() >= 2;
                    for (const auto& sp : arena.stockStartPoints) {
                        const float sx = sp.m[3][0], sz = -sp.m[3][2];
                        if (sx < x0 || sx > x1 || sz < z0 || sz > z1) { coversAllSpawns = false; break; }
                    }
                    if (!coversAllSpawns) navHazards.push_back({x0, y0, z0, x1, y1, z1});
                }
            }
            const auto mapHaz = hazardsEnabled ? botai::NavGrid::loadMapHazardCells(arenaPath)
                                               : std::vector<std::pair<float, float>>{};
            const float buildDeathY = arena.hasExplicitDeathY ? arena.deathY : -1e6f;
            arenaNavGrid.build(
                minX, maxX, minY, maxY, minZ, maxZ, buildDeathY, arenaNavSpawns, navHazards, mapHaz,
                [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                    std::vector<botai::NavHit> out;
                    for (const auto& h : arenaStaticWorld->raycastStaticAll({x0, y0, z0}, {x1, y1, z1}))
                        out.push_back({h.point.y, h.normal.y, h.normal.x, h.normal.z});
                    return out;
                },
                [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                    return arenaStaticWorld->raycastStaticWall({x0, y0, z0}, {x1, y1, z1}, 0.55f);
                });
            if (!arena.hasExplicitDeathY && !arenaNavGrid.nodes.empty()) {
                float minReachY = 1e9f;
                for (const auto& nd : arenaNavGrid.nodes) {
                    if (nd.reachable) minReachY = std::min(minReachY, nd.y);
                }
                if (minReachY < 1e8f) {
                    arena.floorY = minReachY;
                    arena.hasFloorY = true;
                    arena.deathY = minReachY - 3.0f;
                }
            }
            if (std::getenv("RA2_DBGNAV")) {
                std::fprintf(stderr, "[NAV] nodes=%zu multiLayerCols=%d sloped=%d hazards=%d deathY=%.2f\n",
                             arenaNavGrid.nodes.size(), arenaNavGrid.multiLayerCols, arenaNavGrid.slopedNodes,
                             arenaNavGrid.hazardNodes, arena.deathY);
            }
        }
        rebuildRumbleSpawns();
    };
    runWithSplash([&]() { buildArenaNavAndSpawns(); });

    std::vector<Slot> slots(2);
    slots[0].isAi = false;
    std::mt19937 rng{std::random_device{}()};
    auto syncSlotMeta = [&](int i) {
        Slot& s = slots[i];
        s.displayName.clear();
        s.displayCls = -1;
        s.displayTier7 = -1;
        s.displayMassKg = 0.f;
        if (s.mode == 0 || s.path.empty()) return;
        for (const auto& b : aiBots) {
            if (b.path == s.path) {
                s.displayName = b.name.empty() ? b.label : b.name;
                s.displayCls = b.cls;
                s.displayTier7 = b.tier7;
                s.displayMassKg = b.massKg;
                return;
            }
        }
        for (const auto& b : customBots) {
            if (b.path == s.path) {
                s.displayName = b.name.empty() ? b.label : b.name;
                s.displayCls = b.cls;
                s.displayTier7 = b.tier7;
                s.displayMassKg = b.massKg;
                return;
            }
        }
        s.displayName = readBotName(s.path);
        if (s.displayName.empty()) s.displayName = fs::path(s.path).stem().string();
        s.displayCls = classOf(s.path);
        s.displayTier7 = (s.displayCls == 0) ? 2 : (s.displayCls == 1) ? 3 : (s.displayCls == 2) ? 4 : -1;
    };
    auto unloadAllSlots = [&]() {
        for (Slot& s : slots) { unloadGpuParts(s.gpu); s.chassisDeform.clear(); s.chassisDecals.clear(); s.chassisGpuIdx = -1; s.loaded = false; }
    };
    auto loadSlot = [&](int i) {
        Slot& s = slots[i];
        unloadGpuParts(s.gpu);
        s.chassisDeform.clear();
        s.chassisDecals.clear();
        s.chassisGpuIdx = -1;
        s.loaded = false;
        setCrashBot(i, (s.mode != 0 && !s.path.empty()) ? s.path.c_str() : "");
        if (s.mode == 0 || s.path.empty()) return;
        syncSlotMeta(i);
        setCrashStage("loadSlot");
        setCrashFile(s.path.c_str());
        s.loaded = loadBotScene(s.path, catalog, assets, shader, arena, s.spawn, s.gpu, s.bot, s.chassisHeight, s.target, s.half, s.yaw, s.hulls, s.origin0, s.axles, s.zones, &s.compCombatGeom, &s.chassisDeform, &s.chassisGpuIdx, &s.chassisInvRot, &s.chassisRot, &s.chassisDecals);
        if (s.loaded) {
            float maxR = std::hypot(s.half.x, std::hypot(s.half.y, s.half.z));
            const float midY = s.chassisHeight * 0.5f;
            for (const SimHull& h : s.hulls) {
                for (size_t hi = 0; hi + 2 < h.xyz.size(); hi += 3) {
                    const float dy = h.xyz[hi + 1] - midY;
                    maxR = std::max(maxR, std::hypot(h.xyz[hi], std::hypot(dy, h.xyz[hi + 2])));
                }
            }
            s.boundRadius = std::max(1.5f, maxR + 0.75f);
        }
    };
    auto loadAllActiveSlots = [&]() {
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        int nextSp = 0;
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (slots[i].mode == 0 || slots[i].path.empty()) { unloadGpuParts(slots[i].gpu); slots[i].loaded = false; continue; }
            slots[i].spawn = nextSp++ % nSpawns;
            loadSlot(i);
            if (!headless && texSplash.id) drawSplashFrame(false);
        }
    };
    auto botClassKeyByPath = [&](const std::string& p) {
        for (const BotEntry& b : aiBots) if (b.path == p) return entryClassKey(b, useWeight7);
        for (const BotEntry& b : customBots) if (b.path == p) return entryClassKey(b, useWeight7);
        const int sc = classOf(p);
        if (!useWeight7) return sc;
        return (sc == 0) ? 2 : (sc == 1) ? 3 : (sc == 2) ? 4 : -1;
    };
    auto anchorClass = [&](int i) {
        if (weightFilter >= 0) return weightFilter;
        for (int j = 0; j < i && j < static_cast<int>(slots.size()); ++j)
            if (slots[j].mode != 0 && !slots[j].path.empty()) return botClassKeyByPath(slots[j].path);
        return -1;
    };
    auto reroll = [&](int i, bool strictFilter = false) {
        if (aiBots.empty()) return;
        const int cls = strictFilter ? weightFilter : anchorClass(i);
        std::vector<const BotEntry*> cands;
        std::vector<int> counts;
        int minCount = std::numeric_limits<int>::max();
        for (const BotEntry& b : aiBots) {
            if (cls >= 0 && entryClassKey(b, useWeight7) != cls) continue;
            int cnt = 0;
            for (int j = 0; j < static_cast<int>(slots.size()); ++j)
                if (j != i && slots[j].mode != 0 && slots[j].path == b.path) ++cnt;
            cands.push_back(&b);
            counts.push_back(cnt);
            if (cnt < minCount) minCount = cnt;
        }
        std::vector<const BotEntry*> best;
        for (size_t k = 0; k < cands.size(); ++k)
            if (counts[k] == minCount) best.push_back(cands[k]);
        if (!best.empty()) {
            slots[i].path = best[rng() % best.size()]->path;
            syncSlotMeta(i);
        }
    };
    auto refreshRandoms = [&]() {
        std::vector<int> toRoll;
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (slots[i].mode != 1) continue;
            if (weightFilter >= 0 && botClassKeyByPath(slots[i].path) != weightFilter) {
                slots[i].path.clear();
                toRoll.push_back(i);
            }
        }
        for (int i : toRoll) reroll(i, true);
    };
    for (size_t i = 0; i < slots.size(); ++i) slots[i].spawn = static_cast<int>(i);

    enum class Scr { Main, Setup, Match } screen = Scr::Main;
    enum class PickMode { None, Arena, Bot, Custom } pick = PickMode::None;
    int pickSlot = 0;
    float botScroll = 0.f, arenaScroll = 0.f, robotListScroll = 0.f;
    int activeSliderId = -1;
    bool quit = false;
    if (botPath.empty()) {
        if (aiBots.empty()) {
            splashActive = false;
            if (!headless && texSplash.id) { UnloadTexture(texSplash); texSplash = {}; }
            CloseWindow();
            return 1;
        }
        botPath = aiBots[0].path;
    }

    auto resetOverview = [&]() {};  // declared below after computeOverview
    Vector3 overviewTarget{0, 0.25f, 0};
    float overviewDist = 8.f;
    auto computeOverview = [&]() {
        const size_t n = arena.startPoints.size();
        if (n == 0) { overviewTarget = {0, 0.25f, 0}; overviewDist = 6.f; return; }
        float cx = 0, cy = 0, cz = 0;
        for (size_t i = 0; i < n; ++i) { cx += arena.startPoints[i].m[3][0]; cz += arena.startPoints[i].m[3][2]; cy += arena.startFloorY[i]; }
        cx /= n; cy /= n; cz /= n;
        float r = 0;
        for (size_t i = 0; i < n; ++i) r = std::max(r, std::hypot(arena.startPoints[i].m[3][0] - cx, arena.startPoints[i].m[3][2] - cz));
        overviewTarget = {cx, cy + 0.3f, -cz};
        overviewDist = std::max(8.f, r * 2.8f + 4.f);
    };
    computeOverview();

    int focus = (direct && !overviewShot && benchSecs <= 0.f) ? 0 : -1;
    float yaw = shot.empty() ? 35.f : shotYaw, pitch = shot.empty() ? 25.f : shotPitch;
    float dist = focus >= 0 ? 3.4f : overviewDist;
    if (shotDist > 0.f) dist = shotDist;
    enum class CamMode { Orbit, Static, Watch, Driver, Cinematic, Free } camMode = CamMode::Orbit;
    int staticCamIdx = 0, watchCamIdx = 0;
    float camDistSmooth = dist;
    Vector3 watchTarget{0, 0.25f, 0};
    float watchFovSmooth = 45.f;
    bool watchInit = false;
    ra2::cam::DriverCameraState driverCam;
    ra2::cam::CinematicDirector cinematicCam;
    ra2::cam::FreeCameraState freeCam;
    bool freeCursorLocked = false;
    bool freeMouselook = true;
    int freeCursorSkipFrames = 0;
    Vector3 lastCamPos{0.f, 6.f, 10.f}, lastCamTarget{0.f, 0.f, 0.f};
    std::string camToastText;
    float camToastT = 0.f;
    std::vector<ra2::cam::BotKinematics> camBotsScratch;
    const bool autoDrive = std::getenv("RA2_AUTODRIVE") != nullptr;
    auto showCamToast = [&](const std::string& msg) {
        camToastText = msg;
        camToastT = 2.6f;
    };
    auto syncFreeCursor = [&](bool wantLocked) {
        if (headless) { freeCursorLocked = false; return; }
        if (wantLocked == freeCursorLocked) return;
        if (wantLocked) {
            DisableCursor();
            freeCursorLocked = true;
            freeCursorSkipFrames = 2;
        } else {
            EnableCursor();
            freeCursorLocked = false;
            freeCursorSkipFrames = 0;
        }
    };
    if (shotStatic > 0 && shotStatic <= static_cast<int>(arena.staticCams.size())) {
        camMode = CamMode::Static;
        staticCamIdx = shotStatic - 1;
    } else if (shotWatch > 0 && shotWatch <= static_cast<int>(arena.watchCams.size())) {
        camMode = CamMode::Watch;
        watchCamIdx = shotWatch - 1;
    }
    auto applyFocus = [&](int f) {
        camMode = CamMode::Orbit;
        focus = f;
        if (f != -2) { dist = f < 0 ? overviewDist : 3.4f; camDistSmooth = dist; }
    };
    bool autoOrbit = false;
    auto applyDefaultCamera = [&]() {
        const std::string dc = ra2::RA2Config::normalizeCameraName(ra2Cfg.defaultCamera);
        if (dc == "static" && !arena.staticCams.empty()) {
            camMode = CamMode::Static;
            staticCamIdx = 0;
            autoOrbit = false;
            return;
        }
        if (dc == "watch" && !arena.watchCams.empty()) {
            camMode = CamMode::Watch;
            watchCamIdx = 0;
            watchInit = false;
            autoOrbit = false;
            return;
        }
        const bool playerAtStart = !slots.empty() && slots[0].loaded && !slots[0].isAi && !autoDrive;
        if (dc == "driver") {
            camMode = CamMode::Driver;
            driverCam.reset();
            driverCam.setTarget(playerAtStart ? 0 : -1);
            autoOrbit = false;
            return;
        }
        if (dc == "cinematic") {
            camMode = CamMode::Cinematic;
            cinematicCam.reset();
            autoOrbit = false;
            return;
        }
        if (!shot.empty() || overviewShot || benchSecs > 0.f) {
            applyFocus(overviewShot ? -1 : (direct ? 0 : -1));
            autoOrbit = false;
            return;
        }
        if (playerAtStart) {
            applyFocus(0);
            dist = 4.2f;
            camDistSmooth = dist;
            pitch = 24.f;
        } else {
            applyFocus(-2);
            pitch = 28.f;
        }
        autoOrbit = false;
    };
    int hudMode = 0;
    Vector3 frameTarget{0, 0, 0};
    bool frameInit = false;
    bool slot0Ai = (benchSecs > 0.f);
    auto clampRumbleSlots = [&]() {
        if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
            rumbleCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
            if (static_cast<int>(slots.size()) > rumbleCount) {
                unloadAllSlots();
                slots.resize(rumbleCount);
                if (pickSlot >= rumbleCount) { pick = PickMode::None; pickSlot = 0; }
                robotListScroll = 0.f;
            }
        }
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        for (size_t i = 0; i < slots.size(); ++i) slots[i].spawn = static_cast<int>(i) % nSpawns;
    };
    auto setArena = [&](int idx) {
        if (arenaEntries.empty()) return;
        idx = (idx % static_cast<int>(arenaEntries.size()) + static_cast<int>(arenaEntries.size())) % static_cast<int>(arenaEntries.size());
        if (!loadArenaScene(arenaEntries[idx].path, assets, shader, arena)) return;
        arenaPath = arenaEntries[idx].path;
        if (audio.isEnabled()) audio.update(0.016f);
        buildArenaNavAndSpawns();
        if (audio.isEnabled()) audio.update(0.016f);
        unloadAllSlots();
        clampRumbleSlots();
        computeOverview();
        staticCamIdx = 0; watchCamIdx = 0; watchInit = false;
        applyFocus(-1);
    };
    auto applyMatchType = [&](MatchType mt, bool keepArena = false) {
        matchType = mt;
        if (!keepArena && !arenaEntries.empty()) {
            const auto idxs = filteredArenaIndices(mt);
            int curIdx = -1;
            for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i)
                if (samePath(arenaEntries[i].path, arenaPath)) { curIdx = i; break; }
            if (std::find(idxs.begin(), idxs.end(), curIdx) == idxs.end()) setArena(idxs[0]);
        }
        int targetCount = 2;
        if (mt == MatchType::Deathmatch) targetCount = 2;
        else if (mt == MatchType::BattleRoyal || mt == MatchType::KingOfTheHill || mt == MatchType::TeamMatch) targetCount = 4;
        else {
            if (cliBots >= 2) rumbleCount = std::clamp(cliBots, 2, maxRumbleSpawns);
            targetCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
        }
        const bool wasSlot0Ai = !slots.empty() ? slots[0].isAi : slot0Ai;
        unloadAllSlots();
        slots.resize(targetCount);
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        for (int i = 0; i < targetCount; ++i) {
            slots[i].spawn = i % nSpawns;
            slots[i].isAi = (i == 0) ? wasSlot0Ai : true;
            slots[i].team = (mt == MatchType::TeamMatch) ? (i < targetCount / 2 ? 0 : 1) : i;
            if (mt == MatchType::BattleRoyal || mt == MatchType::KingOfTheHill) {
                if (i < 2 && (slots[i].mode == 0 || slots[i].path.empty())) { slots[i].mode = 1; reroll(i, true); }
            } else {
                if (slots[i].mode == 0 || slots[i].path.empty()) { slots[i].mode = 1; reroll(i, true); }
            }
            syncSlotMeta(i);
        }
        robotListScroll = 0.f;
        pick = PickMode::None;
    };
    if (direct) {
        auto resolveBotPath = [&](const std::string& p) {
            std::error_code ec;
            if (fs::exists(p, ec)) return p;
            fs::path cand = fs::path(assets) / p;
            if (fs::exists(cand, ec)) return cand.string();
            if (p.rfind("..\\", 0) == 0 || p.rfind("../", 0) == 0) {
                fs::path stripped = fs::path(assets) / p.substr(3);
                if (fs::exists(stripped, ec)) return stripped.string();
            }
            return p;
        };
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        if (!cliMode.empty()) applyMatchType(matchType, explicitArenaArg);
        if (botPaths.size() > 1) {
            const int cnt = std::max(static_cast<int>(botPaths.size()), (cliBots >= 2 ? std::min(cliBots, maxRumbleSpawns) : 0));
            if (cnt > static_cast<int>(slots.size())) slots.resize(cnt);
            for (size_t i = 0; i < botPaths.size(); ++i) {
                slots[i].mode = 2; slots[i].path = resolveBotPath(botPaths[i]);
                slots[i].spawn = (spawnIdx + static_cast<int>(i)) % nSpawns;
                slots[i].team = (matchType == MatchType::TeamMatch) ? (static_cast<int>(i) < cnt / 2 ? 0 : 1) : static_cast<int>(i);
                slots[i].isAi = (i > 0) || headless || slot0Ai;
            }
            for (int i = static_cast<int>(botPaths.size()); i < static_cast<int>(slots.size()); ++i) {
                if (slots[i].mode == 0 || slots[i].path.empty()) { slots[i].mode = 1; reroll(i, true); }
                slots[i].team = (matchType == MatchType::TeamMatch) ? (i < cnt / 2 ? 0 : 1) : i;
                slots[i].isAi = true;
            }
            loadAllActiveSlots();
            for (size_t i = 0; i < botPaths.size(); ++i)
                if (!slots[i].loaded) { if (!headless) CloseWindow(); return 1; }
        } else if (explicitBot) {
            if (fourShot) { matchType = MatchType::BattleRoyal; applyMatchType(matchType, true); }
            else if (cliBots >= 2 && (matchType == MatchType::Rumble || matchType == MatchType::Tabletop)) {
                rumbleCount = std::clamp(cliBots, 2, maxRumbleSpawns);
                applyMatchType(matchType, true);
            }
            slots[0].mode = 2; slots[0].path = resolveBotPath(botPath); slots[0].spawn = spawnIdx % nSpawns;
            if (fourShot || !cliMode.empty()) {
                for (size_t i = 1; i < slots.size(); ++i) { slots[i].mode = 1; reroll(static_cast<int>(i), true); }
            } else {
                for (size_t i = 1; i < slots.size(); ++i) slots[i].mode = 0;
            }
            loadAllActiveSlots();
            if (!slots[0].loaded) { if (!headless) CloseWindow(); return 1; }
        } else {
            applyMatchType(matchType, explicitArenaArg);
            loadAllActiveSlots();
        }
        if (shotStatic <= 0 && shotWatch <= 0) applyDefaultCamera();
        screen = Scr::Match;
    } else {
        applyMatchType(matchType, explicitArenaArg);
        if (setupShot) screen = Scr::Setup;
        if (setupArenaShot) setupTab = SetupTab::Arena;
        if (setupRobotsShot) setupTab = SetupTab::Robots;
        if (chooseShot) {
            if (slots.size() < 3) slots.resize(3);
            pick = PickMode::Bot; pickSlot = 2;
        }
    }
    (void)resetOverview;
    bool showControls = false;
    bool showPauseMenu = false;
    bool showOptions = false;
    bool optionsFromPause = false;
    int optionsTab = 0;  // 0: Video, 1: Audio
    ra2::RA2Config draftCfg = ra2Cfg;
    bool optScreenDrop = false, optCamDrop = false;
    bool dragSfxVol = false, dragMusVol = false, dragCrowdVol = false, dragAnnVol = false;
    bool musicPreviewActive = false;
    float musicPreviewT = 0.f;
    constexpr float kMusicPreviewBaseVol = 0.55f;
    constexpr float kMusicPreviewHoldSecs = 1.0f;
    constexpr float kMusicPreviewFadeSecs = 0.8f;
    auto stopMusicPreview = [&]() {
        if (musicPreviewActive) {
            audio.stopMusic();
            musicPreviewActive = false;
            musicPreviewT = 0.f;
        }
    };
    auto openOptions = [&](bool fromPause) {
        draftCfg = ra2Cfg;
        showOptions = true;
        optionsFromPause = fromPause;
        optScreenDrop = optCamDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
        stopMusicPreview();
    };
    auto cancelOptions = [&]() {
        stopMusicPreview();
        if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
        applyAudioConfig(ra2Cfg);
        showOptions = false;
        optScreenDrop = optCamDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
    };
    auto commitOptions = [&]() {
        stopMusicPreview();
        if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
        ra2Cfg = draftCfg;
        applyAudioConfig(ra2Cfg);
        applyScreenMode(ra2Cfg.borderless);
        ra2::saveRA2ConfigFile(cfgPath, ra2Cfg);
        showOptions = false;
        optScreenDrop = optCamDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
    };
    bool showChassis = !noChassis;
    bool showMeshes = meshesShot;
    enum class ElimReason { None, Immobile, RingOut, Destroyed };
    bool matchOver = false, timeUp = false;
    int winnerSlot = -1;
    ElimReason lastElimReason = ElimReason::None;
    std::vector<std::string> recentElims;
    static constexpr int kTimeLimits[] = {0, 60, 120, 180, 240, 300, 600, 900, 1200};
    static constexpr const char* kTimeLabels[] = {"No Limit", "1:00", "2:00", "3:00", "4:00", "5:00", "10:00", "15:00", "20:00"};
    int timeLimitIdx = 3;  // 3:00 default
    float matchElapsed = 0.f;
    enum class MatchPhase { Intro, Countdown, Fighting };
    MatchPhase matchPhase = MatchPhase::Fighting;
    float introTimer = 0.f;
    float introDuration = 5.5f;
    std::string introMusicTrack;
    float countdownRem = 0.f;
    int countdownLastSec = 4;
    bool matchEndAnnounced = false;
    ra2::audio::AnnouncerQueue announcerQueue;
    auto beginMatchCountdown = [&](bool fromIntro) {
        matchPhase = MatchPhase::Countdown;
        countdownRem = 3.0f;
        countdownLastSec = 4;
        if (fromIntro) {
            announcerQueue.clear();
            audio.stopAnnouncer();
            if (!musicPreviewActive && audio.isMusicPlaying() && !audio.isMusicFolderActive("Main UI")) {
                audio.stopMusic();
            }
            applyDefaultCamera();
        }
    };
    static constexpr float kTimeScales[] = {0.25f, 0.5f, 1.f, 2.f, 4.f, 8.f};
    static constexpr const char* kTimeScaleLabels[] = {"0.25x", "0.5x", "1x", "2x", "4x", "8x"};
    int timeScaleIdx = 2;  // 1x default
    std::unique_ptr<ra2::sim::PhysicsWorld> physics;
    struct Drive {
        ra2::sim::PhysicsWorld::ConstraintId hinge = -1;
        ra2::sim::PhysicsWorld::WheelId wheel = -1;
        ra2::sim::PhysicsWorld::BurstId burst = -1;
        ra2::sim::PhysicsWorld::ConstraintId slider = -1;
        ra2::sim::PhysicsWorld::PistonId piston = -1;
        int comp;
        float speed, gain;
        bool freewheel;
        float stroke = 0.f;
        bool isSteering = false;
        int bodyIdx = -1;
        bool detached = false;
        int parentBodyIdx = 0;
        bool isServo = false;
        std::string motorSound;
        std::string fireSound;
        float lastThrottle = 0.f;
        std::vector<int> wheelComps;
        ra2::sim::PhysicsWorld::BurstState lastBurstState = ra2::sim::PhysicsWorld::BurstState::Idle;
        ra2::sim::PhysicsWorld::BurstState lastPistonState = ra2::sim::PhysicsWorld::BurstState::Idle;
        ra2::sim::PhysicsWorld::BurstState lastAudioBurstState = ra2::sim::PhysicsWorld::BurstState::Idle;
        ra2::sim::PhysicsWorld::BurstState lastAudioPistonState = ra2::sim::PhysicsWorld::BurstState::Idle;
        struct CompiledLink {
            int sigIdx = -1;
            float sign = 1.f;
            std::uint8_t pairId = 0;
            std::uint8_t role = 0;  // 0:pos(CW/Ext) 1:neg(CCW/Ret) 2:fire 3:fwd 4:back 5:steerLeft 6:steerRight
        };
        std::vector<CompiledLink> compiledLinks;
        int numPairs = 0;
    };
    struct BotSimState {
        ra2::sim::BodyId dropBody = ra2::sim::kInvalidBody;
        std::vector<ra2::sim::BodyId> simBodies;
        std::vector<int> axleIdx, bodyOfComp;
        std::map<std::pair<int, int>, int> steerBodyIdx, steerMountBody;
        struct SteerVisualRoll {
            ra2::sim::PhysicsWorld::WheelId wheel = -1;
            int steerComp = -1;
            ra2::sim::V3 pivot{}, axis{};
        };
        std::vector<SteerVisualRoll> steerRolls;
        std::vector<int> partSteerRoll;
        std::vector<Drive> drives;
        std::unique_ptr<botai::Brain> brain;
        std::string spinTrigger = "Spin";
        std::string whipZone;
        bool isPoker = false;
        std::vector<std::string> pokerTriggers;
        int pokerTrigIdx = 0;
        float pokerCooldown = 0.f;
        std::vector<ra2::sim::PhysicsWorld::ZoneId> botZoneIds;
        float immobileT = 0.f, immobileR = 0.f, turned = 0.f;
        bool invertible = false;
        Vector3 anchor{};
        bool anchorSet = false;
        bool eliminated = false;
        float elimAge = 0.f;
        ElimReason elimReason = ElimReason::None;
        std::vector<int> writeOff;
        int kothPoints = 0;
        ra2::combat::BotCombatState combat;
        std::vector<int> hullBodyIdx;
        float minChildMass = 1.f;
        bool prevWhipping = false;
        float prevTurn = 0.f;
        bool prevInZone = false;
        float lastImpactSfxT = -1.f;
        float lastChassisSfxT = -1.f;
        float lastBumpSfxT = -1.f;
        int lastImmobileBeepSec = -1;
        // Precomputed AI & control bindings (zero per-tick heap allocations / string scans)
        bool aiInitialized = false;
        bool hasAiDrive = false;
        float nfx = 0.f, nfz = -1.f;
        float driveSign = 1.f, steerSign = 1.f;
        int sigSize = 65;
        std::vector<int> ctrlFwdIdxs, ctrlTurnIdxs, ctrlFireIdxs, ctrlSpinIdxs, ctrlSrimechIdxs, ctrlWhipIdxs;
        struct AiZoneRuleState {
            std::vector<int> zoneIdxs;
            std::vector<int> ctrlIdxs;
            float reloadSecs = 0.f;
            float cooldown = 0.f;
            int rrIdx = 0;
        };
        std::vector<AiZoneRuleState> aiZoneRules;
        struct AiFireLink {
            int comp = -1;
            int idx = -1;
            int trigOrder = -1;
            bool hasMatchingZone = false;
            std::vector<int> zoneIdxs;
        };
        std::vector<AiFireLink> aiFireLinks;
        std::vector<float> cmdSignals;
        std::uint32_t aiRngState = 1u;
        // Precomputed render grouping & per-frame body transforms (M3/M4-safe: parts stay independent)
        std::vector<int> partBodyIdx;
        std::vector<std::vector<int>> opaqueByBody;
        std::vector<std::array<float, 16>> bodyMatrices;
        std::vector<bool> bodyValid;
        bool visible = true;
    };
    std::vector<BotSimState> sim;
    struct DebrisPartRef {
        int slotIdx = -1;
        int gpuIdx = -1;
        std::array<float, 16> relMat{};
    };
    struct DebrisBody {
        ra2::sim::BodyId body = ra2::sim::kInvalidBody;
        float boundRadius = 1.0f;
        std::vector<DebrisPartRef> parts;
    };
    std::vector<DebrisBody> debrisBodies;
    static constexpr size_t kDebrisPerBot = 64;
    ra2fx::ParticlePool particles;
    ra2fx::DamagePopupPool dmgPopups;
    ra2fx::ElectricArcPool electricArcs;
    size_t decalFlushCursor = 0;
    float smokeEmitAcc = 0.f;
    float arenaEmitterAcc = 0.f;
    float flameDmgAcc = 0.f;
    std::uint32_t smokeTickIdx = 0;
    std::vector<ra2::sim::PhysicsWorld::ZoneId> arenaZoneIds;
    std::vector<ra2::sim::BodyId> arenaDynBodies;
    std::vector<ra2::sim::BodyId> arenaStaticSubBodies;
    ra2::sim::BodyId arenaStaticBody = ra2::sim::kInvalidBody;
    std::vector<std::array<float, 16>> arenaDynMats;
    std::vector<botai::HazardZone> arenaHazards;
    std::string lastZoneMsg;
    float lastZoneMsgT = 0.f;

    struct PendingScriptDmg { int bot = -1, comp = 0; float amt = 0.f; ra2::sim::V3 hit{}; };
    struct PendingScriptZap { int bot = -1, arcs = 10; float dur = 3.f; };
    struct SimArenaScriptHost final : ra2::script::ArenaScriptHost {
        std::unique_ptr<ra2::sim::PhysicsWorld>& physics;
        ArenaScene& arena;
        std::vector<ra2::sim::PhysicsWorld::ZoneId>& arenaZoneIds;
        std::vector<ra2::sim::BodyId>& arenaDynBodies;
        std::vector<ra2::sim::BodyId>& arenaStaticSubBodies;
        ra2::sim::BodyId& arenaStaticBody;
        std::vector<BotSimState>& sim;
        std::vector<Slot>& slots;
        ra2::audio::AudioEngine& audio;
        const std::string& assets;
        const fs::path& exeDir;
        const MatchType& matchType;
        const bool& matchOver;
        const bool& showControls;
        const bool& showPauseMenu;
        const bool& showOptions;
        const float& matchElapsed;

        std::unordered_map<std::string, ra2::sim::PhysicsWorld::ConstraintId> hingeCache;
        std::vector<std::string> soundTags;
        struct ScriptSfxEntry {
            std::string path;
            bool threeD = false;
            ra2::sim::V3 pos{};
            ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
            bool active = false;
            float baseGain = 0.55f;
        };
        std::vector<ScriptSfxEntry> scriptSounds;
        std::vector<PendingScriptDmg> pendingDmg;
        std::vector<PendingScriptZap> pendingZaps;
        std::vector<std::pair<int, int>> pendingPts;
        std::vector<int> pendingElims;

        SimArenaScriptHost(std::unique_ptr<ra2::sim::PhysicsWorld>& ph, ArenaScene& ar,
                           std::vector<ra2::sim::PhysicsWorld::ZoneId>& az,
                           std::vector<ra2::sim::BodyId>& ad, std::vector<ra2::sim::BodyId>& asub,
                           ra2::sim::BodyId& asb,
                           std::vector<BotSimState>& sm,
                           std::vector<Slot>& sl, ra2::audio::AudioEngine& au,
                           const std::string& as, const fs::path& ex, const MatchType& mt,
                           const bool& mo, const bool& sc, const bool& spm, const bool& so,
                           const float& me)
            : physics(ph), arena(ar), arenaZoneIds(az), arenaDynBodies(ad), arenaStaticSubBodies(asub),
              arenaStaticBody(asb), sim(sm), slots(sl),
              audio(au), assets(as), exeDir(ex), matchType(mt), matchOver(mo), showControls(sc),
              showPauseMenu(spm), showOptions(so), matchElapsed(me) {}

        static std::string lowStr(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }
        std::vector<std::string> moduleSearchRoots() const override {
            std::vector<std::string> roots;
            if (!assets.empty()) roots.push_back(assets);
            std::error_code ec;
            for (const fs::path& cand : {exeDir, exeDir.parent_path(), exeDir.parent_path().parent_path(),
                                         fs::path(assets).parent_path() / "Robot Arena 2 Decompiled"}) {
                if (!cand.empty() && fs::is_directory(cand / "Arenas", ec)) {
                    const std::string cs = cand.string();
                    if (std::find(roots.begin(), roots.end(), cs) == roots.end()) roots.push_back(cs);
                }
            }
            return roots;
        }
        std::string resolveAssetPath(const std::string& relPath) const override {
            std::string n = relPath;
            for (char& c : n) if (c == '\\') c = '/';
            std::error_code ec;
            for (const std::string& r : moduleSearchRoots()) {
                fs::path p1 = fs::path(r) / n;
                if (fs::is_regular_file(p1, ec)) return p1.string();
                fs::path p2 = fs::path(r) / "Arenas" / n;
                if (fs::is_regular_file(p2, ec)) return p2.string();
            }
            return {};
        }
        ra2::sim::BodyId findArenaBody(const std::string& name) const override {
            const std::string ln = lowStr(name);
            for (size_t i = 0; i < arena.dynBodies.size() && i < arenaDynBodies.size(); ++i) {
                if (lowStr(arena.dynBodies[i].name) == ln) return arenaDynBodies[i];
            }
            for (size_t i = 0; i < arena.staticSubBodies.size() && i < arenaStaticSubBodies.size(); ++i) {
                if (lowStr(arena.staticSubBodies[i].name) == ln) return arenaStaticSubBodies[i];
            }
            return ra2::sim::kInvalidBody;
        }
        void setBodyPinned(ra2::sim::BodyId body, bool pinned) override {
            if (physics) physics->setBodyPinned(body, pinned);
        }
        void setBodyActive(ra2::sim::BodyId body, bool active) override {
            if (physics) physics->setBodyActive(body, active);
        }
        void setBodySubMaterial(ra2::sim::BodyId body, const ra2::sim::PhysicsWorld::ArenaSubMaterial& mat) override {
            if (physics) physics->setArenaBodySubMaterial(body, mat);
        }
        int registerSoundTag(const std::string& relPath) override {
            if (relPath.empty()) return -1;
            std::string norm = relPath;
            for (char& c : norm) if (c == '/') c = '\\';
            const std::string ln = lowStr(norm);
            for (size_t i = 0; i < soundTags.size(); ++i) {
                if (lowStr(soundTags[i]) == ln) return static_cast<int>(i);
            }
            soundTags.push_back(std::move(norm));
            return static_cast<int>(soundTags.size()) - 1;
        }
        ra2::sim::PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& hingeName) override {
            if (!physics) return -1;
            const std::string ln = lowStr(hingeName);
            auto it = hingeCache.find(ln);
            if (it != hingeCache.end()) return it->second;
            for (const GmfHinge& hg : arena.hinges) {
                if (lowStr(hg.name) != ln) continue;
                ra2::sim::BodyId ba = findArenaBody(hg.b1);
                ra2::sim::BodyId bb = findArenaBody(hg.b2);
                const bool reversedStatic = (bb == ra2::sim::kInvalidBody && ba != ra2::sim::kInvalidBody);
                if (reversedStatic) std::swap(ba, bb);
                if (bb == ra2::sim::kInvalidBody || ba == bb) break;
                const ra2::sim::V3 pt = ra2::script::ra2PointToPhys({hg.point.x, hg.point.y, hg.point.z});
                ra2::sim::V3 ax = ra2::script::ra2AxisToPhys({hg.axis.x, hg.axis.y, hg.axis.z});
                float lo = hg.minLimit;
                float hi = hg.maxLimit;
                if (reversedStatic) {
                    ax = {-ax.x, -ax.y, -ax.z};
                    std::swap(lo, hi);
                    lo = -lo;
                    hi = -hi;
                }
                const std::string& childName = reversedStatic ? hg.b1 : hg.b2;
                bool negAxisB = false;
                for (const auto& d : arena.dynBodies) {
                    if (lowStr(d.name) == lowStr(childName)) {
                        const Mat4& tm = d.gmfTm;
                        const float bx = hg.axis.x * tm.m[0][0] + hg.axis.y * tm.m[0][1] + hg.axis.z * tm.m[0][2];
                        const float by = hg.axis.x * tm.m[1][0] + hg.axis.y * tm.m[1][1] + hg.axis.z * tm.m[1][2];
                        const float bz = hg.axis.x * tm.m[2][0] + hg.axis.y * tm.m[2][1] + hg.axis.z * tm.m[2][2];
                        negAxisB = (bx < -0.5f || by < -0.5f || bz < -0.5f);
                        break;
                    }
                }
                const auto cid = physics->addArenaHinge(ba, bb, pt, ax, hg.isLimited, lo, hi, hg.friction, negAxisB);
                const std::string& staticParentName = reversedStatic ? hg.b2 : hg.b1;
                if (cid >= 0 && ba == ra2::sim::kInvalidBody && !staticParentName.empty() &&
                    arenaStaticBody != ra2::sim::kInvalidBody) {
                    physics->disableBodyPairCollision(arenaStaticBody, bb);
                }
                hingeCache[ln] = cid;
                return cid;
            }
            return -1;
        }
        ra2::sim::PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string& b1, const std::string& b2,
            ra2::sim::V3 physAxis, float loLimit, float hiLimit, float initOffset) override {
            if (!physics) return -1;
            const ra2::sim::BodyId ba = findArenaBody(b1);
            const ra2::sim::BodyId bb = findArenaBody(b2);
            if (bb == ra2::sim::kInvalidBody || ba == bb) return -1;
            const auto cid = physics->addArenaPrismatic(ba, bb, physAxis, loLimit, hiLimit, initOffset);
            if (cid >= 0 && ba == ra2::sim::kInvalidBody && !b1.empty() &&
                arenaStaticBody != ra2::sim::kInvalidBody) {
                physics->disableBodyPairCollision(arenaStaticBody, bb);
            }
            return cid;
        }
        void setHingePower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) override {
            if (physics) physics->setArenaHingePower(c, v, g);
        }
        void setHingeDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) override {
            if (physics) physics->setArenaHingeDirection(c, d);
        }
        void setHingeLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) override {
            if (physics) physics->setArenaHingeLock(c, l);
        }
        void setHingeAutoLocks(ra2::sim::PhysicsWorld::ConstraintId c, bool mn, bool mx) override {
            if (physics) physics->setArenaHingeAutoLocks(c, mn, mx);
        }
        void setHingeLimits(ra2::sim::PhysicsWorld::ConstraintId c, float lo, float hi) override {
            if (physics) physics->setArenaHingeLimits(c, lo, hi);
        }
        void applyHingeTorque(ra2::sim::PhysicsWorld::ConstraintId c, float t) override {
            if (physics) physics->applyArenaHingeTorque(c, t);
        }
        void setPrismaticPower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) override {
            if (physics) physics->setArenaPrismaticPower(c, v, g);
        }
        void setPrismaticDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) override {
            if (physics) physics->setArenaPrismaticDirection(c, d);
        }
        void setPrismaticLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) override {
            if (physics) physics->setArenaPrismaticLock(c, l);
        }
        void setPrismaticAutoLock(ra2::sim::PhysicsWorld::ConstraintId c, bool a) override {
            if (physics) physics->setArenaPrismaticAutoLock(c, a);
        }
        void applyPrismaticForce(ra2::sim::PhysicsWorld::ConstraintId c, float f) override {
            if (physics) physics->applyArenaPrismaticForce(c, f);
        }
        void registerZoneCallback(const std::string& zoneName, int callbackId) override {
            const std::string ln = lowStr(zoneName);
            for (auto& z : arena.zones) {
                if (lowStr(z.name) == ln) z.callbackId = callbackId;
            }
        }
        std::vector<int> getRobotsInZone(const std::string& zoneName) const override {
            if (!physics) return {};
            const std::string ln = lowStr(zoneName);
            std::vector<int> res;
            for (size_t i = 0; i < arena.zones.size() && i < arenaZoneIds.size(); ++i) {
                if (lowStr(arena.zones[i].name) != ln) continue;
                for (int grp : physics->zoneOccupants(arenaZoneIds[i])) {
                    if (grp >= 0 && grp < static_cast<int>(sim.size())) {
                        const int oneBased = grp + 1;
                        if (std::find(res.begin(), res.end(), oneBased) == res.end()) res.push_back(oneBased);
                    }
                }
            }
            return res;
        }
        std::vector<int> getActivePlayers() const override {
            std::vector<int> res;
            for (size_t i = 0; i < slots.size(); ++i) {
                if (slots[i].loaded) res.push_back(static_cast<int>(i));
            }
            return res;
        }
        bool isMatchOver() const override { return matchOver; }
        bool isMatchPaused() const override { return showControls || showPauseMenu || showOptions; }
        bool isEliminated(int botIdx) const override {
            return botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || sim[botIdx].eliminated;
        }
        bool isDefeated(int botIdx) const override { return isEliminated(botIdx); }
        void eliminatePlayer(int botIdx) override {
            if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) pendingElims.push_back(botIdx);
        }
        void addPoints(int botIdx, int pts) override {
            if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) pendingPts.emplace_back(botIdx, pts);
        }
        ra2::sim::V3 getBotLocationPhys(int botIdx) const override {
            if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) ||
                sim[botIdx].dropBody == ra2::sim::kInvalidBody) return {};
            return physics->position(sim[botIdx].dropBody);
        }
        float getBotHeadingRad(int botIdx) const override {
            if (botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 0.f;
            return std::atan2(-sim[botIdx].nfx, -sim[botIdx].nfz);
        }
        float getBotWeightKg(int botIdx) const override {
            if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 0.f;
            float sum = 0.f;
            for (ra2::sim::BodyId bid : sim[botIdx].simBodies) {
                if (bid != ra2::sim::kInvalidBody) sum += physics->ra2Mass(bid);
            }
            return sum;
        }
        float getBotCompHealthRatio(int botIdx, int compIdx) const override {
            if (botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 1.f;
            const auto& cs = sim[botIdx].combat.comps;
            if (compIdx < 0 || compIdx >= static_cast<int>(cs.size())) return 1.f;
            return std::clamp(cs[compIdx].curHp / std::max(1.f, cs[compIdx].maxHp), 0.f, 1.f);
        }
        std::string getGameTypeName() const override {
            switch (matchType) {
                case MatchType::KingOfTheHill: return "KING OF THE HILL";
                case MatchType::BattleRoyal:
                case MatchType::Rumble: return "BATTLE ROYAL";
                case MatchType::TeamMatch: return "TEAM MATCH";
                case MatchType::Tabletop: return "TABLETOP";
                case MatchType::Deathmatch:
                default: return "DEATHMATCH";
            }
        }
        float getTimeElapsedSec() const override { return matchElapsed; }
        void applyBotDamage(int botIdx, int compIdx, float amount, ra2::sim::V3 physHitPt) override {
            if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) {
                pendingDmg.push_back({botIdx, compIdx, amount, physHitPt});
            }
        }
        void applyBotForce(int botIdx, ra2::sim::V3 physForce) override {
            if (physics && botIdx >= 0 && botIdx < static_cast<int>(sim.size()) &&
                sim[botIdx].dropBody != ra2::sim::kInvalidBody) {
                physics->applyBodyWorldForce(sim[botIdx].dropBody, physForce);
            }
        }
        void applyBotZap(int botIdx, int arcCount, float durationSec) override {
            if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) {
                pendingZaps.push_back({botIdx, arcCount, durationSec});
            }
        }
        bool raycastBots(ra2::sim::V3 physFrom, ra2::sim::V3 physTo,
                         int& outBotIdx, int& outCompIdx, ra2::sim::V3& outPhysPt) const override {
            if (!physics) return false;
            const auto hit = physics->raycastBots(physFrom, physTo);
            if (hit.botSlot < 0) return false;
            outBotIdx = hit.botSlot;
            outCompIdx = hit.compIndex;
            outPhysPt = hit.point;
            return true;
        }
        int createSound(const std::string& relPath, bool threeD, ra2::sim::V3 physPos) override {
            std::string p = relPath;
            for (char& c : p) if (c == '/') c = '\\';
            scriptSounds.push_back({std::move(p), threeD, physPos, ra2::audio::AudioEngine::kInvalidLoop, false, threeD ? 0.55f : 0.35f});
            return static_cast<int>(scriptSounds.size());
        }
        void playSound(int handle) override {
            if (!audio.isEnabled() || isMatchPaused() || handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            const auto& e = scriptSounds[handle - 1];
            if (e.threeD) audio.play3D(e.path, {e.pos.x, e.pos.y, e.pos.z}, 0.72f, 1.f, 6.f, 55.f);
            else audio.play2D(e.path, 0.55f, 1.f, ra2::audio::AudioBus::Sfx);
        }
        void loopSound(int handle) override {
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.active = true;
            e.baseGain = e.threeD ? 0.55f : 0.35f;
            if (!audio.isEnabled() || isMatchPaused()) return;
            if (e.loopId == ra2::audio::AudioEngine::kInvalidLoop) {
                e.loopId = audio.createLoop(e.path, 0.f, ra2::audio::AudioBus::Sfx);
            }
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                if (e.threeD) audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, e.baseGain, 1.f, 6.f, 55.f);
                else audio.setLoopState(e.loopId, true, e.baseGain, 1.f, 0.5f);
            }
        }
        void stopSound(int handle) override {
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.active = false;
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
            }
        }
        void removeSound(int handle) override {
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.active = false;
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.destroyLoop(e.loopId);
                e.loopId = ra2::audio::AudioEngine::kInvalidLoop;
            }
        }
        void fadeInSound(int handle, int volMb, int ms) override {
            (void)ms;
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.baseGain = std::clamp(std::pow(10.f, static_cast<float>(volMb) / 2000.f) * 0.5f, 0.05f, 0.85f);
            e.active = true;
            if (!audio.isEnabled() || isMatchPaused()) return;
            if (e.loopId == ra2::audio::AudioEngine::kInvalidLoop) {
                e.loopId = audio.createLoop(e.path, 0.f, ra2::audio::AudioBus::Sfx);
            }
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                if (e.threeD) audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, e.baseGain, 1.f, 6.f, 55.f);
                else audio.setLoopState(e.loopId, true, e.baseGain, 1.f, 0.5f);
            }
        }
        void fadeOutSound(int handle, int ms) override {
            (void)ms;
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.active = false;
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
            }
        }
        void setSoundVolume(int handle, int volMb, int ms) override {
            (void)ms;
            if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
            auto& e = scriptSounds[handle - 1];
            e.baseGain = std::clamp(std::pow(10.f, static_cast<float>(volMb) / 2000.f) * 0.5f, 0.f, 0.85f);
            e.active = (e.baseGain > 1e-3f);
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                if (!audio.isEnabled() || isMatchPaused() || !e.active) {
                    audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
                } else if (e.threeD) {
                    audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, e.baseGain, 1.f, 6.f, 55.f);
                } else {
                    audio.setLoopState(e.loopId, true, e.baseGain, 1.f, 0.5f);
                }
            }
        }
        void updateLoops(bool activeMatch, bool paused, float timeScale) {
            const float pitch = std::clamp(timeScale, 0.25f, 2.0f);
            const bool allowPlay = audio.isEnabled() && activeMatch && !paused;
            for (auto& e : scriptSounds) {
                if (allowPlay && e.active) {
                    if (e.loopId == ra2::audio::AudioEngine::kInvalidLoop) {
                        e.loopId = audio.createLoop(e.path, 0.f, ra2::audio::AudioBus::Sfx);
                    }
                    if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                        if (e.threeD) audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, e.baseGain, pitch, 6.f, 55.f);
                        else audio.setLoopState(e.loopId, true, e.baseGain, pitch, 0.5f);
                    }
                } else if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.setLoopState(e.loopId, false, 0.f, pitch, 0.5f);
                }
            }
        }
        void destroyAll() {
            for (auto& e : scriptSounds) {
                if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(e.loopId);
                    e.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
            scriptSounds.clear();
            hingeCache.clear();
            soundTags.clear();
            pendingDmg.clear();
            pendingZaps.clear();
            pendingPts.clear();
            pendingElims.clear();
        }
    };
    SimArenaScriptHost arenaScriptHost{
        physics, arena, arenaZoneIds, arenaDynBodies, arenaStaticSubBodies, arenaStaticBody, sim, slots, audio,
        assets, exeDir, matchType, matchOver, showControls, showPauseMenu, showOptions, matchElapsed};
    ra2::script::ArenaScriptRuntime arenaScript;
    auto shutdownArenaScript = [&]() {
        arenaScript.shutdown();
        arenaScriptHost.destroyAll();
    };
    constexpr float kImmobileGrace = 5.f, kImmobileCountdown = 10.f;
    const fs::path uiCommon = fs::path(assets) / "UI" / "common";
    Texture2D texWarn = headless ? Texture2D{} : loadTex((uiCommon / "immobility_warning.tga").string()).tex;
    Texture2D texOut = headless ? Texture2D{} : loadTex((uiCommon / "immobile.tga").string()).tex;
    Texture2D texElim = headless ? Texture2D{} : loadTex((uiCommon / "eliminated.tga").string()).tex;
    Texture2D texDestroyed = headless ? Texture2D{} : uiTex(exeDir, assets, "common/controlboard_destroyed.tga");
    auto elimTagFor = [&](const BotSimState& st) -> const Texture2D& {
        if (st.elimReason == ElimReason::RingOut && texElim.id) return texElim;
        if (st.elimReason == ElimReason::Destroyed) {
            if (texDestroyed.id) return texDestroyed;
            if (texElim.id) return texElim;
        }
        return texOut.id ? texOut : texElim;
    };
    Texture2D texStatusMeter = headless ? Texture2D{} : uiTex(exeDir, assets, "common/status_meters.tga");
    Texture2D texStatusMeterGray{};
    if (!headless && texStatusMeter.id) {
        Image gi = LoadImageFromTexture(texStatusMeter);
        Color* px = LoadImageColors(gi);
        if (px) {
            for (int pi = 0; pi < gi.width * gi.height; ++pi) {
                const uint8_t lum = static_cast<uint8_t>(0.299f * px[pi].r + 0.587f * px[pi].g + 0.114f * px[pi].b);
                px[pi] = Color{lum, lum, lum, px[pi].a};
            }
            Image grayImg{px, gi.width, gi.height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
            texStatusMeterGray = LoadTextureFromImage(grayImg);
            UnloadImageColors(px);
        }
        UnloadImage(gi);
    }
    Texture2D texGreenBar = headless ? Texture2D{} : uiTex(exeDir, assets, "common/greenbar.bmp");
    Texture2D texBlueBar = headless ? Texture2D{} : uiTex(exeDir, assets, "common/bluebar.bmp");
    Texture2D texRedBar = headless ? Texture2D{} : uiTex(exeDir, assets, "common/redbar.bmp");
    Texture2D texWhiteBar = headless ? Texture2D{} : uiTex(exeDir, assets, "common/whitebar.bmp");
    Texture2D texGreenDot = headless ? Texture2D{} : uiTex(exeDir, assets, "common/greendot.bmp");
    Texture2D texYellowDot = headless ? Texture2D{} : uiTex(exeDir, assets, "common/yellowdot.bmp");
    Texture2D texRedDot = headless ? Texture2D{} : uiTex(exeDir, assets, "common/reddot.bmp");
    drawSplashFrame(false);
    Texture2D texCement = headless ? Texture2D{} : uiTex(exeDir, assets, "common/cement_background.bmp");
    Texture2D texLogo = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/ra2_logo.tga");
    Texture2D texMainCard = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop.tga");
    Texture2D texSide1 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side1.tga");
    Texture2D texSide2 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side2.tga");
    Texture2D texSide3 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side3.tga");
    drawSplashFrame(false);
    Texture2D texBarUL = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_UL.tga");
    Texture2D texBarUR = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_UR.tga");
    Texture2D texBarLL = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_LL.tga");
    Texture2D texBarLR = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_LR.tga");
    for (Texture2D bt : {texBarUL, texBarUR, texBarLL, texBarLR}) {
        if (bt.id) SetTextureWrap(bt, TEXTURE_WRAP_CLAMP);
    }
    Texture2D texGear = headless ? Texture2D{} : uiTex(exeDir, assets, "common/little_gear.tga");
    Texture2D texChkOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/checkbox_checked.tga");
    Texture2D texChkOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/checkbox_unchecked.tga");
    Texture2D texSlider = headless ? Texture2D{} : uiTex(exeDir, assets, "common/slider_h.tga");
    Texture2D texDialogPat = headless ? Texture2D{} : uiTex(exeDir, assets, "common/dialog_pattern1.bmp");
    drawSplashFrame(false);
    Texture2D texOptVidOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_video_bc.bmp");
    Texture2D texOptVidOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_video_bn.bmp");
    Texture2D texOptAudOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_audio_bc.bmp");
    Texture2D texOptAudOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_audio_bn.bmp");
    Texture2D texRadioOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/radio_checked.tga");
    Texture2D texRadioOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/radio_unchecked.tga");
    Texture2D texDownArrow = headless ? Texture2D{} : uiTex(exeDir, assets, "common/downarrow.bmp");
    Texture2D texWashers = headless ? Texture2D{} : uiTex(exeDir, assets, "common/junk_washers.tga");
    Texture2D texBolt = headless ? Texture2D{} : uiTex(exeDir, assets, "common/junk_bolt.tga");
    Texture2D texSampleArena = headless ? Texture2D{} : uiTex(exeDir, assets, "exhibition/sample_arena.bmp");
    drawSplashFrame(false);
    Texture2D texModeCard[5] = {};
    if (!headless) {
        texModeCard[0] = uiTex(exeDir, assets, "exhibition/deathmatch.bmp");
        texModeCard[1] = uiTex(exeDir, assets, "exhibition/battleroyal.bmp");
        texModeCard[2] = uiTex(exeDir, assets, "exhibition/teams.bmp");
        texModeCard[3] = uiTex(exeDir, assets, "exhibition/tabletop.bmp");
        texModeCard[4] = uiTex(exeDir, assets, "exhibition/kingofthehill.bmp");
    }
    drawSplashFrame(false);
    Texture2D texWeightBtn[4] = {};
    Texture2D texCtrlBg{}, texCtrlAnalog{}, texCtrlSwitch{}, texCtrlButton{};
    if (!headless) {
        texWeightBtn[0] = uiTex(exeDir, assets, "exhibition/allclasses_button.bmp");
        texWeightBtn[1] = uiTex(exeDir, assets, "exhibition/lightweight_button.bmp");
        texWeightBtn[2] = uiTex(exeDir, assets, "exhibition/mediumweight_button.bmp");
        texWeightBtn[3] = uiTex(exeDir, assets, "exhibition/heavyweight_button.bmp");
        texCtrlBg = uiTex(exeDir, assets, "botlab/wiring_controller.tga");
        texCtrlAnalog = uiTex(exeDir, assets, "botlab/ctrl_analog.bmp");
        texCtrlSwitch = uiTex(exeDir, assets, "botlab/ctrl_switch.bmp");
        texCtrlButton = uiTex(exeDir, assets, "botlab/ctrl_button.bmp");
    }
    drawSplashFrame(false);
    Texture2D texParticles[static_cast<size_t>(ra2fx::ParticleTex::Count)] = {};
    if (!headless && !assets.empty()) {
        static constexpr const char* kParticleFiles[static_cast<size_t>(ra2fx::ParticleTex::Count)] = {
            "spark.tga", "smoke.tga", "smoke2.tga", "smoke3.tga",
            "metal.tga", "metalplate.tga", "metalslice.tga", "metal_nutbolt.tga",
            "rubber.tga", "rubberslice.tga", "flame.tga",
        };
        const fs::path pDir = fs::path(assets) / "Arenas" / "particles";
        for (size_t pi = 0; pi < static_cast<size_t>(ra2fx::ParticleTex::Count); ++pi) {
            texParticles[pi] = loadTex((pDir / kParticleFiles[pi]).string()).tex;
            if (texParticles[pi].id) SetTextureWrap(texParticles[pi], TEXTURE_WRAP_CLAMP);
            drawSplashFrame(false);
        }
    }
    std::map<std::string, ra2fx::DecalBitmap> decalBitmaps;
    if (!headless && !assets.empty()) {
        static constexpr const char* kDecalFiles[] = {
            "batter01.tga", "batter02.tga", "pierce01.tga", "pierce02.tga",
            "single_slash.tga", "double_slash.tga", "fire.tga",
        };
        const fs::path dDir = fs::path(assets) / "Arenas" / "decals";
        for (const char* dfn : kDecalFiles) {
            std::ifstream f((dDir / dfn).string(), std::ios::binary);
            if (!f) continue;
            std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            ra2fx::DecalBitmap bmp;
            if (ra2fx::DecalBitmap::decodeTga(bytes, false, bmp)) decalBitmaps[dfn] = std::move(bmp);
            drawSplashFrame(false);
        }
    }
    splashActive = false;
    if (!headless && texSplash.id) {
        UnloadTexture(texSplash);
        texSplash = {};
    }
    auto lower = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    auto bodyFor = [&](int slot, const GpuPart& g) -> ra2::sim::BodyId {
        if (slot < 0 || slot >= static_cast<int>(sim.size())) return ra2::sim::kInvalidBody;
        const auto& st = sim[slot];
        const int comp = g.comp;
        if (comp < 0 || comp >= static_cast<int>(st.bodyOfComp.size())) return st.dropBody;
        int idx = (g.onAxle && st.axleIdx[comp] >= 0) ? st.axleIdx[comp] : st.bodyOfComp[comp];
        if (g.steerHub >= 0) {
            auto it = st.steerBodyIdx.find({comp, g.steerHub});
            if (it != st.steerBodyIdx.end() && it->second >= 0) idx = it->second;
        }
        return (idx >= 0 && idx < static_cast<int>(st.simBodies.size())) ? st.simBodies[idx] : st.dropBody;
    };
    // Placeholder tuning (see ENGINE_SPEC): motor torque limit = gain * kTorqueScale, speed in rad/s, sign flips the spin sense.
    // Magic Mobility tuning: push force per wheel = motor power (gain) * driveScale; the push fades out near maxSpeed.
    float torqueScale = 70.f, motorSign = -1.f, maxSpeed = 24.f, burstTorqueScale = 1.f, wheelDriveScale = 2.f, pistonForceScale = 50.f;
    if (const char* e = std::getenv("RA2_TORQUE")) torqueScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_MAXSPEED")) maxSpeed = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_MOTORSIGN")) motorSign = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_BURST_TORQUE")) burstTorqueScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_DRIVE_SCALE")) wheelDriveScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_PISTON_FORCE")) pistonForceScale = static_cast<float>(std::atof(e));
    auto flushChassisMesh = [&](Slot& s) {
        if (headless || s.chassisGpuIdx < 0 || s.chassisGpuIdx >= static_cast<int>(s.gpu.size())) {
            s.chassisDeform.dirty = false;
            return;
        }
        Model& mdl = s.gpu[s.chassisGpuIdx].model;
        if (mdl.meshCount <= 0) {
            s.chassisDeform.dirty = false;
            return;
        }
        Mesh& mesh = mdl.meshes[0];
        if (!mesh.vertices || !mesh.normals || mesh.vertexCount < 3) {
            s.chassisDeform.dirty = false;
            return;
        }
        s.chassisDeform.writeToMesh(mesh.vertices, mesh.normals, mesh.vertexCount);
        UpdateMeshBuffer(mesh, RL_DEFAULT_SHADER_ATTRIB_LOCATION_POSITION,
                         mesh.vertices, mesh.vertexCount * 3 * static_cast<int>(sizeof(float)), 0);
        UpdateMeshBuffer(mesh, RL_DEFAULT_SHADER_ATTRIB_LOCATION_NORMAL,
                         mesh.normals, mesh.vertexCount * 3 * static_cast<int>(sizeof(float)), 0);
        s.chassisDeform.dirty = false;
    };
    auto flushChassisDecalTex = [&](Slot& s) {
        if (headless || s.chassisGpuIdx < 0 || s.chassisGpuIdx >= static_cast<int>(s.gpu.size())) {
            s.chassisDecals.dirty = false;
            return;
        }
        Texture2D& tex = s.gpu[s.chassisGpuIdx].tex;
        if (tex.id == 0 || s.chassisDecals.curPixels.size() !=
                               static_cast<size_t>(s.chassisDecals.texW) * s.chassisDecals.texH * 4u) {
            s.chassisDecals.dirty = false;
            return;
        }
        UpdateTexture(tex, s.chassisDecals.curPixels.data());
        s.chassisDecals.dirty = false;
        if (!s.chassisDecals.hasStamps) s.chassisDecals.releaseCpuCache();
    };
    constexpr int kMaxMotorVoices = 16;
    struct MotorAudioPool {
        static int maxVoices() { return kMaxMotorVoices; }
        struct VoiceSlot {
            ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
            int botSlot = -1;
            bool isWeapon = false;
            std::string clip;
            float curVol = 0.f;
            float curPitch = 1.f;
            float curPan = 0.5f;
            bool inUse = false;
        };
        VoiceSlot voices[16]{};

        void stopAll(ra2::audio::AudioEngine& audio) {
            for (VoiceSlot& v : voices) {
                if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.setLoopState(v.loopId, false, 0.f);
                }
                v.inUse = false;
                v.curVol = 0.f;
            }
        }

        void destroyAll(ra2::audio::AudioEngine& audio) {
            for (VoiceSlot& v : voices) {
                if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(v.loopId);
                }
                v = VoiceSlot{};
            }
        }

        void update(float dt, float timeScale, ra2::audio::AudioEngine& audio,
                    const ra2::sim::PhysicsWorld* physics, const std::vector<BotSimState>& sim,
                    bool inMatch, bool paused) {
            if (!audio.isEnabled() || !physics || !inMatch || paused) {
                stopAll(audio);
                return;
            }

            struct GroupAgg {
                bool isWeapon = false;
                std::string clip;
                float omega = 0.f;
                float pwrScale = 0.f;
                bool commanded = false;
                float ratedGain = 20.f;
                ra2::Vec3 pos{};
            };
            struct Candidate {
                int botSlot = -1;
                bool isWeapon = false;
                std::string clip;
                float volume = 0.f;
                float pitch = 1.f;
                float pan = 0.5f;
            };

            std::vector<Candidate> cands;
            std::vector<GroupAgg> botGroups;
            const ra2::Vec3 lisPos = audio.listenerPos();
            const ra2::Vec3 lisRight = audio.listenerRight();

            for (size_t s = 0; s < sim.size(); ++s) {
                const auto& st = sim[s];
                if (st.eliminated || st.dropBody == ra2::sim::kInvalidBody || st.drives.empty()) continue;

                const float elecScale = physics->botPowerStatus(static_cast<int>(s)).elecScale;
                const auto bodyPos = physics->position(st.dropBody);
                botGroups.clear();

                for (const Drive& d : st.drives) {
                    if (d.detached || d.motorSound.empty()) continue;
                    const bool isWeapon = (!d.isSteering && d.wheel < 0 && d.burst < 0 && d.slider < 0 && d.piston < 0);
                    const float compHp = st.combat.compHpScale(d.comp);
                    const float pwrScale = std::clamp(elecScale * compHp, 0.f, 1.f);
                    const bool commanded = (std::fabs(d.lastThrottle) > 0.05f);

                    float omega = 0.f;
                    ra2::Vec3 pos{bodyPos.x, bodyPos.y, bodyPos.z};
                    if (isWeapon) {
                        if (d.bodyIdx < 0 || d.bodyIdx >= static_cast<int>(st.simBodies.size()) ||
                            d.parentBodyIdx < 0 || d.parentBodyIdx >= static_cast<int>(st.simBodies.size())) {
                            continue;
                        }
                        const auto bAxle = st.simBodies[d.bodyIdx];
                        const auto bParent = st.simBodies[d.parentBodyIdx];
                        if (bAxle == ra2::sim::kInvalidBody || bParent == ra2::sim::kInvalidBody) continue;
                        const auto wa = physics->angularVelocity(bAxle);
                        const auto wp = physics->angularVelocity(bParent);
                        const float dx = wa.x - wp.x, dy = wa.y - wp.y, dz = wa.z - wp.z;
                        omega = std::sqrt(dx * dx + dy * dy + dz * dz);
                        const auto ap = physics->position(bAxle);
                        pos = {ap.x, ap.y, ap.z};
                    } else if (d.isSteering && d.wheel >= 0) {
                        const float ratedSpd = (d.speed > 0.f) ? d.speed : 28.f;
                        const float cmdOmega = std::fabs(d.lastThrottle) * ratedSpd * pwrScale;
                        const auto vLin = physics->linearVelocity(st.dropBody);
                        const float rollOmega = std::min(ratedSpd, std::sqrt(vLin.x * vLin.x + vLin.y * vLin.y + vLin.z * vLin.z) / 0.22f);
                        omega = commanded ? std::max(cmdOmega, rollOmega * 0.5f) : 0.f;
                    } else if (d.wheel >= 0) {
                        float actualOmega = 0.f;
                        if (d.bodyIdx >= 0 && d.bodyIdx < static_cast<int>(st.simBodies.size()) &&
                            d.parentBodyIdx >= 0 && d.parentBodyIdx < static_cast<int>(st.simBodies.size())) {
                            const auto bAxle = st.simBodies[d.bodyIdx];
                            const auto bParent = st.simBodies[d.parentBodyIdx];
                            if (bAxle != ra2::sim::kInvalidBody && bParent != ra2::sim::kInvalidBody) {
                                const auto wa = physics->angularVelocity(bAxle);
                                const auto wp = physics->angularVelocity(bParent);
                                const float dx = wa.x - wp.x, dy = wa.y - wp.y, dz = wa.z - wp.z;
                                actualOmega = std::sqrt(dx * dx + dy * dy + dz * dz);
                            }
                        }
                        const float ratedSpd = (d.speed > 0.f) ? d.speed : 24.f;
                        const float cmdOmega = std::fabs(d.lastThrottle) * ratedSpd * pwrScale;
                        omega = commanded ? std::max(actualOmega, cmdOmega * 0.45f) : actualOmega;
                    } else {
                        continue;
                    }

                    GroupAgg* grp = nullptr;
                    for (GroupAgg& g : botGroups) {
                        if (g.isWeapon == isWeapon && g.clip == d.motorSound) {
                            grp = &g;
                            break;
                        }
                    }
                    if (!grp) {
                        botGroups.push_back({isWeapon, d.motorSound, omega, pwrScale, commanded, d.gain, pos});
                    } else {
                        grp->commanded = grp->commanded || commanded;
                        if (omega >= grp->omega) {
                            grp->omega = omega;
                            grp->pwrScale = std::max(grp->pwrScale, pwrScale);
                            grp->ratedGain = std::max(grp->ratedGain, d.gain);
                            grp->pos = pos;
                        }
                    }
                }

                for (const GroupAgg& g : botGroups) {
                    ra2::audio::MotorAudioParams mp =
                        ra2::audio::computeMotorAudio(g.omega, g.pwrScale, g.commanded, g.isWeapon, g.ratedGain);
                    if (!mp.active) continue;
                    if (timeScale < 1.f) mp.pitch *= std::max(0.55f, timeScale);
                    const ra2::audio::SpatialParams sp =
                        ra2::audio::computeSpatial(g.pos, lisPos, lisRight, mp.volume, 12.0f, 90.0f);
                    if (!sp.audible) continue;
                    cands.push_back({static_cast<int>(s), g.isWeapon, g.clip, sp.volume, mp.pitch, sp.pan});
                }
            }

            constexpr int kMaxVoices = 16;
            if (cands.size() > static_cast<size_t>(kMaxVoices)) {
                std::partial_sort(cands.begin(), cands.begin() + kMaxVoices, cands.end(),
                                  [](const Candidate& a, const Candidate& b) { return a.volume > b.volume; });
                cands.resize(static_cast<size_t>(kMaxVoices));
            }

            bool voiceMatched[kMaxVoices] = {};
            std::vector<bool> candMatched(cands.size(), false);

            // 1. Keep existing active voices on matching (botSlot, isWeapon, clip) to avoid seams/re-seeks.
            for (size_t ci = 0; ci < cands.size(); ++ci) {
                const Candidate& c = cands[ci];
                for (int vi = 0; vi < kMaxVoices; ++vi) {
                    VoiceSlot& v = voices[vi];
                    if (v.inUse && !voiceMatched[vi] && v.botSlot == c.botSlot &&
                        v.isWeapon == c.isWeapon && v.clip == c.clip) {
                        voiceMatched[vi] = true;
                        candMatched[ci] = true;
                        const float cdt = std::clamp(dt, 0.001f, 0.1f);
                        const float alpha = 1.f - std::exp(-cdt / 0.055f);
                        v.curVol += (c.volume - v.curVol) * alpha;
                        v.curPitch += (c.pitch - v.curPitch) * alpha;
                        v.curPan += (c.pan - v.curPan) * alpha;
                        audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
                        break;
                    }
                }
            }

            // 2. Assign new top candidates into free or reusable voice slots.
            for (size_t ci = 0; ci < cands.size(); ++ci) {
                if (candMatched[ci]) continue;
                const Candidate& c = cands[ci];
                int slotIdx = -1;
                for (int vi = 0; vi < kMaxVoices; ++vi) {
                    if (!voices[vi].inUse && !voiceMatched[vi] &&
                        voices[vi].loopId != ra2::audio::AudioEngine::kInvalidLoop && voices[vi].clip == c.clip) {
                        slotIdx = vi;
                        break;
                    }
                }
                if (slotIdx < 0) {
                    for (int vi = 0; vi < kMaxVoices; ++vi) {
                        if (!voices[vi].inUse && !voiceMatched[vi]) {
                            slotIdx = vi;
                            break;
                        }
                    }
                }
                if (slotIdx < 0) {
                    float minVol = 1e9f;
                    for (int vi = 0; vi < kMaxVoices; ++vi) {
                        if (!voiceMatched[vi] && voices[vi].curVol < minVol) {
                            minVol = voices[vi].curVol;
                            slotIdx = vi;
                        }
                    }
                }
                if (slotIdx < 0) continue;

                VoiceSlot& v = voices[slotIdx];
                if (v.loopId == ra2::audio::AudioEngine::kInvalidLoop || v.clip != c.clip) {
                    if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) audio.destroyLoop(v.loopId);
                    const float phase = std::fmod(static_cast<float>(c.botSlot) * 0.37f + (c.isWeapon ? 0.51f : 0.f), 0.90f);
                    v.loopId = audio.createLoop(c.clip, phase);
                    v.clip = c.clip;
                }
                if (v.loopId == ra2::audio::AudioEngine::kInvalidLoop) continue;
                v.botSlot = c.botSlot;
                v.isWeapon = c.isWeapon;
                v.curVol = c.volume;
                v.curPitch = c.pitch;
                v.curPan = c.pan;
                v.inUse = true;
                voiceMatched[slotIdx] = true;
                audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
            }

            // 3. Smoothly fade out and silence unmatched voices.
            const float fadeAlpha = 1.f - std::exp(-std::clamp(dt, 0.001f, 0.1f) / 0.045f);
            for (int vi = 0; vi < kMaxVoices; ++vi) {
                VoiceSlot& v = voices[vi];
                if (!v.inUse || voiceMatched[vi]) continue;
                v.curVol *= (1.f - fadeAlpha);
                if (v.curVol < 0.008f) {
                    if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) audio.setLoopState(v.loopId, false, 0.f);
                    v.curVol = 0.f;
                    v.inUse = false;
                } else if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
                }
            }
        }
    } motorAudio;
    struct CrowdAudioPlayer {
        ra2::audio::CrowdAudioDirector director;
        ra2::audio::AudioEngine::LoopId ambientLoop = ra2::audio::AudioEngine::kInvalidLoop;
        ra2::audio::AudioEngine::LoopId bedLoop = ra2::audio::AudioEngine::kInvalidLoop;
        ra2::audio::AudioEngine::LoopId prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
        ra2::audio::AudioEngine::LoopId chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
        std::string curBedClip;
        std::string curChantClip;
        float bedTargetVol = 0.32f;
        float bedFade = 1.f;
        float prevBedVol = 0.f;
        float prevBedFade = 0.f;
        float chantFade = 0.f;
        int lastCountdownSec = -1;
        bool prevKothScoring = false;
        float lastImmobileBeepT = -1.f;
        std::vector<ra2::audio::OneShotCmd> tmpOneShots;

        void emitOneShots(ra2::audio::AudioEngine& audio, const std::vector<ra2::audio::OneShotCmd>& cmds) {
            if (!audio.isEnabled()) return;
            for (const auto& cmd : cmds) {
                if (cmd.clip && cmd.volume > 1e-3f) {
                    audio.play2D(cmd.clip, cmd.volume, 1.0f, ra2::audio::AudioBus::Crowd);
                }
            }
        }

        void onDamageHit(ra2::audio::AudioEngine& audio, bool active, float dmg, bool isCrit, bool isFracture) {
            tmpOneShots.clear();
            director.onDamageHit(dmg, isCrit, isFracture, tmpOneShots);
            if (active) emitOneShots(audio, tmpOneShots);
        }

        void onElimination(ra2::audio::AudioEngine& audio, bool active, bool matchEnding) {
            tmpOneShots.clear();
            director.onElimination(matchEnding, tmpOneShots);
            if (active) emitOneShots(audio, tmpOneShots);
        }

        void stopAll(ra2::audio::AudioEngine& audio) {
            for (auto id : {ambientLoop, bedLoop, prevBedLoop, chantLoop}) {
                if (id != ra2::audio::AudioEngine::kInvalidLoop) audio.setLoopState(id, false, 0.f);
            }
        }

        void destroyAll(ra2::audio::AudioEngine& audio) {
            for (auto* idp : {&ambientLoop, &bedLoop, &prevBedLoop, &chantLoop}) {
                if (*idp != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(*idp);
                    *idp = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
            curBedClip.clear();
            curChantClip.clear();
            bedTargetVol = 0.32f;
            bedFade = 1.f;
            prevBedVol = 0.f;
            prevBedFade = 0.f;
            chantFade = 0.f;
            lastCountdownSec = -1;
            prevKothScoring = false;
            lastImmobileBeepT = -1.f;
            director.reset();
        }

        void update(float dt, ra2::audio::AudioEngine& audio, bool active, bool matchOver) {
            if (!audio.isEnabled() || !active) {
                stopAll(audio);
                return;
            }

            const auto out = director.step(dt, matchOver);
            emitOneShots(audio, out.oneShots);

            if (ambientLoop == ra2::audio::AudioEngine::kInvalidLoop) {
                ambientLoop = audio.createLoop("sounds\\crowd\\ambient_stadium.wav", 0.0f, ra2::audio::AudioBus::Crowd);
            }
            if (ambientLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(ambientLoop, true, out.ambientVolume, 1.0f, 0.5f);
            }

            const std::string wantBed = out.bedClip ? out.bedClip : "";
            if (wantBed != curBedClip) {
                if (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(prevBedLoop);
                    prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
                }
                if (bedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                    prevBedLoop = bedLoop;
                    prevBedVol = bedTargetVol * bedFade;
                    prevBedFade = 1.0f;
                    bedLoop = ra2::audio::AudioEngine::kInvalidLoop;
                }
                curBedClip = wantBed;
                if (!curBedClip.empty()) {
                    bedLoop = audio.createLoop(curBedClip, 0.0f, ra2::audio::AudioBus::Crowd);
                }
                bedFade = (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) ? 0.05f : 1.0f;
            }
            bedTargetVol = out.bedVolume;

            const float cdt = std::clamp(dt, 0.001f, 0.1f);
            bedFade = std::min(1.0f, bedFade + cdt / 0.80f);
            if (bedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(bedLoop, true, bedTargetVol * bedFade, 1.0f, 0.5f);
            }
            if (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                prevBedFade = std::max(0.0f, prevBedFade - cdt / 0.80f);
                if (prevBedFade <= 0.01f) {
                    audio.destroyLoop(prevBedLoop);
                    prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
                } else {
                    audio.setLoopState(prevBedLoop, true, prevBedVol * prevBedFade, 1.0f, 0.5f);
                }
            }

            // chant.wav / stompstompclap.wav loop ONLY while director allows it in LoudCheer_Loop.
            const std::string wantChant = out.chantLoopClip ? out.chantLoopClip : "";
            if (!wantChant.empty()) {
                if (wantChant != curChantClip) {
                    if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                        audio.destroyLoop(chantLoop);
                        chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
                    }
                    curChantClip = wantChant;
                    chantLoop = audio.createLoop(curChantClip, 0.0f, ra2::audio::AudioBus::Crowd);
                    chantFade = 0.0f;
                }
                chantFade = std::min(1.0f, chantFade + cdt / 0.35f);
                if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.setLoopState(chantLoop, true, out.chantLoopVolume * chantFade, 1.0f, 0.5f);
                }
            } else if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                chantFade = std::max(0.0f, chantFade - cdt / 0.35f);
                if (chantFade <= 0.01f) {
                    audio.destroyLoop(chantLoop);
                    chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
                    curChantClip.clear();
                    chantFade = 0.0f;
                } else {
                    audio.setLoopState(chantLoop, true, 0.42f * chantFade, 1.0f, 0.5f);
                }
            }
        }
    } crowdAudio;
    std::uint32_t audioRngState = 0x5A17BEEFu;
    float lastCritSfxT = -1.f;
    auto nextAudioRand01 = [&]() -> float {
        audioRngState ^= audioRngState << 13;
        audioRngState ^= audioRngState >> 17;
        audioRngState ^= audioRngState << 5;
        return static_cast<float>(audioRngState & 0xFFFFu) / 65535.f;
    };
    auto pickAudioVariant = [&](const std::vector<std::string>& list) -> const std::string& {
        const size_t idx = static_cast<size_t>(nextAudioRand01() * static_cast<float>(list.size())) % list.size();
        return list[idx];
    };
    auto startDrop = [&]() {
        setCrashStage("startDrop");
        showPauseMenu = false;
        shutdownArenaScript();
        motorAudio.destroyAll(audio);
        crowdAudio.destroyAll(audio);
        announcerQueue.clear();
        audio.stopAnnouncer();
        matchEndAnnounced = false;
        lastCritSfxT = -1.f;
        physics = std::make_unique<ra2::sim::PhysicsWorld>();
        const int nSlots = static_cast<int>(slots.size());
        decalFlushCursor = 0;
        for (Slot& s : slots) {
            if (s.loaded && s.chassisDeform.reset()) flushChassisMesh(s);
            if (s.loaded && !s.bot.components.empty() && !s.bot.components[0].chassisTga.empty() &&
                s.chassisDecals.reset(s.bot.components[0].chassisTga)) {
                flushChassisDecalTex(s);
            }
        }
        sim.clear();
        sim.resize(nSlots);
        debrisBodies.clear();
        particles.clear();
        dmgPopups.clear();
        electricArcs.clear();
        cinematicCam.reset();
        driverCam.reset();
        smokeEmitAcc = 0.f;
        arenaEmitterAcc = 0.f;
        flameDmgAcc = 0.f;
        smokeTickIdx = 0;
        arenaZoneIds.clear();
        arenaDynBodies.clear();
        arenaStaticSubBodies.clear();
        arenaStaticBody = ra2::sim::kInvalidBody;
        arenaDynMats.clear();
        arenaNavGrid.clearDynamicObstacles();
        nextDynNavStampT = -1.f;
        lastDynElimCount = -1;
        arenaHazards.clear();
        lastZoneMsg.clear();
        lastZoneMsgT = 0.f;
        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1; lastElimReason = ElimReason::None; matchElapsed = 0.f;
        recentElims.clear();
        showControls = false;
        kothSoleKing = -1; kothContested = false; kothScoreAccum = 0.f;
        for (int i = 0; i < nSlots; ++i) {
            sim[i].immobileT = std::getenv("RA2_IMMOBILE_T") ? static_cast<float>(std::atof(std::getenv("RA2_IMMOBILE_T"))) : 0.f;
            sim[i].writeOff.assign(nSlots, 0);
        }
        physics->setMagicMaxSpeed(maxSpeed);
        if (hazardsEnabled && (!arena.dynBodies.empty() || !arena.staticSubBodies.empty())) {
            if (!arena.staticOnlyColIdx.empty())
                arenaStaticBody = physics->addStaticMesh(arena.staticOnlyColVerts, arena.staticOnlyColIdx);
            for (const auto& sb : arena.staticSubBodies) {
                const ra2::sim::BodyId sbid = physics->addStaticMesh(sb.verts, sb.idx);
                arenaStaticSubBodies.push_back(sbid);
            }
            for (const auto& d : arena.dynBodies) {
                ra2::sim::PhysicsWorld::ArenaBodyOptions opts;
                opts.friction = d.friction;
                opts.restitution = d.restitution;
                opts.noCollision = d.noCollision;
                opts.startInactive = d.inactive;
                opts.allowSleeping = d.allowSleeping;
                const ra2::sim::BodyId bid = physics->addDynamicArenaBody(d.hulls, d.origin0, d.mass, opts);
                if (bid != ra2::sim::kInvalidBody && d.hasPivot)
                    physics->addPointConstraint(ra2::sim::kInvalidBody, bid, d.worldPivot);
                if (bid != ra2::sim::kInvalidBody && d.dashpotStiffness > 0.f)
                    physics->addAngularDashpot(bid, d.dashpotStiffness, d.dashpotDampingRatio,
                                               d.dashpotStiffness * 1.25f, 0.38f);
                arenaDynBodies.push_back(bid);
            }
            for (const auto& dp : arena.disabledPairs) {
                const auto ba = arenaScriptHost.findArenaBody(dp.b1);
                const auto bb = arenaScriptHost.findArenaBody(dp.b2);
                if (ba != ra2::sim::kInvalidBody && bb != ra2::sim::kInvalidBody) {
                    physics->disableBodyPairCollision(ba, bb);
                } else if (arenaStaticBody != ra2::sim::kInvalidBody) {
                    const auto dyn = (ba != ra2::sim::kInvalidBody) ? ba : bb;
                    const std::string& statName = (ba != ra2::sim::kInvalidBody) ? dp.b2 : dp.b1;
                    std::string sl;
                    sl.reserve(statName.size());
                    for (char c : statName) sl += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                    // Only disable against the merged static arena mesh when the pair explicitly names a
                    // main shell/floor body — never when paired with a zone (e.g. parkinglot hazardzone1/2
                    // -> cinderblock1..25) or an individual static prop (h_scaffold/h_barrel).
                    if (dyn != ra2::sim::kInvalidBody &&
                        (sl == "main_collision" || sl == "collision box" || sl == "floor_collision")) {
                        physics->disableBodyPairCollision(arenaStaticBody, dyn);
                    }
                }
            }
        } else {
            if (!arena.colIdx.empty()) arenaStaticBody = physics->addStaticMesh(arena.colVerts, arena.colIdx);
        }
        for (const auto& z : arena.zones) {
            arenaZoneIds.push_back(physics->addZone(z.xyz, ra2::sim::kInvalidBody, -1));
            if (!hazardsEnabled) continue;
            if (lower(z.name).find("king") != std::string::npos) continue;
            if (z.xyz.size() < 9) continue;
            float x0 = 1e9f, z0 = 1e9f, x1 = -1e9f, z1 = -1e9f;
            for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                x0 = std::min(x0, z.xyz[k]);
                x1 = std::max(x1, z.xyz[k]);
                z0 = std::min(z0, z.xyz[k + 2]);
                z1 = std::max(z1, z.xyz[k + 2]);
            }
            if (x1 <= x0 || z1 <= z0) continue;
            bool coversAllSpawns = arena.stockStartPoints.size() >= 2;
            for (const auto& sp : arena.stockStartPoints) {
                const float sx = sp.m[3][0], sz = -sp.m[3][2];
                if (sx < x0 || sx > x1 || sz < z0 || sz > z1) { coversAllSpawns = false; break; }
            }
            if (!coversAllSpawns) arenaHazards.push_back({{x0, z0}, {x1, z1}});
        }
        if (arenaNavGrid.empty() && !arena.colVerts.empty()) buildArenaNavAndSpawns();
        for (int i = 0; i < nSlots; ++i) {
            auto& st = sim[i];
            const Slot& s = slots[i];
            if (!s.loaded) continue;
            const float lift = 0.3f;
            const std::vector<SimHull>& hulls = s.hulls;
            const std::vector<AxleDef>& axleDefs = s.axles;
            const int n = static_cast<int>(s.bot.components.size());
            st.axleIdx.assign(n, -1);
            st.bodyOfComp.assign(n, 0);
            st.steerBodyIdx.clear();
            st.steerMountBody.clear();
            st.steerRolls.clear();
            auto resolve = [&]() {
                for (int c = 0; c < n; ++c) {
                    int cur = c, body = 0;
                    for (int depth = 0; depth < 32; ++depth) {
                        const int par = s.bot.components[cur].parent;
                        if (par < 0 || par >= n) break;
                        auto sit = st.steerMountBody.find({par, s.bot.components[cur].parentMount});
                        if (sit != st.steerMountBody.end() && sit->second >= 0) { body = sit->second; break; }
                        if (st.axleIdx[par] >= 0) { body = st.axleIdx[par]; break; }
                        cur = par;
                    }
                    st.bodyOfComp[c] = body;
                }
            };
            int next = 1;
            for (const AxleDef& a : axleDefs) {
                if (a.comp < 0 || a.comp >= n) continue;
                if (a.isSteering) {
                    const int bi = next++;
                    st.steerBodyIdx[{a.comp, a.steerHub}] = bi;
                    if (a.mountId >= 0) st.steerMountBody[{a.comp, a.mountId}] = bi;
                } else {
                    st.axleIdx[a.comp] = next++;
                }
            }
            auto hullBodyIdx = [&](const SimHull& h) -> int {
                if (h.steerHub >= 0 && h.comp < n) {
                    auto it = st.steerBodyIdx.find({h.comp, h.steerHub});
                    if (it != st.steerBodyIdx.end() && it->second >= 0) return it->second;
                }
                return (h.onAxle && h.comp < n && st.axleIdx[h.comp] >= 0) ? st.axleIdx[h.comp] : st.bodyOfComp[h.comp];
            };
            for (int pass = 0; pass < 2; ++pass) {
                resolve();
                std::vector<int> count(next, 0);
                for (const SimHull& h : hulls) ++count[hullBodyIdx(h)];
                for (int c = 0; c < n; ++c) if (st.axleIdx[c] > 0 && count[st.axleIdx[c]] == 0) st.axleIdx[c] = -1;
                for (auto& kv : st.steerBodyIdx) if (kv.second > 0 && count[kv.second] == 0) kv.second = -1;
                for (auto& kv : st.steerMountBody) if (kv.second > 0 && count[kv.second] == 0) kv.second = -1;
            }
            resolve();
            if (std::getenv("RA2_DBGOBJ"))
                for (int c = 0; c < n; ++c)
                    std::fprintf(stderr, "comp %d %s parent %d -> body %d axle %d\n", c, s.bot.components[c].file.c_str(), s.bot.components[c].parent, st.bodyOfComp[c], st.axleIdx[c]);
            std::vector<std::vector<ra2::sim::PhysicsWorld::HullPart>> groups(next);
            st.hullBodyIdx.assign(hulls.size(), 0);
            for (size_t hi = 0; hi < hulls.size(); ++hi) {
                const int bIdx = hullBodyIdx(hulls[hi]);
                st.hullBodyIdx[hi] = bIdx;
                groups[bIdx].push_back(hulls[hi]);
            }
            // Record true un-inflated RA2 mass before minChildMass stabilization so damage impulse J matches Robot Arena 2.exe.
            std::vector<float> rawGroupMass(next, 0.f);
            for (int k = 0; k < next; ++k) {
                for (const auto& h : groups[k]) if (h.mass > 0.f) rawGroupMass[k] += h.mass;
            }
            const float chassisMass = rawGroupMass[0];
            st.minChildMass = std::max(1.0f, chassisMass * 0.05f);
            for (int k = 1; k < next; ++k) {
                if (groups[k].empty()) continue;
                const float m = rawGroupMass[k];
                if (m > 0.f && m < st.minChildMass) {
                    const float scale = st.minChildMass / m;
                    for (auto& h : groups[k]) if (h.mass > 0.f) h.mass *= scale;
                }
            }
            std::uniform_real_distribution<float> jxz(-0.08f, 0.08f), jy(0.f, 0.03f);
            const float dx = shot.empty() ? jxz(rng) : 0.f;
            const float dy = shot.empty() ? jy(rng) : 0.f;
            const float dz = shot.empty() ? jxz(rng) : 0.f;
            const ra2::sim::V3 org{s.origin0.x + dx, s.origin0.y + lift + dy, s.origin0.z + dz};
            for (int k = 0; k < next; ++k)
                st.simBodies.push_back(groups[k].empty() ? ra2::sim::kInvalidBody
                                                         : physics->addDynamicCompound(groups[k], org, 0.5f, i, k, rawGroupMass[k]));
            st.dropBody = st.simBodies[0];
            for (const BotZoneDef& z : slots[i].zones) {
                const int bIdx = (z.comp >= 0 && z.comp < n) ? st.bodyOfComp[z.comp] : 0;
                const ra2::sim::BodyId host =
                    (bIdx >= 0 && bIdx < static_cast<int>(st.simBodies.size()) && st.simBodies[bIdx] != ra2::sim::kInvalidBody)
                    ? st.simBodies[bIdx] : st.dropBody;
                st.botZoneIds.push_back(physics->addZone(z.xyz, host, i));
            }
            {
                float elecMaxCharge = 0.f, elecMaxOut = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f;
                bool hasBattery = false, hasAirTank = false;
                float chassisMaxHp = 100.f;
                for (const BotComponent& comp : s.bot.components) {
                    if (comp.hasMesh && comp.surfaceArea > 0.f && comp.armorStrength > 0.f) {
                        chassisMaxHp = static_cast<float>(std::max(1, static_cast<int>(comp.armorStrength * comp.surfaceArea)));
                    } else if (comp.hasMesh && comp.armorWeight > 0.f) {
                        chassisMaxHp = comp.armorWeight <= 10.f ? 80.f
                                     : comp.armorWeight <= 14.f ? 100.f
                                     : comp.armorWeight <= 18.f ? 150.f : 175.f;
                    }
                    const ComponentStats* cst = catalog.statsFor(comp.file);
                    if (!cst) continue;
                    if (cst->base == "Battery") {
                        elecMaxCharge += std::max(0.f, cst->elecTotal);
                        elecMaxOut += std::max(0.f, cst->elecRate);
                        hasBattery = true;
                    } else if (cst->base == "AirTank") {
                        airMaxCharge += std::max(0.f, cst->airTotal);
                        airMaxOut += std::max(0.f, cst->airRate);
                        hasAirTank = true;
                    }
                }
                st.combat = {};
                st.combat.comps.resize(s.bot.components.size());
                for (size_t ci = 0; ci < s.bot.components.size(); ++ci) {
                    const BotComponent& comp = s.bot.components[ci];
                    auto& cc = st.combat.comps[ci];
                    cc.isChassis = (ci == 0 || comp.type == "Chassis");
                    cc.mountZone = cc.isChassis ? 0 : (comp.parent <= 0 ? 1 : 2);
                    if (cc.isChassis) {
                        cc.maxHp = chassisMaxHp;
                        cc.curHp = chassisMaxHp;
                        cc.fracture = 0.f;
                        cc.damageable = true;
                        cc.material = MaterialKind::Metal;
                        cc.damageScale = 0.1f;
                        cc.piercing = 0.f;
                        cc.concussion = 1.f;
                        static constexpr const char* kChassisTxt[] = {
                            "Components\\chassis_plast.txt",
                            "Components\\chassis_alum.txt",
                            "Components\\chassis_steel.txt",
                            "Components\\chassis_tit.txt"
                        };
                        const int aid = std::clamp(comp.armorId, 0, 3);
                        if (const ComponentStats* chSt = catalog.statsFor(kChassisTxt[aid])) {
                            cc.damageSounds = chSt->damageSounds;
                        }
                        if (cc.damageSounds.empty()) cc.damageSounds.push_back("sounds\\aluminum_collision.wav");
                    } else if (const ComponentStats* cst = catalog.statsFor(comp.file)) {
                        cc.maxHp = std::max(1.f, cst->hitpoints);
                        cc.curHp = cc.maxHp;
                        cc.fracture = cst->fracture;
                        cc.damageable = cst->damageable;
                        cc.material = cst->material;
                        cc.damageScale = cst->damageScale;
                        cc.piercing = cst->piercing;
                        cc.concussion = cst->concussion;
                        cc.normalBothSides = cst->normalBothSides;
                        cc.decalFile = cst->decalFile;
                        cc.decalSx = cst->decalSx;
                        cc.decalSy = cst->decalSy;
                        cc.damageSounds = cst->damageSounds;
                    }
                    if (ci < s.compCombatGeom.size()) {
                        cc.bodyLocalPos = s.compCombatGeom[ci].localPos;
                        cc.bodyEdgeNormals = s.compCombatGeom[ci].edgeNormals;
                    }
                }
                physics->setBotPowerSources(i, elecMaxCharge, elecMaxOut, airMaxCharge, airMaxOut, hasBattery, hasAirTank);
            }
            auto collectWheelComps = [&](const AxleDef& a) {
                std::vector<int> wc;
                for (int c = 0; c < n; ++c) {
                    const ComponentStats* cst = catalog.statsFor(s.bot.components[c].file);
                    if (!cst || cst->base != "Wheel") continue;
                    if (a.isSteering) {
                        if (s.bot.components[c].parent != a.comp) continue;
                        if (a.mountId >= 0 && s.bot.components[c].parentMount != a.mountId) continue;
                    } else if (c != a.comp && s.bot.components[c].parent != a.comp) {
                        continue;
                    }
                    wc.push_back(c);
                }
                return wc;
            };
            std::map<int, int> steerBodyToRoll;
            for (const AxleDef& a : axleDefs) {
                if (a.comp < 0 || a.comp >= n) continue;
                if (a.isSteering) {
                    auto sit = st.steerBodyIdx.find({a.comp, a.steerHub});
                    if (sit == st.steerBodyIdx.end() || sit->second < 0) continue;
                    const ra2::sim::BodyId ba = st.simBodies[st.bodyOfComp[a.comp]];
                    const ra2::sim::BodyId bb = st.simBodies[sit->second];
                    if (ba == ra2::sim::kInvalidBody || bb == ra2::sim::kInvalidBody) continue;
                    const ra2::sim::V3 pt{org.x + a.point.x, org.y + a.point.y, org.z + a.point.z};
                    const auto sh = physics->addSteerHinge(ba, bb, pt, a.steerAxis, 0.61f);
                    if (sh >= 0) {
                        const auto wheel = physics->addMagicWheel(st.simBodies[0], bb, pt, a.axis, -1, a.grip,
                                                                  a.gain > 0.f, a.speed, sh, 0.61f, a.resistance,
                                                                  i, a.elecRate);
                        if (wheel >= 0) {
                            st.steerRolls.push_back({wheel, a.comp, a.point, a.axis});
                            steerBodyToRoll[sit->second] = static_cast<int>(st.steerRolls.size()) - 1;
                        }
                        Drive nd{sh, wheel, -1, -1, -1, a.comp, a.speed, a.gain, true, 0.f, true, sit->second};
                        nd.parentBodyIdx = st.bodyOfComp[a.comp];
                        nd.motorSound = a.motorSound;
                        nd.wheelComps = collectWheelComps(a);
                        st.drives.push_back(std::move(nd));
                    }
                    continue;
                }
                if (st.axleIdx[a.comp] < 0) continue;
                if (a.isSlider) {
                    const ra2::sim::BodyId ba = st.simBodies[st.bodyOfComp[a.comp]];
                    const ra2::sim::BodyId bb = st.simBodies[st.axleIdx[a.comp]];
                    const auto slider = physics->addSlider(ba, bb, a.axis, 0.f, a.stroke, a.slideDamp * 10.f,
                                                           i, a.isServoPiston ? a.airRate : 0.f);
                    if (slider >= 0) {
                        ra2::sim::PhysicsWorld::PistonId piston = -1;
                        if (a.isBurstPiston) {
                            const float fireSpeed = std::max(a.speed, 10.f);
                            const float fireForce = std::max(a.gain, 20.f) * pistonForceScale;
                            const float retractSpeed = std::clamp(fireSpeed * 0.05f, 2.0f, 3.0f);
                            piston = physics->addBurstPiston(slider, ba, bb, a.stroke,
                                                             fireSpeed, fireForce, retractSpeed, fireForce * 0.5f,
                                                             0.20f, 1.0f, i, a.airRate);
                        }
                        Drive nd{-1, -1, -1, slider, piston, a.comp, a.speed, a.gain, false, a.stroke, false, st.axleIdx[a.comp]};
                        nd.parentBodyIdx = st.bodyOfComp[a.comp];
                        nd.isServo = a.isServoPiston;
                        nd.fireSound = a.fireSound;
                        st.drives.push_back(std::move(nd));
                    }
                    if (std::getenv("RA2_DBGOBJ"))
                        std::fprintf(stderr, "slider comp %d axis (%.3f %.3f %.3f) stroke %.3f body %d parentbody %d\n",
                                     a.comp, a.axis.x, a.axis.y, a.axis.z, a.stroke, st.axleIdx[a.comp], st.bodyOfComp[a.comp]);
                    continue;
                }
                const ra2::sim::V3 pt{org.x + a.point.x, org.y + a.point.y, org.z + a.point.z};
                const float hingeElec = (a.isWheel || a.isBurst) ? 0.f : a.elecRate;
                const auto hinge = physics->addHinge(st.simBodies[st.bodyOfComp[a.comp]], st.simBodies[st.axleIdx[a.comp]],
                                                     pt, a.axis, i, hingeElec);
                if (hinge >= 0) {
                    const auto wheel = a.isWheel ? physics->addMagicWheel(st.simBodies[0], st.simBodies[st.axleIdx[a.comp]], pt, a.axis, hinge, a.grip, a.gain > 0.f, a.speed > 0.f ? a.speed : 36.f, -1, 0.61f, a.resistance, i, a.elecRate) : -1;
                    ra2::sim::PhysicsWorld::BurstId burst = -1;
                    if (a.isBurst) {
                        const float fireSpeed = a.burstSpeed > 0.f ? a.burstSpeed : std::max(a.speed, 10.f);
                        const float fireGain = a.burstGain > 0.f ? (a.burstGain + a.burstForce * 0.25f) : std::max(a.gain, 20.f);
                        const float fireTorque = fireGain * torqueScale * burstTorqueScale;
                        const float retractSpeed = a.speed > 0.f ? std::min(a.speed, fireSpeed * 0.5f) : fireSpeed * 0.5f;
                        const float retractTorque = a.gain > 0.f ? std::min(a.gain * torqueScale * 0.5f * burstTorqueScale, fireTorque * 0.5f)
                                                                  : fireTorque * 0.5f;
                        burst = physics->addBurstMotor(hinge, st.simBodies[st.bodyOfComp[a.comp]], st.simBodies[st.axleIdx[a.comp]],
                                                       a.burstSweep, fireSpeed, fireTorque, retractSpeed, retractTorque,
                                                       0.5f, i, a.elecRate);
                    }
                    Drive nd{hinge, wheel, burst, -1, -1, a.comp, a.speed, a.gain, a.freewheel, 0.f, false, st.axleIdx[a.comp]};
                    nd.parentBodyIdx = st.bodyOfComp[a.comp];
                    nd.isServo = a.isServo;
                    nd.motorSound = a.motorSound;
                    nd.fireSound = a.fireSound;
                    if (a.isWheel) nd.wheelComps = collectWheelComps(a);
                    st.drives.push_back(std::move(nd));
                }
                if (std::getenv("RA2_DBGOBJ")) std::fprintf(stderr, "axle comp %d point (%.3f %.3f %.3f) axis (%.3f %.3f %.3f) body %d parentbody %d\n", a.comp, a.point.x, a.point.y, a.point.z, a.axis.x, a.axis.y, a.axis.z, st.axleIdx[a.comp], st.bodyOfComp[a.comp]);
            }
            if (nSlots <= 6 || std::getenv("RA2_DBGOBJ")) {
                std::fprintf(stderr, "slot %d: %d bodies, %d driven axles\n", i, static_cast<int>(st.simBodies.size()),
                             static_cast<int>(st.drives.size()));
            }
            // Precompile drive links & body draw grouping for zero-alloc simulation + rendering.
            for (Drive& d : st.drives) {
                std::vector<std::pair<int, int>> pairs;
                for (const BotLink& l : s.bot.links) {
                    if (l.component != d.comp || l.control < 0) continue;
                    const int idx = (l.control << 4) | (l.axis & 0xF);
                    if (idx < 0) continue;
                    int pid = -1;
                    for (size_t pi = 0; pi < pairs.size(); ++pi) {
                        if (pairs[pi].first == l.control && pairs[pi].second == l.axis) { pid = static_cast<int>(pi); break; }
                    }
                    if (pid < 0) { pid = static_cast<int>(pairs.size()); pairs.push_back({l.control, l.axis}); }
                    const float sg = l.invert ? -1.f : 1.f;
                    auto addRole = [&](std::uint8_t role) {
                        d.compiledLinks.push_back({idx, sg, static_cast<std::uint8_t>(pid), role});
                    };
                    if (l.function.find("Counter-clockwise") != std::string::npos) addRole(1);
                    else if (l.function.find("Clockwise") != std::string::npos) addRole(0);
                    if (l.function.find("Retract") != std::string::npos) addRole(1);
                    else if (l.function.find("Extend") != std::string::npos) addRole(0);
                    if (l.function.find("Fire") != std::string::npos) addRole(2);
                    if (l.function.find("Backward") != std::string::npos) addRole(4);
                    else if (l.function.find("Forward") != std::string::npos) addRole(3);
                    if (l.function.find("Right") != std::string::npos) addRole(6);
                    else if (l.function.find("Left") != std::string::npos) addRole(5);
                }
                d.numPairs = static_cast<int>(pairs.size());
            }
            const int nBodies = static_cast<int>(st.simBodies.size());
            st.bodyMatrices.resize(nBodies);
            st.bodyValid.assign(nBodies, false);
            st.opaqueByBody.assign(nBodies, {});
            st.partBodyIdx.assign(s.gpu.size(), 0);
            st.partSteerRoll.assign(s.gpu.size(), -1);
            for (int gi = 0; gi < static_cast<int>(s.gpu.size()); ++gi) {
                const GpuPart& g = s.gpu[gi];
                int bIdx = 0;
                if (g.comp >= 0 && g.comp < n) {
                    bIdx = (g.onAxle && st.axleIdx[g.comp] >= 0) ? st.axleIdx[g.comp] : st.bodyOfComp[g.comp];
                    if (g.steerHub >= 0) {
                        auto it = st.steerBodyIdx.find({g.comp, g.steerHub});
                        if (it != st.steerBodyIdx.end() && it->second >= 0) bIdx = it->second;
                    }
                }
                if (bIdx < 0 || bIdx >= nBodies || st.simBodies[bIdx] == ra2::sim::kInvalidBody) bIdx = 0;
                st.partBodyIdx[gi] = bIdx;
                if (g.steerHub < 0) {
                    auto rit = steerBodyToRoll.find(bIdx);
                    if (rit != steerBodyToRoll.end() && g.comp != st.steerRolls[rit->second].steerComp)
                        st.partSteerRoll[gi] = rit->second;
                }
                if (g.kind == 0 && !g.translucent && !g.isInternalHidden) st.opaqueByBody[bIdx].push_back(gi);
            }
            auto texIdOf = [](const GpuPart& g) -> unsigned int {
                return g.model.materialCount > 0 ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id : 0u;
            };
            for (int bi = 0; bi < nBodies; ++bi) {
                std::sort(st.opaqueByBody[bi].begin(), st.opaqueByBody[bi].end(), [&](int a, int b) {
                    const GpuPart& ga = s.gpu[a];
                    const GpuPart& gb = s.gpu[b];
                    return std::make_tuple(ga.twoSided, ga.useEnvMap, ga.useLightmap, ga.useVertexColor, texIdOf(ga)) <
                           std::make_tuple(gb.twoSided, gb.useEnvMap, gb.useLightmap, gb.useVertexColor, texIdOf(gb));
                });
            }
            // Precompute AI brain, signs, and control/SmartZone mappings once per drop.
            st.aiRngState = static_cast<std::uint32_t>(i * 747796405u + 2891336453u) | 1u;
            st.sigSize = 65;
            for (const BotControl& c : s.bot.controls) {
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                st.sigSize = std::max(st.sigSize, ((id << 4) | ax) + 1);
            }
            st.cmdSignals.assign(st.sigSize, 0.f);
            std::vector<float> fsig(st.sigSize, 0.f), tsig(st.sigSize, 0.f);
            auto isFwdCtrl = [](const BotControl& c) {
                if (c.name == "Forward") return true;
                return c.keys.size() >= 2 && ((c.keys[0] == 17 || c.keys[0] == 200) && (c.keys[1] == 31 || c.keys[1] == 208));
            };
            auto isTurnCtrl = [](const BotControl& c) {
                if (c.name == "LeftRight") return true;
                return c.keys.size() >= 2 && ((c.keys[0] == 30 || c.keys[0] == 203) && (c.keys[1] == 32 || c.keys[1] == 205));
            };
            for (const BotControl& c : s.bot.controls) {
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                const int idx = (id << 4) | ax;
                if (c.name == "Forward") fsig[idx] = 1.f;
                if (c.name == "LeftRight") tsig[idx] = 1.f;
            }
            bool anyFs = false, anyTs = false;
            for (float v : fsig) if (v != 0.f) { anyFs = true; break; }
            for (float v : tsig) if (v != 0.f) { anyTs = true; break; }
            if (!anyFs || !anyTs) {
                for (const BotControl& c : s.bot.controls) {
                    const int id = c.kind[0], ax = c.kind[1] & 0xF;
                    if (id < 0 || id > 64) continue;
                    const int idx = (id << 4) | ax;
                    if (!anyFs && isFwdCtrl(c)) fsig[idx] = 1.f;
                    if (!anyTs && isTurnCtrl(c)) tsig[idx] = 1.f;
                }
            }
            auto evalPairsInit = [&](const Drive& d, const std::vector<float>& sig, std::uint8_t rPos, std::uint8_t rNeg) {
                float total = 0.f;
                for (const auto& cl : d.compiledLinks) {
                    if (cl.role != rPos && cl.role != rNeg) continue;
                    if (cl.sigIdx < 0 || cl.sigIdx >= static_cast<int>(sig.size())) continue;
                    const float halfMag = std::max(0.f, sig[cl.sigIdx] * cl.sign);
                    if (cl.role == rNeg) total -= halfMag;
                    else total += halfMag;
                }
                return std::clamp(total, -1.f, 1.f);
            };
            float fx = 0.f, fz = 0.f, torqueY = 0.f, cx = 0.f, cz = 0.f;
            int cnt = 0;
            for (const Drive& d : st.drives) {
                if (d.wheel < 0) continue;
                for (const AxleDef& a : s.axles) if (a.comp == d.comp && (!d.isSteering || a.isSteering)) { cx += a.point.x; cz += a.point.z; ++cnt; }
            }
            if (cnt) { cx /= cnt; cz /= cnt; }
            st.nfx = -std::sin(s.yaw);
            st.nfz = -std::cos(s.yaw);
            for (const Drive& d : st.drives) {
                if (d.wheel < 0) continue;
                for (const AxleDef& a : s.axles) {
                    if (a.comp != d.comp) continue;
                    if (d.isSteering) {
                        if (!a.isSteering) continue;
                        const float sf = motorSign * evalPairsInit(d, fsig, 3, 4);
                        const float stVal = evalPairsInit(d, tsig, 5, 6);
                        const float rx = -a.axis.z, rz = a.axis.x;
                        fx += sf * d.gain * rx; fz += sf * d.gain * rz;
                        torqueY += stVal * a.steerAxis.y * ((a.point.x - cx) * st.nfx + (a.point.z - cz) * st.nfz) * d.gain;
                    } else {
                        const float sf = motorSign * evalPairsInit(d, fsig, 0, 1);
                        const float stVal = motorSign * evalPairsInit(d, tsig, 0, 1);
                        const float rx = -a.axis.z, rz = a.axis.x;
                        fx += sf * d.gain * rx; fz += sf * d.gain * rz;
                        torqueY += ((a.point.z - cz) * stVal * d.gain * rx - (a.point.x - cx) * stVal * d.gain * rz);
                    }
                }
            }
            st.hasAiDrive = (st.dropBody != ra2::sim::kInvalidBody) && (fx != 0.f || fz != 0.f);
            st.driveSign = (fx * st.nfx + fz * st.nfz) >= 0.f ? 1.f : -1.f;
            st.steerSign = torqueY >= 0.f ? 1.f : -1.f;
            botai::Params bp;
            std::string aiName = "Rammer";
            st.whipZone.clear();
            st.isPoker = false;
            st.pokerTriggers.clear();
            st.pokerTrigIdx = 0;
            st.pokerCooldown = 0.f;
            st.ctrlSrimechIdxs.clear();
            st.ctrlWhipIdxs.clear();
            st.aiZoneRules.clear();
            const BotBinding* b = gAi.bindingFor(s.path, s.bot.name);
            if (b) {
                aiName = b->ai;
                if (b->topSpeed) bp.topSpeed = *b->topSpeed;
                if (b->throttle) bp.maxThrottle = *b->throttle;
                if (b->turn) bp.maxTurn = *b->turn;
                if (b->turnSpeed) bp.maxTurnSpeed = *b->turnSpeed;
                if (b->radius) bp.radius = *b->radius;
                if (b->range) bp.spinRange = std::min(*b->range * 4.f, 1e6f);
            }
            const AiClassProfile* prof = gAi.profileFor(aiName);
            if (prof) {
                bp.useProfile = true;
                bp.profNoBrain = prof->isNoBrain;
                bp.profEngage = prof->useEngage;
                bp.profCharge = prof->useCharge;
                bp.profReorient = prof->useReorient;
                bp.profSpinner = prof->isSpinner;
                bp.profWhipper = prof->isWhipper;
                bp.profFlipper = prof->isFlipper;
                bp.profWhipAnalog = prof->isWhipper && !prof->whipChannel.empty();
                if ((!b || !b->range) && prof->isSpinner && prof->defaultSpinRange > 0.f)
                    bp.spinRange = prof->defaultSpinRange * 4.f;
            }
            st.isPoker = (prof && prof->isPoker) || (aiName == "Poker");
            if (st.isPoker && b) {
                if (!b->triggers.empty()) {
                    for (const std::string& t : b->triggers) st.pokerTriggers.push_back(lower(t));
                } else if (auto trs = b->extra.find("triggers"); trs != b->extra.end()) {
                    std::string cur;
                    for (char ch : trs->second) {
                        if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-') cur.push_back(ch);
                        else if (!cur.empty()) { st.pokerTriggers.push_back(lower(cur)); cur.clear(); }
                    }
                    if (!cur.empty()) st.pokerTriggers.push_back(lower(cur));
                }
            }
            if (b && !b->trigger.empty()) st.spinTrigger = b->trigger;
            else if (b && b->extra.find("trigger") != b->extra.end()) st.spinTrigger = b->extra.find("trigger")->second;
            else if (prof && !prof->spinTrigger.empty()) st.spinTrigger = prof->spinTrigger;
            else st.spinTrigger = "Spin";

            if (b) {
                const std::string wh = !b->whip.empty() ? b->whip : (b->extra.find("whip") != b->extra.end() ? b->extra.find("whip")->second : "");
                bp.whipAround = (lower(wh) == "around");
            }
            if (aiName == "Whipper" || (prof && prof->isWhipper)) {
                std::string zn = b ? b->zone : "";
                if (zn.empty() && b && b->extra.find("zone") != b->extra.end()) zn = b->extra.find("zone")->second;
                if (zn.empty() && prof && !prof->whipZone.empty()) zn = prof->whipZone;
                st.whipZone = zn.empty() ? "whipzone" : lower(zn);
            }
            bp.invertible = gAi.isInvertible(s.path, s.bot.name);
            bool hasBurst = false, hasSteering = false;
            for (const Drive& d : st.drives) {
                if (d.burst >= 0) hasBurst = true;
                if (d.isSteering) hasSteering = true;
            }
            bp.hasFlipper = (aiName == "Flipper") || (prof && prof->isFlipper) || ((aiName == "Rammer" || (prof && prof->useCharge && !prof->useEngage)) && hasBurst);
            bp.carSteering = gAi.isCarSteering(s.path, s.bot.name) || hasSteering;
            st.brain = std::make_unique<botai::Brain>(aiName, bp);
            st.brain->setTickPhase(static_cast<float>(i % 8) * (botai::Brain::kTickInterval / 8.f));
            const std::string lowSpinTrig = lower(st.spinTrigger);
            const std::string lowWhipChan = prof ? prof->whipChannel : "";
            auto ctrlMatchIdx = [&](const std::string& lowName, std::vector<int>& dst) {
                if (lowName.empty()) return;
                for (const BotControl& ctl : s.bot.controls) {
                    const int id = ctl.kind[0], ax = ctl.kind[1] & 0xF;
                    if (id < 0) continue;
                    const int idx = (id << 4) | ax;
                    if (idx < 0 || idx >= st.sigSize) continue;
                    if (lower(ctl.name) == lowName && std::find(dst.begin(), dst.end(), idx) == dst.end())
                        dst.push_back(idx);
                }
            };
            bool anyExplicitFwd = false, anyExplicitTurn = false;
            for (const BotControl& ctl : s.bot.controls) {
                if (ctl.name == "Forward") anyExplicitFwd = true;
                if (ctl.name == "LeftRight") anyExplicitTurn = true;
            }
            for (const BotControl& ctl : s.bot.controls) {
                const int id = ctl.kind[0], ax = ctl.kind[1] & 0xF;
                if (id < 0) continue;
                const int idx = (id << 4) | ax;
                if (idx < 0 || idx >= st.sigSize) continue;
                if (ctl.name == "Forward" || (!anyExplicitFwd && isFwdCtrl(ctl))) st.ctrlFwdIdxs.push_back(idx);
                else if (ctl.name == "LeftRight" || (!anyExplicitTurn && isTurnCtrl(ctl))) st.ctrlTurnIdxs.push_back(idx);
                else if (lower(ctl.name) == "fire") st.ctrlFireIdxs.push_back(idx);
                else if (lower(ctl.name) == lowSpinTrig) st.ctrlSpinIdxs.push_back(idx);
                if (!lowWhipChan.empty() && lower(ctl.name) == lowWhipChan) st.ctrlWhipIdxs.push_back(idx);
            }
            if (prof) {
                for (const std::string& sr : prof->srimechTriggers) ctrlMatchIdx(sr, st.ctrlSrimechIdxs);
                if (!st.isPoker && !prof->zoneRules.empty()) {
                    for (size_t ri = 0; ri < prof->zoneRules.size(); ++ri) {
                        const AiZoneRule& xr = prof->zoneRules[ri];
                        BotSimState::AiZoneRuleState rs;
                        const std::vector<std::string>& trigNames = (ri == 0 && b && !b->triggers.empty()) ? b->triggers : xr.triggers;
                        for (const std::string& tn : trigNames) ctrlMatchIdx(lower(tn), rs.ctrlIdxs);
                        if (rs.ctrlIdxs.empty()) continue;
                        const std::string zName = (ri == 0 && b && !b->zone.empty()) ? lower(b->zone) : xr.zone;
                        for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                            if (lower(s.zones[zi].name) == zName) rs.zoneIdxs.push_back(static_cast<int>(zi));
                        }
                        const int rTicks = (b && b->reload) ? *b->reload : xr.reloadTicks;
                        rs.reloadSecs = std::max(0, rTicks) * botai::Brain::kTickInterval;
                        st.aiZoneRules.push_back(std::move(rs));
                    }
                }
            }
            for (const BotLink& l : s.bot.links) {
                if (l.control < 0 || l.function.find("Fire") == std::string::npos) continue;
                const int idx = (l.control << 4) | (l.axis & 0xF);
                if (idx < 0 || idx >= st.sigSize) continue;
                std::string ctlName;
                for (const BotControl& ctl : s.bot.controls) {
                    if (ctl.kind[0] == l.control && (ctl.kind[1] & 0xF) == (l.axis & 0xF)) {
                        ctlName = lower(ctl.name);
                        break;
                    }
                }
                BotSimState::AiFireLink afl;
                afl.comp = l.component;
                afl.idx = idx;
                if (!ctlName.empty()) {
                    for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                        if (lower(s.zones[zi].name) == ctlName) {
                            afl.hasMatchingZone = true;
                            afl.zoneIdxs.push_back(static_cast<int>(zi));
                        }
                    }
                    for (size_t ti = 0; ti < st.pokerTriggers.size(); ++ti) {
                        if (st.pokerTriggers[ti] == ctlName) { afl.trigOrder = static_cast<int>(ti); break; }
                    }
                }
                st.aiFireLinks.push_back(std::move(afl));
            }
            st.aiInitialized = true;
        }
        if (headless || !shot.empty() || dropShot || benchSecs > 0.f) {
            matchPhase = MatchPhase::Fighting;
            countdownRem = 0.f;
            introTimer = 0.f;
        }
        if (!arena.sourcePath.empty()) {
            const std::string scriptMod = ra2::script::findArenaScriptModule(
                arena.sourcePath, arenaScriptHost.moduleSearchRoots());
            if (!scriptMod.empty()) {
                if (!arenaScript.loadModule(&arenaScriptHost, scriptMod, hazardsEnabled)) {
                    std::fprintf(stderr, "[SCRIPT] load '%s' failed: %s\n",
                                 scriptMod.c_str(), arenaScript.lastError().c_str());
                } else if (matchPhase == MatchPhase::Fighting) {
                    arenaScript.activate(true);
                }
            }
        }
        if (!(headless || !shot.empty() || dropShot || benchSecs > 0.f) && ra2Cfg.arenaIntros) {
            matchPhase = MatchPhase::Intro;
            introTimer = 0.f;
            introDuration = 5.5f;
            countdownRem = 0.f;
            countdownLastSec = 4;
            applyFocus(-1);
            pitch = 24.f;
            introMusicTrack = pickAudioVariant(ra2::audio::introMusicTracks());
            if (audio.isEnabled() && !musicPreviewActive) {
                audio.playMusic(introMusicTrack, 0.45f, false);
            }
            const auto welc = ra2::audio::arenaWelcomeLines(arenaPath);
            if (!welc.empty()) {
                announcerQueue.enqueue(pickAudioVariant(welc), ra2::audio::AnnouncerPriority::High, 0.90f, 6.0f, false);
            }
            const auto flav = ra2::audio::arenaFlavorIntroLines(arenaPath);
            if (!flav.empty()) {
                announcerQueue.enqueue(pickAudioVariant(flav), ra2::audio::AnnouncerPriority::Normal, 0.88f, 6.0f, false);
            }
        } else {
            beginMatchCountdown(false);
        }
    };
    // Sets every driven axle of a bot from its precompiled control links (zero heap allocations).
    auto evalPairLinks = [&](const Drive& d, const std::vector<float>& signal, std::uint8_t rolePos, std::uint8_t roleNeg) {
        float total = 0.f;
        for (const auto& cl : d.compiledLinks) {
            if (cl.role != rolePos && cl.role != roleNeg) continue;
            if (cl.sigIdx < 0 || cl.sigIdx >= static_cast<int>(signal.size())) continue;
            const float halfMag = std::max(0.f, signal[cl.sigIdx] * cl.sign);
            if (cl.role == roleNeg) total -= halfMag;
            else total += halfMag;
        }
        return std::clamp(total, -1.f, 1.f);
    };
    auto fireOf = [&](const Drive& d, const std::vector<float>& signal) {
        for (const auto& cl : d.compiledLinks) {
            if (cl.role != 2) continue;
            if (cl.sigIdx >= 0 && cl.sigIdx < static_cast<int>(signal.size()) && std::fabs(signal[cl.sigIdx]) > 0.5f) return true;
        }
        return false;
    };
    auto applyDrive = [&](int slot, const std::vector<float>& signal) {
        if (slot < 0 || slot >= static_cast<int>(sim.size())) return;
        for (Drive& d : sim[slot].drives) {
            if (d.detached) {
                d.lastThrottle = 0.f;
                continue;
            }
            d.lastThrottle = 0.f;
            if (d.piston >= 0) {
                physics->triggerBurstPiston(d.piston, fireOf(d, signal));
            } else if (d.slider >= 0) {
                const float e = evalPairLinks(d, signal, 0, 1);
                const float maxForce = d.gain * pistonForceScale;
                if (d.isServo) {
                    const float throttleFrac = std::fabs(e) * sim[slot].combat.compHpScale(d.comp);
                    physics->setSliderServo(d.slider, e == 0.f ? 0.f : e * d.speed,
                                            maxForce * 4.0f, maxForce * 6.0f, throttleFrac);
                } else {
                    physics->setSliderMotor(d.slider, e == 0.f ? 0.f : e * d.speed, maxForce);
                }
            } else if (d.burst >= 0) {
                physics->triggerBurstMotor(d.burst, fireOf(d, signal));
            } else if (d.isSteering && d.wheel >= 0) {
                const float thr = evalPairLinks(d, signal, 3, 4);
                const float stv = evalPairLinks(d, signal, 5, 6);
                d.lastThrottle = thr;
                physics->setWheelDrive(d.wheel, motorSign * thr * d.gain * torqueScale * wheelDriveScale, motorSign * thr);
                physics->setWheelSteer(d.wheel, stv * 0.61f);
            } else if (d.isSteering) {
                // Wheel detached from an intact Steering hub: keep its kingpin steerHinge attached without spin-motor drive.
                d.lastThrottle = 0.f;
            } else if (d.wheel >= 0) {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                physics->setWheelDrive(d.wheel, motorSign * t * d.gain * torqueScale * wheelDriveScale, motorSign * t);
            } else if (d.isServo) {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                const float activeTorque = d.gain * torqueScale * 4.5f;
                const float holdTorque = d.gain * torqueScale * 8.0f;
                const float throttleFrac = std::fabs(t) * sim[slot].combat.compHpScale(d.comp);
                physics->setHingeServo(d.hinge, motorSign * t * d.speed, activeTorque, holdTorque, throttleFrac);
            } else {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                const float power = d.gain * torqueScale * kMotorPowerFrac;
                const float throttleFrac = !d.freewheel ? (std::fabs(t) * sim[slot].combat.compHpScale(d.comp)) : -1.f;
                physics->setHingeMotor(d.hinge, motorSign * t * d.speed, t == 0.f && d.freewheel ? power * 0.5f : power, throttleFrac);
            }
        }
    };
    const bool dbgBurst = std::getenv("RA2_DBGBURST") != nullptr;
    auto logBurstTransitions = [&]() {
        if (!dbgBurst || !physics) return;
        static const char* const kStateNames[] = {"Idle", "Firing", "Holding", "Retracting"};
        for (size_t s = 0; s < sim.size(); ++s) {
            for (Drive& d : sim[s].drives) {
                if (d.detached || d.burst < 0) continue;
                const auto st = physics->burstMotorState(d.burst);
                if (st != d.lastBurstState) {
                    const float ang = physics->hingeAngle(d.hinge);
                    const int prevI = static_cast<int>(d.lastBurstState);
                    const int curI = static_cast<int>(st);
                    std::fprintf(stderr, "[BURST] t=%.2fs slot=%zu(%s) comp=%d %s->%s angle=%.3f%s\n",
                                 matchElapsed, s + 1, slots[s].bot.name.c_str(), d.comp,
                                 kStateNames[prevI], kStateNames[curI], ang,
                                 (sim[s].dropBody != ra2::sim::kInvalidBody &&
                                  (1.f - 2.f * (physics->orientation(sim[s].dropBody).x * physics->orientation(sim[s].dropBody).x +
                                                physics->orientation(sim[s].dropBody).z * physics->orientation(sim[s].dropBody).z)) < 0.f)
                                     ? " inverted=1" : "");
                    d.lastBurstState = st;
                }
            }
        }
    };
    const bool dbgPiston = std::getenv("RA2_DBGPISTON") != nullptr;
    auto logPistonTransitions = [&]() {
        if (!dbgPiston || !physics) return;
        static const char* const kStateNames[] = {"Idle", "Firing", "Holding", "Retracting"};
        for (size_t s = 0; s < sim.size(); ++s) {
            for (Drive& d : sim[s].drives) {
                if (d.detached || d.piston < 0) continue;
                const auto st = physics->burstPistonState(d.piston);
                if (st != d.lastPistonState) {
                    const float pos = physics->sliderPosition(d.slider);
                    std::fprintf(stderr, "[PISTON] t=%.2fs slot=%zu(%s) comp=%d %s->%s pos=%.3f\n",
                                 matchElapsed, s + 1, slots[s].bot.name.c_str(), d.comp,
                                 kStateNames[static_cast<int>(d.lastPistonState)],
                                 kStateNames[static_cast<int>(st)], pos);
                    d.lastPistonState = st;
                }
            }
        }
    };
    auto pollWeaponFireAudio = [&]() {
        if (!audio.isEnabled() || !physics || screen != Scr::Match || showControls) return;
        const float slowPitch = (kTimeScales[timeScaleIdx] < 1.f) ? std::max(0.60f, kTimeScales[timeScaleIdx]) : 1.f;
        for (size_t s = 0; s < sim.size(); ++s) {
            if (sim[s].eliminated) continue;
            const auto ps = physics->botPowerStatus(static_cast<int>(s));
            auto drivePos = [&](const Drive& d) -> Vec3 {
                if (d.bodyIdx >= 0 && d.bodyIdx < static_cast<int>(sim[s].simBodies.size()) &&
                    sim[s].simBodies[d.bodyIdx] != ra2::sim::kInvalidBody) {
                    const auto p = physics->position(sim[s].simBodies[d.bodyIdx]);
                    return {p.x, p.y, p.z};
                }
                if (sim[s].dropBody != ra2::sim::kInvalidBody) {
                    const auto p = physics->position(sim[s].dropBody);
                    return {p.x, p.y, p.z};
                }
                return {0.f, 0.f, 0.f};
            };
            for (Drive& d : sim[s].drives) {
                if (d.detached) continue;
                if (d.burst >= 0) {
                    const auto st = physics->burstMotorState(d.burst);
                    if (st == ra2::sim::PhysicsWorld::BurstState::Firing &&
                        d.lastAudioBurstState != ra2::sim::PhysicsWorld::BurstState::Firing &&
                        !d.fireSound.empty()) {
                        const float pwr = std::clamp(ps.elecScale * sim[s].combat.compHpScale(d.comp), 0.f, 1.f);
                        const float vol = 0.78f * (0.55f + 0.45f * pwr);
                        const float pitch = (0.94f + 0.06f * pwr + (nextAudioRand01() - 0.5f) * 0.04f) * slowPitch;
                        audio.play3D(d.fireSound, drivePos(d), vol, pitch, 7.0f, 55.0f);
                    }
                    d.lastAudioBurstState = st;
                }
                if (d.piston >= 0) {
                    const auto st = physics->burstPistonState(d.piston);
                    if (st == ra2::sim::PhysicsWorld::BurstState::Firing &&
                        d.lastAudioPistonState != ra2::sim::PhysicsWorld::BurstState::Firing &&
                        !d.fireSound.empty()) {
                        const float pwr = std::clamp(ps.airScale * sim[s].combat.compHpScale(d.comp), 0.f, 1.f);
                        const float vol = 0.78f * (0.55f + 0.45f * pwr);
                        const float pitch = (0.94f + 0.06f * pwr + (nextAudioRand01() - 0.5f) * 0.04f) * slowPitch;
                        audio.play3D(d.fireSound, drivePos(d), vol, pitch, 7.0f, 55.0f);
                    }
                    d.lastAudioPistonState = st;
                }
            }
        }
    };
    // Links refer to a control by its id (first number of its "kind" triple), not by its position in the file.
    auto makeSignals = [&](int slot, auto&& valueOf) {
        std::vector<float> sig;
        for (const BotControl& c : slots[slot].bot.controls) {
            const int id = c.kind[0], ax = c.kind[1] & 0xF;
            if (id < 0 || id > 64) continue;
            const int idx = (id << 4) | ax;
            if (static_cast<int>(sig.size()) <= idx) sig.resize(idx + 1, 0.f);
            sig[idx] = valueOf(c);
        }
        return sig;
    };
    auto keySignals = [&](int slot) {
        return makeSignals(slot, [&](const BotControl& c) {
            auto down = [&](size_t k) { return k < c.keys.size() && IsKeyDown(diToRaylib(c.keys[k])); };
            return c.keys.size() >= 2 ? (down(0) ? 1.f : 0.f) - (down(1) ? 1.f : 0.f) : (down(0) ? 1.f : 0.f);
        });
    };
    auto autoSignals = [&](int slot) {
        const bool turn = std::getenv("RA2_AUTOTURN") != nullptr;
        const bool osc = std::getenv("RA2_AUTOOSC") != nullptr;
        const long sec = physics ? static_cast<long>(physics->stepCount() / ra2::sim::PhysicsWorld::kStepHz) : 0;
        return makeSignals(slot, [&](const BotControl& c) {
            if (osc) {
                if (c.name == "Forward") return sec % 2 == 0 ? 1.f : -1.f;
                if (c.name == "LeftRight") return (sec / 2) % 2 == 0 ? 0.5f : -0.5f;
                return 0.f;
            }
            if (const char* sp = std::getenv("RA2_AUTOSPIN")) if (c.name == sp) return 1.f;
            return c.name == (turn ? "LeftRight" : "Forward") ? 1.f : 0.f;
        });
    };
    struct BotSnap {
        float px = 0.f, py = 0.f, pz = 0.f;
        float vx = 0.f, vy = 0.f, vz = 0.f;
        float wx = 0.f, wy = 0.f, wz = 0.f;
        float qx = 0.f, qy = 0.f, qz = 0.f, qw = 1.f;
        float immobileT = 0.f;
        float radius = 1.0f;
        bool valid = false, eliminated = false, isHuman = false;
        int team = 0;
    };
    std::vector<BotSnap> botSnaps;
    std::vector<int> activeAiSlots;
    const std::vector<float> kZeroSignals(65, 0.f);
    // Snapshot all bot poses once per tick (O(N) Jolt reads), then run AI brains & A* in parallel across cores.
    auto snapshotBots = [&]() {
        const size_t n = sim.size();
        botSnaps.resize(n);
        for (size_t j = 0; j < n; ++j) {
            BotSnap& bs = botSnaps[j];
            bs.eliminated = sim[j].eliminated;
            bs.immobileT = sim[j].immobileT;
            bs.team = slots[j].team;
            bs.radius = std::clamp(slots[j].boundRadius, 0.6f, 2.2f);
            bs.isHuman = !slots[j].isAi && !autoDrive && !headless;
            const ra2::sim::BodyId b = sim[j].dropBody;
            bs.valid = (b != ra2::sim::kInvalidBody);
            if (!bs.valid) continue;
            const auto p = physics->position(b);
            const auto q = physics->orientation(b);
            const auto v = physics->linearVelocity(b);
            const auto w = physics->angularVelocity(b);
            bs.px = p.x; bs.py = p.y; bs.pz = p.z;
            bs.qx = q.x; bs.qy = q.y; bs.qz = q.z; bs.qw = q.w;
            bs.vx = v.x; bs.vy = v.y; bs.vz = v.z;
            bs.wx = w.x; bs.wy = w.y; bs.wz = w.z;
        }
    };
    auto computeAiSignalsForSlot = [&](int slot, float dt) {
        const Slot& s = slots[slot];
        BotSimState& st = sim[slot];
        std::vector<float>& out = st.cmdSignals;
        out.assign(st.sigSize, 0.f);
        if (!st.aiInitialized || !st.hasAiDrive || !st.brain) return;
        const BotSnap& me = botSnaps[slot];
        if (!me.valid) return;
        const float tx = 2.f * (me.qy * st.nfz);
        const float ty = 2.f * (me.qz * st.nfx - me.qx * st.nfz);
        const float tz = 2.f * (-me.qy * st.nfx);
        float wx = st.nfx + me.qw * tx + (me.qy * tz - me.qz * ty);
        float wz = st.nfz + me.qw * tz + (me.qx * ty - me.qy * tx);
        const float wl = std::hypot(wx, wz);
        if (wl < 1e-4f) return;
        wx /= wl; wz /= wl;

        botai::Self sense;
        sense.pos = {me.px, me.pz};
        sense.fwd = {wx, wz};
        sense.y = me.py;
        sense.speed = me.vx * wx + me.vz * wz;
        sense.yawRate = me.wy;
        sense.time = static_cast<float>(physics->stepCount()) / ra2::sim::PhysicsWorld::kStepHz;
        if (st.immobileT > kImmobileGrace) sense.immobileFor = st.immobileT - kImmobileGrace;
        auto hasLiveTargetInZone = [&](ra2::sim::PhysicsWorld::ZoneId zid) {
            for (int grp : physics->zoneOccupants(zid)) {
                if (grp < 0 || grp >= static_cast<int>(botSnaps.size()) || grp == slot) continue;
                if (matchType == MatchType::TeamMatch && botSnaps[grp].team == me.team) continue;
                if (!botSnaps[grp].eliminated && botSnaps[grp].immobileT <= kImmobileGrace) return true;
            }
            return false;
        };
        if (!st.whipZone.empty()) {
            bool hasMatching = false;
            for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                if (lower(s.zones[zi].name) == st.whipZone) {
                    hasMatching = true;
                    if (hasLiveTargetInZone(st.botZoneIds[zi])) { sense.inSmartZone = true; break; }
                }
            }
            if (!hasMatching) {
                for (auto zid : st.botZoneIds) {
                    if (hasLiveTargetInZone(zid)) { sense.inSmartZone = true; break; }
                }
            }
        } else {
            for (auto zid : st.botZoneIds) {
                if (hasLiveTargetInZone(zid)) { sense.inSmartZone = true; break; }
            }
        }
        const bool isInverted = (1.f - 2.f * (me.qx * me.qx + me.qz * me.qz)) < 0.f;
        sense.inverted = !matchOver && isInverted;
        std::vector<botai::Enemy> enemies;
        enemies.reserve(botSnaps.size());
        for (int j = 0; j < static_cast<int>(botSnaps.size()); ++j) {
            const BotSnap& ej = botSnaps[j];
            if (j == slot || !ej.valid || ej.eliminated) continue;
            if (matchType == MatchType::TeamMatch && ej.team == me.team) continue;
            int& view = st.writeOff[j];
            if (ej.immobileT > kImmobileGrace) {
                if (view == 0) {
                    st.aiRngState ^= st.aiRngState << 13;
                    st.aiRngState ^= st.aiRngState >> 17;
                    st.aiRngState ^= st.aiRngState << 5;
                    view = (st.aiRngState % 10 == 0) ? 2 : 1;
                }
                if (view == 1) continue;
            } else view = 0;
            enemies.push_back({j, {ej.px, ej.pz}, ej.isHuman, ej.py});
        }
        botai::KothInfo kothInfo;
        const botai::KothInfo* kothPtr = nullptr;
        if (matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0 && kingZoneIdx < static_cast<int>(arenaZoneIds.size())) {
            kothInfo.active = true;
            kothInfo.center = kingZoneCenter;
            kothInfo.y = kingZoneY;
            kothInfo.radius = kingZoneRadius;
            kothInfo.soleKingId = kothSoleKing;
            for (int grp : physics->zoneOccupants(arenaZoneIds[kingZoneIdx])) {
                if (grp == slot) { kothInfo.selfInZone = true; break; }
            }
            kothPtr = &kothInfo;
        }
        const botai::Output bo = st.brain->step(dt, sense, enemies, arenaHazards, &arenaNavGrid, kothPtr, &frameRepathBudget);
        const float go = bo.throttle / 100.f * st.driveSign * (isInverted ? -1.f : 1.f);
        const float turn = bo.turn / 100.f * st.steerSign;
        for (int idx : st.ctrlFwdIdxs) out[idx] = go;
        for (int idx : st.ctrlTurnIdxs) out[idx] = turn;
        const float fireVal = (bo.fire || bo.selfRight) ? 1.f : 0.f;
        if (st.aiZoneRules.empty()) {
            for (int idx : st.ctrlFireIdxs) out[idx] = fireVal;
        }
        const float spinVal = bo.spin ? 1.f : 0.f;
        for (int idx : st.ctrlSpinIdxs) out[idx] = spinVal;
        for (int idx : st.ctrlWhipIdxs) out[idx] = bo.whipAnalog;
        if (bo.selfRight) {
            for (int idx : st.ctrlSrimechIdxs) out[idx] = 1.f;
        }

        if (st.isPoker) st.pokerCooldown = std::max(0.f, st.pokerCooldown - dt);
        struct FireLinkReq { int comp; int idx; int trigOrder; bool want; };
        FireLinkReq reqBuf[16];
        std::vector<FireLinkReq> reqHeap;
        int nReqs = 0;
        const int totalLinks = static_cast<int>(st.aiFireLinks.size());
        FireLinkReq* reqs = totalLinks <= 16 ? reqBuf : (reqHeap.resize(totalLinks), reqHeap.data());
        for (const auto& afl : st.aiFireLinks) {
            bool matchingOcc = false;
            if (afl.hasMatchingZone) {
                for (int zi : afl.zoneIdxs) {
                    if (hasLiveTargetInZone(st.botZoneIds[zi])) { matchingOcc = true; break; }
                }
            }
            const bool shouldFire = bo.selfRight || (afl.hasMatchingZone ? matchingOcc : bo.fire);
            reqs[nReqs++] = {afl.comp, afl.idx, afl.trigOrder, shouldFire};
        }
        auto isCompIdle = [&](int comp) {
            for (const Drive& d : st.drives) {
                if (d.detached || d.comp != comp) continue;
                if (d.piston >= 0 && !physics->burstPistonReady(d.piston)) return false;
                if (d.burst >= 0 && physics->burstMotorState(d.burst) != ra2::sim::PhysicsWorld::BurstState::Idle) return false;
            }
            return true;
        };
        if (st.isPoker && st.pokerTriggers.size() > 1 && !bo.selfRight) {
            int chosen = -1;
            if (st.pokerCooldown <= 0.f) {
                const int tn = static_cast<int>(st.pokerTriggers.size());
                for (int off = 0; off < tn; ++off) {
                    const int cand = (st.pokerTrigIdx + off) % tn;
                    for (int ri = 0; ri < nReqs; ++ri) {
                        if (reqs[ri].trigOrder == cand && reqs[ri].want && isCompIdle(reqs[ri].comp)) { chosen = cand; break; }
                    }
                    if (chosen >= 0) {
                        st.pokerTrigIdx = (chosen + 1) % tn;
                        st.pokerCooldown = 0.5f;
                        break;
                    }
                }
            }
            for (int ri = 0; ri < nReqs; ++ri)
                out[reqs[ri].idx] = (reqs[ri].trigOrder >= 0 ? (reqs[ri].trigOrder == chosen) : reqs[ri].want) ? 1.f : 0.f;
        } else if (st.aiZoneRules.empty()) {
            for (int ri = 0; ri < nReqs; ++ri) out[reqs[ri].idx] = reqs[ri].want ? 1.f : 0.f;
        }
        if (!st.aiZoneRules.empty()) {
            for (BotSimState::AiZoneRuleState& zr : st.aiZoneRules) {
                zr.cooldown = std::max(0.f, zr.cooldown - dt);
                bool trig = false;
                if (!zr.zoneIdxs.empty()) {
                    for (int zi : zr.zoneIdxs) {
                        if (hasLiveTargetInZone(st.botZoneIds[zi])) { trig = true; break; }
                    }
                } else {
                    trig = sense.inSmartZone;
                }
                if (trig && zr.cooldown <= 0.f && !zr.ctrlIdxs.empty()) {
                    const int cidx = zr.ctrlIdxs[zr.rrIdx % static_cast<int>(zr.ctrlIdxs.size())];
                    out[cidx] = 1.f;
                    zr.rrIdx = (zr.rrIdx + 1) % static_cast<int>(zr.ctrlIdxs.size());
                    zr.cooldown = zr.reloadSecs;
                }
            }
            if (bo.selfRight && st.ctrlSrimechIdxs.empty()) {
                for (int ri = 0; ri < nReqs; ++ri) out[reqs[ri].idx] = 1.f;
            }
        }
    };
    auto stepAiBatch = [&](float dt, bool allowSlot0Player) {
        snapshotBots();
        if (!arenaNavGrid.empty()) {
            int elimCount = 0;
            for (const BotSnap& bs : botSnaps) {
                if (bs.valid && bs.eliminated && bs.py > arena.deathY + 0.05f) ++elimCount;
            }
            const float simTime = static_cast<float>(physics->stepCount()) / ra2::sim::PhysicsWorld::kStepHz;
            if (elimCount != lastDynElimCount || (elimCount > 0 && simTime >= nextDynNavStampT)) {
                dynNavObsScratch.clear();
                for (const BotSnap& bs : botSnaps) {
                    if (bs.valid && bs.eliminated && bs.py > arena.deathY + 0.05f) {
                        dynNavObsScratch.push_back({bs.px, bs.py, bs.pz, bs.radius});
                    }
                }
                arenaNavGrid.stampDynamicObstacles(dynNavObsScratch);
                lastDynElimCount = elimCount;
                nextDynNavStampT = simTime + 0.25f;
            }
        }
        frameRepathBudget.store(headless ? 16 : 8, std::memory_order_relaxed);
        activeAiSlots.clear();
        for (size_t k = 0; k < sim.size(); ++k) {
            if (sim[k].drives.empty()) continue;
            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) continue;
            if (allowSlot0Player && k == 0 && !autoDrive && !slots[0].isAi) continue;
            activeAiSlots.push_back(static_cast<int>(k));
        }
        const int nAi = static_cast<int>(activeAiSlots.size());
        if (nAi >= 8) {
            physics->parallelFor(nAi, 4, [&](int b, int e) {
                for (int ai = b; ai < e; ++ai) computeAiSignalsForSlot(activeAiSlots[ai], dt);
            });
        } else {
            for (int ai = 0; ai < nAi; ++ai) computeAiSignalsForSlot(activeAiSlots[ai], dt);
        }
        for (size_t k = 0; k < sim.size(); ++k) {
            if (sim[k].drives.empty()) continue;
            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) {
                applyDrive(static_cast<int>(k), kZeroSignals);
            } else if (allowSlot0Player && k == 0 && !autoDrive && !slots[0].isAi) {
                applyDrive(0, keySignals(0));
            } else {
                applyDrive(static_cast<int>(k), sim[k].cmdSignals);
            }
        }
    };
    auto markBotEliminated = [&](size_t k, ElimReason reason) {
        if (k >= sim.size() || sim[k].eliminated) return;
        sim[k].eliminated = true;
        sim[k].elimReason = reason;
        lastElimReason = reason;
        const char* rTxt = (reason == ElimReason::RingOut) ? "Eliminated"
                         : (reason == ElimReason::Destroyed) ? "Destroyed" : "Immobile";
        const std::string nm = (k < slots.size() && !slots[k].bot.name.empty())
                             ? slots[k].bot.name : ("Bot " + std::to_string(k + 1));
        recentElims.push_back(nm + " (" + rTxt + ")");
        if (recentElims.size() > 3) recentElims.erase(recentElims.begin());
        int aliveLoaded = 0;
        for (size_t j = 0; j < slots.size() && j < sim.size(); ++j) {
            if (slots[j].loaded && !sim[j].eliminated) ++aliveLoaded;
        }
        const bool activeAudio = audio.isEnabled() && screen == Scr::Match && !showControls && !showPauseMenu && !showOptions;
        crowdAudio.onElimination(audio, activeAudio, aliveLoaded <= 1);
        if (reason == ElimReason::Destroyed) {
            Vec3 elimPos{0.f, 0.f, 0.f};
            if (physics && sim[k].dropBody != ra2::sim::kInvalidBody) {
                const auto ep = physics->position(sim[k].dropBody);
                elimPos = {ep.x, ep.y, ep.z};
            } else if (k < slots.size()) {
                elimPos = {slots[k].target.x, slots[k].target.y, slots[k].target.z};
            }
            cinematicCam.onElimination(matchElapsed, {elimPos.x, elimPos.y, elimPos.z}, static_cast<int>(k), true);
        }
    };
    auto updateImmobility = [&](float dt) {
        for (size_t k = 0; k < sim.size(); ++k) {
            auto& st = sim[k];
            if (st.dropBody == ra2::sim::kInvalidBody || st.eliminated) continue;
            const auto p = physics->position(st.dropBody);
            if (p.y < arena.deathY) { markBotEliminated(k, ElimReason::RingOut); continue; }
            const auto w = physics->angularVelocity(st.dropBody);
            const auto q = physics->orientation(st.dropBody);
            if (!st.anchorSet) {
                float r = 0.f;
                for (const SimHull& h : slots[k].hulls) {
                    if (!h.isChassis) continue;
                    for (size_t i = 0; i + 2 < h.xyz.size(); i += 3) r = std::max(r, std::hypot(h.xyz[i], h.xyz[i + 2]));
                }
                if (r <= 0.f) {
                    for (const SimHull& h : slots[k].hulls)
                        for (size_t i = 0; i + 2 < h.xyz.size(); i += 3) r = std::max(r, std::hypot(h.xyz[i], h.xyz[i + 2]));
                }
                st.immobileR = std::clamp(r * 0.80f, 0.50f, 0.95f);
                st.invertible = gAi.isInvertible(slots[k].path, slots[k].bot.name);
                st.anchor = {p.x, p.y, p.z}; st.turned = 0.f; st.anchorSet = true;
            }
            const float upY = 1.f - 2.f * (q.x * q.x + q.z * q.z);
            const bool canTurnReset = (upY >= 0.2f) || st.invertible;
            if (canTurnReset) st.turned += w.y * dt;
            else st.turned = 0.f;
            const float dx = p.x - st.anchor.x, dy = p.y - st.anchor.y, dz = p.z - st.anchor.z;
            const float distXZ = std::hypot(dx, dz);
            const float immobileY = std::max(0.85f, st.immobileR);
            if (distXZ > st.immobileR || std::fabs(dy) > immobileY ||
                (canTurnReset && std::fabs(st.turned) > 3.14159f)) {
                st.anchor = {p.x, p.y, p.z}; st.turned = 0.f; st.immobileT = 0.f;
                st.lastImmobileBeepSec = -1;
            } else {
                st.immobileT += dt;
                if (st.immobileT > kImmobileGrace) {
                    const int rem = std::max(0, static_cast<int>(std::ceil(kImmobileGrace + kImmobileCountdown - st.immobileT)));
                    if (rem >= 1 && rem <= 10 && rem != st.lastImmobileBeepSec) {
                        st.lastImmobileBeepSec = rem;
                        if (audio.isEnabled() && screen == Scr::Match && (matchElapsed - crowdAudio.lastImmobileBeepT) >= 0.25f) {
                            audio.play3D("sounds\\immobile_countdown.wav", {p.x, p.y, p.z}, 0.55f, 1.0f, 10.0f, 55.0f);
                            crowdAudio.lastImmobileBeepT = matchElapsed;
                        }
                    }
                } else {
                    st.lastImmobileBeepSec = -1;
                }
            }
            if (st.immobileT > kImmobileGrace + kImmobileCountdown) { markBotEliminated(k, ElimReason::Immobile); }
        }
    };
    const bool dbgZone = std::getenv("RA2_DBGZONE") != nullptr;
    const bool dbgDmg = std::getenv("RA2_DBGDMG") != nullptr;
    auto syncBotCombatDegradation = [&](int botIdx) {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || botIdx >= static_cast<int>(slots.size())) return;
        const auto& st = sim[botIdx];
        const auto& s = slots[botIdx];
        float elecWeighted = 0.f, elecRateSum = 0.f;
        float airWeighted = 0.f, airRateSum = 0.f;
        for (size_t ci = 0; ci < s.bot.components.size() && ci < st.combat.comps.size(); ++ci) {
            const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file);
            if (!cst) continue;
            const float sc = st.combat.comps[ci].hpScale();
            if (cst->base == "Battery") {
                const float w = std::max(0.f, cst->elecRate);
                elecWeighted += w * sc;
                elecRateSum += w;
            } else if (cst->base == "AirTank") {
                const float w = std::max(0.f, cst->airRate);
                airWeighted += w * sc;
                airRateSum += w;
            }
        }
        physics->setBotPowerHpScale(botIdx, elecRateSum > 0.f ? (elecWeighted / elecRateSum) : 1.f,
                                    airRateSum > 0.f ? (airWeighted / airRateSum) : 1.f);
        for (const Drive& d : st.drives) {
            if (d.detached) continue;
            const float sc = st.combat.compHpScale(d.comp);
            if (d.piston >= 0) physics->setBurstPistonHpScale(d.piston, sc);
            if (d.slider >= 0) physics->setSliderHpScale(d.slider, sc);
            if (d.burst >= 0) physics->setBurstMotorHpScale(d.burst, sc);
            if (d.wheel >= 0) physics->setWheelHpScale(d.wheel, sc);
            if (d.hinge >= 0 && d.burst < 0 && d.wheel < 0) physics->setHingeHpScale(d.hinge, sc);
        }
    };
    auto compWorldPos = [&](int botIdx, int compIdx) -> Vec3 {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return {0.f, 0.f, 0.f};
        const auto& st = sim[botIdx];
        const int bIdx = (compIdx >= 0 && compIdx < static_cast<int>(st.bodyOfComp.size())) ? st.bodyOfComp[compIdx] : 0;
        const ra2::sim::BodyId bid =
            (bIdx >= 0 && bIdx < static_cast<int>(st.simBodies.size()) && st.simBodies[bIdx] != ra2::sim::kInvalidBody)
                ? st.simBodies[bIdx]
                : st.dropBody;
        if (bid == ra2::sim::kInvalidBody) return {0.f, 0.f, 0.f};
        const auto org = physics->origin(bid);
        const auto q = physics->orientation(bid);
        const float q4[4] = {q.x, q.y, q.z, q.w};
        const Vec3 lp = (compIdx >= 0 && compIdx < static_cast<int>(st.combat.comps.size()))
                            ? st.combat.comps[compIdx].bodyLocalPos
                            : Vec3{};
        const Vec3 r = ra2::combat::rotateByQuat(q4, lp);
        return {org.x + r.x, org.y + r.y, org.z + r.z};
    };
    const bool dbgDetach = std::getenv("RA2_DBGDETACH") != nullptr;
    auto detachBotComponent = [&](int botIdx, int rootCompIdx) {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || botIdx >= static_cast<int>(slots.size())) return;
        auto& st = sim[botIdx];
        const auto& s = slots[botIdx];
        const int nComps = static_cast<int>(s.bot.components.size());
        const int nBodies = static_cast<int>(st.simBodies.size());
        const std::vector<int> detached = ra2::combat::detachSubtree(s.bot, st.combat, rootCompIdx);
        if (detached.empty()) return;

        std::vector<bool> isDetached(nComps, false);
        for (int ci : detached) if (ci >= 0 && ci < nComps) isDetached[ci] = true;

        struct BodySnap {
            bool valid = false;
            ra2::sim::V3 org{}, com{}, linVel{}, angVel{};
            ra2::sim::Quat4 q{};
            std::array<float, 16> mat{};
        };
        std::vector<BodySnap> snaps(nBodies);
        for (int bi = 0; bi < nBodies; ++bi) {
            const ra2::sim::BodyId bid = st.simBodies[bi];
            if (bid == ra2::sim::kInvalidBody) continue;
            BodySnap& bs = snaps[bi];
            bs.valid = true;
            bs.org = physics->origin(bid);
            bs.com = physics->position(bid);
            bs.q = physics->orientation(bid);
            bs.linVel = physics->linearVelocity(bid);
            bs.angVel = physics->angularVelocity(bid);
            const float xx = bs.q.x * bs.q.x, yy = bs.q.y * bs.q.y, zz = bs.q.z * bs.q.z;
            bs.mat = {
                1.f - 2.f * (yy + zz), 2.f * (bs.q.x * bs.q.y + bs.q.z * bs.q.w), 2.f * (bs.q.x * bs.q.z - bs.q.y * bs.q.w), 0.f,
                2.f * (bs.q.x * bs.q.y - bs.q.z * bs.q.w), 1.f - 2.f * (xx + zz), 2.f * (bs.q.y * bs.q.z + bs.q.x * bs.q.w), 0.f,
                2.f * (bs.q.x * bs.q.z + bs.q.y * bs.q.w), 2.f * (bs.q.y * bs.q.z - bs.q.x * bs.q.w), 1.f - 2.f * (xx + yy), 0.f,
                bs.org.x, bs.org.y, bs.org.z, 1.f
            };
        }

        std::vector<bool> affectedBody(nBodies, false);
        std::vector<ra2::sim::PhysicsWorld::HullPart> rawDetachedHulls;
        std::vector<Vec3> worldVerts;
        Vec3 ptSum{0.f, 0.f, 0.f};
        size_t ptCount = 0;
        float rawDebrisMass = 0.f;
        for (size_t hi = 0; hi < s.hulls.size() && hi < st.hullBodyIdx.size(); ++hi) {
            const int hb = st.hullBodyIdx[hi];
            if (hb < 0 || hb >= nBodies) continue;
            const SimHull& h = s.hulls[hi];
            if (h.comp < 0 || h.comp >= nComps || !isDetached[h.comp]) continue;
            affectedBody[hb] = true;
            if (!snaps[hb].valid) continue;
            const float q4[4] = {snaps[hb].q.x, snaps[hb].q.y, snaps[hb].q.z, snaps[hb].q.w};
            ra2::sim::PhysicsWorld::HullPart wp = h;
            for (size_t k = 0; k + 2 < wp.xyz.size(); k += 3) {
                const Vec3 r = ra2::combat::rotateByQuat(q4, Vec3{wp.xyz[k], wp.xyz[k + 1], wp.xyz[k + 2]});
                const Vec3 wpt{snaps[hb].org.x + r.x, snaps[hb].org.y + r.y, snaps[hb].org.z + r.z};
                wp.xyz[k] = wpt.x; wp.xyz[k + 1] = wpt.y; wp.xyz[k + 2] = wpt.z;
                ptSum.x += wpt.x; ptSum.y += wpt.y; ptSum.z += wpt.z;
                worldVerts.push_back(wpt);
                ++ptCount;
            }
            if (h.mass > 0.f) rawDebrisMass += h.mass;
            rawDetachedHulls.push_back(std::move(wp));
            st.hullBodyIdx[hi] = -2;
        }
        for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
            const int c = s.gpu[gi].comp;
            if (c >= 0 && c < nComps && isDetached[c] && st.partBodyIdx[gi] >= 0 && st.partBodyIdx[gi] < nBodies) {
                affectedBody[st.partBodyIdx[gi]] = true;
            }
        }

        // Gather remaining attached hulls per affected body so we know which child bodies became empty.
        std::vector<std::vector<ra2::sim::PhysicsWorld::HullPart>> remByBody(nBodies);
        std::vector<float> rawRemMass(nBodies, 0.f);
        for (size_t hi = 0; hi < s.hulls.size() && hi < st.hullBodyIdx.size(); ++hi) {
            const int hb = st.hullBodyIdx[hi];
            if (hb < 0 || hb >= nBodies || !affectedBody[hb]) continue;
            remByBody[hb].push_back(s.hulls[hi]);
            if (s.hulls[hi].mass > 0.f) rawRemMass[hb] += s.hulls[hi].mass;
        }

        // Disable Drive constraints only when the motor/actuator itself detached or its body became empty.
        // When only a wheel detaches from an intact motor/steering hub, disable Magic Mobility wheel propulsion
        // but keep the hinge active so the axle stays attached to the motor.
        for (Drive& d : st.drives) {
            if (d.detached) continue;
            bool motorGone = (d.comp >= 0 && d.comp < nComps && st.combat.comps[d.comp].detachState != 0);
            if (!motorGone && d.bodyIdx > 0 && d.bodyIdx < nBodies && affectedBody[d.bodyIdx] && remByBody[d.bodyIdx].empty()) {
                motorGone = true;
            }
            if (motorGone) {
                if (d.burst >= 0) physics->disableBurstMotor(d.burst);
                if (d.piston >= 0) physics->disableBurstPiston(d.piston);
                if (d.wheel >= 0) { physics->disableWheel(d.wheel, true); d.wheel = -1; }
                if (d.slider >= 0) physics->disableConstraint(d.slider);
                if (d.hinge >= 0) physics->disableConstraint(d.hinge);
                d.detached = true;
                continue;
            }
            if (d.wheel >= 0 && !d.wheelComps.empty()) {
                bool anyWheelLeft = false;
                for (int wc : d.wheelComps) {
                    if (wc >= 0 && wc < nComps && st.combat.comps[wc].detachState == 0) { anyWheelLeft = true; break; }
                }
                if (!anyWheelLeft) {
                    physics->disableWheel(d.wheel, false);
                    d.wheel = -1;
                }
            }
        }
        for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
            const int zc = s.zones[zi].comp;
            if (zc >= 0 && zc < nComps && st.combat.comps[zc].detachState != 0) {
                physics->disableZone(st.botZoneIds[zi]);
            }
        }

        // Rebuild affected bodies with remaining hulls or remove emptied child bodies before next step.
        for (int bi = 0; bi < nBodies; ++bi) {
            if (!affectedBody[bi] || st.simBodies[bi] == ra2::sim::kInvalidBody) continue;
            if (remByBody[bi].empty() && bi > 0) {
                // Defensively re-parent any still-attached visual parts (e.g. hull-less custom/DSL motor axles).
                for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
                    if (st.partBodyIdx[gi] != bi) continue;
                    const GpuPart& g = s.gpu[gi];
                    if (g.comp < 0 || g.comp >= nComps || isDetached[g.comp]) continue;
                    const int fallbackB = std::clamp(st.bodyOfComp[g.comp], 0, nBodies - 1);
                    if (fallbackB != bi && st.simBodies[fallbackB] != ra2::sim::kInvalidBody) {
                        st.partBodyIdx[gi] = fallbackB;
                        auto& srcOb = st.opaqueByBody[bi];
                        srcOb.erase(std::remove(srcOb.begin(), srcOb.end(), static_cast<int>(gi)), srcOb.end());
                        if (g.kind == 0 && !g.translucent && !g.isInternalHidden) {
                            st.opaqueByBody[fallbackB].push_back(static_cast<int>(gi));
                        }
                    }
                }
                physics->removeBody(st.simBodies[bi]);
                st.simBodies[bi] = ra2::sim::kInvalidBody;
                if (bi < static_cast<int>(st.bodyValid.size())) st.bodyValid[bi] = false;
            } else if (!remByBody[bi].empty()) {
                if (bi > 0 && rawRemMass[bi] > 0.f && rawRemMass[bi] < st.minChildMass) {
                    const float sc = st.minChildMass / rawRemMass[bi];
                    for (auto& h : remByBody[bi]) if (h.mass > 0.f) h.mass *= sc;
                }
                physics->rebuildDynamicCompound(st.simBodies[bi], remByBody[bi], 0.5f, rawRemMass[bi]);
            }
        }

        // Spawn a single loose Arenium debris body preserving exact live world pose & momentum.
        ra2::sim::BodyId debrisBodyId = ra2::sim::kInvalidBody;
        ra2::sim::V3 debrisOrigin{};
        float debrisBoundR = 0.5f;
        if (ptCount > 0 && !rawDetachedHulls.empty()) {
            debrisOrigin = {ptSum.x / static_cast<float>(ptCount), ptSum.y / static_cast<float>(ptCount),
                            ptSum.z / static_cast<float>(ptCount)};
            for (auto& wp : rawDetachedHulls) {
                for (size_t k = 0; k + 2 < wp.xyz.size(); k += 3) {
                    wp.xyz[k] -= debrisOrigin.x;
                    wp.xyz[k + 1] -= debrisOrigin.y;
                    wp.xyz[k + 2] -= debrisOrigin.z;
                    const float distSq = wp.xyz[k] * wp.xyz[k] + wp.xyz[k + 1] * wp.xyz[k + 1] + wp.xyz[k + 2] * wp.xyz[k + 2];
                    debrisBoundR = std::max(debrisBoundR, std::sqrt(distSq) + 0.35f);
                }
            }
            int rootBIdx = (rootCompIdx >= 0 && rootCompIdx < static_cast<int>(st.bodyOfComp.size()))
                               ? st.bodyOfComp[rootCompIdx]
                               : 0;
            if (rootCompIdx >= 0 && rootCompIdx < static_cast<int>(st.axleIdx.size()) && st.axleIdx[rootCompIdx] >= 0) {
                rootBIdx = st.axleIdx[rootCompIdx];
            }
            if (rootBIdx < 0 || rootBIdx >= nBodies || !snaps[rootBIdx].valid) rootBIdx = 0;
            const BodySnap& rp = snaps[rootBIdx];
            const float rx = debrisOrigin.x - rp.com.x, ry = debrisOrigin.y - rp.com.y, rz = debrisOrigin.z - rp.com.z;
            ra2::sim::V3 linVel{
                rp.linVel.x + (rp.angVel.y * rz - rp.angVel.z * ry),
                rp.linVel.y + (rp.angVel.z * rx - rp.angVel.x * rz),
                rp.linVel.z + (rp.angVel.x * ry - rp.angVel.y * rx)
            };
            if (snaps[0].valid) {
                const float ox = debrisOrigin.x - snaps[0].com.x;
                const float oy = debrisOrigin.y - snaps[0].com.y;
                const float oz = debrisOrigin.z - snaps[0].com.z;
                const float ol = std::sqrt(ox * ox + oy * oy + oz * oz);
                if (ol > 1e-3f) {
                    linVel.x += (ox / ol) * 1.2f;
                    linVel.y += (oy / ol) * 0.6f + 0.35f;
                    linVel.z += (oz / ol) * 1.2f;
                }
            }
            const float lSpd = std::sqrt(linVel.x * linVel.x + linVel.y * linVel.y + linVel.z * linVel.z);
            if (lSpd > 35.f) {
                const float sCap = 35.f / lSpd;
                linVel.x *= sCap; linVel.y *= sCap; linVel.z *= sCap;
            }
            ra2::sim::V3 angVel = rp.angVel;
            const float aSpd = std::sqrt(angVel.x * angVel.x + angVel.y * angVel.y + angVel.z * angVel.z);
            if (aSpd > 30.f) {
                const float aCap = 30.f / aSpd;
                angVel.x *= aCap; angVel.y *= aCap; angVel.z *= aCap;
            }
            debrisBodyId = physics->addDebrisCompound(rawDetachedHulls, debrisOrigin, 0.5f, linVel, angVel,
                                                      botIdx, 0.25f, rawDebrisMass);
        }

        auto mulColMat = [](const std::array<float, 16>& a, const std::array<float, 16>& b) {
            std::array<float, 16> out{};
            for (int col = 0; col < 4; ++col)
                for (int row = 0; row < 4; ++row)
                    for (int k = 0; k < 4; ++k) out[col * 4 + row] += a[k * 4 + row] * b[col * 4 + k];
            return out;
        };
        auto transColMat = [](float x, float y, float z) {
            return std::array<float, 16>{1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  x, y, z, 1};
        };
        auto rotAxisColMat = [](ra2::sim::V3 ax, float rad) {
            const float al = std::sqrt(ax.x * ax.x + ax.y * ax.y + ax.z * ax.z);
            if (al < 1e-6f) return std::array<float, 16>{1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};
            const float x = ax.x / al, y = ax.y / al, z = ax.z / al;
            const float c = std::cos(rad), s = std::sin(rad), t = 1.f - c;
            return std::array<float, 16>{
                t * x * x + c,     t * x * y + s * z, t * x * z - s * y, 0.f,
                t * x * y - s * z, t * y * y + c,     t * y * z + s * x, 0.f,
                t * x * z + s * y, t * y * z - s * x, t * z * z + c,     0.f,
                0.f,               0.f,               0.f,               1.f
            };
        };

        DebrisBody db;
        db.body = debrisBodyId;
        db.boundRadius = debrisBoundR;
        if (debrisBodyId != ra2::sim::kInvalidBody) {
            const auto dCom = physics->position(debrisBodyId);
            const float dx = dCom.x - debrisOrigin.x, dy = dCom.y - debrisOrigin.y, dz = dCom.z - debrisOrigin.z;
            db.boundRadius += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        const std::array<float, 16> tNegDebris = transColMat(-debrisOrigin.x, -debrisOrigin.y, -debrisOrigin.z);
        const std::array<float, 16> tNegOrig0 = transColMat(-s.origin0.x, -s.origin0.y, -s.origin0.z);
        bool powerChanged = false;
        for (int ci : detached) {
            if (ci < 0 || ci >= nComps) continue;
            if (const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file)) {
                if (cst->base == "Battery" || cst->base == "AirTank") powerChanged = true;
            }
        }
        for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
            const int c = s.gpu[gi].comp;
            if (c < 0 || c >= nComps || !isDetached[c] || st.partBodyIdx[gi] == -2) continue;
            const int oldBIdx = std::clamp(st.partBodyIdx[gi], 0, std::max(0, nBodies - 1));
            if (debrisBodyId != ra2::sim::kInvalidBody && oldBIdx < nBodies && snaps[oldBIdx].valid) {
                std::array<float, 16> relMat = mulColMat(tNegDebris, mulColMat(snaps[oldBIdx].mat, tNegOrig0));
                if (gi < st.partSteerRoll.size() && st.partSteerRoll[gi] >= 0 &&
                    st.partSteerRoll[gi] < static_cast<int>(st.steerRolls.size())) {
                    const auto& sr = st.steerRolls[st.partSteerRoll[gi]];
                    const float rollRad = physics->wheelRollAngle(sr.wheel);
                    const float px = s.origin0.x + sr.pivot.x, py = s.origin0.y + sr.pivot.y, pz = s.origin0.z + sr.pivot.z;
                    relMat = mulColMat(relMat, mulColMat(transColMat(px, py, pz),
                                                         mulColMat(rotAxisColMat(sr.axis, rollRad), transColMat(-px, -py, -pz))));
                }
                db.parts.push_back({botIdx, static_cast<int>(gi), relMat});
            }
            st.partBodyIdx[gi] = -2;
            if (gi < st.partSteerRoll.size()) st.partSteerRoll[gi] = -1;
        }
        for (int bi = 0; bi < nBodies; ++bi) {
            auto& ob = st.opaqueByBody[bi];
            ob.erase(std::remove_if(ob.begin(), ob.end(),
                                    [&](int gi) { return gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] < 0; }),
                     ob.end());
        }
        if (debrisBodyId != ra2::sim::kInvalidBody && !db.parts.empty()) {
            if (!headless) particles.emitDetachBurst(debrisOrigin.x, debrisOrigin.y, debrisOrigin.z);
            debrisBodies.push_back(std::move(db));
            size_t matchBots = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++matchBots;
            const size_t maxDebrisBodies = std::max<size_t>(1, matchBots) * kDebrisPerBot;
            while (debrisBodies.size() > maxDebrisBodies) {
                // Priority eviction: prefer behind/off-screen, sleeping, distant, older debris; never evict the newest.
                float fx = lastCamTarget.x - lastCamPos.x;
                float fy = lastCamTarget.y - lastCamPos.y;
                float fz = lastCamTarget.z - lastCamPos.z;
                const float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
                if (fl > 1e-4f) { fx /= fl; fy /= fl; fz /= fl; }
                else { fx = 0.f; fy = 0.f; fz = -1.f; }
                size_t victim = 0;
                float bestScore = -1e30f;
                const size_t limit = debrisBodies.size() > 1 ? debrisBodies.size() - 1 : 1;
                for (size_t di = 0; di < limit; ++di) {
                    const DebrisBody& cand = debrisBodies[di];
                    const auto cp = physics->position(cand.body);
                    const float vx = cp.x - lastCamPos.x, vy = cp.y - lastCamPos.y, vz = cp.z - lastCamPos.z;
                    const float dist = std::sqrt(vx * vx + vy * vy + vz * vz);
                    const float fwdDot = vx * fx + vy * fy + vz * fz;
                    float score = dist * 0.5f + static_cast<float>(limit - di) * 0.02f;
                    if (fwdDot < -cand.boundRadius) score += 1000.f;
                    if (physics->isSleeping(cand.body)) score += 200.f;
                    if (score > bestScore) { bestScore = score; victim = di; }
                }
                physics->removeBody(debrisBodies[victim].body);
                debrisBodies.erase(debrisBodies.begin() + static_cast<ptrdiff_t>(victim));
            }
        } else if (debrisBodyId != ra2::sim::kInvalidBody) {
            physics->removeBody(debrisBodyId);
        }
        if (powerChanged) {
            float elecMaxCharge = 0.f, elecMaxOut = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f;
            bool hasBattery = false, hasAirTank = false;
            for (int ci = 0; ci < nComps && ci < static_cast<int>(st.combat.comps.size()); ++ci) {
                if (st.combat.comps[ci].detachState != 0) continue;
                const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file);
                if (!cst) continue;
                if (cst->base == "Battery") {
                    elecMaxCharge += std::max(0.f, cst->elecTotal);
                    elecMaxOut += std::max(0.f, cst->elecRate);
                    hasBattery = true;
                } else if (cst->base == "AirTank") {
                    airMaxCharge += std::max(0.f, cst->airTotal);
                    airMaxOut += std::max(0.f, cst->airRate);
                    hasAirTank = true;
                }
            }
            physics->updateBotPowerCapacity(botIdx, elecMaxCharge, elecMaxOut, airMaxCharge, airMaxOut, hasBattery, hasAirTank);
        }
        syncBotCombatDegradation(botIdx);
        if (dbgDmg || dbgDetach) {
            std::fprintf(stderr, "[DETACH] t=%.2f slot=%d(%s) root=c%d(%s) chain=%zu mass=%.1f debris=%zu\n",
                         matchElapsed, botIdx + 1, s.bot.name.c_str(), rootCompIdx,
                         s.bot.components[rootCompIdx].file.c_str(), detached.size(),
                         rawDebrisMass, debrisBodies.size());
        }
    };
    auto processCombatImpacts = [&]() {
        if (!physics) return;
        const auto impacts = physics->drainImpacts();
        if (matchOver || impacts.empty()) return;
        std::vector<std::pair<int, int>> pendingFractures;
        struct PendingImpactSfx {
            std::string clip;
            Vec3 pos{};
            float volume = 0.f;
            float pitch = 1.f;
            float refDist = 6.f;
            float maxDist = 55.f;
            float priority = 0.f;
        };
        std::vector<PendingImpactSfx> pendingImpactSfx;
        const bool playCombatAudio = audio.isEnabled() && screen == Scr::Match && !showControls;
        const float slowPitch = (kTimeScales[timeScaleIdx] < 1.f) ? std::max(0.60f, kTimeScales[timeScaleIdx]) : 1.f;
        const Vec3 lisPos = audio.listenerPos();
        const Vec3 lisRight = audio.listenerRight();
        auto queueImpactSfx = [&](const std::string& clip, Vec3 pos, float vol, float pitch,
                                  float refDist, float maxDist, float bonusPriority = 0.f) {
            if (!playCombatAudio || clip.empty() || vol <= 1e-3f) return;
            const auto sp = ra2::audio::computeSpatial(pos, lisPos, lisRight, vol, refDist, maxDist);
            if (!sp.audible) return;
            pendingImpactSfx.push_back({clip, pos, vol, pitch, refDist, maxDist, sp.volume + bonusPriority});
        };

        auto applyOneDir = [&](int atkBot, int atkComp, ra2::sim::BodyId atkBody, bool atkStatic,
                               int atkArenaMatKind, float atkArenaDmgScale, int atkArenaSoundTag,
                               int tgtBot, int tgtComp, float closingSpeed, float impulseJ,
                               Vec3 impactPt, Vec3 normalAtkToTgt) {
            if (tgtBot < 0 || tgtBot >= static_cast<int>(sim.size())) return;
            auto& tgtState = sim[tgtBot];
            const bool tgtEliminated = tgtState.eliminated;
            if (tgtState.combat.comps.empty()) return;
            const int tgtCompIdx =
                (tgtComp >= 0 && tgtComp < static_cast<int>(tgtState.combat.comps.size())) ? tgtComp : 0;
            const auto& tgtCc = tgtState.combat.comps[tgtCompIdx];
            const MaterialKind tgtMat = tgtCc.material;

            ra2::combat::AttackerSpec atkSpec = ra2::combat::AttackerSpec::arenium();
            const ra2::combat::CompCombatState* atkCcPtr = nullptr;
            float atkQuat[4] = {0.f, 0.f, 0.f, 1.f};
            if (!atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) && !sim[atkBot].combat.comps.empty()) {
                const auto& atkState = sim[atkBot];
                const int atkCompIdx =
                    (atkComp >= 0 && atkComp < static_cast<int>(atkState.combat.comps.size())) ? atkComp : 0;
                atkCcPtr = &atkState.combat.comps[atkCompIdx];
                atkSpec = ra2::combat::AttackerSpec::fromComp(*atkCcPtr);
                if (atkBody != ra2::sim::kInvalidBody) {
                    const auto q = physics->orientation(atkBody);
                    atkQuat[0] = q.x; atkQuat[1] = q.y; atkQuat[2] = q.z; atkQuat[3] = q.w;
                }
            }

            // Arena::vt[6] sub-material override (e.g. SetSubMaterial/SetSubMaterialSound): dmg = impulseJ * scale, bypasses Rubber immunity.
            const bool hasArenaSubOverride = (atkBot < 0 && atkArenaDmgScale >= 0.f);
            float dmg = 0.f;
            if (hasArenaSubOverride) {
                (void)atkArenaMatKind;
                dmg = impulseJ * atkArenaDmgScale;
            } else {
                dmg = ra2::combat::computeImpactDamage(
                    atkSpec, tgtMat, closingSpeed, impulseJ, normalAtkToTgt, atkQuat);
            }
            if (hasArenaSubOverride && dmg > 0.5f && playCombatAudio &&
                atkArenaSoundTag >= 0 && atkArenaSoundTag < static_cast<int>(arenaScriptHost.soundTags.size()) &&
                (matchElapsed - tgtState.lastImpactSfxT) >= 0.14f) {
                const auto da = ra2::audio::computeDamageAudio(std::max(15.f, dmg), closingSpeed, true, false, nextAudioRand01());
                queueImpactSfx(arenaScriptHost.soundTags[atkArenaSoundTag], impactPt,
                               std::max(0.45f, da.volume), da.pitch * slowPitch, 8.0f, 65.f, 0.2f);
                tgtState.lastImpactSfxT = matchElapsed;
            }
            if (dmg < ra2::combat::kMinDamageThreshold) {
                if (!headless && ra2Cfg.graphicEffects && closingSpeed > 2.5f && tgtMat != MaterialKind::Rubber &&
                    atkSpec.material != MaterialKind::Rubber) {
                    particles.emitImpactSparks(impactPt.x, impactPt.y, impactPt.z,
                                              -normalAtkToTgt.x, -normalAtkToTgt.y, -normalAtkToTgt.z,
                                              0.f, false);
                }
                if (playCombatAudio && closingSpeed >= 2.5f && (matchElapsed - tgtState.lastBumpSfxT) >= 0.18f) {
                    const auto da = ra2::audio::computeDamageAudio(0.f, closingSpeed, false, false, nextAudioRand01());
                    if (da.audible) {
                        const std::string& clip = !tgtCc.damageSounds.empty() ? pickAudioVariant(tgtCc.damageSounds)
                                                : (atkCcPtr && !atkCcPtr->damageSounds.empty()) ? pickAudioVariant(atkCcPtr->damageSounds)
                                                : std::string("sounds\\metal_collision_light.wav");
                        queueImpactSfx(clip, impactPt, da.volume, da.pitch * slowPitch, 9.0f, 65.f, tgtCc.isChassis ? 0.10f : 0.f);
                        tgtState.lastBumpSfxT = matchElapsed;
                    }
                }
                return;
            }

            const auto res = ra2::combat::applyDamageToBot(
                tgtState.combat, tgtCompIdx, dmg, impactPt,
                [&](int ci) { return compWorldPos(tgtBot, ci); });
            if (res.fracturedComp >= 0) pendingFractures.emplace_back(tgtBot, res.fracturedComp);
            if (res.appliedDmg <= 0.f) return;
            if (!tgtEliminated) {
                crowdAudio.onDamageHit(audio, playCombatAudio, res.appliedDmg, res.critTriggered, res.fracturedComp >= 0);
                cinematicCam.onHit(matchElapsed, {impactPt.x, impactPt.y, impactPt.z},
                                   atkStatic ? -1 : atkBot, tgtBot, res.appliedDmg,
                                   res.critTriggered, res.fracturedComp >= 0);
            }
            if (playCombatAudio) {
                const bool atkHasSfx = (atkCcPtr && !atkCcPtr->isChassis && !atkCcPtr->damageSounds.empty());
                const float minCd = (atkHasSfx && atkCcPtr->damageSounds[0].find("sawblade") != std::string::npos) ? 0.18f : 0.065f;
                float& lastSfxT = tgtCc.isChassis ? tgtState.lastChassisSfxT : tgtState.lastImpactSfxT;
                if (res.critTriggered || res.fracturedComp >= 0 || (matchElapsed - lastSfxT) >= minCd) {
                    const auto da = ra2::audio::computeDamageAudio(
                        res.appliedDmg, closingSpeed, atkHasSfx, res.critTriggered, nextAudioRand01());
                    if (da.audible) {
                        const float bonus = res.critTriggered ? 0.50f : (res.fracturedComp >= 0 ? 0.35f : 0.f);
                        const float pitch = da.pitch * slowPitch;
                        if (tgtCc.isChassis) {
                            const std::string& chClip = !tgtCc.damageSounds.empty()
                                                            ? pickAudioVariant(tgtCc.damageSounds)
                                                            : std::string("sounds\\aluminum_collision.wav");
                            queueImpactSfx(chClip, impactPt, da.volume, pitch, 10.0f, 75.f, bonus + 0.15f);
                            if (atkHasSfx) {
                                queueImpactSfx(pickAudioVariant(atkCcPtr->damageSounds), impactPt,
                                               da.volume * 0.90f, pitch, 9.0f, 70.f, bonus);
                            }
                        } else if (atkHasSfx) {
                            queueImpactSfx(pickAudioVariant(atkCcPtr->damageSounds), impactPt,
                                           da.volume, pitch, 9.0f, 70.f, bonus);
                            if (!tgtCc.damageSounds.empty() && res.appliedDmg >= 15.f) {
                                queueImpactSfx(pickAudioVariant(tgtCc.damageSounds), impactPt,
                                               da.volume * 0.75f, pitch, 8.5f, 65.f, bonus * 0.5f);
                            }
                        } else {
                            const std::string& clip = !tgtCc.damageSounds.empty()
                                                          ? pickAudioVariant(tgtCc.damageSounds)
                                                          : std::string("sounds\\aluminum_collision.wav");
                            queueImpactSfx(clip, impactPt, da.volume, pitch, 9.0f, 70.f, bonus);
                        }
                        lastSfxT = matchElapsed;
                    }
                }
                if (!tgtEliminated && res.critTriggered && (matchElapsed - lastCritSfxT) >= 0.15f) {
                    static constexpr const char* kZapSfx[] = {
                        "sounds\\zapped_1.wav", "sounds\\zapped_2.wav", "sounds\\zapped_3.wav"
                    };
                    const int zi = static_cast<int>(nextAudioRand01() * 3.f) % 3;
                    audio.play3D("sounds\\critical_hit.wav", impactPt, 0.95f, slowPitch, 10.0f, 70.0f);
                    audio.play3D(kZapSfx[zi], impactPt, 0.55f, (0.98f + 0.04f * nextAudioRand01()) * slowPitch, 8.0f, 60.0f);
                    lastCritSfxT = matchElapsed;
                }
            }
            if (!headless) {
                if (ra2Cfg.graphicEffects) {
                    particles.emitImpactSparks(impactPt.x, impactPt.y, impactPt.z,
                                              -normalAtkToTgt.x, -normalAtkToTgt.y, -normalAtkToTgt.z,
                                              dmg, tgtMat == MaterialKind::Rubber);
                    if (!tgtEliminated && res.critTriggered) {
                        particles.emitCritBurst(impactPt.x, impactPt.y, impactPt.z, tgtState.combat.critHits);
                        electricArcs.emitChassisCritArcs(tgtBot, tgtState.combat.critHits,
                                                         slots[tgtBot].chassisDeform.curVerts.size(),
                                                         slots[tgtBot].half.x, slots[tgtBot].half.y, slots[tgtBot].half.z);
                    }
                }
                if (!tgtEliminated && ra2Cfg.statusMessages) {
                    dmgPopups.addHit(tgtBot, impactPt.x, impactPt.y, impactPt.z,
                                     res.appliedDmg, res.critTriggered, res.fracturedComp >= 0, atkBot < 0);
                }
                if (tgtState.combat.comps[tgtCompIdx].isChassis && tgtState.dropBody != ra2::sim::kInvalidBody) {
                    Slot& tgtSlot = slots[tgtBot];
                    if (tgtSlot.chassisDeform.valid() || tgtSlot.chassisDecals.valid()) {
                        const auto org = physics->origin(tgtState.dropBody);
                        const auto q = physics->orientation(tgtState.dropBody);
                        const float q4[4] = {q.x, q.y, q.z, q.w};
                        const Vec3 jPt = ra2::combat::rotateByQuatInv(
                            q4, {impactPt.x - org.x, impactPt.y - org.y, impactPt.z - org.z});
                        const Vec3 jDir = ra2::combat::rotateByQuatInv(q4, normalAtkToTgt);
                        const Vec3 rawPt = transformPt(tgtSlot.chassisInvRot, {jPt.x, jPt.y, -jPt.z});
                        const Vec3 rawDir = transformPt(tgtSlot.chassisInvRot, {jDir.x, jDir.y, -jDir.z});
                        if (tgtSlot.chassisDeform.valid()) tgtSlot.chassisDeform.applyHit(rawPt, rawDir, dmg);
                        if (tgtSlot.chassisDecals.valid() && !tgtSlot.bot.components.empty() &&
                            !tgtSlot.bot.components[0].chassisTga.empty() && !decalBitmaps.empty()) {
                            const ra2::combat::CompCombatState* atkCc = nullptr;
                            if (!atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) &&
                                !sim[atkBot].combat.comps.empty()) {
                                const int aci = (atkComp >= 0 && atkComp < static_cast<int>(sim[atkBot].combat.comps.size()))
                                                    ? atkComp
                                                    : 0;
                                atkCc = &sim[atkBot].combat.comps[aci];
                            }
                            std::string dKey;
                            float bsx = 0.45f, bsy = 0.45f;
                            if (atkCc && !atkCc->decalFile.empty() && decalBitmaps.count(atkCc->decalFile)) {
                                dKey = atkCc->decalFile;
                                if (atkCc->decalSx > 0.f) bsx = atkCc->decalSx;
                                if (atkCc->decalSy > 0.f) bsy = atkCc->decalSy;
                            } else if (atkCc && atkCc->piercing > atkCc->concussion) {
                                dKey = (dmg >= 75.f) ? "pierce02.tga" : "pierce01.tga";
                                bsx = bsy = 0.42f;
                            } else {
                                dKey = (dmg >= 75.f) ? "batter02.tga" : "batter01.tga";
                                bsx = bsy = 0.45f;
                            }
                            auto dit = decalBitmaps.find(dKey);
                            if (dit == decalBitmaps.end()) dit = decalBitmaps.find("batter01.tga");
                            if (dit != decalBitmaps.end()) {
                                const float dmgScale = std::clamp(0.65f + 0.45f * (dmg / 100.f), 0.65f, 1.25f);
                                tgtSlot.chassisDecals.applyStamp(
                                    tgtSlot.bot.components[0].chassisTga, dit->second,
                                    rawPt, rawDir, bsx * dmgScale, bsy * dmgScale, matchElapsed);
                            }
                        }
                    }
                }
            }
            syncBotCombatDegradation(tgtBot);

            if (!tgtEliminated && !atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) &&
                atkBot != tgtBot && !sim[atkBot].eliminated &&
                matchType != MatchType::KingOfTheHill &&
                (matchType != MatchType::TeamMatch || slots[atkBot].team != slots[tgtBot].team)) {
                sim[atkBot].combat.matchPointsAccum += res.appliedDmg;
            }
            if (dbgDmg) {
                std::fprintf(stderr,
                             "[DMG] t=%.2f atk=%d(c%d)->tgt=%d(c%d) v=%.2f J=%.2f dmg=%.1f applied=%.1f chHp=%.1f/%.0f crit=%d spill=%d\n",
                             matchElapsed, atkBot, atkComp, tgtBot, tgtComp, closingSpeed, impulseJ,
                             dmg, res.appliedDmg, tgtState.combat.chassisHp(), tgtState.combat.chassisMaxHp(),
                             tgtState.combat.critHits, res.internalSpillHits);
            }
            if (!tgtEliminated && res.destroyedNow) {
                markBotEliminated(static_cast<size_t>(tgtBot), ElimReason::Destroyed);
            }
        };

        for (const auto& ev : impacts) {
            if (ev.staticA && ev.staticB) continue;
            if (ev.botA >= 0 && ev.botA == ev.botB) continue;
            const Vec3 pt{ev.point.x, ev.point.y, ev.point.z};
            const Vec3 nAB{ev.normal.x, ev.normal.y, ev.normal.z};
            const Vec3 nBA{-ev.normal.x, -ev.normal.y, -ev.normal.z};
            applyOneDir(ev.botA, ev.compA, ev.bodyA, ev.staticA,
                        ev.arenaMatKindA, ev.arenaDamageScaleA, ev.arenaSoundTagA,
                        ev.botB, ev.compB, ev.closingSpeed, ev.impulseJ, pt, nAB);
            applyOneDir(ev.botB, ev.compB, ev.bodyB, ev.staticB,
                        ev.arenaMatKindB, ev.arenaDamageScaleB, ev.arenaSoundTagB,
                        ev.botA, ev.compA, ev.closingSpeed, ev.impulseJ, pt, nBA);
        }
        for (const auto& [bIdx, cIdx] : pendingFractures) {
            detachBotComponent(bIdx, cIdx);
            if (playCombatAudio) {
                static constexpr const char* kFrcSfx[] = {
                    "sounds\\frc_generic1.wav", "sounds\\frc_generic2.wav",
                    "sounds\\frc_generic4.wav", "sounds\\frc_generic5.wav"
                };
                const int fi = static_cast<int>(nextAudioRand01() * 4.f) % 4;
                audio.play3D(kFrcSfx[fi], compWorldPos(bIdx, cIdx), 0.88f,
                             (0.98f + 0.04f * nextAudioRand01()) * slowPitch, 8.0f, 60.0f);
            }
        }
        if (!pendingImpactSfx.empty()) {
            constexpr size_t kMaxImpactSfxPerTick = 8;
            if (pendingImpactSfx.size() > kMaxImpactSfxPerTick) {
                std::partial_sort(pendingImpactSfx.begin(), pendingImpactSfx.begin() + kMaxImpactSfxPerTick,
                                  pendingImpactSfx.end(),
                                  [](const PendingImpactSfx& a, const PendingImpactSfx& b) {
                                      return a.priority > b.priority;
                                  });
                pendingImpactSfx.resize(kMaxImpactSfxPerTick);
            }
            for (const PendingImpactSfx& sfx : pendingImpactSfx) {
                audio.play3D(sfx.clip, sfx.pos, sfx.volume, sfx.pitch, sfx.refDist, sfx.maxDist);
            }
        }
    };
    auto pollZones = [&]() {
        if (!physics) return;
        const auto events = physics->updateZones();
        for (const auto& ev : events) {
            bool handled = false;
            for (size_t idx = 0; idx < arenaZoneIds.size() && idx < arena.zones.size(); ++idx) {
                if (arenaZoneIds[idx] != ev.zone) continue;
                const auto& z = arena.zones[idx];
                if (arenaScript.isLoaded() && z.callbackId >= 0) {
                    arenaScript.sendZoneEvent(ev.direction > 0 ? 1 : -1, z.callbackId,
                                              ev.robotGroup + 1, ev.hitChassis);
                }
                if (dbgZone)
                    std::fprintf(stderr, "[ZONE] %s \"%s\" (cb=%d) slot=%d chassis=%d\n",
                                 ev.direction > 0 ? "ENTER" : "EXIT", z.name.c_str(), z.callbackId,
                                 ev.robotGroup + 1, ev.hitChassis ? 1 : 0);
                lastZoneMsg = TextFormat("ZONE %s: %s (cb=%d) [Slot %d%s]",
                                         ev.direction > 0 ? "ENTER" : "EXIT", z.name.c_str(), z.callbackId,
                                         ev.robotGroup + 1, ev.hitChassis ? " chassis" : "");
                lastZoneMsgT = 2.5f;
                handled = true;
                break;
            }
            if (handled) continue;
            for (size_t s = 0; s < sim.size(); ++s) {
                for (size_t idx = 0; idx < sim[s].botZoneIds.size() && idx < slots[s].zones.size(); ++idx) {
                    if (sim[s].botZoneIds[idx] != ev.zone) continue;
                    const auto& z = slots[s].zones[idx];
                    if (dbgZone)
                        std::fprintf(stderr, "[BOTZONE] %s slot=%zu(%s) zone=\"%s\" by slot=%d chassis=%d\n",
                                     ev.direction > 0 ? "ENTER" : "EXIT", s + 1, slots[s].bot.name.c_str(),
                                     z.name.c_str(), ev.robotGroup + 1, ev.hitChassis ? 1 : 0);
                    lastZoneMsg = TextFormat("BOTZONE %s: %s \"%s\" <- [Slot %d%s]",
                                             ev.direction > 0 ? "ENTER" : "EXIT", slots[s].bot.name.c_str(),
                                             z.name.c_str(), ev.robotGroup + 1, ev.hitChassis ? " chassis" : "");
                    lastZoneMsgT = 2.5f;
                    break;
                }
            }
        }
    };
    auto drainScriptEffects = [&]() {
        std::vector<std::pair<int, int>> scriptFractures;
        for (const auto& d : arenaScriptHost.pendingDmg) {
            if (d.bot < 0 || d.bot >= static_cast<int>(sim.size()) || sim[d.bot].combat.comps.empty()) continue;
            auto& st = sim[d.bot];
            const bool wasElim = st.eliminated;
            const int ci = (d.comp >= 0 && d.comp < static_cast<int>(st.combat.comps.size())) ? d.comp : 0;
            const auto res = ra2::combat::applyDamageToBot(
                st.combat, ci, d.amt, {d.hit.x, d.hit.y, d.hit.z},
                [&](int cidx) { return compWorldPos(d.bot, cidx); },
                /*allowFracture*/ false);
            if (res.appliedDmg > 0.f) {
                syncBotCombatDegradation(d.bot);
                if (!headless && !wasElim && ra2Cfg.statusMessages) {
                    dmgPopups.addHit(d.bot, d.hit.x, d.hit.y, d.hit.z,
                                     res.appliedDmg, res.critTriggered, false, true);
                }
                if (!wasElim && res.destroyedNow) {
                    markBotEliminated(static_cast<size_t>(d.bot), ElimReason::Destroyed);
                }
            }
        }
        arenaScriptHost.pendingDmg.clear();
        for (const auto& [bi, ci] : scriptFractures) detachBotComponent(bi, ci);

        for (const auto& z : arenaScriptHost.pendingZaps) {
            if (headless || !ra2Cfg.graphicEffects) continue;
            if (z.bot >= 0 && z.bot < static_cast<int>(sim.size()) && z.bot < static_cast<int>(slots.size())) {
                electricArcs.emitChassisCritArcs(z.bot, std::max(1, z.arcs),
                                                 slots[z.bot].chassisDeform.curVerts.size(),
                                                 slots[z.bot].half.x, slots[z.bot].half.y, slots[z.bot].half.z);
            }
        }
        arenaScriptHost.pendingZaps.clear();

        if (!(matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0)) {
            for (const auto& [bi, pts] : arenaScriptHost.pendingPts) {
                if (bi >= 0 && bi < static_cast<int>(sim.size())) sim[bi].kothPoints += pts;
            }
        }
        arenaScriptHost.pendingPts.clear();

        for (int bi : arenaScriptHost.pendingElims) {
            if (bi >= 0 && bi < static_cast<int>(sim.size())) {
                markBotEliminated(static_cast<size_t>(bi), ElimReason::RingOut);
            }
        }
        arenaScriptHost.pendingElims.clear();
    };
    const float headlessTimeLimit = std::getenv("RA2_SECS")
        ? std::max(0.1f, static_cast<float>(std::atof(std::getenv("RA2_SECS"))))
        : headlessSecs;
    auto stepMatchRules = [&](float simDt) {
        updateImmobility(simDt);
        for (auto& st : sim) {
            if (!st.eliminated) st.combat.trafficBlinkT += simDt;
        }
        matchElapsed += simDt;
        if (matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0 && kingZoneIdx < static_cast<int>(arenaZoneIds.size())) {
            std::vector<int> aliveInZone;
            for (int grp : physics->zoneOccupants(arenaZoneIds[kingZoneIdx])) {
                if (grp >= 0 && grp < static_cast<int>(sim.size()) && !sim[grp].eliminated) {
                    if (std::find(aliveInZone.begin(), aliveInZone.end(), grp) == aliveInZone.end())
                        aliveInZone.push_back(grp);
                }
            }
            if (aliveInZone.size() == 1) {
                crowdAudio.prevKothScoring = true;
                const int k = aliveInZone[0];
                if (kothSoleKing != k) { kothSoleKing = k; kothScoreAccum = 0.f; }
                kothContested = false;
                kothScoreAccum += simDt;
                while (kothScoreAccum >= 1.0f) {
                    sim[k].kothPoints += 10;
                    kothScoreAccum -= 1.0f;
                    if (!headless && audio.isEnabled() && screen == Scr::Match) {
                        audio.play2D("sounds\\start_scoring.wav", 0.72f, 1.0f, ra2::audio::AudioBus::Sfx);
                    }
                    if (dbgZone || headless)
                        std::fprintf(stderr, "[KOTH] t=%.2fs slot=%d(%s) pts=%d\n",
                                     matchElapsed, k + 1, slots[k].bot.name.c_str(), sim[k].kothPoints);
                }
                if (kKothLimits[kothLimitIdx] > 0 && sim[k].kothPoints >= kKothLimits[kothLimitIdx]) {
                    matchOver = true;
                    winnerSlot = k;
                    return;
                }
            } else if (aliveInZone.size() > 1) {
                crowdAudio.prevKothScoring = false;
                kothContested = true;
            } else {
                crowdAudio.prevKothScoring = false;
                kothSoleKing = -1;
                kothContested = false;
                kothScoreAccum = 0.f;
            }
        }
        int loadedCount = 0, aliveCount = 0, lastAlive = -1;
        int aliveTeams[2] = {0, 0}, firstAliveTeamSlot[2] = {-1, -1};
        for (int k = 0; k < static_cast<int>(slots.size()); ++k) {
            if (!slots[k].loaded) continue;
            ++loadedCount;
            if (!sim[k].eliminated) {
                ++aliveCount;
                lastAlive = k;
                const int tm = (slots[k].team == 1) ? 1 : 0;
                ++aliveTeams[tm];
                if (firstAliveTeamSlot[tm] < 0) firstAliveTeamSlot[tm] = k;
            }
        }
        if (matchType == MatchType::TeamMatch && loadedCount >= 2) {
            if (aliveTeams[0] == 0 || aliveTeams[1] == 0) {
                matchOver = true;
                if (aliveTeams[0] > 0) { winnerTeam = 0; winnerSlot = firstAliveTeamSlot[0]; }
                else if (aliveTeams[1] > 0) { winnerTeam = 1; winnerSlot = firstAliveTeamSlot[1]; }
                else { winnerTeam = -1; winnerSlot = -1; }
                return;
            }
        } else if (loadedCount >= 2 && aliveCount <= 1) {
            matchOver = true;
            winnerSlot = lastAlive;
            return;
        }
        const float effectiveTimeLimit = headless ? headlessTimeLimit : static_cast<float>(kTimeLimits[timeLimitIdx]);
        if (!headless && effectiveTimeLimit > 0.f && audio.isEnabled() && screen == Scr::Match) {
            if (matchElapsed >= effectiveTimeLimit - 1e-3f) {
                audio.play2D("sounds\\match_countdown_high.wav", 0.85f, 1.0f);
            } else {
                const int rem = static_cast<int>(std::ceil(effectiveTimeLimit - matchElapsed));
                if (rem >= 1 && rem <= 10 && rem != crowdAudio.lastCountdownSec) {
                    crowdAudio.lastCountdownSec = rem;
                    audio.play2D("sounds\\match_countdown.wav", 0.72f, 1.0f);
                }
            }
        }
        if (effectiveTimeLimit > 0.f && matchElapsed >= effectiveTimeLimit - 1e-3f) {
            matchOver = true;
            timeUp = true;
            if (matchType == MatchType::KingOfTheHill) {
                int bestPts = 0, bestSlot = -1;
                bool tie = false;
                for (int k = 0; k < static_cast<int>(sim.size()); ++k) {
                    if (!slots[k].loaded) continue;
                    if (sim[k].kothPoints > bestPts) { bestPts = sim[k].kothPoints; bestSlot = k; tie = false; }
                    else if (sim[k].kothPoints == bestPts && bestPts > 0) tie = true;
                }
                winnerSlot = tie ? -1 : bestSlot;
            } else if (matchType == MatchType::TeamMatch) {
                int teamPts[2] = {0, 0};
                int firstSlot[2] = {-1, -1};
                for (int k = 0; k < static_cast<int>(sim.size()) && k < static_cast<int>(slots.size()); ++k) {
                    if (!slots[k].loaded) continue;
                    const int tm = (slots[k].team == 1) ? 1 : 0;
                    teamPts[tm] += sim[k].combat.matchPoints();
                    if (firstSlot[tm] < 0 || (!sim[k].eliminated && sim[firstSlot[tm]].eliminated)) firstSlot[tm] = k;
                }
                if (teamPts[0] > teamPts[1]) { winnerTeam = 0; winnerSlot = firstSlot[0]; }
                else if (teamPts[1] > teamPts[0]) { winnerTeam = 1; winnerSlot = firstSlot[1]; }
                else { winnerTeam = -1; winnerSlot = -1; }
            } else {
                int bestPts = 0, bestSlot = -1;
                bool tie = false;
                for (int k = 0; k < static_cast<int>(sim.size()) && k < static_cast<int>(slots.size()); ++k) {
                    if (!slots[k].loaded || sim[k].eliminated) continue;
                    const int pts = sim[k].combat.matchPoints();
                    if (pts > bestPts) { bestPts = pts; bestSlot = k; tie = false; }
                    else if (pts == bestPts && bestPts > 0) tie = true;
                }
                winnerSlot = tie ? -1 : bestSlot;
            }
        }
    };
    if (dropShot) {
        if (!shot.empty() || headless) {
            const float simSecs = std::getenv("RA2_SECS") ? static_cast<float>(std::atof(std::getenv("RA2_SECS"))) : headlessSecs;
            const int totalSteps = static_cast<int>(ra2::sim::PhysicsWorld::kStepHz * simSecs);
            const float stepDt = 1.f / ra2::sim::PhysicsWorld::kStepHz;
            const bool runAi = headless || std::getenv("RA2_AI") != nullptr;
            const bool stopOnOver = untilOver || headlessRuns > 1;
            std::vector<int> wins(slots.size(), 0);
            int draws = 0;
            const int nRuns = headless ? headlessRuns : 1;
            std::string savePath = outPath;
            if (savePath.empty() && nRuns > 1) {
                char ts[32] = {};
                std::time_t now = std::time(nullptr);
                if (const std::tm* lt = std::localtime(&now))
                    std::snprintf(ts, sizeof(ts), "%04d%02d%02d_%02d%02d%02d",
                                  lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
                fs::path resDir = exeDir / "simtest_results";
                std::error_code ec;
                fs::create_directories(resDir, ec);
                fs::path outDir = fs::is_directory(resDir, ec) ? resDir : exeDir;
                savePath = (outDir / (std::string("ra2_simtest_results_") + ts + ".txt")).string();
            }
            if (!savePath.empty()) {
                fs::path parent = fs::path(savePath).parent_path();
                if (!parent.empty()) {
                    std::error_code ec;
                    fs::create_directories(parent, ec);
                }
            }
            FILE* outFile = !savePath.empty() ? std::fopen(savePath.c_str(), "w") : nullptr;
            if (outFile) {
                std::fprintf(outFile, "Arena: %s\nMaxSecs: %.2f\nRuns: %d\n", arenaPath.c_str(), simSecs, nRuns);
                for (size_t k = 0; k < slots.size(); ++k)
                    if (slots[k].loaded) std::fprintf(outFile, "Slot %zu: %s (%s)\n", k + 1, slots[k].bot.name.c_str(), slots[k].path.c_str());
                std::fprintf(outFile, "\n");
            }
            int totalNanBodies = 0;
            size_t loadedBots = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++loadedBots;
            for (int r = 0; r < nRuns; ++r) {
                startDrop();
                int runSteps = 0;
                int runNanBodies = 0;
                float runMaxSpeed = 0.f;
                for (int i = 0; i < totalSteps; ++i) {
                    if (autoDrive) {
                        for (size_t k = 0; k < slots.size(); ++k)
                            if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), sim[k].eliminated ? kZeroSignals : autoSignals(static_cast<int>(k)));
                    } else if (runAi) {
                        stepAiBatch(stepDt, false);
                    }
                    physics->advance(stepDt);
                    processCombatImpacts();
                    logBurstTransitions();
                    logPistonTransitions();
                    pollZones();
                    if (arenaScript.isLoaded()) arenaScript.step(stepDt);
                    drainScriptEffects();
                    stepMatchRules(stepDt);
                    ++runSteps;
                    const bool doneStep = (i + 1 == totalSteps) || (stopOnOver && matchOver);
                    if ((i % 24 == 0) || doneStep) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            for (ra2::sim::BodyId bid : sim[k].simBodies) {
                                if (bid == ra2::sim::kInvalidBody) continue;
                                const auto bp = physics->position(bid);
                                const auto bv = physics->linearVelocity(bid);
                                if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                                    !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                                    ++runNanBodies;
                                } else {
                                    const float spd = std::sqrt(bv.x * bv.x + bv.y * bv.y + bv.z * bv.z);
                                    if (spd > runMaxSpeed) runMaxSpeed = spd;
                                }
                            }
                        }
                    } else if (i % 12 == 0) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            const ra2::sim::BodyId bid = sim[k].dropBody;
                            if (bid == ra2::sim::kInvalidBody) continue;
                            const auto bp = physics->position(bid);
                            const auto bv = physics->linearVelocity(bid);
                            if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                                !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                                ++runNanBodies;
                            } else {
                                const float spd = std::sqrt(bv.x * bv.x + bv.y * bv.y + bv.z * bv.z);
                                if (spd > runMaxSpeed) runMaxSpeed = spd;
                            }
                        }
                    }
                    if (stopOnOver && matchOver) break;
                }
                totalNanBodies += runNanBodies;
                std::fprintf(stderr, "[SOAK] arena=%s bots=%zu secs=%.1f steps=%d nanBodies=%d maxSpeed=%.2f\n",
                             arenaPath.c_str(), loadedBots, static_cast<float>(runSteps) * stepDt, runSteps,
                             runNanBodies, runMaxSpeed);
                if (std::getenv("RA2_DBGPWR") && physics) {
                    for (size_t s = 0; s < slots.size() && s < 4; ++s) {
                        if (!slots[s].loaded) continue;
                        const auto ps = physics->botPowerStatus(static_cast<int>(s));
                        std::fprintf(stderr, "[PWR] slot=%zu (%s) elec=%.1f/%.0f (scale=%.2f) air=%.1f/%.0f (scale=%.2f)\n",
                                     s + 1, slots[s].bot.name.c_str(),
                                     ps.elecCharge, ps.elecMaxCharge, ps.elecScale,
                                     ps.airCharge, ps.airMaxCharge, ps.airScale);
                    }
                }
                if (stopOnOver) {
                    if (winnerSlot >= 0) ++wins[winnerSlot];
                    else ++draws;
                    const char* wName = winnerSlot >= 0 ? slots[winnerSlot].bot.name.c_str() : "draw";
                    const char* reason = "timeup";
                    if (!timeUp && matchOver) {
                        if (lastElimReason == ElimReason::Immobile) reason = "immobilized";
                        else if (lastElimReason == ElimReason::RingOut) reason = "eliminated";
                        else if (lastElimReason == ElimReason::Destroyed) reason = "destroyed";
                        else if (matchType == MatchType::KingOfTheHill && winnerSlot >= 0) reason = "points";
                        else reason = "eliminated";
                    }
                    std::fprintf(stdout, "run %d/%d: winner=%d name=\"%s\" reason=%s elapsed=%.2fs\n",
                                 r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, wName, reason, matchElapsed);
                    if (outFile)
                        std::fprintf(outFile, "run %d/%d: winner=%d name=\"%s\" reason=%s elapsed=%.2fs\n",
                                     r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, wName, reason, matchElapsed);
                }
            }
            if (nRuns > 1) {
                std::fprintf(stdout, "SUMMARY (%d runs):", nRuns);
                if (outFile) std::fprintf(outFile, "\nSUMMARY (%d runs):", nRuns);
                for (size_t k = 0; k < slots.size(); ++k)
                    if (slots[k].loaded) {
                        std::fprintf(stdout, "  Slot%zu(%s)=%d (%.1f%%)", k + 1, slots[k].bot.name.c_str(), wins[k], 100.f * wins[k] / nRuns);
                        if (outFile) std::fprintf(outFile, "  Slot%zu(%s)=%d (%.1f%%)", k + 1, slots[k].bot.name.c_str(), wins[k], 100.f * wins[k] / nRuns);
                    }
                std::fprintf(stdout, "  Draws=%d (%.1f%%)\n", draws, 100.f * draws / nRuns);
                if (outFile) std::fprintf(outFile, "  Draws=%d (%.1f%%)\n", draws, 100.f * draws / nRuns);
            }
            if (outFile) {
                std::fclose(outFile);
                std::fprintf(stdout, "Results saved to: %s\n", savePath.c_str());
            }
            for (size_t k = 0; k < sim.size(); ++k)
                if (sim[k].dropBody != ra2::sim::kInvalidBody) {
                    const auto q = physics->orientation(sim[k].dropBody);
                    const auto p = physics->position(sim[k].dropBody);
                    const auto lv = physics->linearVelocity(sim[k].dropBody);
                    std::fprintf(stderr, "slot %zu(%s) yaw %.1f deg | COM (%.3f %.3f %.3f), start (%.3f %.3f %.3f), |v_xz|=%.2f m/s",
                                 k, slots[k].bot.name.c_str(), 2.f * std::atan2(q.y, q.w) * 57.2958f,
                                 p.x, p.y, p.z, slots[k].origin0.x, slots[k].origin0.y, slots[k].origin0.z, std::hypot(lv.x, lv.z));
                    if (matchType == MatchType::KingOfTheHill) std::fprintf(stderr, " kothPts=%d", sim[k].kothPoints);
                    else std::fprintf(stderr, " hp=%.0f/%.0f crit=%d pts=%d",
                                      sim[k].combat.chassisHp(), sim[k].combat.chassisMaxHp(),
                                      sim[k].combat.critHits, sim[k].combat.matchPoints());
                    std::fprintf(stderr, "\n");
                }
            if (headless) return (totalNanBodies > 0) ? 1 : 0;
        } else startDrop();
        if (headless) return 0;
    }
    int frame = 0;
    std::vector<Vector3> camPtsScratch;
    struct TransRenderItem {
        const GpuPart* g = nullptr;
        int slotIdx = -1;
        int debrisIdx = -1;
        int debrisPartIdx = -1;
    };
    std::vector<TransRenderItem> transScratch;
    double benchElapsed = 0.0, benchMinMs = 1e9, benchMaxMs = 0.0;
    int benchFrames = 0;
    std::uint64_t benchDrawCallsSum = 0, benchCulledBotsSum = 0;
    while (!quit && !WindowShouldClose()) {
        float dt = GetFrameTime();
        const Vector2 mouse = GetMousePosition();
        const float sw = static_cast<float>(GetScreenWidth());
        const float sh = static_cast<float>(GetScreenHeight());
        const float wheel = GetMouseWheelMove();
        camToastT = std::max(0.f, camToastT - dt);
        const bool playerControlled = !slots.empty() && slots[0].loaded && !slots[0].isAi && !autoDrive;
        const bool playerActive = playerControlled && (sim.empty() || !sim[0].eliminated);
        if (screen == Scr::Match && !showControls && !showPauseMenu && !showOptions) {
            if (camMode == CamMode::Orbit) {
                dist = std::clamp(dist - wheel * (focus < 0 ? 0.75f : 0.25f), 0.8f, 60.f);
                if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                    Vector2 d = GetMouseDelta();
                    yaw -= d.x * 0.4f; pitch = std::clamp(pitch + d.y * 0.4f, -10.f, 89.f);
                    autoOrbit = false;
                }
            } else if (camMode == CamMode::Driver) {
                if (std::abs(wheel) > 1e-6f) {
                    driverCam.userZoomScale = std::clamp(driverCam.userZoomScale - wheel * 0.08f, 0.65f, 2.2f);
                }
                if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                    Vector2 d = GetMouseDelta();
                    driverCam.applyOrbitDrag(d.x, d.y);
                }
            }
        }
        auto isPlayerBoundKey = [&](int rk) -> bool {
            if (!playerControlled || rk == KEY_NULL) return false;
            for (const BotControl& ctl : slots[0].bot.controls) {
                for (int sc : ctl.keys) {
                    if (diToRaylib(sc) == rk) return true;
                }
            }
            return false;
        };
        auto debugKeyPressed = [&](int rk) -> bool {
            return IsKeyPressed(rk) && (hudMode >= 1 || !isPlayerBoundKey(rk));
        };
        if (showOptions) {
            if (IsKeyPressed(KEY_ESCAPE)) cancelOptions();
        } else if (screen == Scr::Match) {
            const bool matchModalOpen = (showControls || showPauseMenu);
            if (!playerControlled || matchOver) showControls = false;
            if (IsKeyPressed(KEY_F1) && playerControlled && !matchOver && !showPauseMenu) showControls = !showControls;
            if (!matchModalOpen) {
                if (IsKeyPressed(KEY_H)) hudMode = (hudMode + 1) % 3;
                if (debugKeyPressed(KEY_M)) showMeshes = !showMeshes;
                if (IsKeyPressed(KEY_F7) && camMode == CamMode::Orbit) {
                    autoOrbit = !autoOrbit;
                    showCamToast(autoOrbit ? "Auto-Rotate: ON" : "Auto-Rotate: OFF");
                }
                if (debugKeyPressed(KEY_C)) showChassis = !showChassis;
                if (debugKeyPressed(KEY_P)) {
                    if (physics) {
                        shutdownArenaScript();
                        motorAudio.destroyAll(audio);
                        crowdAudio.destroyAll(audio);
                        announcerQueue.clear();
                        audio.stopAnnouncer();
                        matchPhase = MatchPhase::Fighting;
                        physics.reset();
                    } else startDrop();
                }
                if (debugKeyPressed(KEY_MINUS) || debugKeyPressed(KEY_KP_SUBTRACT) || debugKeyPressed(KEY_LEFT_BRACKET))
                    timeScaleIdx = std::max(0, timeScaleIdx - 1);
                if (debugKeyPressed(KEY_EQUAL) || debugKeyPressed(KEY_KP_ADD) || debugKeyPressed(KEY_RIGHT_BRACKET))
                    timeScaleIdx = std::min(5, timeScaleIdx + 1);
                if (debugKeyPressed(KEY_BACKSPACE) || debugKeyPressed(KEY_BACKSLASH))
                    timeScaleIdx = 2;
                if (IsKeyPressed(KEY_F2)) {
                    if (playerActive) {
                        applyFocus(0);
                        dist = 4.2f;
                        camDistSmooth = dist;
                        showCamToast("Orbit Camera (Player)");
                    } else {
                        applyFocus(-2);
                        showCamToast("Orbit Camera (All Competitors)");
                    }
                }
                if (IsKeyPressed(KEY_F3) && !arena.staticCams.empty()) {
                    if (camMode != CamMode::Static) { camMode = CamMode::Static; staticCamIdx = 0; }
                    else staticCamIdx = (staticCamIdx + 1) % static_cast<int>(arena.staticCams.size());
                    autoOrbit = false;
                    showCamToast(TextFormat("Static Camera (%d/%zu)", staticCamIdx + 1, arena.staticCams.size()));
                }
                if (IsKeyPressed(KEY_F4) && !arena.watchCams.empty()) {
                    if (camMode != CamMode::Watch) { camMode = CamMode::Watch; watchCamIdx = 0; }
                    else watchCamIdx = (watchCamIdx + 1) % static_cast<int>(arena.watchCams.size());
                    watchInit = false;
                    autoOrbit = false;
                    showCamToast(TextFormat("Watch Camera (%d/%zu)", watchCamIdx + 1, arena.watchCams.size()));
                }
                if (IsKeyPressed(KEY_F5)) {
                    if (camMode != CamMode::Driver) {
                        const int initSlot = (focus >= 0 && focus < static_cast<int>(slots.size()) && slots[focus].loaded)
                                                 ? focus
                                                 : (playerActive ? 0 : -1);
                        camMode = CamMode::Driver;
                        driverCam.resetView();
                        driverCam.setTarget(initSlot);
                        autoOrbit = false;
                        showCamToast("Driver Camera");
                    } else {
                        driverCam.resetView();
                        driverCam.initialized = false;
                        showCamToast("Driver Camera (Reset)");
                    }
                }
                if (IsKeyPressed(KEY_F6)) {
                    if (camMode != CamMode::Cinematic) {
                        camMode = CamMode::Cinematic;
                        autoOrbit = false;
                        if (cinematicCam.hasShot) cinematicCam.requestManualCut();
                    } else {
                        cinematicCam.requestManualCut();
                    }
                    showCamToast("Cinematic Camera");
                }
                if (IsKeyPressed(KEY_F10)) {
                    camMode = CamMode::Free;
                    autoOrbit = false;
                    freeMouselook = true;
                    freeCam.initFromPose({lastCamPos.x, lastCamPos.y, lastCamPos.z},
                                         {lastCamTarget.x, lastCamTarget.y, lastCamTarget.z});
                    showCamToast("Free Camera: Mouselook ON (LMB: toggle, Wheel: fly)");
                }
                if (debugKeyPressed(KEY_ZERO)) applyFocus(-1);
                const int maxKeySlots = std::min(9, static_cast<int>(slots.size()));
                for (int i = 0; i < maxKeySlots; ++i) {
                    if (debugKeyPressed(KEY_ONE + i) && slots[i].loaded) {
                        if (camMode == CamMode::Driver) { driverCam.setTarget(i); focus = i; }
                        else applyFocus(i);
                    }
                }
                if (debugKeyPressed(KEY_N) && !slots.empty()) {
                    for (size_t step = 1; step <= slots.size(); ++step) {
                        const int cand = (std::max(focus, -1) + static_cast<int>(step)) % static_cast<int>(slots.size());
                        if (slots[cand].loaded) {
                            if (camMode == CamMode::Driver) { driverCam.setTarget(cand); focus = cand; }
                            else applyFocus(cand);
                            break;
                        }
                    }
                }
            }
            if (IsKeyPressed(KEY_ESCAPE)) {
                if (showControls) showControls = false;
                else showPauseMenu = !showPauseMenu;
            }
        } else {
            autoOrbit = false;
            showControls = false;
            showPauseMenu = false;
            if (screen == Scr::Setup && IsKeyPressed(KEY_ESCAPE)) {
                if (pick != PickMode::None) pick = PickMode::None; else screen = Scr::Main;
            }
        }
        const bool matchPaused = (showControls || showPauseMenu || showOptions);
        const bool freeCamActive = (screen == Scr::Match && camMode == CamMode::Free &&
                                    !matchPaused && !matchOver && IsWindowFocused());
        if (freeCamActive && matchPhase != MatchPhase::Intro && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            freeMouselook = !freeMouselook;
            showCamToast(freeMouselook ? "Free Camera: Mouselook ON" : "Free Camera: Mouselook OFF");
        }
        const bool wantFreeCursorLock = freeCamActive && freeMouselook;
        syncFreeCursor(wantFreeCursorLock);
        if (freeCamActive) {
            Vector2 md{0.f, 0.f};
            if (wantFreeCursorLock) {
                if (freeCursorSkipFrames > 0) --freeCursorSkipFrames;
                else md = GetMouseDelta();
            }
            const bool fastFly = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            freeCam.applyInput(md.x, md.y, wheel, fastFly);
        }
        const bool winnerOrbit = (screen == Scr::Match && matchOver && focus == -2 && winnerSlot >= 0);
        if ((autoOrbit || winnerOrbit) && !matchPaused) yaw += dt * 25.f;

        if (physics && screen != Scr::Match && !dropShot) {
            shutdownArenaScript();
            motorAudio.destroyAll(audio);
            crowdAudio.destroyAll(audio);
            announcerQueue.clear();
            audio.stopAnnouncer();
            matchPhase = MatchPhase::Fighting;
            physics.reset();
        }
        if (physics && !matchPaused) {
            setCrashStage("match_tick");
            const float simDt = std::min(dt, 0.1f) * kTimeScales[timeScaleIdx];
            if (screen == Scr::Match && matchPhase == MatchPhase::Intro) {
                const float uiDt = std::min(dt, 0.1f);
                introTimer += uiDt;
                yaw += uiDt * 16.f;
                for (size_t k = 0; k < sim.size(); ++k) {
                    if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), kZeroSignals);
                }
                physics->advance(simDt);
                const float rem = introDuration - introTimer;
                if (!musicPreviewActive && audio.isEnabled() && rem < 0.8f && audio.isMusicPlaying()) {
                    const float u = std::clamp(rem / 0.8f, 0.f, 1.f);
                    audio.setMusicVolume(0.45f * (u * u));
                }
                const bool skipIntro = (introTimer > 0.25f) &&
                                       (IsKeyPressed(KEY_SPACE) || IsKeyPressed(KEY_ENTER) ||
                                        (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)));
                const bool voiceDone = (introTimer >= 3.2f && !announcerQueue.isBusy() && !audio.isAnnouncerPlaying());
                if (skipIntro || introTimer >= introDuration || voiceDone) {
                    beginMatchCountdown(true);
                }
            } else if (screen == Scr::Match && matchPhase == MatchPhase::Countdown) {
                const float uiDt = std::min(dt, 0.1f);
                for (size_t k = 0; k < sim.size(); ++k) {
                    if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), kZeroSignals);
                }
                physics->advance(simDt);
                countdownRem -= uiDt;
                const int sec = static_cast<int>(std::ceil(countdownRem));
                if (sec >= 1 && sec <= 3 && sec != countdownLastSec) {
                    countdownLastSec = sec;
                    if (audio.isEnabled()) audio.play2D("sounds\\match_countdown.wav", 0.78f, 1.0f);
                }
                if (countdownRem <= 0.f) {
                    matchPhase = MatchPhase::Fighting;
                    countdownRem = 0.f;
                    if (arenaScript.isLoaded()) arenaScript.activate(true);
                    if (audio.isEnabled()) {
                        audio.play2D("sounds\\match_countdown_high.wav", 0.88f, 1.0f);
                        announcerQueue.enqueue(pickAudioVariant(ra2::audio::beginLines()),
                                               ra2::audio::AnnouncerPriority::High, 0.92f, 4.0f, true);
                    }
                }
            } else {
                if (screen == Scr::Match) {
                    for (size_t k = 0; k < sim.size(); ++k) {
                        if (sim[k].eliminated) sim[k].elimAge += dt;
                    }
                    if (autoDrive) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            if (sim[k].drives.empty()) continue;
                            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) {
                                applyDrive(static_cast<int>(k), kZeroSignals);
                            } else {
                                applyDrive(static_cast<int>(k), autoSignals(static_cast<int>(k)));
                            }
                        }
                    } else {
                        stepAiBatch(simDt, true);
                    }
                }
                physics->advance(simDt);
                processCombatImpacts();
                if (!headless) {
                    for (Slot& s : slots) {
                        if (s.loaded && s.chassisDeform.dirty) flushChassisMesh(s);
                    }
                    if (!slots.empty()) {
                        constexpr int kMaxDecalUploadsPerFrame = 10;
                        int uploaded = 0;
                        const size_t nSl = slots.size();
                        for (size_t off = 0; off < nSl && uploaded < kMaxDecalUploadsPerFrame; ++off) {
                            const size_t idx = (decalFlushCursor + off) % nSl;
                            if (slots[idx].loaded && slots[idx].chassisDecals.dirty) {
                                flushChassisDecalTex(slots[idx]);
                                ++uploaded;
                                decalFlushCursor = (idx + 1) % nSl;
                            }
                        }
                    }
                    particles.step(simDt, arena.hasFloorY ? arena.floorY : -1e9f);
                    dmgPopups.step(simDt);
                    electricArcs.step(simDt);
                    if (!headless && ra2Cfg.graphicEffects && arenaScript.isLoaded()) {
                        const auto& emitters = arenaScript.emitters();
                        if (!emitters.empty()) {
                            arenaEmitterAcc = std::min(arenaEmitterAcc + simDt, 0.12f);
                            while (arenaEmitterAcc >= 0.018f) {
                                arenaEmitterAcc -= 0.018f;
                                for (const auto& em : emitters) {
                                    if (!em.emitting) continue;
                                    const auto pos = ra2::script::ra2PointToPhys(em.pos);
                                    const auto vel = ra2::script::ra2PointToPhys(em.vel);
                                    particles.emitFlameJet(pos.x, pos.y, pos.z, vel.x, vel.y, vel.z,
                                                           std::fabs(em.variance.x), std::fabs(em.variance.y), std::fabs(em.variance.z));
                                }
                            }
                        } else {
                            arenaEmitterAcc = 0.f;
                        }
                    }
                    smokeEmitAcc = std::min(smokeEmitAcc + simDt, 0.25f);
                    while (smokeEmitAcc >= 0.125f) {
                        smokeEmitAcc -= 0.125f;
                        ++smokeTickIdx;
                        if (!ra2Cfg.graphicEffects) continue;
                        for (size_t k = 0; k < sim.size(); ++k) {
                            if (k >= slots.size() || !slots[k].loaded || !sim[k].visible ||
                                sim[k].dropBody == ra2::sim::kInvalidBody)
                                continue;
                            const auto cp = physics->position(sim[k].dropBody);
                            if (cp.y <= arena.deathY + 0.1f) continue;
                            const auto lv = physics->linearVelocity(sim[k].dropBody);
                            if (sim[k].combat.destroyed && sim[k].elimAge < 25.f && ((smokeTickIdx + k) & 1u) == 0u) {
                                particles.emitSmokePuff(cp.x, cp.y, cp.z, lv.x, lv.y, lv.z, true);
                            }
                            for (size_t ci = 0; ci < sim[k].combat.comps.size(); ++ci) {
                                const auto& cc = sim[k].combat.comps[ci];
                                if (cc.smoking && cc.detachState == 0) {
                                    const Vec3 wp = compWorldPos(static_cast<int>(k), static_cast<int>(ci));
                                    particles.emitSmokePuff(wp.x, wp.y, wp.z, lv.x, lv.y, lv.z, false);
                                }
                            }
                        }
                    }
                }
                logBurstTransitions();
                logPistonTransitions();
                pollWeaponFireAudio();
                pollZones();
                if (screen == Scr::Match && matchPhase == MatchPhase::Fighting && arenaScript.isLoaded()) {
                    arenaScript.step(simDt);
                    drainScriptEffects();
                    if (!matchOver && physics) {
                        const auto& emitters = arenaScript.emitters();
                        if (!emitters.empty()) {
                            flameDmgAcc = std::min(flameDmgAcc + simDt, 0.5f);
                            while (flameDmgAcc >= 0.25f) {
                                flameDmgAcc -= 0.25f;
                                for (const auto& em : emitters) {
                                    if (!em.emitting) continue;
                                    const auto pos = ra2::script::ra2PointToPhys(em.pos);
                                    const auto vel = ra2::script::ra2PointToPhys(em.vel);
                                    const ra2::sim::V3 tip{pos.x + vel.x, pos.y + vel.y, pos.z + vel.z};
                                    const auto hit = physics->raycastBots(pos, tip, /*ignoreStatic*/ true);
                                    if (hit.botSlot < 0 || hit.botSlot >= static_cast<int>(sim.size())) continue;
                                    auto& st = sim[hit.botSlot];
                                    if (st.combat.comps.empty()) continue;
                                    const bool wasElim = st.eliminated;
                                    // Apply flame damage directly to chassis (index 0) so internal components
                                    // receive spill damage just like Electric Arena, with allowFracture=false.
                                    const auto res = ra2::combat::applyDamageToBot(
                                        st.combat, 0, 25.f, {hit.point.x, hit.point.y, hit.point.z},
                                        [&](int cidx) { return compWorldPos(hit.botSlot, cidx); },
                                        /*allowFracture*/ false);
                                    if (res.appliedDmg > 0.f) {
                                        syncBotCombatDegradation(hit.botSlot);
                                        if (!headless && !wasElim && ra2Cfg.statusMessages) {
                                            dmgPopups.addHit(hit.botSlot, hit.point.x, hit.point.y, hit.point.z,
                                                             res.appliedDmg, res.critTriggered, false, true);
                                        }
                                        if (!wasElim && res.destroyedNow) {
                                            markBotEliminated(static_cast<size_t>(hit.botSlot), ElimReason::Destroyed);
                                        }
                                    }
                                }
                            }
                        } else {
                            flameDmgAcc = 0.f;
                        }
                    }
                }
                if (screen == Scr::Match && !matchOver) {
                    stepMatchRules(simDt);
                    if (matchOver && !matchEndAnnounced && !headless && audio.isEnabled()) {
                        matchEndAnnounced = true;
                        announcerQueue.enqueue(pickAudioVariant(ra2::audio::endLines()),
                                               ra2::audio::AnnouncerPriority::Critical, 0.92f, 5.0f, true);
                    }
                }
            }
        }
        auto fillCamBotsScratch = [&]() {
            camBotsScratch.resize(slots.size());
            for (size_t k = 0; k < slots.size(); ++k) {
                ra2::cam::BotKinematics& bk = camBotsScratch[k];
                bk = {};
                bk.slot = static_cast<int>(k);
                bk.loaded = slots[k].loaded;
                bk.boundRadius = std::max(0.5f, slots[k].boundRadius);
                bk.nfx = -std::sin(slots[k].yaw);
                bk.nfz = -std::cos(slots[k].yaw);
                bk.pos = {slots[k].target.x, slots[k].target.y, slots[k].target.z};
                if (k < sim.size()) {
                    bk.eliminated = sim[k].eliminated;
                    bk.immobile = (sim[k].immobileT > kImmobileGrace);
                    if (sim[k].nfx != 0.f || sim[k].nfz != 0.f) {
                        bk.nfx = sim[k].nfx;
                        bk.nfz = sim[k].nfz;
                    }
                    if (physics && sim[k].dropBody != ra2::sim::kInvalidBody) {
                        const auto p = physics->position(sim[k].dropBody);
                        const auto q = physics->orientation(sim[k].dropBody);
                        const auto v = physics->linearVelocity(sim[k].dropBody);
                        bk.pos = {p.x, p.y, p.z};
                        bk.vel = {v.x, v.y, v.z};
                        bk.qx = q.x; bk.qy = q.y; bk.qz = q.z; bk.qw = q.w;
                    }
                }
            }
        };
        auto arenaCamRaycast = [&](ra2::cam::Vec3 origin, ra2::cam::Vec3 dir, float maxDist) -> float {
            if (screen != Scr::Match || arena.camTris.empty()) return maxDist;
            const Vector3 o{origin.x, origin.y, origin.z};
            const Vector3 d{dir.x, dir.y, dir.z};
            float hitDist = raycastCamMeshes(arena, o, d, maxDist);
            const Vector3 upAxis = (std::abs(d.y) > 0.95f) ? Vector3{0.f, 0.f, 1.f} : Vector3{0.f, 1.f, 0.f};
            Vector3 right{d.y * upAxis.z - d.z * upAxis.y, d.z * upAxis.x - d.x * upAxis.z, d.x * upAxis.y - d.y * upAxis.x};
            const float rl = std::sqrt(right.x * right.x + right.y * right.y + right.z * right.z);
            if (rl > 1e-5f) { right.x /= rl; right.y /= rl; right.z /= rl; }
            const Vector3 camUp{
                d.y * right.z - d.z * right.y,
                d.z * right.x - d.x * right.z,
                d.x * right.y - d.y * right.x};
            for (const Vector3& off : {
                    Vector3{ 0.18f * right.x,  0.18f * right.y,  0.18f * right.z},
                    Vector3{-0.18f * right.x, -0.18f * right.y, -0.18f * right.z},
                    Vector3{ 0.18f * camUp.x,  0.18f * camUp.y,  0.18f * camUp.z},
                    Vector3{-0.18f * camUp.x, -0.18f * camUp.y, -0.18f * camUp.z}}) {
                hitDist = std::min(hitDist, raycastCamMeshes(arena, {o.x + off.x, o.y + off.y, o.z + off.z}, d, maxDist));
            }
            return hitDist;
        };

        Camera3D cam{};
        cam.projection = CAMERA_PERSPECTIVE;
        if (screen == Scr::Match && camMode == CamMode::Static &&
            staticCamIdx >= 0 && staticCamIdx < static_cast<int>(arena.staticCams.size())) {
            const auto& sc = arena.staticCams[staticCamIdx];
            cam.position = {sc.pos.x, sc.pos.y, sc.pos.z};
            const float cp = std::cos(sc.pitch), sp = std::sin(sc.pitch);
            const float cy = std::cos(sc.yaw), sy = std::sin(sc.yaw);
            const Vector3 fwd{cp * sy, -sp, -cp * cy};
            cam.target = {cam.position.x + fwd.x, cam.position.y + fwd.y, cam.position.z + fwd.z};
            cam.up = {sp * sy, cp, -sp * cy};
            cam.fovy = sc.fovDeg;
        } else if (screen == Scr::Match && camMode == CamMode::Watch &&
                   watchCamIdx >= 0 && watchCamIdx < static_cast<int>(arena.watchCams.size())) {
            const auto& wc = arena.watchCams[watchCamIdx];
            cam.position = {wc.pos.x, wc.pos.y, wc.pos.z};
            std::vector<Vector3>& pts = camPtsScratch;
            auto collectBots = [&](bool aliveOnly, bool onArenaOnly) {
                pts.clear();
                for (size_t k = 0; k < slots.size(); ++k) {
                    if (!slots[k].loaded) continue;
                    if (aliveOnly && k < sim.size() && sim[k].eliminated) continue;
                    Vector3 p = slots[k].target;
                    if (physics && k < sim.size() && sim[k].dropBody != ra2::sim::kInvalidBody) {
                        const auto c = physics->position(sim[k].dropBody);
                        p = {c.x, c.y, c.z};
                    }
                    if (onArenaOnly && p.y < arena.deathY + 0.5f) continue;
                    p.y = std::max(p.y, arena.deathY + 0.5f);
                    pts.push_back(p);
                }
            };
            collectBots(true, true);
            if (pts.empty()) collectBots(true, false);
            if (pts.empty()) collectBots(false, false);
            Vector3 desiredTarget = overviewTarget;
            if (!pts.empty()) {
                desiredTarget = {0, 0, 0};
                for (const Vector3& pt : pts) {
                    desiredTarget.x += pt.x;
                    desiredTarget.y += pt.y;
                    desiredTarget.z += pt.z;
                }
                desiredTarget.x /= pts.size(); desiredTarget.y /= pts.size(); desiredTarget.z /= pts.size();
            }
            const bool snap = !watchInit || !shot.empty();
            const float ta = snap ? 1.f : (1.f - std::exp(-6.f * dt));
            watchTarget = snap ? desiredTarget : Vector3{
                watchTarget.x + (desiredTarget.x - watchTarget.x) * ta,
                watchTarget.y + (desiredTarget.y - watchTarget.y) * ta,
                watchTarget.z + (desiredTarget.z - watchTarget.z) * ta};
            const float dx = watchTarget.x - cam.position.x;
            const float dy = watchTarget.y - cam.position.y;
            const float dz = watchTarget.z - cam.position.z;
            const float d = std::max(1e-3f, std::sqrt(dx * dx + dy * dy + dz * dz));
            const float tRange = (std::abs(wc.dFar - wc.dNear) > 1e-4f)
                ? std::clamp((d - wc.dNear) / (wc.dFar - wc.dNear), 0.f, 1.f)
                : 0.f;
            const float baseFov = wc.fovNearDeg + (wc.fovFarDeg - wc.fovNearDeg) * tRange;
            const Vector3 dir{dx / d, dy / d, dz / d};
            float maxAng = 0.f;
            for (const Vector3& pt : pts) {
                const float bx = pt.x - cam.position.x;
                const float by = pt.y - cam.position.y;
                const float bz = pt.z - cam.position.z;
                const float bd = std::max(1e-3f, std::sqrt(bx * bx + by * by + bz * bz));
                const float dot = std::clamp((bx * dir.x + by * dir.y + bz * dir.z) / bd, -1.f, 1.f);
                maxAng = std::max(maxAng, std::acos(dot));
            }
            const float wantFov = std::clamp(std::max(baseFov, maxAng * 2.f * RAD2DEG + 12.f), 15.f, 95.f);
            const float fa = snap ? 1.f : (1.f - std::exp(-5.f * dt));
            watchFovSmooth = snap ? wantFov : (watchFovSmooth + (wantFov - watchFovSmooth) * fa);
            cam.target = watchTarget;
            cam.fovy = watchFovSmooth;
            cam.up = (std::abs(dir.y) > 0.995f) ? Vector3{0, 0, -1} : Vector3{0, 1, 0};
            watchInit = true;
        } else if (screen == Scr::Match && camMode == CamMode::Driver) {
            fillCamBotsScratch();
            const auto pose = driverCam.update(camBotsScratch, playerControlled, focus, matchPaused ? 0.f : dt,
                                               arena.hasFloorY, arena.floorY, arenaCamRaycast);
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else if (screen == Scr::Match && camMode == CamMode::Cinematic) {
            fillCamBotsScratch();
            const float cinDt = matchPaused ? 0.f : (dt * kTimeScales[timeScaleIdx]);
            const auto pose = cinematicCam.update(
                camBotsScratch, matchElapsed, cinDt, arena.hasFloorY, arena.floorY, arena.deathY,
                {overviewTarget.x, overviewTarget.y, overviewTarget.z}, arenaCamRaycast);
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else if (screen == Scr::Match && camMode == CamMode::Free) {
            const auto pose = freeCam.pose();
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else {
            Vector3 target = (focus >= 0 && focus < static_cast<int>(slots.size()) && slots[focus].loaded) ? slots[focus].target : overviewTarget;
            if (physics && focus >= 0 && focus < static_cast<int>(sim.size()) && sim[focus].dropBody != ra2::sim::kInvalidBody) {
                const auto c = physics->position(sim[focus].dropBody);
                target = {c.x, c.y, c.z};
            }
            if (focus == -2) {
                std::vector<Vector3>& pts = camPtsScratch;
                auto collectOrbit = [&](bool inPlayOnly) {
                    pts.clear();
                    for (size_t k = 0; k < slots.size(); ++k) {
                        if (!slots[k].loaded || (k < sim.size() && sim[k].eliminated)) continue;
                        Vector3 p = slots[k].target;
                        if (physics && k < sim.size() && sim[k].dropBody != ra2::sim::kInvalidBody) {
                            const auto c = physics->position(sim[k].dropBody);
                            p = {c.x, c.y, c.z};
                        }
                        if (inPlayOnly && p.y < arena.deathY + 0.5f) continue;
                        p.y = std::max(p.y, arena.deathY + 0.5f);
                        pts.push_back(p);
                    }
                };
                if (matchOver && winnerSlot >= 0 && winnerSlot < static_cast<int>(slots.size()) && slots[winnerSlot].loaded) {
                    Vector3 p = slots[winnerSlot].target;
                    if (physics && winnerSlot < static_cast<int>(sim.size()) && sim[winnerSlot].dropBody != ra2::sim::kInvalidBody) {
                        const auto c = physics->position(sim[winnerSlot].dropBody);
                        p = {c.x, c.y, c.z};
                    }
                    p.y = std::max(p.y, arena.deathY + 0.5f);
                    const float want = std::clamp(slots[winnerSlot].boundRadius * 3.0f, 4.5f, 12.f);
                    const float a = frameInit ? std::min(1.f, dt * 3.5f) : 1.f;
                    frameTarget = frameInit ? Vector3{frameTarget.x + (p.x - frameTarget.x) * a,
                                                      frameTarget.y + (p.y - frameTarget.y) * a,
                                                      frameTarget.z + (p.z - frameTarget.z) * a} : p;
                    dist += (want - dist) * a;
                    frameInit = true;
                } else {
                    collectOrbit(true);
                    if (pts.empty()) collectOrbit(false);
                    if (!pts.empty()) {
                        std::vector<ra2::cam::Vec3> orbitPts;
                        orbitPts.reserve(pts.size());
                        for (const Vector3& pt : pts) orbitPts.push_back({pt.x, pt.y, pt.z});
                        const auto fr = ra2::cam::computeOrbitFrame(orbitPts, overviewDist);
                        if (fr.valid) {
                            const Vector3 c{fr.target.x, fr.target.y, fr.target.z};
                            const float a = frameInit ? std::min(1.f, dt * 3.f) : 1.f;
                            frameTarget = frameInit ? Vector3{frameTarget.x + (c.x - frameTarget.x) * a,
                                                              frameTarget.y + (c.y - frameTarget.y) * a,
                                                              frameTarget.z + (c.z - frameTarget.z) * a} : c;
                            dist += (fr.dist - dist) * a;
                            frameInit = true;
                        }
                    }
                }
                target = frameTarget;
            } else {
                frameInit = false;
            }
            const float shift = screen == Scr::Match ? 0.f : dist * 0.3f;
            float yr = yaw * DEG2RAD, pr = pitch * DEG2RAD;
            Vector3 camTarget = {target.x - std::cos(yr) * shift, target.y, target.z + std::sin(yr) * shift};
            const Vector3 rayDir{std::cos(pr) * std::sin(yr), std::sin(pr), std::cos(pr) * std::cos(yr)};
            const bool useSpringArm = screen == Scr::Match && !arena.camTris.empty() &&
                                      (focus != -2 || arena.hasExplicitCamBlockers || arena.isEnclosedArena);
            if (useSpringArm) {
                const Vector3 camRight{std::cos(yr), 0.f, -std::sin(yr)};
                const Vector3 camUp{
                    rayDir.y * camRight.z - rayDir.z * camRight.y,
                    rayDir.z * camRight.x - rayDir.x * camRight.z,
                    rayDir.x * camRight.y - rayDir.y * camRight.x};
                float rayY = camTarget.y + (focus >= 0 ? 0.15f : (focus == -2 ? 0.35f : 0.f));
                const Vector3 rayOrigin{camTarget.x, rayY, camTarget.z};
                const bool ignoreFlat = (focus == -2);
                float hitDist = raycastCamMeshes(arena, rayOrigin, rayDir, dist, ignoreFlat);
                for (const Vector3& off : {
                        Vector3{ 0.18f * camRight.x,  0.18f * camRight.y,  0.18f * camRight.z},
                        Vector3{-0.18f * camRight.x, -0.18f * camRight.y, -0.18f * camRight.z},
                        Vector3{ 0.18f * camUp.x,     0.18f * camUp.y,     0.18f * camUp.z},
                        Vector3{-0.18f * camUp.x,    -0.18f * camUp.y,    -0.18f * camUp.z}}) {
                    const Vector3 o{rayOrigin.x + off.x, rayOrigin.y + off.y, rayOrigin.z + off.z};
                    hitDist = std::min(hitDist, raycastCamMeshes(arena, o, rayDir, dist, ignoreFlat));
                }
                const float targetDist = (hitDist < dist) ? std::max(0.8f, hitDist - 0.35f) : dist;
                if (!shot.empty()) camDistSmooth = targetDist;
                else {
                    const float rate = (targetDist < camDistSmooth) ? 10.f : 4.5f;
                    camDistSmooth += (targetDist - camDistSmooth) * (1.f - std::exp(-rate * dt));
                }
            } else {
                camDistSmooth = dist;
            }
            cam.target = camTarget;
            cam.position = {camTarget.x + rayDir.x * camDistSmooth, camTarget.y + rayDir.y * camDistSmooth,
                            camTarget.z + rayDir.z * camDistSmooth};
            cam.up = {0, 1, 0};
            cam.fovy = 45;
        }
        lastCamPos = cam.position;
        lastCamTarget = cam.target;

        auto bodyPose = [&](ra2::sim::BodyId body, float* mf) {
            const auto p = physics->origin(body);
            const auto q = physics->orientation(body);
            const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
            const float t[16] = {1 - 2 * (yy + zz), 2 * (q.x * q.y + q.z * q.w), 2 * (q.x * q.z - q.y * q.w), 0,
                                 2 * (q.x * q.y - q.z * q.w), 1 - 2 * (xx + zz), 2 * (q.y * q.z + q.x * q.w), 0,
                                 2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (xx + yy), 0,
                                 p.x, p.y, p.z, 1};
            std::copy(t, t + 16, mf);
        };
        struct Frustum {
            Vector3 pos{}, fwd{}, right{}, up{};
            float tanHalfH = 1.f, tanHalfV = 1.f, invCosH = 1.414f, invCosV = 1.414f;
            bool visible(Vector3 p, float r) const {
                const float dx = p.x - pos.x, dy = p.y - pos.y, dz = p.z - pos.z;
                const float z = dx * fwd.x + dy * fwd.y + dz * fwd.z;
                if (z + r < 0.01f || z - r > 1000.f) return false;
                const float x = dx * right.x + dy * right.y + dz * right.z;
                if (std::abs(x) > z * tanHalfH + r * invCosH) return false;
                const float y = dx * up.x + dy * up.y + dz * up.z;
                if (std::abs(y) > z * tanHalfV + r * invCosV) return false;
                return true;
            }
        } frustum;
        int frameDrawCalls = 0, frameCulledBots = 0;
        if (screen == Scr::Match) {
            auto norm3 = [](Vector3 v) {
                const float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                return l > 1e-6f ? Vector3{v.x / l, v.y / l, v.z / l} : Vector3{0, 0, -1};
            };
            auto cross3 = [](Vector3 a, Vector3 b) {
                return Vector3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
            };
            frustum.pos = cam.position;
            frustum.fwd = norm3({cam.target.x - cam.position.x, cam.target.y - cam.position.y, cam.target.z - cam.position.z});
            frustum.right = norm3(cross3(frustum.fwd, cam.up));
            frustum.up = cross3(frustum.right, frustum.fwd);
            const float aspect = sw / std::max(1.f, sh);
            frustum.tanHalfV = std::tan(cam.fovy * 0.5f * DEG2RAD);
            frustum.tanHalfH = frustum.tanHalfV * aspect;
            frustum.invCosV = std::sqrt(1.f + frustum.tanHalfV * frustum.tanHalfV);
            frustum.invCosH = std::sqrt(1.f + frustum.tanHalfH * frustum.tanHalfH);
            if (physics) {
                for (size_t i = 0; i < slots.size() && i < sim.size(); ++i) {
                    auto& st = sim[i];
                    if (!slots[i].loaded || st.dropBody == ra2::sim::kInvalidBody) { st.visible = false; continue; }
                    const auto dp = physics->position(st.dropBody);
                    st.visible = frustum.visible({dp.x, dp.y, dp.z}, slots[i].boundRadius);
                    if (!st.visible) { ++frameCulledBots; continue; }
                    for (size_t b = 0; b < st.simBodies.size(); ++b) {
                        if (st.simBodies[b] != ra2::sim::kInvalidBody) {
                            bodyPose(st.simBodies[b], st.bodyMatrices[b].data());
                            st.bodyValid[b] = true;
                        } else {
                            st.bodyValid[b] = false;
                        }
                    }
                }
            }
        }
        int curEv = -1, curLm = -1, curVc = -1, curTwoSided = -1;
        float curAlphaCut = -1.f;
        auto setPartUniforms = [&](const GpuPart& g) {
            const int ev = g.useEnvMap ? 1 : 0;
            const int lm = g.useLightmap ? 1 : 0;
            const int vc = g.useVertexColor ? 1 : 0;
            const int ts = g.twoSided ? 1 : 0;
            const float ac = g.alphaCutout ? 0.45f : 0.01f;
            if (ev != curEv) { SetShaderValue(shader, envLoc, &ev, SHADER_UNIFORM_INT); curEv = ev; }
            if (lm != curLm) { SetShaderValue(shader, lmLoc, &lm, SHADER_UNIFORM_INT); curLm = lm; }
            if (vc != curVc) { SetShaderValue(shader, vcLoc, &vc, SHADER_UNIFORM_INT); curVc = vc; }
            if (ac != curAlphaCut && alphaCutLoc >= 0) {
                SetShaderValue(shader, alphaCutLoc, &ac, SHADER_UNIFORM_FLOAT);
                curAlphaCut = ac;
            }
            if (ts != curTwoSided) {
                if (ts) rlDisableBackfaceCulling();
                else { rlEnableBackfaceCulling(); rlSetCullFace(RL_CULL_FACE_BACK); }
                curTwoSided = ts;
            }
        };
        auto drawModelWithSteerRoll = [&](const GpuPart& g, int gi, int slotIdx, Color tint) {
            if (slotIdx >= 0 && physics && slotIdx < static_cast<int>(sim.size())) {
                const auto& st = sim[slotIdx];
                const int rIdx = (gi >= 0 && gi < static_cast<int>(st.partSteerRoll.size())) ? st.partSteerRoll[gi] : -1;
                if (rIdx >= 0 && rIdx < static_cast<int>(st.steerRolls.size())) {
                    const auto& sr = st.steerRolls[rIdx];
                    const float rollDeg = physics->wheelRollAngle(sr.wheel) * (180.f / 3.14159265f);
                    const float px = slots[slotIdx].origin0.x + sr.pivot.x;
                    const float py = slots[slotIdx].origin0.y + sr.pivot.y;
                    const float pz = slots[slotIdx].origin0.z + sr.pivot.z;
                    rlPushMatrix();
                    rlTranslatef(px, py, pz);
                    rlRotatef(rollDeg, sr.axis.x, sr.axis.y, sr.axis.z);
                    rlTranslatef(-px, -py, -pz);
                    DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, tint);
                    rlPopMatrix();
                    ++frameDrawCalls;
                    return;
                }
            }
            DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, tint);
            ++frameDrawCalls;
        };
        auto drawPartIdx = [&](const GpuPart& g, int gi, int slotIdx, Color tint) {
            bool pushed = false;
            if (slotIdx < 0 && physics && g.arenaDynBodyIdx >= 0 &&
                g.arenaDynBodyIdx < static_cast<int>(arenaDynBodies.size()) &&
                arenaDynBodies[g.arenaDynBodyIdx] != ra2::sim::kInvalidBody &&
                g.arenaDynBodyIdx < static_cast<int>(arenaDynMats.size()) &&
                g.arenaDynBodyIdx < static_cast<int>(arena.dynBodies.size())) {
                const auto& d = arena.dynBodies[g.arenaDynBodyIdx];
                rlPushMatrix();
                rlMultMatrixf(arenaDynMats[g.arenaDynBodyIdx].data());
                rlTranslatef(-d.origin0.x, -d.origin0.y, -d.origin0.z);
                pushed = true;
            } else if (slotIdx >= 0 && physics && slotIdx < static_cast<int>(sim.size())) {
                const auto& st = sim[slotIdx];
                const int bIdx = (gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size())) ? st.partBodyIdx[gi] : 0;
                if (bIdx >= 0 && bIdx < static_cast<int>(st.bodyValid.size()) && st.bodyValid[bIdx]) {
                    rlPushMatrix();
                    rlMultMatrixf(st.bodyMatrices[bIdx].data());
                    rlTranslatef(-slots[slotIdx].origin0.x, -slots[slotIdx].origin0.y, -slots[slotIdx].origin0.z);
                    pushed = true;
                } else {
                    const ra2::sim::BodyId body = bodyFor(slotIdx, g);
                    if (body != ra2::sim::kInvalidBody) {
                        float mf[16];
                        bodyPose(body, mf);
                        rlPushMatrix();
                        rlMultMatrixf(mf);
                        rlTranslatef(-slots[slotIdx].origin0.x, -slots[slotIdx].origin0.y, -slots[slotIdx].origin0.z);
                        pushed = true;
                    }
                }
            }
            drawModelWithSteerRoll(g, gi, slotIdx, tint);
            if (pushed) rlPopMatrix();
        };
        auto drawList = [&](const std::vector<GpuPart>& list, bool translucent, bool filterChassis, int slotIdx = -1) {
            for (int gi = 0; gi < static_cast<int>(list.size()); ++gi) {
                if (slotIdx >= 0 && slotIdx < static_cast<int>(sim.size()) &&
                    gi < static_cast<int>(sim[slotIdx].partBodyIdx.size()) &&
                    sim[slotIdx].partBodyIdx[gi] < 0)
                    continue;
                const GpuPart& g = list[gi];
                if (g.translucent == translucent && (g.kind == 0 || showMeshes) &&
                    (!filterChassis || ((showChassis || !g.isChassis) && (!showChassis || !g.isInternalHidden)))) {
                    setPartUniforms(g);
                    drawPartIdx(g, gi, slotIdx, WHITE);
                }
            }
        };

        audio.setListener(
            {cam.position.x, cam.position.y, cam.position.z},
            {cam.target.x - cam.position.x, cam.target.y - cam.position.y, cam.target.z - cam.position.z},
            {cam.up.x, cam.up.y, cam.up.z});
        motorAudio.update(dt, kTimeScales[timeScaleIdx], audio, physics.get(), sim,
                          screen == Scr::Match && matchPhase == MatchPhase::Fighting, matchPaused);
        arenaScriptHost.updateLoops(screen == Scr::Match && matchPhase == MatchPhase::Fighting,
                                    matchPaused, kTimeScales[timeScaleIdx]);
        crowdAudio.update(dt, audio,
                          physics != nullptr && screen == Scr::Match && !matchPaused && matchPhase == MatchPhase::Fighting,
                          matchOver);
        if (audio.isEnabled() && !matchPaused) {
            const auto act = announcerQueue.step(std::min(dt, 0.1f), audio.isAnnouncerPlaying());
            if (act.stopCurrent) audio.stopAnnouncer();
            if (!act.playClip.empty()) audio.playAnnouncer(act.playClip, act.volume);
        }
        if (musicPreviewActive) {
            if (!showOptions || optionsTab != 1 || draftCfg.musicMuted) {
                stopMusicPreview();
            } else if (dragMusVol) {
                audio.setMusicVolume(kMusicPreviewBaseVol);
            } else {
                musicPreviewT -= dt;
                if (musicPreviewT <= 0.f) {
                    stopMusicPreview();
                } else if (musicPreviewT < kMusicPreviewFadeSecs) {
                    const float u = std::clamp(musicPreviewT / kMusicPreviewFadeSecs, 0.f, 1.f);
                    audio.setMusicVolume(kMusicPreviewBaseVol * (u * u));
                } else {
                    audio.setMusicVolume(kMusicPreviewBaseVol);
                }
            }
        } else if (!headless && audio.isEnabled()) {
            const bool wantMenuMusic = (screen == Scr::Main || screen == Scr::Setup) &&
                                       !(showOptions && optionsTab == 1) && !ra2Cfg.musicMuted;
            if (wantMenuMusic) {
                if (!audio.isMusicFolderActive("Main UI")) {
                    audio.playMusicFolder("Main UI", 0.42f);
                }
            } else if (!(screen == Scr::Match && matchPhase == MatchPhase::Intro && !ra2Cfg.musicMuted)) {
                if (!audio.currentMusicKey().empty()) audio.stopMusic();
            }
        }
        audio.update(dt);

        BeginDrawing();
        if (screen == Scr::Match) {
            if (physics && !arenaDynBodies.empty()) {
                arenaDynMats.resize(arenaDynBodies.size());
                for (size_t di = 0; di < arenaDynBodies.size(); ++di) {
                    if (arenaDynBodies[di] != ra2::sim::kInvalidBody)
                        bodyPose(arenaDynBodies[di], arenaDynMats[di].data());
                }
            }
            ClearBackground(Color{28, 32, 40, 255});
            BeginMode3D(cam);
            rlEnableBackfaceCulling();
            rlSetCullFace(RL_CULL_FACE_BACK);
            curEv = curLm = curVc = -1;
            curAlphaCut = -1.f;
            curTwoSided = 0;
            if (arena.gpu.empty()) DrawGrid(20, 0.25f);
            if (!ghostShot) {
                if (!showMeshes && !arena.opaqueOrder.empty()) {
                    for (int gi : arena.opaqueOrder) {
                        const GpuPart& g = arena.gpu[gi];
                        setPartUniforms(g);
                        drawPartIdx(g, gi, -1, WHITE);
                    }
                } else {
                    drawList(arena.gpu, false, false);
                }
            }
            for (size_t i = 0; i < slots.size(); ++i) {
                if (!slots[i].loaded) continue;
                if (physics && i < sim.size()) {
                    const auto& st = sim[i];
                    if (!st.visible) continue;
                    if (!showMeshes && showChassis) {
                        for (size_t b = 0; b < st.opaqueByBody.size(); ++b) {
                            if (st.opaqueByBody[b].empty() || !st.bodyValid[b]) continue;
                            rlPushMatrix();
                            rlMultMatrixf(st.bodyMatrices[b].data());
                            rlTranslatef(-slots[i].origin0.x, -slots[i].origin0.y, -slots[i].origin0.z);
                            for (int gi : st.opaqueByBody[b]) {
                                if (gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] < 0) continue;
                                const GpuPart& g = slots[i].gpu[gi];
                                setPartUniforms(g);
                                drawModelWithSteerRoll(g, gi, static_cast<int>(i), WHITE);
                            }
                            rlPopMatrix();
                        }
                        continue;
                    }
                } else if (!frustum.visible(slots[i].target, slots[i].boundRadius)) {
                    ++frameCulledBots;
                    continue;
                }
                drawList(slots[i].gpu, false, true, static_cast<int>(i));
            }
            if (physics) {
                for (const DebrisBody& db : debrisBodies) {
                    if (db.body == ra2::sim::kInvalidBody) continue;
                    const auto dp = physics->position(db.body);
                    if (!frustum.visible({dp.x, dp.y, dp.z}, db.boundRadius)) continue;
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    for (const DebrisPartRef& pr : db.parts) {
                        if (pr.slotIdx < 0 || pr.slotIdx >= static_cast<int>(slots.size())) continue;
                        const auto& sGpu = slots[pr.slotIdx].gpu;
                        if (pr.gpuIdx < 0 || pr.gpuIdx >= static_cast<int>(sGpu.size())) continue;
                        const GpuPart& g = sGpu[pr.gpuIdx];
                        if (g.translucent || (g.kind != 0 && !showMeshes) || (!showChassis && g.isChassis)) continue;
                        setPartUniforms(g);
                        rlPushMatrix();
                        rlMultMatrixf(dMf);
                        rlMultMatrixf(pr.relMat.data());
                        DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
                        rlPopMatrix();
                        ++frameDrawCalls;
                    }
                }
            }
            BeginBlendMode(BLEND_ALPHA);
            rlDisableDepthMask();
            if (ghostShot) {
                for (int gi = 0; gi < static_cast<int>(arena.gpu.size()); ++gi) {
                    const GpuPart& g = arena.gpu[gi];
                    if (g.translucent || (g.kind != 0 && !showMeshes)) continue;
                    setPartUniforms(g);
                    drawPartIdx(g, gi, -1, Color{255, 255, 255, 60});
                }
            }
            for (size_t idx = 0; idx < arena.zones.size(); ++idx) {
                const int gIdx = arena.zones[idx].gpuIdx;
                if (gIdx < 0 || gIdx >= static_cast<int>(arena.gpu.size())) continue;
                GpuPart& gpPart = arena.gpu[gIdx];
                if (gpPart.model.materialCount <= 0) continue;
                const bool occ = physics && idx < arenaZoneIds.size() && physics->isZoneOccupied(arenaZoneIds[idx]);
                gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = occ ? Color{40, 255, 80, 155} : Color{255, 150, 0, 90};
            }
            for (size_t s = 0; s < slots.size(); ++s) {
                for (size_t idx = 0; idx < slots[s].zones.size(); ++idx) {
                    const int gIdx = slots[s].zones[idx].gpuIdx;
                    if (gIdx < 0 || gIdx >= static_cast<int>(slots[s].gpu.size())) continue;
                    GpuPart& gpPart = slots[s].gpu[gIdx];
                    if (gpPart.model.materialCount <= 0) continue;
                    const bool occ = physics && s < sim.size() && idx < sim[s].botZoneIds.size() &&
                                     physics->isZoneOccupied(sim[s].botZoneIds[idx]);
                    gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = occ ? Color{40, 255, 80, 155} : Color{255, 150, 0, 90};
                }
            }
            transScratch.clear();
            for (const GpuPart& g : arena.gpu) if (g.translucent && (g.kind == 0 || showMeshes)) transScratch.push_back({&g, -1, -1, -1});
            for (size_t i = 0; i < slots.size(); ++i) {
                if (!slots[i].loaded) continue;
                if (physics && i < sim.size() && !sim[i].visible) continue;
                for (int gi = 0; gi < static_cast<int>(slots[i].gpu.size()); ++gi) {
                    if (i < sim.size() && gi < static_cast<int>(sim[i].partBodyIdx.size()) && sim[i].partBodyIdx[gi] < 0) continue;
                    const GpuPart& g = slots[i].gpu[gi];
                    if (g.translucent && (g.kind == 0 || showMeshes) && (showChassis || !g.isChassis) &&
                        (!showChassis || !g.isInternalHidden))
                        transScratch.push_back({&g, static_cast<int>(i), -1, -1});
                }
            }
            if (physics) {
                for (size_t di = 0; di < debrisBodies.size(); ++di) {
                    const DebrisBody& db = debrisBodies[di];
                    if (db.body == ra2::sim::kInvalidBody) continue;
                    const auto dp = physics->position(db.body);
                    if (!frustum.visible({dp.x, dp.y, dp.z}, db.boundRadius)) continue;
                    for (size_t pi = 0; pi < db.parts.size(); ++pi) {
                        const DebrisPartRef& pr = db.parts[pi];
                        if (pr.slotIdx < 0 || pr.slotIdx >= static_cast<int>(slots.size())) continue;
                        const auto& sGpu = slots[pr.slotIdx].gpu;
                        if (pr.gpuIdx < 0 || pr.gpuIdx >= static_cast<int>(sGpu.size())) continue;
                        const GpuPart& g = sGpu[pr.gpuIdx];
                        if (!g.translucent || (g.kind != 0 && !showMeshes) || (!showChassis && g.isChassis)) continue;
                        transScratch.push_back({&g, pr.slotIdx, static_cast<int>(di), static_cast<int>(pi)});
                    }
                }
            }
            auto worldCenter = [&](const TransRenderItem& item) -> Vec3 {
                const GpuPart* p = item.g;
                const int si = item.slotIdx;
                Vec3 c = p->drawCenter;
                if (item.debrisIdx >= 0 && physics) {
                    const DebrisBody& db = debrisBodies[item.debrisIdx];
                    const DebrisPartRef& pr = db.parts[item.debrisPartIdx];
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    const float* R = pr.relMat.data();
                    const float lx = R[0] * c.x + R[4] * c.y + R[8]  * c.z + R[12];
                    const float ly = R[1] * c.x + R[5] * c.y + R[9]  * c.z + R[13];
                    const float lz = R[2] * c.x + R[6] * c.y + R[10] * c.z + R[14];
                    return {
                        dMf[0] * lx + dMf[4] * ly + dMf[8]  * lz + dMf[12],
                        dMf[1] * lx + dMf[5] * ly + dMf[9]  * lz + dMf[13],
                        dMf[2] * lx + dMf[6] * ly + dMf[10] * lz + dMf[14]
                    };
                }
                if (si >= 0 && physics && si < static_cast<int>(sim.size())) {
                    const auto& st = sim[si];
                    const int gi = static_cast<int>(p - slots[si].gpu.data());
                    const int bIdx = (gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size())) ? st.partBodyIdx[gi] : -1;
                    const float* M = nullptr;
                    float mf[16];
                    if (bIdx >= 0 && bIdx < static_cast<int>(st.bodyValid.size()) && st.bodyValid[bIdx]) {
                        M = st.bodyMatrices[bIdx].data();
                    } else {
                        const ra2::sim::BodyId body = bodyFor(si, *p);
                        if (body != ra2::sim::kInvalidBody) {
                            bodyPose(body, mf);
                            M = mf;
                        }
                    }
                    if (M) {
                        const float lx = c.x - slots[si].origin0.x;
                        const float ly = c.y - slots[si].origin0.y;
                        const float lz = c.z - slots[si].origin0.z;
                        return {
                            M[0] * lx + M[4] * ly + M[8]  * lz + M[12],
                            M[1] * lx + M[5] * ly + M[9]  * lz + M[13],
                            M[2] * lx + M[6] * ly + M[10] * lz + M[14]
                        };
                    }
                } else if (si < 0 && physics && p->arenaDynBodyIdx >= 0 &&
                           p->arenaDynBodyIdx < static_cast<int>(arenaDynBodies.size()) &&
                           arenaDynBodies[p->arenaDynBodyIdx] != ra2::sim::kInvalidBody &&
                           p->arenaDynBodyIdx < static_cast<int>(arenaDynMats.size()) &&
                           p->arenaDynBodyIdx < static_cast<int>(arena.dynBodies.size())) {
                    const float* M = arenaDynMats[p->arenaDynBodyIdx].data();
                    const auto& d = arena.dynBodies[p->arenaDynBodyIdx];
                    const float lx = c.x - d.origin0.x;
                    const float ly = c.y - d.origin0.y;
                    const float lz = c.z - d.origin0.z;
                    return {
                        M[0] * lx + M[4] * ly + M[8]  * lz + M[12],
                        M[1] * lx + M[5] * ly + M[9]  * lz + M[13],
                        M[2] * lx + M[6] * ly + M[10] * lz + M[14]
                    };
                }
                return c;
            };
            std::sort(transScratch.begin(), transScratch.end(), [&](const auto& a, const auto& b) {
                auto distSq = [&](const TransRenderItem& it) {
                    const Vec3 wc = worldCenter(it);
                    const float dx = wc.x - cam.position.x;
                    const float dy = wc.y - cam.position.y;
                    const float dz = wc.z - cam.position.z;
                    return dx * dx + dy * dy + dz * dz;
                };
                return distSq(a) > distSq(b);
            });
            for (const auto& item : transScratch) {
                if (item.debrisIdx >= 0 && physics) {
                    const DebrisBody& db = debrisBodies[item.debrisIdx];
                    const DebrisPartRef& pr = db.parts[item.debrisPartIdx];
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    setPartUniforms(*item.g);
                    rlPushMatrix();
                    rlMultMatrixf(dMf);
                    rlMultMatrixf(pr.relMat.data());
                    DrawModelEx(item.g->model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
                    rlPopMatrix();
                    ++frameDrawCalls;
                } else {
                    const int gi = (item.slotIdx >= 0) ? static_cast<int>(item.g - slots[item.slotIdx].gpu.data()) : -1;
                    setPartUniforms(*item.g);
                    drawPartIdx(*item.g, gi, item.slotIdx, WHITE);
                }
            }
            if (!headless && ra2Cfg.graphicEffects &&
                (particles.count() > 0 || electricArcs.count() > 0 ||
                 (arenaScript.isLoaded() && !arenaScript.lightnings().empty()))) {
                const Vector3 cDiff{cam.target.x - cam.position.x, cam.target.y - cam.position.y, cam.target.z - cam.position.z};
                const float cLen = std::max(1e-5f, std::sqrt(cDiff.x * cDiff.x + cDiff.y * cDiff.y + cDiff.z * cDiff.z));
                const Vec3 camFwd{cDiff.x / cLen, cDiff.y / cLen, cDiff.z / cLen};
                const Vec3 cRight{
                    camFwd.y * cam.up.z - camFwd.z * cam.up.y,
                    camFwd.z * cam.up.x - camFwd.x * cam.up.z,
                    camFwd.x * cam.up.y - camFwd.y * cam.up.x
                };
                const float rLen = std::max(1e-5f, std::sqrt(cRight.x * cRight.x + cRight.y * cRight.y + cRight.z * cRight.z));
                const Vec3 camRight{cRight.x / rLen, cRight.y / rLen, cRight.z / rLen};
                const Vec3 camUp{
                    camRight.y * camFwd.z - camRight.z * camFwd.y,
                    camRight.z * camFwd.x - camRight.x * camFwd.z,
                    camRight.x * camFwd.y - camRight.y * camFwd.x
                };
                const auto& plist = particles.particles();
                auto drawParticlePass = [&](bool additivePass) {
                    for (size_t ti = 0; ti < static_cast<size_t>(ra2fx::ParticleTex::Count); ++ti) {
                        if (texParticles[ti].id == 0) continue;
                        bool any = false;
                        for (const auto& p : plist) {
                            if (p.additive == additivePass && static_cast<size_t>(p.tex) == ti) { any = true; break; }
                        }
                        if (!any) continue;
                        rlSetTexture(texParticles[ti].id);
                        rlBegin(RL_QUADS);
                        for (const auto& p : plist) {
                            if (p.additive != additivePass || static_cast<size_t>(p.tex) != ti) continue;
                            const float t = std::clamp(p.age / std::max(1e-4f, p.life), 0.f, 1.f);
                            const float sz = p.size0 + (p.size1 - p.size0) * t;
                            if (sz <= 1e-4f || !frustum.visible({p.x, p.y, p.z}, sz * 2.5f)) continue;
                            const std::uint8_t alpha = static_cast<std::uint8_t>(std::clamp(p.a0 * (1.f - t), 0.f, 255.f));
                            if (alpha == 0) continue;

                            Vec3 rx, ry;
                            const float speed = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
                            if (p.streak && speed > 0.5f) {
                                const Vec3 dir{p.vx / speed, p.vy / speed, p.vz / speed};
                                Vec3 side{
                                    dir.y * camFwd.z - dir.z * camFwd.y,
                                    dir.z * camFwd.x - dir.x * camFwd.z,
                                    dir.x * camFwd.y - dir.y * camFwd.x
                                };
                                const float sl = std::sqrt(side.x * side.x + side.y * side.y + side.z * side.z);
                                if (sl > 1e-4f) {
                                    side = {side.x / sl, side.y / sl, side.z / sl};
                                    const float lenMul = 1.f + std::min(speed, 14.f) * 0.18f;
                                    rx = {side.x * (sz * 0.45f), side.y * (sz * 0.45f), side.z * (sz * 0.45f)};
                                    ry = {dir.x * (sz * lenMul), dir.y * (sz * lenMul), dir.z * (sz * lenMul)};
                                } else {
                                    rx = {camRight.x * sz, camRight.y * sz, camRight.z * sz};
                                    ry = {camUp.x * sz, camUp.y * sz, camUp.z * sz};
                                }
                            } else {
                                const float c = std::cos(p.rot), s = std::sin(p.rot);
                                rx = {(camRight.x * c + camUp.x * s) * sz,
                                      (camRight.y * c + camUp.y * s) * sz,
                                      (camRight.z * c + camUp.z * s) * sz};
                                ry = {(-camRight.x * s + camUp.x * c) * sz,
                                      (-camRight.y * s + camUp.y * c) * sz,
                                      (-camRight.z * s + camUp.z * c) * sz};
                            }

                            if (p.tex == ra2fx::ParticleTex::Fire) {
                                // Smooth yellow-white -> orange -> deep red flame ramp over normalized lifetime.
                                const std::uint8_t fg = static_cast<std::uint8_t>(std::clamp(p.g * (1.f - 0.72f * t), 0.f, 255.f));
                                const std::uint8_t fb = static_cast<std::uint8_t>(std::clamp(p.b * (1.f - 0.92f * t), 0.f, 255.f));
                                rlColor4ub(p.r, fg, fb, alpha);
                            } else {
                                rlColor4ub(p.r, p.g, p.b, alpha);
                            }
                            rlTexCoord2f(0.f, 1.f); rlVertex3f(p.x - rx.x - ry.x, p.y - rx.y - ry.y, p.z - rx.z - ry.z);
                            rlTexCoord2f(1.f, 1.f); rlVertex3f(p.x + rx.x - ry.x, p.y + rx.y - ry.y, p.z + rx.z - ry.z);
                            rlTexCoord2f(1.f, 0.f); rlVertex3f(p.x + rx.x + ry.x, p.y + rx.y + ry.y, p.z + rx.z + ry.z);
                            rlTexCoord2f(0.f, 0.f); rlVertex3f(p.x - rx.x + ry.x, p.y - rx.y + ry.y, p.z - rx.z + ry.z);
                        }
                        rlEnd();
                        rlSetTexture(0);
                        ++frameDrawCalls;
                    }
                };
                drawParticlePass(false);
                EndBlendMode();
                BeginBlendMode(BLEND_ADDITIVE);
                drawParticlePass(true);
                bool hasLiveLightning = false;
                if (arenaScript.isLoaded()) {
                    for (const auto& l : arenaScript.lightnings()) {
                        if (l.visible) { hasLiveLightning = true; break; }
                    }
                }
                if (!electricArcs.arcs.empty() || hasLiveLightning) {
                    rlSetTexture(rlGetTextureIdDefault());
                    rlBegin(RL_QUADS);
                    float arcPts[(ra2fx::ElectricArcPool::kSegments + 1) * 3];
                    auto drawWorldLightning = [&](Vec3 p0, Vec3 p1, float jitterAmp, std::uint32_t seed,
                                                  float env, float baseGlowW, float baseCoreW) {
                        const float span = std::sqrt((p1.x - p0.x) * (p1.x - p0.x) +
                                                     (p1.y - p0.y) * (p1.y - p0.y) +
                                                     (p1.z - p0.z) * (p1.z - p0.z));
                        if (span <= 1e-4f) return;
                        const float midX = 0.5f * (p0.x + p1.x);
                        const float midY = 0.5f * (p0.y + p1.y);
                        const float midZ = 0.5f * (p0.z + p1.z);
                        if (!frustum.visible({midX, midY, midZ}, 0.5f * span + 0.5f)) return;
                        ra2fx::ElectricArcPool::buildPolyline(
                            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z,
                            jitterAmp, seed, ra2fx::ElectricArcPool::kSegments, arcPts);
                        const std::uint8_t glowA = static_cast<std::uint8_t>(std::clamp(env * 135.f, 0.f, 255.f));
                        const std::uint8_t coreA = static_cast<std::uint8_t>(std::clamp(env * 255.f, 0.f, 255.f));
                        if (glowA == 0 && coreA == 0) return;
                        const float camDist = std::sqrt((midX - cam.position.x) * (midX - cam.position.x) +
                                                        (midY - cam.position.y) * (midY - cam.position.y) +
                                                        (midZ - cam.position.z) * (midZ - cam.position.z));
                        const float distScale = std::clamp(camDist * 0.045f, 1.0f, 3.0f);
                        auto emitRibbonPass = [&](float halfW, std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a) {
                            if (a == 0) return;
                            rlColor4ub(r, g, b, a);
                            for (int sIdx = 0; sIdx < ra2fx::ElectricArcPool::kSegments; ++sIdx) {
                                const float ax = arcPts[sIdx * 3 + 0], ay = arcPts[sIdx * 3 + 1], az = arcPts[sIdx * 3 + 2];
                                const float bx = arcPts[(sIdx + 1) * 3 + 0], by = arcPts[(sIdx + 1) * 3 + 1], bz = arcPts[(sIdx + 1) * 3 + 2];
                                const float sx = bx - ax, sy = by - ay, sz = bz - az;
                                float px = sy * camFwd.z - sz * camFwd.y;
                                float py = sz * camFwd.x - sx * camFwd.z;
                                float pz = sx * camFwd.y - sy * camFwd.x;
                                const float pl = std::sqrt(px * px + py * py + pz * pz);
                                if (pl > 1e-5f) {
                                    const float sc = halfW / pl;
                                    px *= sc; py *= sc; pz *= sc;
                                } else {
                                    px = camRight.x * halfW; py = camRight.y * halfW; pz = camRight.z * halfW;
                                }
                                rlTexCoord2f(0.f, 0.f); rlVertex3f(ax - px, ay - py, az - pz);
                                rlTexCoord2f(1.f, 0.f); rlVertex3f(ax + px, ay + py, az + pz);
                                rlTexCoord2f(1.f, 1.f); rlVertex3f(bx + px, by + py, bz + pz);
                                rlTexCoord2f(0.f, 1.f); rlVertex3f(bx - px, by - py, bz - pz);
                            }
                        };
                        emitRibbonPass(baseGlowW * distScale, 60, 165, 255, glowA);
                        emitRibbonPass(baseCoreW * distScale, 235, 250, 255, coreA);
                    };
                    if (hasLiveLightning) {
                        const std::uint32_t frameBucket = static_cast<std::uint32_t>(matchElapsed * 25.f);
                        for (const auto& l : arenaScript.lightnings()) {
                            if (!l.visible) continue;
                            const auto sPhys = ra2::script::ra2PointToPhys(l.start);
                            const auto ePhys = ra2::script::ra2PointToPhys(l.end);
                            const std::uint32_t seed = (static_cast<std::uint32_t>(l.id + 1) * 0x9e3779b9u) ^ (frameBucket * 0x85ebca6bu);
                            const float flicker = 0.72f + 0.28f * (static_cast<float>(seed & 255u) / 255.f);
                            drawWorldLightning({sPhys.x, sPhys.y, sPhys.z}, {ePhys.x, ePhys.y, ePhys.z},
                                               0.22f, seed, flicker, 0.085f, 0.028f);
                        }
                    }
                    for (const auto& arc : electricArcs.arcs) {
                        Vec3 p0{arc.ax, arc.ay, arc.az}, p1{arc.bx, arc.by, arc.bz};
                        Vec3 bow{0.f, 0.f, 0.f};
                        if (arc.botSlot >= 0) {
                            if (!physics || arc.botSlot >= static_cast<int>(slots.size()) ||
                                arc.botSlot >= static_cast<int>(sim.size()) ||
                                !slots[arc.botSlot].loaded || !sim[arc.botSlot].visible ||
                                sim[arc.botSlot].dropBody == ra2::sim::kInvalidBody)
                                continue;
                            const auto org = physics->origin(sim[arc.botSlot].dropBody);
                            const auto com = physics->position(sim[arc.botSlot].dropBody);
                            const auto q = physics->orientation(sim[arc.botSlot].dropBody);
                            const float q4[4] = {q.x, q.y, q.z, q.w};
                            const auto& s = slots[arc.botSlot];
                            auto joltToWorld = [&](Vec3 jl) -> Vec3 {
                                const Vec3 wr = ra2::combat::rotateByQuat(q4, jl);
                                return {org.x + wr.x, org.y + wr.y, org.z + wr.z};
                            };
                            const auto& cv = s.chassisDeform.curVerts;
                            if (arc.vertA >= 0 && arc.vertB >= 0 &&
                                static_cast<size_t>(arc.vertA) < cv.size() &&
                                static_cast<size_t>(arc.vertB) < cv.size()) {
                                const Vec3 ra = transformPt(s.chassisRot, cv[arc.vertA]);
                                const Vec3 rb = transformPt(s.chassisRot, cv[arc.vertB]);
                                p0 = joltToWorld({ra.x, ra.y, -ra.z});
                                p1 = joltToWorld({rb.x, rb.y, -rb.z});
                            } else {
                                p0 = joltToWorld(p0);
                                p1 = joltToWorld(p1);
                            }
                            auto pushOut = [&](Vec3& pt) {
                                const float ox = pt.x - com.x, oy = pt.y - com.y, oz = pt.z - com.z;
                                const float ol = std::sqrt(ox * ox + oy * oy + oz * oz);
                                if (ol > 1e-4f) {
                                    const float sc = 0.10f / ol;
                                    pt.x += ox * sc;
                                    pt.y += oy * sc + 0.04f;
                                    pt.z += oz * sc;
                                } else {
                                    pt.y += 0.12f;
                                }
                            };
                            pushOut(p0);
                            pushOut(p1);
                            const float mx = 0.5f * (p0.x + p1.x) - com.x;
                            const float my = 0.5f * (p0.y + p1.y) - com.y + 0.35f;
                            const float mz = 0.5f * (p0.z + p1.z) - com.z;
                            const float ml = std::sqrt(mx * mx + my * my + mz * mz);
                            if (ml > 1e-4f) {
                                const float bs = 0.24f / ml;
                                bow = {mx * bs, my * bs, mz * bs};
                            }
                        }
                        const float span = std::sqrt((p1.x - p0.x) * (p1.x - p0.x) +
                                                     (p1.y - p0.y) * (p1.y - p0.y) +
                                                     (p1.z - p0.z) * (p1.z - p0.z));
                        if (span <= 1e-4f) continue;
                        const float midX = 0.5f * (p0.x + p1.x);
                        const float midY = 0.5f * (p0.y + p1.y);
                        const float midZ = 0.5f * (p0.z + p1.z);
                        if (!frustum.visible({midX, midY, midZ}, 0.5f * span + 0.5f))
                            continue;

                        ra2fx::ElectricArcPool::buildPolyline(
                            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z,
                            arc.jitterAmp, arc.seed, ra2fx::ElectricArcPool::kSegments, arcPts,
                            bow.x, bow.y, bow.z);

                        const float frac = std::clamp(arc.age / std::max(1e-4f, arc.life), 0.f, 1.f);
                        const float tailFade = std::clamp((1.f - frac) / 0.35f, 0.f, 1.f);
                        const float flicker = 0.75f + 0.25f * (static_cast<float>(arc.seed & 255u) / 255.f);
                        const float env = tailFade * flicker;
                        const std::uint8_t glowA = static_cast<std::uint8_t>(std::clamp(env * 125.f, 0.f, 255.f));
                        const std::uint8_t coreA = static_cast<std::uint8_t>(std::clamp(env * 255.f, 0.f, 255.f));
                        if (glowA == 0 && coreA == 0) continue;

                        const float camDist = std::sqrt((midX - cam.position.x) * (midX - cam.position.x) +
                                                        (midY - cam.position.y) * (midY - cam.position.y) +
                                                        (midZ - cam.position.z) * (midZ - cam.position.z));
                        const float distScale = std::clamp(camDist * 0.045f, 1.0f, 3.0f);

                        auto emitRibbonPass = [&](float halfW, std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a) {
                            if (a == 0) return;
                            rlColor4ub(r, g, b, a);
                            for (int sIdx = 0; sIdx < ra2fx::ElectricArcPool::kSegments; ++sIdx) {
                                const float ax = arcPts[sIdx * 3 + 0], ay = arcPts[sIdx * 3 + 1], az = arcPts[sIdx * 3 + 2];
                                const float bx = arcPts[(sIdx + 1) * 3 + 0], by = arcPts[(sIdx + 1) * 3 + 1], bz = arcPts[(sIdx + 1) * 3 + 2];
                                const float sx = bx - ax, sy = by - ay, sz = bz - az;
                                float px = sy * camFwd.z - sz * camFwd.y;
                                float py = sz * camFwd.x - sx * camFwd.z;
                                float pz = sx * camFwd.y - sy * camFwd.x;
                                const float pl = std::sqrt(px * px + py * py + pz * pz);
                                if (pl > 1e-5f) {
                                    const float sc = halfW / pl;
                                    px *= sc; py *= sc; pz *= sc;
                                } else {
                                    px = camRight.x * halfW; py = camRight.y * halfW; pz = camRight.z * halfW;
                                }
                                rlTexCoord2f(0.f, 0.f); rlVertex3f(ax - px, ay - py, az - pz);
                                rlTexCoord2f(1.f, 0.f); rlVertex3f(ax + px, ay + py, az + pz);
                                rlTexCoord2f(1.f, 1.f); rlVertex3f(bx + px, by + py, bz + pz);
                                rlTexCoord2f(0.f, 1.f); rlVertex3f(bx - px, by - py, bz - pz);
                            }
                        };
                        emitRibbonPass(0.065f * distScale, 60, 165, 255, glowA);
                        emitRibbonPass(0.022f * distScale, 235, 250, 255, coreA);
                    }
                    rlEnd();
                    rlSetTexture(0);
                    ++frameDrawCalls;
                }
            }
            EndBlendMode();
            rlEnableBackfaceCulling();
            rlSetCullFace(RL_CULL_FACE_BACK);
            rlEnableDepthMask();
            if ((showMeshes || std::getenv("RA2_DBGNAV")) && !arenaNavGrid.empty()) {
                for (int ni = 0; ni < static_cast<int>(arenaNavGrid.nodes.size()); ++ni) {
                    const auto& a = arenaNavGrid.nodes[ni];
                    if (!a.reachable) continue;
                    const Color col = a.hazard ? RED : (arenaNavGrid.nodeDynPenalty(ni) > 0.f ? ORANGE : a.sloped ? SKYBLUE : (a.clearance == 0 ? YELLOW : GREEN));
                    for (int d = 0; d < 4; ++d) {
                        const int nb = a.nbr[d];
                        if (nb < 0) continue;
                        const auto& b = arenaNavGrid.nodes[nb];
                        DrawLine3D({a.x, a.y + 0.08f, a.z}, {b.x, b.y + 0.08f, b.z}, col);
                    }
                }
            }
            EndMode3D();
            if (!headless && ra2Cfg.statusMessages && !dmgPopups.popups.empty()) {
                const bool isRumbleScale = (matchType == MatchType::Rumble || slots.size() > 8);
                const Vector3 cDiff{cam.target.x - cam.position.x, cam.target.y - cam.position.y, cam.target.z - cam.position.z};
                const float cLen = std::max(1e-5f, std::sqrt(cDiff.x * cDiff.x + cDiff.y * cDiff.y + cDiff.z * cDiff.z));
                const Vec3 camFwd{cDiff.x / cLen, cDiff.y / cLen, cDiff.z / cLen};
                for (const auto& dp : dmgPopups.popups) {
                    const float fwdDot = (dp.x - cam.position.x) * camFwd.x +
                                         (dp.y - cam.position.y) * camFwd.y +
                                         (dp.z - cam.position.z) * camFwd.z;
                    if (fwdDot <= 0.2f) continue;
                    const Vector2 sp = GetWorldToScreen({dp.x, dp.y, dp.z}, cam);
                    if (sp.x < -40.f || sp.x > sw + 40.f || sp.y < -40.f || sp.y > sh + 40.f) continue;

                    if (dp.fromArena && dp.amount <= ra2::combat::kMinDamageThreshold) continue;
                    const float t = std::clamp(dp.age / std::max(1e-4f, dp.life), 0.f, 1.f);
                    float fade = (t < 0.55f) ? 1.f : std::clamp((1.f - t) / 0.45f, 0.f, 1.f);
                    if (isRumbleScale && !dp.fromArena) {
                        fade *= std::clamp(0.12f + 0.88f * ((dp.amount - 10.f) / 490.f), 0.12f, 1.0f);
                    }
                    const unsigned char a = static_cast<unsigned char>(fade * 255.f);
                    const unsigned char oa = static_cast<unsigned char>(fade * 220.f);
                    if (a == 0) continue;

                    const int val = static_cast<int>(std::round(dp.amount));
                    const char* txt = dp.isCrit ? TextFormat("%d!", val) : TextFormat("%d", val);
                    const int fs = dp.isCrit ? 24 : ((dp.amount >= 100.f || dp.isBreak) ? 22 : 18);
                    const Color col = dp.fromArena
                                    ? (dp.isCrit ? Color{255, 45, 40, a} : Color{255, 70, 60, a})
                                    : (dp.isCrit || dp.amount >= 100.f || dp.isBreak
                                           ? Color{110, 255, 125, a}
                                           : Color{80, 235, 100, a});
                    const int tx = static_cast<int>(sp.x) - MeasureText(txt, fs) / 2;
                    const int ty = static_cast<int>(sp.y) - fs / 2;
                    const Color outCol{0, 0, 0, oa};
                    DrawText(txt, tx - 1, ty, fs, outCol);
                    DrawText(txt, tx + 1, ty, fs, outCol);
                    DrawText(txt, tx, ty - 1, fs, outCol);
                    DrawText(txt, tx, ty + 1, fs, outCol);
                    DrawText(txt, tx, ty, fs, col);
                }
            }
        } else {
            drawCementBg(texCement, sw, sh);
        }
        gUiInputBlocked = (showOptions || showPauseMenu);

        if (screen == Scr::Main) {
            const float s = std::min(1.f, std::min((sw - 40.f) / 1160.f, (sh - 120.f) / 520.f));
            if (texLogo.id) {
                const float lw = static_cast<float>(texLogo.width) * s, lh = static_cast<float>(texLogo.height) * s;
                DrawTexturePro(texLogo, {0, 0, static_cast<float>(texLogo.width), static_cast<float>(texLogo.height)},
                               {(sw - lw) * 0.5f, std::max(18.f, sh * 0.07f), lw, lh}, {0, 0}, 0.f, WHITE);
            } else {
                const char* t = "ROBOT ARENA 2";
                drawTextOutlined(t, static_cast<int>((sw - MeasureText(t, 44)) * 0.5f), 44, 44, WHITE);
            }
            const float gx = (sw - 640.f * s) * 0.5f;
            const float gy = std::max(72.f, sh * 0.5f - 240.f * s);
            auto drawPartTex = [](Texture2D tx, float x, float y, float w, float h) {
                if (tx.id) DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                                          {x, y, w, h}, {0, 0}, 0.f, WHITE);
            };
            // Exact mainmenu.gib sawback grp hierarchy (stretched cleanly to window edges if wider than 1280).
            const float ulRight = gx + 18.f * s, llRight = gx + 140.f * s;
            const float urLeft = gx + 592.f * s, lrLeft = gx + 640.f * s;
            drawPartTex(texSide1, gx + 18.f * s,  gy + 152.f * s, 112.f * s, 84.f * s);
            drawPartTex(texSide2, gx + 512.f * s, gy + 165.f * s, 80.f * s,  64.f * s);
            drawPartTex(texSide3, gx + 512.f * s, gy + 255.f * s, 128.f * s, 128.f * s);
            drawPartTex(texBarLL, std::min(-4.f, gx - 200.f * s), gy + 320.f * s, std::max(340.f * s, llRight + 4.f), 64.f * s);
            drawPartTex(texBarUL, std::min(-4.f, gx - 322.f * s), gy + 145.f * s, std::max(340.f * s, ulRight + 4.f), 64.f * s);
            if (texMainCard.id) {
                drawPartTex(texMainCard, gx + 68.f * s, gy + 64.f * s, 512.f * s, 440.f * s);
            } else {
                DrawRectangleRec({gx + 118.f * s, gy + 114.f * s, 412.f * s, 340.f * s}, Color{85, 90, 98, 240});
            }
            drawPartTex(texBarUR, urLeft, gy + 158.f * s, std::max(240.f * s, sw + 4.f - urLeft), 64.f * s);
            drawPartTex(texBarLR, lrLeft, gy + 265.f * s, std::max(190.f * s, sw + 4.f - lrLeft), 48.f * s);
            const float bw = 167.f * s, bh = 28.f * s, bx = gx + 236.f * s;
            if (uiRa2Button({bx, gy + 190.f * s, bw, bh}, "EXHIBITION", false, true, static_cast<int>(18 * s))) {
                screen = Scr::Setup; setupTab = SetupTab::GameSettings; pick = PickMode::None;
            }
            uiRa2Button({bx, gy + 268.f * s, bw, bh}, "TEAM HQ", false, false, static_cast<int>(18 * s));
            uiRa2Button({bx, gy + 346.f * s, bw, bh}, "MULTIPLAYER", false, false, static_cast<int>(18 * s));
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Credits", false, "Quit", true);
            if (bnav == 0) openOptions(false);
            if (bnav == 2) quit = true;
        } else if (screen == Scr::Setup) {
            const char* hdr = "EXHIBITION MATCH";
            drawTextOutlined(hdr, static_cast<int>((sw - MeasureText(hdr, 24)) * 0.5f), 28, 24, WHITE);
            const float marginX = 36.f, tabW = 144.f, topY = 82.f;
            const Rectangle box{marginX + tabW + 18.f, topY, sw - (marginX + tabW + 18.f) - marginX, sh - topY - 96.f};
            if (uiRa2Button({marginX, topY + 8.f, tabW, 28.f}, "Game Settings", setupTab == SetupTab::GameSettings, true, 16)) {
                setupTab = SetupTab::GameSettings; pick = PickMode::None;
            }
            if (uiRa2Button({marginX, topY + 46.f, tabW, 28.f}, "Arena", setupTab == SetupTab::Arena, true, 16)) {
                setupTab = SetupTab::Arena; pick = PickMode::None;
            }
            if (uiRa2Button({marginX, topY + 84.f, tabW, 28.f}, "Robots", setupTab == SetupTab::Robots, true, 16)) {
                setupTab = SetupTab::Robots; pick = PickMode::None;
            }
            DrawRectangleRec(box, Color{20, 22, 26, 130});
            DrawRectangleLinesEx(box, 1.f, Color{155, 160, 168, 255});

            if (setupTab == SetupTab::GameSettings) {
                const float areaX = box.x + 22.f, areaW = box.width - 44.f, areaY = box.y + 18.f;
                const float cardsH = std::max(220.f, box.height * 0.62f);
                const float gapX = 18.f, gapY = 14.f;
                const float cw = (areaW - gapX * 2.f) / 3.f;
                const float ch = (cardsH - gapY) / 2.f;
                static constexpr MatchType kModes[6] = {
                    MatchType::Deathmatch, MatchType::BattleRoyal, MatchType::TeamMatch,
                    MatchType::Tabletop, MatchType::KingOfTheHill, MatchType::Rumble
                };
                for (int i = 0; i < 6; ++i) {
                    const int col = i % 3, row = i / 3;
                    const Rectangle card{areaX + col * (cw + gapX), areaY + row * (ch + gapY), cw, ch};
                    const bool sel = (matchType == kModes[i]);
                    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, card);
                    if (i < 5 && texModeCard[i].id) {
                        const Color tint = sel ? WHITE : hov ? Color{235, 235, 245, 215} : Color{255, 255, 255, 115};
                        DrawTexturePro(texModeCard[i], {0, 0, static_cast<float>(texModeCard[i].width), static_cast<float>(texModeCard[i].height)},
                                       card, {0, 0}, 0.f, tint);
                    } else {
                        const Color bg = sel ? Color{78, 32, 32, 235} : hov ? Color{54, 42, 46, 220} : Color{32, 34, 40, 200};
                        DrawRectangleRec(card, bg);
                        DrawRectangle(static_cast<int>(card.x) + 4, static_cast<int>(card.y) + 4,
                                      static_cast<int>(card.width) - 8, static_cast<int>(card.height) - 8, Color{0, 0, 0, 70});
                        const char* rt = "RUMBLE";
                        const char* rs1 = "Unlimited robots! Unlimited carnage!";
                        const char* rs2 = TextFormat("Up to %d spawns in arena", maxRumbleSpawns);
                        const char* rs3 = "(No graphic yet - placeholder)";
                        drawTextOutlined(rt, static_cast<int>(card.x + (card.width - MeasureText(rt, 30)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.24f), 30, sel ? GOLD : ORANGE);
                        drawTextOutlined(rs1, static_cast<int>(card.x + (card.width - MeasureText(rs1, 14)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.52f), 14, sel ? WHITE : LIGHTGRAY);
                        drawTextOutlined(rs2, static_cast<int>(card.x + (card.width - MeasureText(rs2, 13)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.67f), 13, SKYBLUE);
                        drawTextOutlined(rs3, static_cast<int>(card.x + (card.width - MeasureText(rs3, 11)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.81f), 11, GRAY);
                    }
                    DrawRectangleLinesEx(card, sel ? 2.f : 1.f, sel ? Color{190, 175, 255, 255} : Color{90, 94, 102, 220});
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) applyMatchType(kModes[i]);
                }

                const float sep1Y = areaY + cardsH + 18.f;
                DrawLine(static_cast<int>(areaX), static_cast<int>(sep1Y), static_cast<int>(areaX + areaW), static_cast<int>(sep1Y), Color{160, 165, 172, 200});
                const float wY = sep1Y + 14.f;
                drawTextOutlined("Weight class:", static_cast<int>(areaX), static_cast<int>(wY + 3.f), 16, WHITE);
                const Rectangle modeBtn{areaX + 122.f, wY, 74.f, 24.f};
                if (uiRa2Button(modeBtn, useWeight7 ? "7-Tier" : "Stock", true, true, 12)) {
                    useWeight7 = !useWeight7;
                    weightFilter = -1;
                    refreshRandoms();
                }
                float px = modeBtn.x + modeBtn.width + 8.f;
                const float maxPx = areaX + areaW;
                if (useWeight7) {
                    int counts[9] = {};
                    counts[0] = static_cast<int>(aiBots.size());
                    for (const BotEntry& b : aiBots) {
                        const int k = entryClassKey(b, true);
                        if (k >= 0 && k < 8) ++counts[k + 1];
                    }
                    static constexpr int kW7Vals[9] = {-1, 0, 1, 2, 3, 4, 5, 6, 7};
                    static constexpr const char* kW7Labels[9] = {"All", "Ant", "Beetle", "Light", "Mid", "Heavy", "Super", "Giga", "Open"};
                    for (int wi = 0; wi < 9; ++wi) {
                        const int cnt = counts[wi];
                        const bool hasBots = (wi == 0 || cnt > 0);
                        const char* lbl = TextFormat("%s(%d)", kW7Labels[wi], cnt);
                        const float pw = static_cast<float>(MeasureText(lbl, 11)) + 12.f;
                        if (px + pw > maxPx) break;
                        const Rectangle wr{px, wY, pw, 24.f};
                        const bool wSel = (weightFilter == kW7Vals[wi]);
                        if (uiRa2Button(wr, lbl, wSel, hasBots, 11)) {
                            weightFilter = kW7Vals[wi];
                            refreshRandoms();
                        }
                        px += pw + 4.f;
                    }
                } else {
                    static constexpr int kWVals[4] = {-1, 0, 1, 2};
                    static constexpr const char* kWNames[4] = {"ALL CLASSES", "LIGHTWEIGHT", "MIDDLEWEIGHT", "HEAVYWEIGHT"};
                    for (int wi = 0; wi < 4; ++wi) {
                        const Rectangle wr{px, wY, 94.f, 24.f};
                        const bool wSel = (weightFilter == kWVals[wi]);
                        const bool wHov = !gUiInputBlocked && CheckCollisionPointRec(mouse, wr);
                        if (texWeightBtn[wi].id) {
                            const Color wt = wSel ? WHITE : wHov ? Color{225, 225, 235, 210} : Color{180, 180, 188, 130};
                            DrawTexturePro(texWeightBtn[wi], {0, 0, static_cast<float>(texWeightBtn[wi].width), static_cast<float>(texWeightBtn[wi].height)},
                                           wr, {0, 0}, 0.f, wt);
                            if (wSel) DrawRectangleLinesEx(wr, 2.f, Color{200, 195, 255, 255});
                            if (wHov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { weightFilter = kWVals[wi]; refreshRandoms(); }
                        } else {
                            if (uiRa2Button(wr, kWNames[wi], wSel, true, 12)) { weightFilter = kWVals[wi]; refreshRandoms(); }
                        }
                        px += 100.f;
                    }
                }

                const float sep2Y = wY + 42.f;
                DrawLine(static_cast<int>(areaX), static_cast<int>(sep2Y), static_cast<int>(areaX + areaW), static_cast<int>(sep2Y), Color{160, 165, 172, 200});
                const float optY = sep2Y + 18.f;
                drawTextOutlined("Match Time:", static_cast<int>(areaX), static_cast<int>(optY + 4.f), 16, WHITE);
                if (uiRa2Button({areaX + 122.f, optY, 26.f, 26.f}, "<", false, true, 15)) timeLimitIdx = (timeLimitIdx + 8) % 9;
                if (uiRa2Button({areaX + 150.f, optY, 108.f, 26.f}, kTimeLabels[timeLimitIdx], false, true, 15)) timeLimitIdx = (timeLimitIdx + 1) % 9;
                if (uiRa2Button({areaX + 260.f, optY, 26.f, 26.f}, ">", false, true, 15)) timeLimitIdx = (timeLimitIdx + 1) % 9;

                if (matchType == MatchType::KingOfTheHill) {
                    const float rx = areaX + 340.f;
                    drawTextOutlined("Point Limit:", static_cast<int>(rx), static_cast<int>(optY + 4.f), 16, WHITE);
                    if (uiRa2Button({rx + 106.f, optY, 26.f, 26.f}, "<", false, true, 15)) kothLimitIdx = (kothLimitIdx + 4) % 5;
                    if (uiRa2Button({rx + 134.f, optY, 118.f, 26.f}, kKothLabels[kothLimitIdx], false, true, 15)) kothLimitIdx = (kothLimitIdx + 1) % 5;
                    if (uiRa2Button({rx + 254.f, optY, 26.f, 26.f}, ">", false, true, 15)) kothLimitIdx = (kothLimitIdx + 1) % 5;
                } else if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
                    const float rx = areaX + 330.f;
                    drawTextOutlined("Amount of Robots:", static_cast<int>(rx), static_cast<int>(optY + 4.f), 16, WHITE);
                    const Rectangle sRect{rx + 152.f, optY, std::max(140.f, areaX + areaW - (rx + 230.f)), 26.f};
                    if (uiIntSlider(sRect, rumbleCount, 2, maxRumbleSpawns, activeSliderId, 1, texSlider)) {
                        applyMatchType(matchType, true);
                    }
                    drawTextOutlined(TextFormat("%d / %d", rumbleCount, maxRumbleSpawns),
                                     static_cast<int>(sRect.x + sRect.width + 10.f), static_cast<int>(optY + 4.f), 16, GOLD);

                    const float optY2 = optY + 34.f;
                    drawTextOutlined("Clearance Radius:", static_cast<int>(rx), static_cast<int>(optY2 + 4.f), 16, WHITE);
                    const Rectangle cRect{sRect.x, optY2, sRect.width, 26.f};
                    if (uiIntSlider(cRect, rumbleClearanceTenths, 5, 40, activeSliderId, 3, texSlider)) {
                        rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
                        rebuildRumbleSpawns();
                        clampRumbleSlots();
                    }
                    drawTextOutlined(TextFormat("%.1fm", rumbleClearanceRadius),
                                     static_cast<int>(cRect.x + cRect.width + 10.f), static_cast<int>(optY2 + 4.f), 16, SKYBLUE);
                }
            } else if (setupTab == SetupTab::Arena) {
                const auto aIndices = filteredArenaIndices(matchType);
                int curArenaIdx = -1;
                for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i)
                    if (samePath(arenaEntries[i].path, arenaPath)) { curArenaIdx = i; break; }
                const float padX = 24.f, padY = 26.f;
                const float listW = std::clamp(box.width * 0.36f, 240.f, 360.f);
                const float listH = std::max(200.f, box.height - 135.f);
                const Rectangle listRect{box.x + padX, box.y + padY, listW, listH};
                const int clickedA = uiArenaList(listRect, arenaEntries, aIndices, curArenaIdx, arenaScroll);
                if (clickedA >= 0) setArena(clickedA);

                const bool prevHaz = hazardsEnabled;
                uiCheckbox({listRect.x, listRect.y + listRect.height + 16.f, 180.f, 22.f}, "Hazards enabled",
                           hazardsEnabled, texChkOn, texChkOff, 16);
                if (hazardsEnabled != prevHaz) { buildArenaNavAndSpawns(); clampRumbleSlots(); }
                drawTextOutlined(TextFormat("Spawns: %zu stock | %d rumble cap", arena.stockStartPoints.size(), maxRumbleSpawns),
                                 static_cast<int>(listRect.x), static_cast<int>(listRect.y + listRect.height + 46.f), 14, LIGHTGRAY);

                const float pvX = listRect.x + listW + 28.f;
                const float pvW = std::max(220.f, box.x + box.width - padX - pvX);
                const float pvH = std::min(box.height - padY * 2.f, pvW * 0.72f);
                const Rectangle pvRect{pvX, box.y + padY, pvW, pvH};
                DrawRectangleRec(pvRect, Color{10, 12, 16, 255});
                Texture2D pvTex = texSampleArena;
                std::string desc;
                if (curArenaIdx >= 0 && curArenaIdx < static_cast<int>(arenaEntries.size())) {
                    if (!arenaEntries[curArenaIdx].previewPath.empty()) {
                        Texture2D loadedPv = loadTex(arenaEntries[curArenaIdx].previewPath).tex;
                        if (loadedPv.id) pvTex = loadedPv;
                    }
                    desc = arenaEntries[curArenaIdx].description;
                }
                if (pvTex.id) {
                    DrawTexturePro(pvTex, {0, 0, static_cast<float>(pvTex.width), static_cast<float>(pvTex.height)},
                                   pvRect, {0, 0}, 0.f, WHITE);
                }
                if (!desc.empty()) {
                    const Rectangle scrim{pvRect.x, pvRect.y + pvRect.height - 66.f, pvRect.width, 66.f};
                    DrawRectangleRec(scrim, Color{0, 0, 0, 165});
                    drawWrappedText(desc, {scrim.x + 10.f, scrim.y + 8.f, scrim.width - 20.f, scrim.height - 12.f}, 14, WHITE);
                }
                DrawRectangleLinesEx(pvRect, 1.f, Color{130, 134, 142, 255});
            } else {
                const float padX = 18.f, topBarY = box.y + 12.f;
                const char* modeTitle =
                    matchType == MatchType::Deathmatch ? "DEATHMATCH (1 vs 1)" :
                    matchType == MatchType::BattleRoyal ? "BATTLE ROYAL (Up to 4)" :
                    matchType == MatchType::TeamMatch ? "TEAM MATCH (2 vs 2)" :
                    matchType == MatchType::Tabletop ? "TABLETOP RUMBLE" :
                    matchType == MatchType::KingOfTheHill ? "KING OF THE HILL" : "RUMBLE (Unlimited)";
                drawTextOutlined(modeTitle, static_cast<int>(box.x + padX), static_cast<int>(topBarY + 4.f), 17, GOLD);
                if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
                    const Rectangle sr{box.x + 210.f, topBarY + 2.f, 180.f, 24.f};
                    if (uiIntSlider(sr, rumbleCount, 2, maxRumbleSpawns, activeSliderId, 2, texSlider)) {
                        applyMatchType(matchType, true);
                    }
                    drawTextOutlined(TextFormat("%d / %d bots", rumbleCount, maxRumbleSpawns),
                                     static_cast<int>(sr.x + sr.width + 10.f), static_cast<int>(topBarY + 5.f), 15, WHITE);
                    if (box.width >= 900.f) {
                        const float cxLbl = sr.x + sr.width + 108.f;
                        drawTextOutlined("Clearance:", static_cast<int>(cxLbl), static_cast<int>(topBarY + 5.f), 15, WHITE);
                        const Rectangle cr{cxLbl + 82.f, topBarY + 2.f, 150.f, 24.f};
                        if (uiIntSlider(cr, rumbleClearanceTenths, 5, 40, activeSliderId, 4, texSlider)) {
                            rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
                            rebuildRumbleSpawns();
                            clampRumbleSlots();
                        }
                        drawTextOutlined(TextFormat("%.1fm", rumbleClearanceRadius),
                                         static_cast<int>(cr.x + cr.width + 8.f), static_cast<int>(topBarY + 5.f), 15, SKYBLUE);
                    }
                }
                if (uiRa2Button({box.x + box.width - 148.f, topBarY, 130.f, 26.f}, "Randomize All", false, !aiBots.empty(), 14)) {
                    for (size_t i = 0; i < slots.size(); ++i) {
                        if (slots[i].mode != 0) { slots[i].mode = 1; slots[i].path.clear(); }
                    }
                    for (size_t i = 0; i < slots.size(); ++i) {
                        if (slots[i].mode == 1) reroll(static_cast<int>(i), true);
                    }
                }
                const bool pickerOpen = (pick == PickMode::Bot || pick == PickMode::Custom) &&
                                        pickSlot >= 0 && pickSlot < static_cast<int>(slots.size());
                const float listW = pickerOpen ? (box.width * 0.49f) : (box.width - padX * 2.f);
                const Rectangle sView{box.x + padX, topBarY + 36.f, listW, box.height - 56.f};
                const float rowH = 66.f;
                const float totalH = static_cast<float>(slots.size()) * rowH;
                if (CheckCollisionPointRec(mouse, sView))
                    robotListScroll = std::clamp(robotListScroll - wheel * 48.f, 0.f, std::max(0.f, totalH - sView.height));
                BeginScissorMode(static_cast<int>(sView.x), static_cast<int>(sView.y), static_cast<int>(sView.width), static_cast<int>(sView.height));
                for (size_t i = 0; i < slots.size(); ++i) {
                    const float ry = sView.y + i * rowH - robotListScroll;
                    if (ry + rowH < sView.y || ry > sView.y + sView.height) continue;
                    const Rectangle row{sView.x, ry, sView.width - 12.f, rowH - 6.f};
                    DrawRectangleRec(row, Color{28, 32, 40, 210});
                    DrawRectangleLinesEx(row, 1.f, Color{92, 98, 110, 230});
                    Slot& s = slots[i];
                    float infoX = row.x + 10.f;
                    const char* slotHdr = TextFormat("#%zu", i + 1);
                    drawTextOutlined(slotHdr, static_cast<int>(infoX), static_cast<int>(row.y + 6.f), 15, SKYBLUE);
                    infoX += MeasureText(slotHdr, 15) + 10.f;
                    if (matchType == MatchType::TeamMatch) {
                        const Rectangle tBtn{infoX, row.y + 4.f, 78.f, 20.f};
                        const bool t0 = (s.team == 0);
                        DrawRectangleRec(tBtn, t0 ? Color{40, 75, 165, 240} : Color{165, 45, 45, 240});
                        DrawRectangleLinesEx(tBtn, 1.f, WHITE);
                        const char* tl = t0 ? "TEAM BLUE" : "TEAM RED";
                        DrawText(tl, static_cast<int>(tBtn.x + (tBtn.width - MeasureText(tl, 11)) * 0.5f), static_cast<int>(tBtn.y + 5.f), 11, WHITE);
                        if (!gUiInputBlocked && CheckCollisionPointRec(mouse, tBtn) && CheckCollisionPointRec(mouse, sView) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
                            s.team = 1 - s.team;
                        infoX += 86.f;
                    }
                    if (i == 0) {
                        const Rectangle hBtn{infoX, row.y + 4.f, 68.f, 20.f};
                        if (uiRa2Button(hBtn, s.isAi ? "AI" : "PLAYER", !s.isAi, true, 12)) {
                            s.isAi = !s.isAi;
                            slot0Ai = s.isAi;
                        }
                        infoX += 76.f;
                    }
                    std::string bInfo = (s.mode == 0 || s.path.empty())
                        ? "(empty)"
                        : (s.displayName.empty() ? fs::path(s.path).stem().string() : s.displayName) +
                              (useWeight7 && s.displayTier7 >= 0
                                   ? (s.displayMassKg > 0.f
                                          ? std::string(TextFormat("  [%s %.0fkg]", weightTier7Short(s.displayTier7), s.displayMassKg))
                                          : std::string(TextFormat("  [%s]", weightTier7Name(s.displayTier7))))
                                   : std::string(TextFormat("  [%s]", className(s.displayCls))));
                    if (s.mode == 1 && !s.path.empty()) bInfo = "Random: " + bInfo;
                    drawTextOutlined(fitText(bInfo, static_cast<int>(row.x + row.width - infoX - 8.f), 15).c_str(),
                                     static_cast<int>(infoX), static_cast<int>(row.y + 6.f), 15, s.mode == 0 ? GRAY : RAYWHITE);

                    const bool canEmpty = (matchType == MatchType::BattleRoyal || matchType == MatchType::KingOfTheHill) && i >= 2;
                    const int nBtns = canEmpty ? 4 : 3;
                    const float btnW = (row.width - 20.f - (nBtns - 1) * 8.f) / nBtns;
                    float bx2 = row.x + 10.f;
                    const float by2 = row.y + 30.f;
                    if (canEmpty) {
                        if (uiRa2Button({bx2, by2, btnW, 24.f}, "Empty", s.mode == 0, CheckCollisionPointRec(mouse, sView), 13)) {
                            s.mode = 0; s.path.clear(); syncSlotMeta(static_cast<int>(i));
                        }
                        bx2 += btnW + 8.f;
                    }
                    if (uiRa2Button({bx2, by2, btnW, 24.f}, "Random", s.mode == 1, CheckCollisionPointRec(mouse, sView) && !aiBots.empty(), 13)) {
                        s.mode = 1; reroll(static_cast<int>(i), true);
                    }
                    bx2 += btnW + 8.f;
                    if (uiRa2Button({bx2, by2, btnW, 24.f}, "Choose...", s.mode == 2 || (pick == PickMode::Bot && pickSlot == static_cast<int>(i)),
                                    CheckCollisionPointRec(mouse, sView), 13)) {
                        pick = PickMode::Bot; pickSlot = static_cast<int>(i); botScroll = 0.f;
                    }
                    bx2 += btnW + 8.f;
                    if (uiRa2Button({bx2, by2, btnW, 24.f}, "Custom", s.mode == 3 || (pick == PickMode::Custom && pickSlot == static_cast<int>(i)),
                                    CheckCollisionPointRec(mouse, sView) && !customBots.empty(), 13)) {
                        pick = PickMode::Custom; pickSlot = static_cast<int>(i); botScroll = 0.f;
                    }
                }
                EndScissorMode();
                const float maxSc = std::max(0.f, totalH - sView.height);
                if (maxSc > 0.f) {
                    const Rectangle track{sView.x + sView.width - 8.f, sView.y, 6.f, sView.height};
                    const float thumbH = std::max(28.f, track.height * sView.height / totalH);
                    const float thumbY = track.y + (track.height - thumbH) * (robotListScroll / maxSc);
                    DrawRectangleRec(track, Color{24, 26, 32, 255});
                    DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{110, 125, 160, 255});
                }

                if (pickerOpen) {
                    const Rectangle pRect{box.x + box.width * 0.51f, topBarY + 36.f, box.width * 0.49f - padX, box.height - 56.f};
                    if (pick == PickMode::Bot) {
                        const auto fBots = filteredBots(aiBots, weightFilter, useWeight7);
                        int c = uiBotList(pRect, TextFormat("Choose bot for #%d", pickSlot + 1), fBots, botScroll,
                                          slots[pickSlot].path, assets, weightFilter, useWeight7);
                        if (c >= 0) {
                            slots[pickSlot].mode = 2; slots[pickSlot].path = fBots[c].path; syncSlotMeta(pickSlot);
                            pick = PickMode::None;
                        }
                    } else if (pick == PickMode::Custom) {
                        const auto fCustom = filteredBots(customBots, weightFilter, useWeight7);
                        int c = uiBotList(pRect, TextFormat("Custom designs for #%d (%zu)", pickSlot + 1, fCustom.size()), fCustom, botScroll,
                                          slots[pickSlot].path, assets, -1, useWeight7);
                        if (c >= 0) {
                            slots[pickSlot].mode = 3; slots[pickSlot].path = fCustom[c].path; syncSlotMeta(pickSlot);
                            pick = PickMode::None;
                        }
                    }
                }
                refreshRandoms();
            }

            bool anyBot = false;
            for (const Slot& s : slots) if (s.mode != 0 && !s.path.empty()) { anyBot = true; break; }
            if (uiRa2Button({sw - marginX - 110.f, sh - 80.f, 110.f, 28.f}, "Start Game", false, anyBot, 16)) {
                clampRumbleSlots();
                loadAllActiveSlots();
                screen = Scr::Match; applyDefaultCamera(); pick = PickMode::None;
                startDrop();
            }
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Main Menu", true, "Help", false);
            if (bnav == 0) openOptions(false);
            if (bnav == 1) { screen = Scr::Main; pick = PickMode::None; }
        } else {
            lastZoneMsgT = std::max(0.f, lastZoneMsgT - dt);
            const int lim = kTimeLimits[timeLimitIdx];
            const int dispSecs = lim > 0 ? std::max(0, static_cast<int>(std::ceil(lim - matchElapsed)))
                                         : static_cast<int>(matchElapsed);
            const char* tStr = TextFormat("Time: %d:%02d", dispSecs / 60, dispSecs % 60);
            const int tFs = 16;
            const int tw = MeasureText(tStr, tFs);
            const int boxW = tw + 24, boxH = 22;
            const int boxX = static_cast<int>((sw - boxW) * 0.5f), boxY = static_cast<int>(sh) - boxH - 4;
            DrawRectangle(boxX, boxY, boxW, boxH, Color{0, 0, 0, 140});
            Color tCol = (lim > 0 && dispSecs <= 10) ? RED : WHITE;
            DrawText(tStr, boxX + (boxW - tw) / 2, boxY + (boxH - tFs) / 2, tFs, tCol);

            int loadedBotCount = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++loadedBotCount;
            const bool showCornerMeters = (matchType != MatchType::Rumble && loadedBotCount > 0 && loadedBotCount <= 4);
            const float mScale = std::clamp(sh / 520.f, 1.15f, 1.5f);
            const float mcW = 84.f * mScale, mcH = 64.f * mScale;
            const float mcPadX = std::max(8.f, sw * 0.01f), mcPadY = std::max(8.f, sh * 0.02f);
            if (showCornerMeters && texStatusMeter.id) {
                const Vector2 corners[4] = {
                    {mcPadX, mcPadY},
                    {sw - mcPadX - mcW, mcPadY},
                    {mcPadX, sh - mcPadY - mcH},
                    {sw - mcPadX - mcW, sh - mcPadY - mcH},
                };
                int cardIdx = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size() && cardIdx < 4; ++k) {
                    if (!slots[k].loaded) continue;
                    const float cx = std::floor(corners[cardIdx].x), cy = std::floor(corners[cardIdx].y);
                    ++cardIdx;
                    const bool isOut = sim[k].eliminated;
                    const Texture2D& meterTex = (isOut && texStatusMeterGray.id) ? texStatusMeterGray : texStatusMeter;
                    const Color cardTint = isOut ? Color{135, 135, 135, 200} : WHITE;
                    const Color textTint = isOut ? Color{165, 165, 165, 215} : WHITE;
                    const Color barTint = isOut ? Color{110, 110, 110, 185} : WHITE;
                    DrawTexturePro(meterTex,
                                   {0.f, 0.f, static_cast<float>(meterTex.width), static_cast<float>(meterTex.height)},
                                   {cx, cy, mcW, mcH}, {0.f, 0.f}, 0.f, cardTint);
                    const int nameFs = std::max(10, static_cast<int>(std::round(9.f * mScale)));
                    const std::string nm = fitText(slots[k].bot.name, static_cast<int>(mcW - 6.f), nameFs);
                    const int nmW = MeasureText(nm.c_str(), nameFs);
                    DrawText(nm.c_str(), static_cast<int>(cx + (mcW - nmW) * 0.5f),
                             static_cast<int>(cy + std::max(1.f, (12.f * mScale - nameFs) * 0.5f)), nameFs, textTint);

                    const auto pwr = physics ? physics->botPowerStatus(static_cast<int>(k))
                                             : ra2::sim::PhysicsWorld::BotPowerStatus{};
                    const float elecFrac = (pwr.hasBattery && pwr.elecMaxCharge > 0.f)
                                               ? std::clamp(pwr.elecCharge / pwr.elecMaxCharge, 0.f, 1.f)
                                               : 0.f;
                    const float airFrac = (pwr.hasAirTank && pwr.airMaxCharge > 0.f)
                                              ? std::clamp(pwr.airCharge / pwr.airMaxCharge, 0.f, 1.f)
                                              : 0.f;
                    const float armorFrac = sim[k].combat.armorFrac();
                    const Texture2D& elecBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texGreenBar;
                    const Texture2D& airBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texBlueBar;
                    const Texture2D& armorBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texRedBar;
                    if (elecBarTex.id && elecFrac > 0.f) {
                        DrawTexturePro(elecBarTex,
                                       {0.f, 0.f, static_cast<float>(elecBarTex.width), static_cast<float>(elecBarTex.height)},
                                       {cx + 23.f * mScale, cy + 19.f * mScale, 52.f * elecFrac * mScale, 4.f * mScale},
                                       {0.f, 0.f}, 0.f, barTint);
                    }
                    if (airBarTex.id && airFrac > 0.f) {
                        DrawTexturePro(airBarTex,
                                       {0.f, 0.f, static_cast<float>(airBarTex.width), static_cast<float>(airBarTex.height)},
                                       {cx + 23.f * mScale, cy + 29.f * mScale, 52.f * airFrac * mScale, 4.f * mScale},
                                       {0.f, 0.f}, 0.f, barTint);
                    }
                    if (armorBarTex.id && armorFrac > 0.f) {
                        DrawTexturePro(armorBarTex,
                                       {0.f, 0.f, static_cast<float>(armorBarTex.width), static_cast<float>(armorBarTex.height)},
                                       {cx + 49.f * mScale, cy + 39.f * mScale, 26.f * armorFrac * mScale, 4.f * mScale},
                                       {0.f, 0.f}, 0.f, barTint);
                    }
                    const int crits = sim[k].combat.critHits;
                    if (!isOut && crits < ra2::combat::kChassisDestroyCritHits) {
                        Texture2D dotTex{};
                        float dotX = 29.f;
                        bool dotOn = true;
                        if (crits <= 0) {
                            dotTex = texGreenDot;
                            dotX = 29.f;
                        } else if (crits == 1) {
                            dotTex = texYellowDot;
                            dotX = 24.f;
                            dotOn = std::fmod(sim[k].combat.trafficBlinkT, 2.f * ra2::combat::kTrafficBlinkYellowPeriod) <
                                    ra2::combat::kTrafficBlinkYellowPeriod;
                        } else {
                            dotTex = texRedDot;
                            dotX = 19.f;
                            dotOn = std::fmod(sim[k].combat.trafficBlinkT, 2.f * ra2::combat::kTrafficBlinkRedPeriod) <
                                    ra2::combat::kTrafficBlinkRedPeriod;
                        }
                        if (dotOn && dotTex.id) {
                            DrawTexturePro(dotTex,
                                           {0.f, 0.f, static_cast<float>(dotTex.width), static_cast<float>(dotTex.height)},
                                           {cx + dotX * mScale, cy + 39.f * mScale, 4.f * mScale, 4.f * mScale},
                                           {0.f, 0.f}, 0.f, WHITE);
                        }
                    }
                    const int ptsFs = std::max(10, static_cast<int>(std::round(10.f * mScale)));
                    const int cardPts = (matchType == MatchType::KingOfTheHill) ? sim[k].kothPoints : sim[k].combat.matchPoints();
                    DrawText(TextFormat("%d", cardPts),
                             static_cast<int>(cx + 48.f * mScale),
                             static_cast<int>(cy + 51.f * mScale + std::max(0.f, (12.f * mScale - ptsFs) * 0.5f)),
                             ptsFs, textTint);
                    if (isOut) {
                        const Texture2D& tagTex = elimTagFor(sim[k]);
                        if (tagTex.id) {
                            const float sc = std::min((mcW * 0.96f) / tagTex.width, (mcH * 0.60f) / tagTex.height);
                            const float dw = tagTex.width * sc, dh = tagTex.height * sc;
                            DrawTexturePro(tagTex,
                                           {0.f, 0.f, static_cast<float>(tagTex.width), static_cast<float>(tagTex.height)},
                                           {cx + (mcW - dw) * 0.5f, cy + 32.f * mScale - dh * 0.5f, dw, dh},
                                           {0.f, 0.f}, 0.f, WHITE);
                        }
                    }
                }
            }
            int hudY = showCornerMeters ? static_cast<int>(mcPadY + mcH + 8.f) : 10;
            if (matchType == MatchType::KingOfTheHill) {
                const char* stxt = kothContested ? "KING ZONE: CONTESTED (PAUSED)"
                                 : (kothSoleKing >= 0 && kothSoleKing < static_cast<int>(slots.size()))
                                 ? TextFormat("KING: %s (+10/s)", slots[kothSoleKing].bot.name.c_str())
                                 : "KING ZONE: UNCLAIMED";
                drawTextOutlined(stxt, 12, hudY, 17, kothContested ? ORANGE : (kothSoleKing >= 0 ? LIME : LIGHTGRAY));
                hudY += 22;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                    if (!slots[k].loaded) continue;
                    drawTextOutlined(TextFormat("[%zu] %s: %d pts%s", k + 1, slots[k].bot.name.c_str(), sim[k].kothPoints,
                                                sim[k].eliminated ? " (OUT)" : ""),
                                     12, hudY, 15, static_cast<int>(k) == kothSoleKing ? GOLD : RAYWHITE);
                    hudY += 18;
                }
            } else if (matchType == MatchType::TeamMatch) {
                int a0 = 0, a1 = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k)
                    if (slots[k].loaded && !sim[k].eliminated) { if (slots[k].team == 0) ++a0; else ++a1; }
                drawTextOutlined(TextFormat("BLUE: %d alive   |   RED: %d alive", a0, a1), 12, hudY, 17, SKYBLUE);
                hudY += 22;
            } else if (matchType == MatchType::Rumble || slots.size() > 4) {
                int alive = 0, loaded = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k)
                    if (slots[k].loaded) { ++loaded; if (!sim[k].eliminated) ++alive; }
                drawTextOutlined(TextFormat("%s - ALIVE: %d / %d", matchType == MatchType::Tabletop ? "TABLETOP" : "RUMBLE", alive, loaded),
                                 12, hudY, 17, GOLD);
                hudY += 22;
                for (size_t ri = recentElims.size(); ri > 0; --ri) {
                    const bool newest = (ri == recentElims.size());
                    drawTextOutlined(TextFormat("OUT: %s", recentElims[ri - 1].c_str()), 14, hudY, 14,
                                     newest ? RAYWHITE : Color{185, 190, 200, 220});
                    hudY += 17;
                }
                if (matchType == MatchType::Rumble) {
                    std::vector<std::pair<int, size_t>> active;
                    active.reserve(slots.size());
                    int highPts = -1;
                    size_t highSlot = slots.size();
                    for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                        if (!slots[k].loaded) continue;
                        const int pts = sim[k].combat.matchPoints();
                        if (!sim[k].eliminated) active.emplace_back(pts, k);
                        if (highSlot >= slots.size() || pts > highPts ||
                            (pts == highPts && !sim[k].eliminated && sim[highSlot].eliminated)) {
                            highPts = pts;
                            highSlot = k;
                        }
                    }
                    const size_t nTop = std::min<size_t>(5, active.size());
                    if (nTop > 0) {
                        std::partial_sort(active.begin(), active.begin() + static_cast<std::ptrdiff_t>(nTop), active.end(),
                                          [](const auto& a, const auto& b) {
                                              if (a.first != b.first) return a.first > b.first;
                                              return a.second < b.second;
                                          });
                        hudY += 4;
                        drawTextOutlined("TOP 5 ACTIVE:", 12, hudY, 14, SKYBLUE);
                        hudY += 17;
                        for (size_t r = 0; r < nTop; ++r) {
                            const size_t k = active[r].second;
                            const std::string& nm = !slots[k].bot.name.empty() ? slots[k].bot.name : slots[k].displayName;
                            drawTextOutlined(TextFormat("%zu. %s - %d pts", r + 1, nm.c_str(), active[r].first),
                                             14, hudY, 14, r == 0 ? GOLD : RAYWHITE);
                            hudY += 17;
                        }
                    }
                    if (highSlot < slots.size()) {
                        const std::string& hsName = !slots[highSlot].bot.name.empty()
                                                        ? slots[highSlot].bot.name
                                                        : slots[highSlot].displayName;
                        hudY += 2;
                        drawTextOutlined(TextFormat("HIGH SCORE: %s - %d pts%s", hsName.c_str(), highPts,
                                                    sim[highSlot].eliminated ? " (OUT)" : ""),
                                         12, hudY, 14, sim[highSlot].eliminated ? ORANGE : LIME);
                        hudY += 18;
                    }
                }
            }
            if (hudMode >= 1) {
                if (slots.size() <= 4 && !showCornerMeters) {
                    std::string who;
                    for (size_t i = 0; i < slots.size(); ++i)
                        if (slots[i].loaded) who += TextFormat("[%zu] %s   ", i + 1, slots[i].bot.name.c_str());
                    if (!who.empty()) {
                        drawTextOutlined(who.c_str(), 12, hudY, 17, RAYWHITE);
                        hudY += 22;
                    }
                }
                const float speedBtnY = (showCornerMeters && loadedBotCount >= 2) ? (mcPadY + mcH + 8.f) : 10.f;
                if (uiButton({sw - 140.f, speedBtnY, 128.f, 28.f}, TextFormat("Speed: %s", kTimeScaleLabels[timeScaleIdx]), timeScaleIdx != 2, true, 15)) {
                    timeScaleIdx = (timeScaleIdx + 1) % 6;
                }
                if (camMode == CamMode::Static && staticCamIdx >= 0 && staticCamIdx < static_cast<int>(arena.staticCams.size())) {
                    drawTextOutlined(TextFormat("Static: %s (%d/%zu)", arena.staticCams[staticCamIdx].name.c_str(),
                                                staticCamIdx + 1, arena.staticCams.size()), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Watch && watchCamIdx >= 0 && watchCamIdx < static_cast<int>(arena.watchCams.size())) {
                    drawTextOutlined(TextFormat("Watch: %s (%d/%zu)", arena.watchCams[watchCamIdx].name.c_str(),
                                                watchCamIdx + 1, arena.watchCams.size()), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Driver) {
                    const char* drvName = (driverCam.targetSlot >= 0 && driverCam.targetSlot < static_cast<int>(slots.size()) &&
                                           slots[driverCam.targetSlot].loaded)
                                              ? slots[driverCam.targetSlot].bot.name.c_str()
                                              : "None";
                    drawTextOutlined(TextFormat("Driver: %s  (LMB: orbit, Wheel: zoom, F5: reset, 1-9/N: switch bot)", drvName), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Cinematic) {
                    const char* cinName = (cinematicCam.focusPrimary >= 0 &&
                                           cinematicCam.focusPrimary < static_cast<int>(slots.size()) &&
                                           slots[cinematicCam.focusPrimary].loaded)
                                              ? slots[cinematicCam.focusPrimary].bot.name.c_str()
                                              : "Arena";
                    drawTextOutlined(TextFormat("Cinematic: %s  (F6: smash cut)", cinName), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Free) {
                    drawTextOutlined(
                        freeMouselook
                            ? "Free Camera: Mouselook ON (LMB: disable) | Wheel: fly fwd/back (Shift: fast) | F2-F6 exit"
                            : "Free Camera: Mouselook OFF (LMB: enable) | Wheel: fly fwd/back (Shift: fast) | F2-F6 exit",
                        12, hudY, 16, SKYBLUE);
                    hudY += 22;
                }
                if (hudMode == 1) {
                    drawTextOutlined("F2: orbit  F3: static  F4: watch  F5: driver  F6: cinematic  F7: auto  F10: free  0/1-9/N: focus  Esc: pause  H: HUD", 12, hudY, 15, LIGHTGRAY);
                    hudY += 22;
                } else {
                    const char* simInfo = physics
                        ? TextFormat("%d FPS | %s | bodies: %d | zones: %zu", GetFPS(), kTimeScaleLabels[timeScaleIdx], physics->bodyCount(), arena.zones.size())
                        : TextFormat("%d FPS | physics paused", GetFPS());
                    drawTextOutlined(simInfo, 12, hudY, 16, GREEN);
                    hudY += 22;
                    drawTextOutlined("Camera: LMB orbit | Wheel zoom/fly | 0 overview | 1-9/N focus | F2 orbit | F3 static | F4 watch | F5 driver | F6 cin | F7 auto | F10 free", 12, hudY, 15, LIGHTGRAY);
                    hudY += 20;
                    drawTextOutlined("Sim: P start/reset physics  |  - / + slower/faster speed  |  Backspace reset 1x speed  |  Esc return to setup", 12, hudY, 15, LIGHTGRAY);
                    hudY += 20;
                    drawTextOutlined("Debug: M toggle collision & smartzone meshes  |  C toggle chassis (paused)  |  H cycle HUD (off/concise/verbose)", 12, hudY, 15, LIGHTGRAY);
                    hudY += 22;
                }
            }
            if (showMeshes) {
                if (physics) {
                    std::string activeStr;
                    for (size_t idx = 0; idx < arena.zones.size() && idx < arenaZoneIds.size(); ++idx) {
                        if (physics->isZoneOccupied(arenaZoneIds[idx])) {
                            if (!activeStr.empty()) activeStr += ", ";
                            activeStr += arena.zones[idx].name;
                        }
                    }
                    for (size_t s = 0; s < slots.size() && s < sim.size(); ++s) {
                        for (size_t idx = 0; idx < slots[s].zones.size() && idx < sim[s].botZoneIds.size(); ++idx) {
                            if (physics->isZoneOccupied(sim[s].botZoneIds[idx])) {
                                if (!activeStr.empty()) activeStr += ", ";
                                activeStr += slots[s].bot.name + ":" + slots[s].zones[idx].name;
                            }
                        }
                    }
                    if (!activeStr.empty()) {
                        drawTextOutlined(TextFormat("ACTIVE ZONES: %s", activeStr.c_str()), 12, hudY, 16, LIME);
                        hudY += 22;
                    }
                }
                if (lastZoneMsgT > 0.f && !lastZoneMsg.empty()) {
                    drawTextOutlined(lastZoneMsg.c_str(), 12, hudY, 16, GOLD);
                }
            }
            if (showControls && playerControlled && !matchOver) {
                const auto& ctrls = slots[0].bot.controls;
                const float ctrlS = std::clamp(sh * 0.44f, 260.f, 380.f);
                const float headerH = 22.f, footerH = 132.f;
                const float totalH = headerH + ctrlS + 4.f + footerH;
                const float txX = std::floor((sw - ctrlS) * 0.5f);
                const float baseY = std::floor((sh - totalH) * 0.5f);
                const float txY = baseY + headerH;

                DrawRectangleRec({txX, baseY, ctrlS, headerH - 2.f}, Color{0, 0, 0, 150});
                DrawText("Robot Controls:", static_cast<int>(txX) + 6, static_cast<int>(baseY) + 4, 13, Color{205, 205, 205, 255});
                const std::string bName = fitText(slots[0].bot.name, static_cast<int>(ctrlS * 0.50f), 13);
                const int bW = MeasureText(bName.c_str(), 13);
                DrawText(bName.c_str(), static_cast<int>(txX + ctrlS) - bW - 6, static_cast<int>(baseY) + 4, 13, WHITE);

                if (texCtrlBg.id) {
                    DrawTexturePro(texCtrlBg, {0, 0, static_cast<float>(texCtrlBg.width), static_cast<float>(texCtrlBg.height)},
                                 {txX, txY, ctrlS, ctrlS}, {0, 0}, 0.f, WHITE);
                } else {
                    DrawRectangleRec({txX, txY, ctrlS, ctrlS}, Color{135, 135, 135, 240});
                    DrawRectangleLinesEx({txX, txY, ctrlS, ctrlS}, 3.f, BLACK);
                }

                const float gridX = txX + ctrlS * 0.064f;
                const float gridY = txY + ctrlS * 0.243f;
                const float gridW = ctrlS * 0.880f;
                const float gridH = ctrlS * 0.700f;
                const int nCtrls = static_cast<int>(ctrls.size());
                const int cols = (nCtrls > 9) ? 4 : 3;
                const int rows = (nCtrls > cols * 3) ? ((nCtrls + cols - 1) / cols) : 3;
                const float cellW = gridW / static_cast<float>(cols);
                const float cellH = gridH / static_cast<float>(rows);

                for (int r = 0; r < rows; ++r) {
                    for (int c = 0; c < cols; ++c) {
                        const float cx = gridX + c * cellW;
                        const float cy = gridY + r * cellH;
                        DrawRectangleLinesEx({cx, cy, cellW, cellH}, 1.f, Color{102, 102, 102, 220});
                        const int idx = r * cols + c;
                        if (idx >= nCtrls) continue;
                        const BotControl& bc = ctrls[idx];
                        const Texture2D& icon = (bc.kind[2] == 2) ? texCtrlSwitch
                                              : (bc.kind[2] == 4) ? texCtrlButton : texCtrlAnalog;
                        if (icon.id) {
                            const float maxIw = cellW * 0.66f, maxIh = cellH * 0.52f;
                            const float sc = std::min(maxIw / static_cast<float>(icon.width), maxIh / static_cast<float>(icon.height));
                            const float iw = icon.width * sc, ih = icon.height * sc;
                            DrawTexturePro(icon, {0, 0, static_cast<float>(icon.width), static_cast<float>(icon.height)},
                                         {cx + (cellW - iw) * 0.5f, cy + 2.f + (maxIh - ih) * 0.5f, iw, ih}, {0, 0}, 0.f, WHITE);
                        }
                        const std::string cname = fitText(bc.name, static_cast<int>(cellW - 4.f), 11);
                        const int nw = MeasureText(cname.c_str(), 11);
                        DrawText(cname.c_str(), static_cast<int>(cx + (cellW - nw) * 0.5f),
                                 static_cast<int>(cy + cellH * 0.57f), 11, Color{15, 15, 15, 255});

                        std::string kStr;
                        if (bc.keys.size() >= 2)
                            kStr = std::string(diKeyName(bc.keys[0])) + " - " + diKeyName(bc.keys[1]);
                        else if (!bc.keys.empty())
                            kStr = diKeyName(bc.keys[0]);
                        const float barY = cy + cellH - 17.f;
                        DrawRectangleRec({cx + 2.f, barY, cellW - 4.f, 15.f}, Color{24, 24, 24, 245});
                        const std::string kfit = fitText(kStr, static_cast<int>(cellW - 6.f), 11);
                        const int kw = MeasureText(kfit.c_str(), 11);
                        DrawText(kfit.c_str(), static_cast<int>(cx + (cellW - kw) * 0.5f),
                                 static_cast<int>(barY) + 2, 11, Color{255, 128, 76, 255});
                    }
                }

                const float fy = txY + ctrlS + 4.f;
                const float fw = std::max(ctrlS * 0.92f, 250.f);
                const float fx = txX + (ctrlS - fw) * 0.5f;
                DrawRectangleRec({fx, fy, fw, footerH}, Color{0, 0, 0, 175});
                static const char* const kFooterLines[8] = {
                    "F1 = Toggle bot controls reminder",
                    "F2 = Orbit Camera (player / all)",
                    "F3 = Cycle static cameras",
                    "F4 = Cycle watch cameras",
                    "F5 = Driver Camera (chase behind bot)",
                    "F6 = Cinematic Camera (hit smash-cuts)",
                    "F7 = Toggle Orbit Auto-Rotate",
                    "F10 = Free Camera (LMB toggle look, wheel fly)",
                };
                for (int li = 0; li < 8; ++li)
                    DrawText(kFooterLines[li], static_cast<int>(fx) + 12, static_cast<int>(fy) + 7 + li * 15, 13, WHITE);
            }
            if (matchOver) {
                const float mw = 520.f, mh = 180.f;
                Rectangle box{sw * 0.5f - mw * 0.5f, sh * 0.5f - mh * 0.5f, mw, mh};
                DrawRectangleRec(box, Color{14, 18, 24, 235});
                DrawRectangleLinesEx(box, 2.f, GOLD);
                const char* hdr = "MATCH OVER";
                const int hw = MeasureText(hdr, 28);
                drawTextOutlined(hdr, static_cast<int>(box.x + (mw - hw) * 0.5f), static_cast<int>(box.y) + 18, 28, GOLD);
                const char* winTxt =
                    (matchType == MatchType::TeamMatch && winnerTeam >= 0)
                        ? TextFormat("TEAM %d (%s) WINS!", winnerTeam + 1, winnerTeam == 0 ? "BLUE" : "RED")
                    : (matchType == MatchType::KingOfTheHill && winnerSlot >= 0)
                        ? TextFormat("KING: %s (Slot %d) - %d pts", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1, sim[winnerSlot].kothPoints)
                    : (winnerSlot >= 0 && timeUp)
                        ? TextFormat("WINNER: %s (Slot %d) - %d pts", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1, sim[winnerSlot].combat.matchPoints())
                    : (winnerSlot >= 0)
                        ? TextFormat("WINNER: %s (Slot %d)", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1)
                        : (timeUp ? "TIME UP - DRAW" : "DRAW - NO SURVIVORS");
                const int ww = MeasureText(winTxt, 20);
                drawTextOutlined(winTxt, static_cast<int>(box.x + (mw - ww) * 0.5f), static_cast<int>(box.y) + 60, 20, RAYWHITE);
                if (uiRa2Button({box.x + 24.f, box.y + 114.f, 146.f, 38.f}, "REMATCH", false, true, 16)) {
                    startDrop();
                }
                if (uiRa2Button({box.x + 186.f, box.y + 114.f, 152.f, 38.f}, "SETUP", false, true, 16)) {
                    announcerQueue.clear(); audio.stopAnnouncer(); matchPhase = MatchPhase::Fighting;
                    screen = Scr::Setup; pick = PickMode::None; applyFocus(-1); autoOrbit = false; pitch = 28.f;
                    matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                }
                if (uiRa2Button({box.x + 354.f, box.y + 114.f, 142.f, 38.f}, "MAIN MENU", false, true, 16)) {
                    announcerQueue.clear(); audio.stopAnnouncer(); matchPhase = MatchPhase::Fighting;
                    screen = Scr::Main; pick = PickMode::None; applyFocus(-1); autoOrbit = false; pitch = 28.f;
                    matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                }
            }
            if (camMode == CamMode::Free && !matchPaused && !matchOver && matchPhase != MatchPhase::Intro) {
                const char* freeTxt = freeMouselook
                    ? "FREE CAMERA  |  LMB: disable mouselook  |  Wheel: fly fwd/back (Shift: fast)  |  F2-F6: exit  |  Esc: pause"
                    : "FREE CAMERA (Mouselook OFF)  |  LMB: enable mouselook  |  Wheel: fly fwd/back (Shift: fast)  |  F2-F6: exit  |  Esc: pause";
                const int fw = MeasureText(freeTxt, 14);
                DrawRectangle(static_cast<int>((sw - (fw + 20)) * 0.5f), static_cast<int>(sh) - 52, fw + 20, 22, Color{0, 0, 0, 145});
                drawTextOutlined(freeTxt, static_cast<int>((sw - fw) * 0.5f), static_cast<int>(sh) - 48, 14, SKYBLUE);
            }
            if (camToastT > 0.f && !camToastText.empty() && matchPhase != MatchPhase::Intro) {
                const float alpha = std::clamp(camToastT / 0.45f, 0.f, 1.f);
                const unsigned char aByte = static_cast<unsigned char>(alpha * 240.f);
                const int twToast = MeasureText(camToastText.c_str(), 16);
                const int tx = static_cast<int>((sw - (twToast + 24)) * 0.5f);
                DrawRectangle(tx, 10, twToast + 24, 26, Color{10, 14, 20, static_cast<unsigned char>(alpha * 175.f)});
                DrawRectangleLines(tx, 10, twToast + 24, 26, Color{110, 180, 255, aByte});
                DrawText(camToastText.c_str(), tx + 12, 15, 16, Color{235, 245, 255, aByte});
            }
            if (matchPhase == MatchPhase::Intro && !showPauseMenu && !showOptions) {
                std::string aTitle = fs::path(arenaPath).stem().string();
                for (const ArenaEntry& ae : arenaEntries) {
                    if (samePath(ae.path, arenaPath)) { aTitle = ae.name; break; }
                }
                const int twTitle = MeasureText(aTitle.c_str(), 24);
                DrawRectangle(static_cast<int>((sw - (twTitle + 48)) * 0.5f), 22, twTitle + 48, 38, Color{0, 0, 0, 155});
                DrawRectangleLines(static_cast<int>((sw - (twTitle + 48)) * 0.5f), 22, twTitle + 48, 38, BLACK);
                drawTextOutlined(aTitle.c_str(), static_cast<int>((sw - twTitle) * 0.5f), 29, 24, GOLD);
                const char* skipTxt = "Press SPACE or CLICK to skip intro";
                const int swTxt = MeasureText(skipTxt, 15);
                drawTextOutlined(skipTxt, static_cast<int>((sw - swTxt) * 0.5f), static_cast<int>(sh) - 56, 15, LIGHTGRAY);
            } else if (matchPhase == MatchPhase::Countdown && !showControls && !showPauseMenu && !showOptions) {
                const float cw = 290.f, ch = 132.f;
                const float cx = std::floor((sw - cw) * 0.5f), cy = std::floor(sh * 0.32f);
                DrawRectangleRec({cx, cy, cw, ch}, Color{0, 0, 0, 155});
                DrawRectangleLinesEx({cx, cy, cw, ch}, 1.f, BLACK);
                const char* topTxt = "COMPETITORS READY!";
                const int topW = MeasureText(topTxt, 20);
                drawTextOutlined(topTxt, static_cast<int>(cx + (cw - topW) * 0.5f), static_cast<int>(cy + 10.f), 20, WHITE);
                const char* subTxt = "MATCH BEGINS IN...";
                const int subW = MeasureText(subTxt, 16);
                drawTextOutlined(subTxt, static_cast<int>(cx + (cw - subW) * 0.5f), static_cast<int>(cy + 36.f), 16, WHITE);
                const float bw = 76.f, bh = 48.f;
                const float bx = cx + (cw - bw) * 0.5f, by = cy + 68.f;
                DrawRectangleRec({bx, by, bw, bh}, BLACK);
                DrawRectangleLinesEx({bx, by, bw, bh}, 2.f, Color{175, 175, 175, 255});
                const int sec = std::clamp(static_cast<int>(std::ceil(countdownRem)), 1, 3);
                const char* dTxt = TextFormat("%d", sec);
                const int dw = MeasureText(dTxt, 32);
                DrawText(dTxt, static_cast<int>(bx + (bw - dw) * 0.5f), static_cast<int>(by + (bh - 32.f) * 0.5f), 32, Color{20, 255, 85, 255});
            }
            if (physics)
                for (size_t k = 0; k < sim.size(); ++k) {
                    const auto& st = sim[k];
                    if (st.dropBody == ra2::sim::kInvalidBody) continue;
                    const bool warn = !st.eliminated && st.immobileT > kImmobileGrace;
                    const bool showElim = st.eliminated && st.elimAge < 5.f;
                    if (!warn && !showElim) continue;
                    const Texture2D& tex = st.eliminated ? elimTagFor(st) : texWarn;
                    if (!tex.id) continue;
                    const auto bp = physics->position(st.dropBody);
                    const Vector2 sp = GetWorldToScreen({bp.x, std::max(bp.y, arena.deathY) + 0.9f, bp.z}, cam);
                    const float x = std::floor(sp.x - tex.width / 2.f), y = std::floor(sp.y - tex.height);
                    DrawTexture(tex, static_cast<int>(x), static_cast<int>(y), WHITE);
                    if (warn) {
                        const int secs = std::max(0, static_cast<int>(std::ceil(kImmobileGrace + kImmobileCountdown - st.immobileT)));
                        const char* txt = TextFormat("%d", secs);
                        const int tw = MeasureText(txt, 12);
                        DrawText(txt, static_cast<int>(x) + 54 + (18 - tw) / 2, static_cast<int>(y) + 15, 12, WHITE);
                    }
                }
        }
        gUiInputBlocked = false;
        if (screen == Scr::Match && showPauseMenu && !showOptions) {
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 95});
            const float pw = 240.f, ph = 264.f;
            const float px = std::floor((sw - pw) * 0.5f), py = std::floor((sh - ph) * 0.5f);
            drawTiledDialogBg(texDialogPat, {px, py, pw, ph});
            drawTextOutlined("Press F1 during match to see", static_cast<int>(px) + 18, static_cast<int>(py) + 14, 15, WHITE);
            drawTextOutlined("robot controls reminder.", static_cast<int>(px) + 18, static_cast<int>(py) + 32, 15, WHITE);
            const float bx = px + 30.f, bw = 180.f, bh = 32.f;
            if (uiRa2Button({bx, py + 62.f, bw, bh}, "Resume Game", false, true, 16)) {
                showPauseMenu = false;
            }
            if (uiRa2Button({bx, py + 104.f, bw, bh}, "End Match", false, true, 16)) {
                showPauseMenu = false;
                shutdownArenaScript();
                motorAudio.destroyAll(audio);
                crowdAudio.destroyAll(audio);
                announcerQueue.clear();
                audio.stopAnnouncer();
                matchPhase = MatchPhase::Fighting;
                physics.reset();
                screen = Scr::Setup;
                applyFocus(-1);
                autoOrbit = false;
                pitch = 28.f;
            }
            if (uiRa2Button({bx, py + 146.f, bw, bh}, "Options", false, true, 16)) {
                openOptions(true);
            }
            const int divY = static_cast<int>(py + 193.f);
            DrawLine(static_cast<int>(px) + 12, divY, static_cast<int>(px + pw) - 12, divY, Color{18, 20, 24, 230});
            DrawLine(static_cast<int>(px) + 12, divY + 1, static_cast<int>(px + pw) - 12, divY + 1, Color{110, 114, 122, 110});
            if (uiRa2Button({bx, py + 208.f, bw, bh}, "Quit", false, true, 16)) {
                quit = true;
            }
        }
        if (showOptions) {
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 115});
            const float dw = 520.f, dh = 360.f;
            const float dx = std::floor((sw - dw) * 0.5f), dy = std::floor((sh - dh) * 0.5f);
            drawTiledDialogBg(texDialogPat, {dx, dy, dw, dh});
            if (texWashers.id) DrawTexture(texWashers, static_cast<int>(dx + 12.f), static_cast<int>(dy + 8.f), WHITE);
            if (texBolt.id) {
                DrawTexturePro(texBolt, {0, 0, static_cast<float>(texBolt.width), static_cast<float>(texBolt.height)},
                               {dx + 22.f, dy + 32.f, 24.f, 24.f}, {0, 0}, 0.f, WHITE);
            }
            if (texGear.id) DrawTexture(texGear, static_cast<int>(dx + 28.f), static_cast<int>(dy + 72.f), WHITE);

            DrawRectangleRec({dx + 78.f, dy + 18.f, dw - 94.f, 34.f}, Color{18, 20, 22, 230});
            drawTextOutlined("OPTIONS", static_cast<int>(dx + 88.f), static_cast<int>(dy + 25.f), 20, WHITE);

            auto drawOptTab = [&](Rectangle r, const char* lbl, bool sel, Texture2D tOn, Texture2D tOff) -> bool {
                const bool hov = CheckCollisionPointRec(mouse, r);
                Texture2D tx = sel ? tOn : tOff;
                if (tx.id) {
                    DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                                   r, {0, 0}, 0.f, hov ? Color{255, 255, 255, 255} : Color{238, 238, 242, 255});
                    DrawRectangleLinesEx(r, 1.f, sel ? Color{195, 185, 255, 255} : Color{26, 28, 32, 255});
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        playUiClick();
                        return true;
                    }
                    return false;
                }
                return uiRa2Button(r, lbl, sel, true, 16);
            };
            if (drawOptTab({dx + 214.f, dy + 14.f, 100.f, 40.f}, "Video", optionsTab == 0, texOptVidOn, texOptVidOff)) {
                optionsTab = 0; optScreenDrop = optCamDrop = false;
                stopMusicPreview();
                if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
            }
            if (drawOptTab({dx + 324.f, dy + 14.f, 100.f, 40.f}, "Audio", optionsTab == 1, texOptAudOn, texOptAudOff)) {
                optionsTab = 1; optScreenDrop = optCamDrop = false;
            }

            const float cx = dx + 92.f, rx = dx + 276.f;
            const Rectangle screenDropRec{rx, dy + 90.f, 198.f, 26.f};
            const Rectangle camDropRec{rx, dy + 232.f, 198.f, 26.f};
            if (optionsTab == 0) {
                drawTextOutlined("Screen Type", static_cast<int>(cx), static_cast<int>(dy + 94.f), 16, WHITE);
                if (uiDropdownButton(screenDropRec, draftCfg.borderless ? "Borderless" : "Windowed", texDownArrow, optScreenDrop)) {
                    optScreenDrop = !optScreenDrop;
                    optCamDrop = false;
                }

                const bool prevBlock = gUiInputBlocked;
                gUiInputBlocked = (optScreenDrop || optCamDrop);
                drawTextOutlined("Effects", static_cast<int>(cx), static_cast<int>(dy + 144.f), 16, WHITE);
                if (uiRadio({rx, dy + 140.f, 70.f, 26.f}, "Off", !draftCfg.graphicEffects, texRadioOn, texRadioOff, 16))
                    draftCfg.graphicEffects = false;
                if (uiRadio({rx + 96.f, dy + 140.f, 70.f, 26.f}, "On", draftCfg.graphicEffects, texRadioOn, texRadioOff, 16))
                    draftCfg.graphicEffects = true;

                drawTextOutlined("Status Messages", static_cast<int>(cx), static_cast<int>(dy + 188.f), 16, WHITE);
                if (uiRadio({rx, dy + 184.f, 70.f, 26.f}, "Off", !draftCfg.statusMessages, texRadioOn, texRadioOff, 16))
                    draftCfg.statusMessages = false;
                if (uiRadio({rx + 96.f, dy + 184.f, 70.f, 26.f}, "On", draftCfg.statusMessages, texRadioOn, texRadioOff, 16))
                    draftCfg.statusMessages = true;
                gUiInputBlocked = prevBlock;

                drawTextOutlined("Default Camera Type", static_cast<int>(cx), static_cast<int>(dy + 236.f), 16, WHITE);
                if (uiDropdownButton(camDropRec, draftCfg.defaultCamera.c_str(), texDownArrow, optCamDrop)) {
                    optCamDrop = !optCamDrop;
                    optScreenDrop = false;
                }
            } else {
                drawTextOutlined("Volume:", static_cast<int>(rx - 14.f), static_cast<int>(dy + 66.f), 15, WHITE);

                bool sfxOn = !draftCfg.soundMuted;
                uiCheckbox({cx, dy + 90.f, 155.f, 24.f}, "Sound Effects", sfxOn, texChkOn, texChkOff, 16, false);
                if (sfxOn != !draftCfg.soundMuted) {
                    draftCfg.soundMuted = !sfxOn;
                    applyAudioConfig(draftCfg);
                    if (!draftCfg.soundMuted) playUiClick();
                }
                float sfxU = ra2::RA2Config::dbToSlider01(draftCfg.soundVolumeDb);
                bool sfxRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 88.f, 224.f, 28.f}, sfxU, dragSfxVol, sfxRel, texSlider)) {
                    draftCfg.soundVolumeDb = ra2::RA2Config::slider01ToDb(sfxU);
                    applyAudioConfig(draftCfg);
                }
                if (sfxRel) {
                    playUiClick();
                }

                bool musOn = !draftCfg.musicMuted;
                uiCheckbox({cx, dy + 130.f, 155.f, 24.f}, "Music", musOn, texChkOn, texChkOff, 16);
                if (musOn != !draftCfg.musicMuted) {
                    draftCfg.musicMuted = !musOn;
                    applyAudioConfig(draftCfg);
                    if (draftCfg.musicMuted) stopMusicPreview();
                }
                float musU = ra2::RA2Config::dbToSlider01(draftCfg.musicVolumeDb);
                bool musRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 128.f, 224.f, 28.f}, musU, dragMusVol, musRel, texSlider)) {
                    draftCfg.musicVolumeDb = ra2::RA2Config::slider01ToDb(musU);
                    applyAudioConfig(draftCfg);
                }
                if ((dragMusVol || musRel) && !draftCfg.musicMuted && audio.isEnabled()) {
                    if (audio.playMusic("sounds\\droneloop.wav", kMusicPreviewBaseVol, true)) {
                        musicPreviewActive = true;
                        musicPreviewT = kMusicPreviewHoldSecs + kMusicPreviewFadeSecs;
                    }
                }

                bool crdOn = !draftCfg.crowdMuted;
                uiCheckbox({cx, dy + 170.f, 155.f, 24.f}, "Crowd Noise", crdOn, texChkOn, texChkOff, 16);
                if (crdOn != !draftCfg.crowdMuted) {
                    draftCfg.crowdMuted = !crdOn;
                    applyAudioConfig(draftCfg);
                }
                float crdU = ra2::RA2Config::dbToSlider01(draftCfg.crowdVolumeDb);
                bool crdRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 168.f, 224.f, 28.f}, crdU, dragCrowdVol, crdRel, texSlider)) {
                    draftCfg.crowdVolumeDb = ra2::RA2Config::slider01ToDb(crdU);
                    applyAudioConfig(draftCfg);
                }
                if (crdRel && audio.isEnabled()) {
                    audio.play2D("sounds\\crowd\\med_burstcheer.wav", 0.45f, 1.0f, ra2::audio::AudioBus::Crowd);
                }

                bool annOn = !draftCfg.announcerMuted;
                uiCheckbox({cx, dy + 210.f, 155.f, 24.f}, "Announcer", annOn, texChkOn, texChkOff, 16);
                if (annOn != !draftCfg.announcerMuted) {
                    draftCfg.announcerMuted = !annOn;
                    applyAudioConfig(draftCfg);
                    if (draftCfg.announcerMuted) audio.stopAnnouncer();
                }
                float annU = ra2::RA2Config::dbToSlider01(draftCfg.announcerVolumeDb);
                bool annRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 208.f, 224.f, 28.f}, annU, dragAnnVol, annRel, texSlider)) {
                    draftCfg.announcerVolumeDb = ra2::RA2Config::slider01ToDb(annU);
                    applyAudioConfig(draftCfg);
                }
                if (annRel && !draftCfg.announcerMuted && audio.isEnabled()) {
                    audio.playAnnouncer(pickAudioVariant(ra2::audio::readyLines()), 0.90f);
                }

                drawTextOutlined("Arena Introductions", static_cast<int>(cx), static_cast<int>(dy + 260.f), 16, WHITE);
                if (uiRadio({rx, dy + 256.f, 70.f, 26.f}, "Off", !draftCfg.arenaIntros, texRadioOn, texRadioOff, 16))
                    draftCfg.arenaIntros = false;
                if (uiRadio({rx + 96.f, dy + 256.f, 70.f, 26.f}, "On", draftCfg.arenaIntros, texRadioOn, texRadioOff, 16))
                    draftCfg.arenaIntros = true;
            }

            const bool prevBtnBlock = gUiInputBlocked;
            gUiInputBlocked = (optionsTab == 0 && (optScreenDrop || optCamDrop));
            if (uiRa2Button({dx + dw - 214.f, dy + dh - 44.f, 96.f, 28.f}, "OK", false, true, 16)) {
                commitOptions();
            }
            if (uiRa2Button({dx + dw - 108.f, dy + dh - 44.f, 96.f, 28.f}, "Cancel", false, true, 16)) {
                cancelOptions();
            }
            gUiInputBlocked = prevBtnBlock;

            if (optionsTab == 0 && optScreenDrop) {
                const Rectangle listRec{screenDropRec.x, screenDropRec.y + screenDropRec.height, screenDropRec.width, 52.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                static constexpr const char* kScrOpts[2] = {"Windowed", "Borderless"};
                for (int oi = 0; oi < 2; ++oi) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + oi * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (draftCfg.borderless == (oi == 1));
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kScrOpts[oi], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.borderless = (oi == 1);
                        optScreenDrop = false;
                        playUiClick();
                    }
                }
            } else if (optionsTab == 0 && optCamDrop) {
                const Rectangle listRec{camDropRec.x, camDropRec.y + camDropRec.height, camDropRec.width, 127.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                static constexpr const char* kCamOpts[5] = {"orbit", "static", "watch", "driver", "cinematic"};
                for (int ci = 0; ci < 5; ++ci) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + ci * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (draftCfg.defaultCamera == kCamOpts[ci]);
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kCamOpts[ci], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.defaultCamera = kCamOpts[ci];
                        optCamDrop = false;
                        playUiClick();
                    }
                }
            }
        }
        EndDrawing();

        if (benchSecs > 0.f && screen == Scr::Match) {
            if (benchFrames > 0) {
                const double ms = static_cast<double>(dt) * 1000.0;
                benchElapsed += dt;
                if (ms < benchMinMs) benchMinMs = ms;
                if (ms > benchMaxMs) benchMaxMs = ms;
                benchDrawCallsSum += static_cast<std::uint64_t>(frameDrawCalls);
                benchCulledBotsSum += static_cast<std::uint64_t>(frameCulledBots);
            }
            ++benchFrames;
            if (benchElapsed >= static_cast<double>(benchSecs) && benchFrames > 1) {
                const int counted = benchFrames - 1;
                const double avgFps = static_cast<double>(counted) / benchElapsed;
                const double avgMs = (benchElapsed * 1000.0) / static_cast<double>(counted);
                std::fprintf(stderr,
                             "[BENCH] arena=%s bots=%zu frames=%d wall=%.2fs avgFps=%.2f avgMs=%.2f minMs=%.2f maxMs=%.2f avgDrawCalls=%llu avgCulled=%llu\n",
                             arenaPath.c_str(), slots.size(), counted, benchElapsed, avgFps, avgMs, benchMinMs, benchMaxMs,
                             static_cast<unsigned long long>(benchDrawCallsSum / counted),
                             static_cast<unsigned long long>(benchCulledBotsSum / counted));
                break;
            }
        }
        if (!shot.empty() && ++frame == 4) {
            if (std::getenv("RA2_DBG") && !slots.empty()) for (GpuPart& g : slots[0].gpu) {
                Vector3 p{g.model.transform.m12, g.model.transform.m13, -g.model.transform.m14};
                Vector2 s = GetWorldToScreen(p, cam);
                std::fprintf(stderr, "SCR (%.2f %.2f %.2f) -> %.0f %.0f vc=%d\n", p.x, p.y, p.z, s.x, s.y, g.model.meshes[0].vertexCount);
            }
            Image img = LoadImageFromScreen();
            ExportImage(img, shot.c_str());
            UnloadImage(img);
            break;
        }
    }
    syncFreeCursor(false);
    gUiAudio = nullptr;
    audio.shutdown();
    CloseWindow();
    return 0;
    } catch (const std::exception& e) {
        reportCaughtException(typeid(e).name(), e.what());
        return 1;
    } catch (...) {
        reportCaughtException("unknown", "non-std::exception");
        return 1;
    }
}
