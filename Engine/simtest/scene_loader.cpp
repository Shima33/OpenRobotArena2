// Scene, GPU part, arena, and bot loaders extracted from simtest/main.cpp.
#include "scene_types.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rlgl.h"
#include "formats/cfz.hpp"
#include "game/weight_class.hpp"
#include "sim/arena_hulls.hpp"
#include "crash_dump.hpp"

namespace fs = std::filesystem;
using namespace ra2;

const char* const kVs = R"(#version 330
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

const char* const kOpaqueVs = R"(#version 330
in vec3 vertexPosition; in vec2 vertexTexCoord; in vec2 vertexTexCoord2; in vec3 vertexNormal; in vec4 vertexColor;
uniform mat4 matViewProj; uniform mat4 matModel; uniform mat4 matView;
out vec2 uv; out vec2 uv2; out vec3 n; out vec3 vPos; out vec3 vNorm; out vec4 vCol;
void main(){
  uv = vertexTexCoord;
  uv2 = vertexTexCoord2;
  vCol = vertexColor;
  n = normalize(mat3(matModel) * vertexNormal);
  vec4 wp = matModel * vec4(vertexPosition, 1.0);
  vec4 vp = matView * wp;
  vPos = vp.xyz;
  vNorm = normalize(mat3(matView) * n);
  gl_Position = matViewProj * wp;
})";

const char* const kFs = R"(#version 330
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


// A convex collision hull of a bot, tagged with what it belongs to so it can be assigned to a physics body.


bool isLockedGmfHinge(const GmfHinge& hg) {
    return hg.isLimited && std::fabs(hg.maxLimit - hg.minLimit) < 0.02f;
}

bool isWheelInternalHinge(const GmfHinge& hg, const std::string& contactMesh) {
    if (isLockedGmfHinge(hg)) return true;
    if (!contactMesh.empty() && (ieqName(hg.b1, contactMesh) || ieqName(hg.b2, contactMesh))) return true;
    return false;
}

// A spin motor's hinge, in the bot's body-local draw space (relative to the spawn origin).



// DirectInput scancode (as stored in .bot control bindings) -> raylib key.
static const std::pair<int, int> kDiKeyTable[] = {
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
    {207, KEY_END}, {208, KEY_DOWN}, {209, KEY_PAGE_DOWN}, {210, KEY_INSERT}, {211, KEY_DELETE}
};

int diToRaylib(int sc) {
    for (const auto& kv : kDiKeyTable) {
        if (kv.first == sc) return kv.second;
    }
    return KEY_NULL;
}

int capturePressedDiKey() {
    for (const auto& kv : kDiKeyTable) {
        if (kv.first == 211 || kv.first == 14) continue;  // Backspace/Delete clear key binding during capture
        if (IsKeyPressed(kv.second)) return kv.first;
    }
    return -1;
}

const char* diKeyName(int sc) {
    switch (sc) {
        case 0: return "";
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
        case 54: return "RSHFT"; case 55: return "NUM*"; case 56: return "LALT"; case 57: return "Space";
        case 71: return "NUM7"; case 72: return "NUM8"; case 73: return "NUM9"; case 74: return "NUM-";
        case 75: return "NUM4"; case 76: return "NUM5"; case 77: return "NUM6"; case 78: return "NUM+";
        case 79: return "NUM1"; case 80: return "NUM2"; case 81: return "NUM3"; case 82: return "NUM0";
        case 83: return "NUM."; case 156: return "NUMENT"; case 157: return "RCTRL"; case 181: return "NUM/";
        case 184: return "RALT"; case 199: return "HOME"; case 200: return "UpArrow"; case 201: return "PGUP";
        case 203: return "LeftArrow"; case 205: return "RightArrow"; case 207: return "END"; case 208: return "DownArrow";
        case 209: return "PGDN"; case 210: return "INS"; case 211: return "DEL";
        default: return "?";
    }
}

// True if `o` is the object of body `bodyName`, or hangs under it in the object hierarchy.
bool ieqName(const std::string& a, const std::string& b) {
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

int debugKind(const GmfModel& model, const GmfObject& o, const std::string& lname, bool arena,
                     const std::string& contactMesh) {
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
    if (!arena && model.isHiddenBodyCollisionMesh(o)) return 3;
    return 0;
}

Matrix toRaylib(const Mat4& m) {
    Matrix r;
    // raylib's Matrix fields are named column-major (m<row + 4*col>), and the game's matrices are row-vector, so transpose.
    r.m0 = m.m[0][0]; r.m4 = m.m[1][0]; r.m8 = m.m[2][0]; r.m12 = m.m[3][0];
    r.m1 = m.m[0][1]; r.m5 = m.m[1][1]; r.m9 = m.m[2][1]; r.m13 = m.m[3][1];
    r.m2 = m.m[0][2]; r.m6 = m.m[1][2]; r.m10 = m.m[2][2]; r.m14 = m.m[3][2];
    r.m3 = m.m[0][3]; r.m7 = m.m[1][3]; r.m11 = m.m[2][3]; r.m15 = m.m[3][3];
    return r;
}

Mesh newMesh(int triangles) {
    Mesh m{};
    m.triangleCount = triangles;
    m.vertexCount = triangles * 3;
    m.vertices = static_cast<float*>(MemAlloc(m.vertexCount * 3 * sizeof(float)));
    m.normals = static_cast<float*>(MemAlloc(m.vertexCount * 3 * sizeof(float)));
    m.texcoords = static_cast<float*>(MemAlloc(m.vertexCount * 2 * sizeof(float)));
    return m;
}

static std::unordered_map<std::string, std::string> gTexPathCache;

std::string findTexture(const std::string& bitmap, const std::string& modelDir, const std::string& assets) {
    std::string base = bitmap;
    size_t s = base.find_last_of("/\\");
    if (s != std::string::npos) base = base.substr(s + 1);
    std::string key;
    key.reserve(modelDir.size() + assets.size() + base.size() + 2);
    key.append(modelDir).push_back('\n');
    key.append(assets).push_back('\n');
    key.append(base);
    if (auto it = gTexPathCache.find(key); it != gTexPathCache.end()) return it->second;
    std::string found;
    std::error_code ec;
    for (const fs::path& p : {fs::path(modelDir) / "maps" / base, fs::path(modelDir) / base,
                              fs::path(assets) / "Texture Library" / base}) {
        if (fs::exists(p, ec) && !ec) {
            found = p.string();
            break;
        }
        ec.clear();
    }
    if (gTexPathCache.size() >= 8192) gTexPathCache.clear();
    gTexPathCache.emplace(std::move(key), found);
    return found;
}


std::map<std::string, CachedTex> gTextures;

// Decodes an uncompressed 24/32-bit TGA (the .bot chassis skin or alpha-mapped textures) without relying on raylib's TGA support.
Texture2D textureFromTga(const std::vector<uint8_t>& d, bool forceOpaque, bool* outHasAlpha, bool* outAnyAlpha) {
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
CachedTex loadTex(const std::string& path) {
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


AiData gAi;
std::map<int, Texture2D> gLogos;

Texture2D logoFor(int team, const std::string& assets) {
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

std::unordered_map<std::string, Texture2D> gBotThumbs;

Texture2D botThumbFor(const std::string& path) {
    if (path.empty()) return {};
    const std::string key = normalizeBotCacheKey(path);
    auto it = gBotThumbs.find(key);
    if (it != gBotThumbs.end()) return it->second;
    Texture2D tex{};
    std::string dummyName;
    int dummyCls = -1;
    std::vector<uint8_t> tga;
    if (ra2::loadBotHeaderAndThumb(path, dummyName, dummyCls, tga) && tga.size() >= 18) {
        tex = textureFromTga(tga, true);
        if (tex.id) {
            SetTextureFilter(tex, TEXTURE_FILTER_BILINEAR);
            SetTextureWrap(tex, TEXTURE_WRAP_CLAMP);
        }
    }
    gBotThumbs[key] = tex;
    return tex;
}

void invalidateBotThumb(const std::string& path) {
    if (path.empty()) return;
    const std::string key = normalizeBotCacheKey(path);
    auto it = gBotThumbs.find(key);
    if (it == gBotThumbs.end()) return;
    if (it->second.id) UnloadTexture(it->second);
    gBotThumbs.erase(it);
}

void drawBotThumbBox(Rectangle r, const std::string& path, Texture2D fallbackTex, bool emptySlot) {
    DrawRectangleRec(r, Color{14, 16, 22, 255});
    const Rectangle inner{r.x + 1.f, r.y + 1.f, std::max(1.f, r.width - 2.f), std::max(1.f, r.height - 2.f)};
    if (!emptySlot && !path.empty()) {
        Texture2D t = botThumbFor(path);
        if (t.id) {
            DrawTexturePro(t, {0.f, 0.f, static_cast<float>(t.width), static_cast<float>(t.height)},
                           inner, {0.f, 0.f}, 0.f, WHITE);
        } else if (fallbackTex.id) {
            DrawTexturePro(fallbackTex, {0.f, 0.f, static_cast<float>(fallbackTex.width), static_cast<float>(fallbackTex.height)},
                           inner, {0.f, 0.f}, 0.f, Color{185, 190, 200, 175});
        }
    } else if (fallbackTex.id) {
        DrawTexturePro(fallbackTex, {0.f, 0.f, static_cast<float>(fallbackTex.width), static_cast<float>(fallbackTex.height)},
                       inner, {0.f, 0.f}, 0.f, Color{130, 134, 142, 110});
    }
    DrawRectangleLinesEx(r, 1.f, Color{96, 104, 118, 220});
}

int readBotClass(const fs::path& p) {
    std::ifstream f(p);
    std::string line;
    std::getline(f, line);
    std::getline(f, line);
    if (!std::getline(f, line)) return -1;
    size_t c = line.find(':');
    return c == std::string::npos ? -1 : std::atoi(line.c_str() + c + 1);
}

int classOf(const std::string& path) {
    static std::map<std::string, int> cache;
    auto it = cache.find(path);
    if (it != cache.end()) return it->second;
    return cache[path] = readBotClass(path);
}

const char* className(int c) { return stockWeightName(c); }
Color classColor(int c) {
    return c == 0 ? Color{120, 220, 140, 255} : c == 1 ? Color{240, 200, 90, 255} : c == 2 ? Color{240, 110, 100, 255} : GRAY;
}
Color tier7Color(int t) {
    switch (t) {
        case 0: return Color{170, 225, 255, 255};  // Antweight
        case 1: return Color{110, 230, 205, 255};  // Beetleweight
        case 2: return Color{120, 220, 140, 255};  // Lightweight
        case 3: return Color{240, 200, 90, 255};   // Middleweight
        case 4: return Color{245, 172, 85, 255};   // Cruiserweight
        case 5: return Color{245, 125, 80, 255};   // Heavyweight
        case 6: return Color{240, 88, 95, 255};    // Superheavyweight
        case 7: return Color{215, 115, 245, 255};  // Gigaheavyweight
        case 8: return Color{255, 190, 220, 255};  // Unlimited
        default: return GRAY;
    }
}
int entryClassKey(const BotEntry& b, bool useWeight7) {
    if (useWeight7) return b.tier7 >= 0 ? b.tier7 : b.cls;
    return b.cls;
}
GmfRootMassEntry buildGmfRootMassEntry(const GmfModel& m) {
    GmfRootMassEntry e;
    for (const GmfBodyTm& b : m.allBodies) {
        const float bm = (b.mass > 0.f && std::isfinite(b.mass)) ? b.mass : 0.f;
        if (!b.isSubBody || e.roots.empty()) {
            e.roots.emplace_back(b.name, bm);
        } else {
            e.roots.back().second += bm;
        }
    }
    for (const GmfBody& b : m.bodies) {
        if (b.mass > 0.f && std::isfinite(b.mass)) e.fallbackBodySum += b.mass;
    }
    return e;
}
float componentMassCached(const std::string& fullGmfPath,
                                   const std::string& masterName,
                                   float massOverride,
                                   std::map<std::string, GmfRootMassEntry>& cache) {
    auto it = cache.find(fullGmfPath);
    if (it == cache.end()) {
        GmfRootMassEntry e;
        try {
            e = buildGmfRootMassEntry(loadGmfFile(fullGmfPath));
        } catch (...) {
        }
        it = cache.emplace(fullGmfPath, std::move(e)).first;
    }
    const GmfRootMassEntry& e = it->second;
    const bool hasOverride = (massOverride > 0.f && std::isfinite(massOverride));
    if (!e.roots.empty()) {
        size_t masterIdx = 0;
        if (hasOverride && !masterName.empty()) {
            for (size_t r = 0; r < e.roots.size(); ++r) {
                if (ieqName(e.roots[r].first, masterName)) {
                    masterIdx = r;
                    break;
                }
            }
        }
        float total = 0.f;
        for (size_t r = 0; r < e.roots.size(); ++r) {
            total += (hasOverride && r == masterIdx) ? massOverride : e.roots[r].second;
        }
        return total;
    }
    return hasOverride ? massOverride : e.fallbackBodySum;
}
bool isCheatbot2Component(const ComponentStats* st) {
    if (!st) return false;
    return st->hiddenLevel == 2 ||
           ieqName(st->base, "Cannon") ||
           ieqName(st->base, "Flamethrower") ||
           ieqName(st->base, "Hovercraft") ||
           ieqName(st->base, "Magnet");
}
float computeBotMassKg(const fs::path& botPath, const ComponentCatalog& catalog, const std::string& assets,
                              std::map<std::string, GmfRootMassEntry>& gmfMassCache,
                              bool* outUsesCheatbot2) {
    bool usesCb2 = false;
    try {
        const Bot b = loadBotFile(botPath.string());
        float total = 0.f;
        for (const BotComponent& comp : b.components) {
            if (comp.type == "Chassis") {
                total += (comp.armorWeight > 0.f && comp.surfaceArea > 0.f) ? (comp.armorWeight * comp.surfaceArea) : 30.f;
                continue;
            }
            const ComponentStats* st = catalog.statsFor(comp.file);
            if (isCheatbot2Component(st)) usesCb2 = true;
            const std::string relGmf = catalog.modelFor(comp.file);
            if (!relGmf.empty()) {
                const std::string master = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(comp.file);
                total += componentMassCached((fs::path(assets) / "Components" / relGmf).string(),
                                             master, st ? st->massOverride : 0.f, gmfMassCache);
            }
        }
        if (outUsesCheatbot2) *outUsesCheatbot2 = usesCb2;
        return total;
    } catch (...) {
        if (outUsesCheatbot2) *outUsesCheatbot2 = usesCb2;
        return 0.f;
    }
}

std::string readBotName(const fs::path& p) {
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

std::vector<BotEntry> scanBotDir(const fs::path& aiDir, const std::string& assets,
                                        const ComponentCatalog* catalog,
                                        std::unordered_map<std::string, BotMetaCacheEntry>* metaCache,
                                        bool* cacheDirty,
                                        bool recursive) {
    std::vector<BotEntry> out;
    std::map<std::string, GmfRootMassEntry> gmfMassCache;
    std::error_code ec;
    if (aiDir.empty() || !fs::exists(aiDir, ec)) return out;
    auto processEntry = [&](const fs::directory_entry& entry) {
        try {
            if (!entry.is_regular_file(ec) || ec) return;
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
            if (ext != ".bot") return;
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
            bool usesCb2 = false;
            bool cacheHit = false;
            if (metaCache) {
                auto it = metaCache->find(key);
                if (it != metaCache->end() && it->second.fileSize == fsize && it->second.mtimeSec == mtimeSec &&
                    it->second.tier7 >= 0) {
                    name = it->second.name;
                    stockCls = it->second.stockClass;
                    massKg = it->second.massKg;
                    tier7 = it->second.tier7;
                    usesCb2 = it->second.usesCheatbot2;
                    cacheHit = true;
                }
            }
            if (!cacheHit) {
                name = readBotName(entry.path());
                stockCls = readBotClass(entry.path());
                if (catalog) {
                    massKg = computeBotMassKg(entry.path(), *catalog, assets, gmfMassCache, &usesCb2);
                    if (massKg > 0.f) tier7 = classifyMass7(massKg);
                }
                if (tier7 < 0) tier7 = ra2::fallbackTierFromStockClass(stockCls);
                if (metaCache) {
                    (*metaCache)[key] = {fsize, mtimeSec, name, stockCls, massKg, tier7, usesCb2};
                    if (cacheDirty) *cacheDirty = true;
                }
            }
            std::string label = name.empty() ? rel : (rel + "  (" + name + ")");
            BotEntry e{fullPath, label, name, stockCls, -1, -1, massKg, tier7, usesCb2};
            AiData::parseBotPath(e.path, e.team, e.bot);
            out.push_back(std::move(e));
        } catch (const std::exception&) {
            return;
        } catch (...) {
            return;
        }
    };
    if (recursive) {
        for (const auto& entry : fs::recursive_directory_iterator(aiDir, ec)) processEntry(entry);
    } else {
        for (const auto& entry : fs::directory_iterator(aiDir, ec)) processEntry(entry);
    }
    std::sort(out.begin(), out.end(), [](const BotEntry& a, const BotEntry& b) {
        return std::tie(a.team, a.bot, a.label) < std::tie(b.team, b.bot, b.label);
    });
    return out;
}

std::vector<BotEntry> scanAiBots(const std::string& assets, const char* sub,
                                        const ComponentCatalog* catalog,
                                        std::unordered_map<std::string, BotMetaCacheEntry>* metaCache,
                                        bool* cacheDirty) {
    return scanBotDir(fs::path(assets) / sub, assets, catalog, metaCache, cacheDirty, true);
}

std::vector<BotEntry> scanArenas(const std::string& arenaPath, const std::string& assets) {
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

void drawTextOutlined(const char* text, int x, int y, int fontSize, Color color) {
    const Color outline{0, 0, 0, 220};
    DrawText(text, x - 1, y, fontSize, outline);
    DrawText(text, x + 1, y, fontSize, outline);
    DrawText(text, x, y - 1, fontSize, outline);
    DrawText(text, x, y + 1, fontSize, outline);
    DrawText(text, x, y, fontSize, color);
}

void unloadGpuParts(std::vector<GpuPart>& gpu) {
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

Vec3 transformPt(const Mat4& m, const Vec3& v) {
    return {
        v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0],
        v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1],
        v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2],
    };
}

static bool raycastFloorDown(const GmfModel& model, const std::vector<GmfVisualInstance>& visualInstances,
                             float x, float startY, float z, float& outY) {
    bool hit = false;
    float bestY = -1e9f;
    for (const GmfVisualInstance& inst : visualInstances) {
        if (inst.objectIndex < 0 || static_cast<size_t>(inst.objectIndex) >= model.objects.size()) continue;
        const GmfObject& o = model.objects[static_cast<size_t>(inst.objectIndex)];
        if ((o.type != 2 && o.type != 24) || o.mesh.faces.empty()) continue;
        std::string lname = o.name;
        std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return std::tolower(c); });
        if (lname.find("collision") != std::string::npos || lname.find("zone") != std::string::npos ||
            lname.find("_sim") != std::string::npos) continue;
        for (const auto& f : o.mesh.faces) {
            Vec3 a = transformPt(inst.worldTm, o.mesh.verts[f[0]]);
            Vec3 b = transformPt(inst.worldTm, o.mesh.verts[f[1]]);
            Vec3 c = transformPt(inst.worldTm, o.mesh.verts[f[2]]);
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
    const bool trustFaceNormals = ra2::sim::meshFaceNormalsCollinear(o, w, pv);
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
        if (trustFaceNormals && fi < o.mesh.normals.size()) {
            const Vec3& fn0 = o.mesh.normals[fi][0];
            const Vec3 fn{
                fn0.x * w.m[0][0] + fn0.y * w.m[1][0] + fn0.z * w.m[2][0],
                fn0.x * w.m[0][1] + fn0.y * w.m[1][1] + fn0.z * w.m[2][1],
                -(fn0.x * w.m[0][2] + fn0.y * w.m[1][2] + fn0.z * w.m[2][2]),
            };
            const float cLen = std::sqrt(cx * cx + cy * cy + cz * cz);
            const float fLen = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
            if (fLen > 1e-6f && (cx * fn.x + cy * fn.y + cz * fn.z) < -0.9f * cLen * fLen)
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
    // Outward-wound enclosing room shells have vol > 0 and surrounding faces pointing away from spawns;
    // solid slab/wall-ring arenas (e.g. RWRA2/RW2004 Abandoned Subway, Studio 3/7/Tenny, Tokyo, DSLTourney)
    // already face toward spawns / +Y floor and must stay unflipped.
    const bool flipInward = ra2::sim::shouldFlipArenaShellInward(pv, proxyTris, lo, hi, vol6, arenaSpawns);
    // Only genuinely thin 0-thickness open vertical sheets (fences/barriers) need two-sided walls;
    // detect per connected component so closed boxes inside the same compound mesh don't mask open sheets.
    const bool checkPerCompSheets = (openEdges > 0) && !flipInward;
    std::vector<uint8_t> triThinOpen(proxyTris.size(), 0);
    int thinOpenTris = 0;
    if (checkPerCompSheets) {
        std::vector<int> uf(pv.size());
        for (size_t i = 0; i < pv.size(); ++i) uf[i] = static_cast<int>(i);
        auto ufFind = [&](int x) {
            while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
            return x;
        };
        auto ufUnion = [&](int a, int b) {
            a = ufFind(a); b = ufFind(b);
            if (a != b) uf[a] = b;
        };
        for (const auto& t : proxyTris) {
            ufUnion(static_cast<int>(t[0]), static_cast<int>(t[1]));
            ufUnion(static_cast<int>(t[0]), static_cast<int>(t[2]));
        }
        std::map<int, int> compOpenE;
        for (const auto& kv : edgeCnt) {
            if (kv.second == 1) ++compOpenE[ufFind(static_cast<int>(kv.first.first))];
        }
        // Compute signed volume per component relative to a vertex on the component (translation-invariant for closed,
        // and ~0 for any flat planar sheet regardless of offset from mesh center).
        std::map<int, Vec3> compRef;
        for (const auto& t : proxyTris) {
            const int r = ufFind(static_cast<int>(t[0]));
            if (compRef.find(r) == compRef.end()) compRef[r] = pv[t[0]];
        }
        std::map<int, double> compVol6;
        for (const auto& t : proxyTris) {
            const int r = ufFind(static_cast<int>(t[0]));
            const Vec3& ref = compRef[r];
            const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
            const double ax = pa.x - ref.x, ay = pa.y - ref.y, az = pa.z - ref.z;
            const double bx = pb.x - ref.x, by = pb.y - ref.y, bz = pb.z - ref.z;
            const double cx = pc.x - ref.x, cy = pc.y - ref.y, cz = pc.z - ref.z;
            compVol6[r] += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
        }
        for (size_t ti = 0; ti < proxyTris.size(); ++ti) {
            const int r = ufFind(static_cast<int>(proxyTris[ti][0]));
            if (compOpenE[r] > 0 && std::fabs(compVol6[r]) < 1e-2) {
                triThinOpen[ti] = 1;
                ++thinOpenTris;
            }
        }
    }
    if (std::getenv("RA2_DBGARENA"))
        std::fprintf(stderr, "  colproxy '%s' vol %.1f openE=%d%s%s%s\n", o.name.c_str(), vol6 / 6.0, openEdges,
                     flipInward ? " [flipped inward]" : "", thinOpenTris > 0 ? " [double-sided walls]" : "",
                     emitToStaticOnly ? "" : " [dynamic]");
    const std::uint32_t sBase = (emitToStaticOnly && staticOnlyVerts && staticOnlyIdx)
                                ? static_cast<std::uint32_t>(staticOnlyVerts->size() / 3) : 0u;
    if (emitToStaticOnly && staticOnlyVerts && staticOnlyIdx) {
        for (const Vec3& p : pv) staticOnlyVerts->insert(staticOnlyVerts->end(), {p.x, p.y, p.z});
    }
    for (size_t ti = 0; ti < proxyTris.size(); ++ti) {
        auto& t = proxyTris[ti];
        if (flipInward) std::swap(t[1], t[2]);
        colIdx.insert(colIdx.end(), {base + t[0], base + t[1], base + t[2]});
        if (emitToStaticOnly && staticOnlyIdx)
            staticOnlyIdx->insert(staticOnlyIdx->end(), {sBase + t[0], sBase + t[1], sBase + t[2]});
        if (triThinOpen[ti]) {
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

void uploadGmfModel(const GmfModel& model, const std::string& modelDir, const std::string& assets,
                           Shader shader, const Mat4& worldTm, std::vector<GpuPart>& gpu,
                           float* minY, const PlacedPart* part,
                           std::vector<float>* colVerts, std::vector<std::uint32_t>* colIdx,
                           std::vector<SimHull>* hulls, bool hullFromVisual,
                           std::vector<CamTri>* camTris, std::vector<CamMesh>* camMeshes,
                           const std::string& extraMovingBody,
                           const std::vector<Mat4>* arenaSpawns,
                           const std::string& attachingMesh,
                           const std::string& contactMesh,
                           std::vector<float>* staticOnlyColVerts,
                           std::vector<std::uint32_t>* staticOnlyColIdx,
                           const std::set<std::string>* dynBodyNamesLower,
                           bool ignoreSelfHinge,
                           bool flipHingeMovingBody,
                           const std::vector<GmfVisualInstance>* arenaVisuals,
                           const std::vector<int>* arenaBodyToDynIdx) {
    const std::string axleBody = (part && !ignoreSelfHinge && !model.hinges.empty())
                                     ? (flipHingeMovingBody ? model.hinges[0].b1 : model.hinges[0].b2)
                               : (part && !extraMovingBody.empty()) ? extraMovingBody
                               : (part ? attachingMesh : std::string());
    auto emitVisualObject = [&](const GmfObject& o, const std::string& lname, int kind,
                                const Mat4& objWorld, int arenaDynIdx) {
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
            g.arenaDynBodyIdx = arenaDynIdx;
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
    };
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
                    if (b.elasticity >= 0.f) h.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
                    h.onAxle = !axleBody.empty() && ieqName(b.name, axleBody);
                    static const bool dbgHull = (std::getenv("RA2_DBGHULL") != nullptr);
                    if (dbgHull)
                        std::fprintf(stderr, "  hull comp %d obj '%s' body '%s' mass %.2f fric %.2f%s\n", h.comp, o.name.c_str(),
                                     b.name.c_str(), b.mass, b.friction, h.onAxle ? " [axle]" : "");
                }
            if (!matchedBody) {
                auto applyBody = [&](const GmfBodyTm& b) {
                    matchedBody = true;
                    hullBodyName = b.name;
                    h.mass = b.mass;
                    if (b.friction > 0.f) h.friction = b.friction;
                    if (b.elasticity >= 0.f) h.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
                    h.onAxle = !axleBody.empty() && ieqName(b.name, axleBody);
                    static const bool dbgHull = (std::getenv("RA2_DBGHULL") != nullptr);
                    if (dbgHull)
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
        if (worlds.empty()) {
            worlds.push_back(part ? part->objectWorld(o)
                                  : ((kind == 1 ? model.resolveObjectTm(o) : o.tm) * worldTm));
        }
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
        if (shader.id != 0 && (!arenaVisuals || part != nullptr || kind != 0)) {
            for (const Mat4& objWorld : worlds) {
                emitVisualObject(o, lname, kind, objWorld, -1);
            }
        }
    }
    if (shader.id != 0 && !part && arenaVisuals != nullptr) {
        for (const GmfVisualInstance& inst : *arenaVisuals) {
            if (inst.objectIndex < 0 || static_cast<size_t>(inst.objectIndex) >= model.objects.size()) continue;
            const GmfObject& o = model.objects[static_cast<size_t>(inst.objectIndex)];
            if (o.mesh.faces.empty()) continue;
            std::string lname = o.name;
            std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return std::tolower(c); });
            if (debugKind(model, o, lname, true, contactMesh) != 0) continue;
            int dynIdx = -1;
            if (arenaBodyToDynIdx && inst.bodyIndex >= 0 &&
                static_cast<size_t>(inst.bodyIndex) < arenaBodyToDynIdx->size()) {
                dynIdx = (*arenaBodyToDynIdx)[static_cast<size_t>(inst.bodyIndex)];
            }
            emitVisualObject(o, lname, 0, inst.worldTm * worldTm, dynIdx);
        }
    }
}


float raycastCamMeshes(const ArenaScene& arena, Vector3 origin, Vector3 dir, float maxDist,
                              bool ignoreFlatSteps) {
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

bool loadArenaScene(const std::string& arenaPath, const std::string& assets, Shader shader, ArenaScene& out) {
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
    if (ra2::sim::isBattleboxArenaPath(arenaPath)) {
        ra2::sim::patchBattleboxHinges(out.hinges, model.objects, model.allBodies);
    }
    out.disabledPairs = model.disabledPairs;
    const std::vector<GmfVisualInstance> visualInstances = resolveArenaVisualInstances(model);
    for (const GmfObject& o : model.objects) {
        if (o.type == 21 && ieqName(o.attachType, "startpoint")) {
            out.startPoints.push_back(o.tm);
            out.stockStartPoints.push_back(o.tm);
            float fy = o.tm.m[3][1];
            bool hasFloor = raycastFloorDown(model, visualInstances, o.tm.m[3][0], o.tm.m[3][1] + 0.5f, o.tm.m[3][2], fy);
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
    std::vector<int> bodyToDynIdx(model.allBodies.size(), -1);
    for (size_t bi = 0; bi < model.allBodies.size(); ++bi) {
        const GmfBodyTm& b = model.allBodies[bi];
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
        // mass == 0 with no dynamic constraint or hinge means a static arena body, even if exported with inactive=1 (e.g. DSL Ice Arena).
        // unyield == 1 ("Unyielding") with no dynamic constraint or hinge child also stays static (e.g. DSLTourney corner saws).
        const bool isMovable = (b.mass > 0.f && !b.unyield) || hasDynConstraint || isHingeChild;
        const bool wantDyn = isMovable && (!b.noCollision || hasDynConstraint || isHingeChild || (isHingeParent && b.mass > 0.f && !b.unyield));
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
        bodyToDynIdx[bi] = static_cast<int>(out.dynBodies.size());
        out.dynBodies.push_back(std::move(def));
    }

    // Separate named non-shell static colliders (e.g. compressor Spike1_Zone..4) so SetSubMaterial[Sound]
    // attaches per-body hazard damage & sound without turning the entire arena floor into spikes.
    // Merge duplicate-named static bodies (e.g. bbeans 4x fence / outerfloor / lexan) into one sub-body per name.
    std::set<std::string> excludedFromStaticOnlyLower = dynBodyNamesLower;
    std::map<std::string, size_t> staticSubIdxByName;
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
        auto sit = staticSubIdxByName.find(sl);
        if (sit != staticSubIdxByName.end()) {
            auto& sb = out.staticSubBodies[sit->second];
            appendArenaColMesh(*colObj, b.tm, &out.startPoints, sb.verts, sb.idx, nullptr, nullptr, false);
        } else {
            ArenaScene::ArenaStaticSubBodyDef sb;
            sb.name = b.name;
            appendArenaColMesh(*colObj, b.tm, &out.startPoints, sb.verts, sb.idx, nullptr, nullptr, false);
            if (!sb.idx.empty()) {
                staticSubIdxByName[sl] = out.staticSubBodies.size();
                excludedFromStaticOnlyLower.insert(sl);
                out.staticSubBodies.push_back(std::move(sb));
            }
        }
    }

    const std::string modelDir = fs::path(arenaPath).parent_path().string();
    uploadGmfModel(model, modelDir, assets, shader, Mat4{}, out.gpu, nullptr, nullptr, &out.colVerts, &out.colIdx,
                   nullptr, false, &out.camTris, &out.camMeshes, {}, &out.startPoints, {}, {},
                   &out.staticOnlyColVerts, &out.staticOnlyColIdx, &excludedFromStaticOnlyLower,
                   false, false, &visualInstances, &bodyToDynIdx);
    // Patch lt_rwarena/rwarena.gmf (and rwarena3.gmf / rwarena3sumo.gmf) floating N/S wall bottoms
    // (y=0.024 -> 0.0), panel gaps, and pit winding.
    {
        const std::string lowFile = lowArenaStr(fs::path(arenaPath).filename().string());
        if (lowFile == "rwarena.gmf" || lowFile == "rwarena3.gmf" || lowFile == "rwarena3sumo.gmf") {
            ra2::sim::patchRwarenaWallSeams(out.colVerts, out.colIdx);
            for (auto& sb : out.staticSubBodies) {
                if (lowArenaStr(sb.name) == "arena_collision") {
                    ra2::sim::patchRwarenaWallSeams(sb.verts, sb.idx);
                }
            }
        }
    }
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
            if (g.arenaDynBodyIdx >= 0) continue;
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
            size_t lineStart = pyLow.rfind('\n', gp);
            lineStart = (lineStart == std::string::npos) ? 0 : lineStart + 1;
            size_t lineEnd = pyLow.find('\n', gp);
            if (lineEnd == std::string::npos) lineEnd = pyLow.size();
            const std::string lineLow = trimStr(pyLow.substr(lineStart, lineEnd - lineStart));
            if (!lineLow.empty() && lineLow[0] != '#') {
                size_t lt = pyLow.find("[1] <", gp);
                if (lt == std::string::npos) lt = pyLow.find("[1]<", gp);
                if (lt != std::string::npos && lt < lineEnd && lt - gp < 48) {
                    // Skip conditional regional OOTA checks (e.g. bbeans.py: loc[1] < -0.6 and (abs(loc[0]) > 11.3 or ...))
                    // which are handled per-frame by ArenaScriptRuntime rather than as a global killplane.
                    const bool isConditionalBounds =
                        (lineLow.find(" and ") != std::string::npos) &&
                        (lineLow.find("[0]") != std::string::npos || lineLow.find("[2]") != std::string::npos);
                    if (!isConditionalBounds) {
                        size_t num = pyLow.find('<', lt) + 1;
                        const float candidateY = static_cast<float>(std::atof(matchedPy.c_str() + num));
                        if (!hasAnyFloor || candidateY < minFloorY - 0.05f) {
                            out.deathY = candidateY;
                            out.hasExplicitDeathY = true;
                            break;
                        }
                    }
                }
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
            size_t koh = trimmed.find("KingOfHill.__init__");
            if (koh != std::string::npos) {
                size_t lp = trimmed.find('(', koh);
                size_t rp = trimmed.rfind(')');
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    auto args = splitArgs(trimmed.substr(lp + 1, rp - lp - 1));
                    std::string zname;
                    if (args.size() >= 4 && extractQuoted(args[2], zname)) {
                        regZones[lowStr(zname)] = std::atoi(trimStr(args[3]).c_str());
                    }
                }
            }
            size_t ph = trimmed.find("GetRobotsInPhantom");
            if (ph != std::string::npos) {
                size_t lp = trimmed.find('(', ph);
                size_t rp = trimmed.find(')', lp == std::string::npos ? 0 : lp);
                if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
                    auto args = splitArgs(trimmed.substr(lp + 1, rp - lp - 1));
                    std::string zname;
                    if (!args.empty() && extractQuoted(args[0], zname)) {
                        const std::string zl = lowStr(zname);
                        if (regZones.find(zl) == regZones.end()) regZones[zl] = -1;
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
        const bool looksLikeZoneName =
            (zlow.find("zone") != std::string::npos || zlow.find("_sim") != std::string::npos);
        if (rzIt == regZones.end() && !(isNoCollBody && looksLikeZoneName)) continue;
        ArenaScene::ArenaZoneDef zd;
        zd.name = o.name;
        zd.callbackId = (rzIt != regZones.end()) ? rzIt->second : -1;
        zd.xyz.reserve(o.mesh.verts.size() * 3);
        const Mat4 ztm = model.resolveObjectTm(o);
        for (const Vec3& v : o.mesh.verts) {
            Vec3 p = transformPt(ztm, v);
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

bool appendArenaObstacleGmf(const std::string& obstaclePath, const std::string& soundPath,
                                   const std::string& assets, Shader shader, ArenaScene& out) {
    if (obstaclePath.empty()) return true;
    GmfModel model;
    try {
        model = loadGmfFile(obstaclePath);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "failed to load arena obstacle %s: %s\n", obstaclePath.c_str(), e.what());
        return false;
    }
    auto lowArenaStr = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    std::set<std::string> obstacleBodyNamesLower;
    std::map<std::string, size_t> obstacleStaticSubIdx;
    const std::vector<GmfVisualInstance> visualInstances = resolveArenaVisualInstances(model);
    std::vector<int> bodyToDynIdx(model.allBodies.size(), -1);
    const size_t dynBase = out.dynBodies.size();
    const size_t gpuBase = out.gpu.size();

    for (size_t bi = 0; bi < model.allBodies.size(); ++bi) {
        const GmfBodyTm& b = model.allBodies[bi];
        if (b.isInfinitePlane) continue;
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
        if (b.mass > 0.f || b.inactive) {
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
            def.obstacleSoundPath = soundPath;
            if (colObj) {
                const bool hollowShell = (b.shapeType == 5);
                def.hulls = ra2::sim::buildDynamicArenaHulls(*colObj, b.tm, def.origin0, def.friction, hollowShell);
            }
            if (!def.hulls.empty()) {
                obstacleBodyNamesLower.insert(lowArenaStr(b.name));
                bodyToDynIdx[bi] = static_cast<int>(out.dynBodies.size());
                out.dynBodies.push_back(std::move(def));
            }
        } else if (!b.noCollision && colObj) {
            const std::string sl = lowArenaStr(b.name);
            auto sit = obstacleStaticSubIdx.find(sl);
            if (sit != obstacleStaticSubIdx.end()) {
                auto& sb = out.staticSubBodies[sit->second];
                appendArenaColMesh(*colObj, b.tm, &out.startPoints, sb.verts, sb.idx, nullptr, nullptr, false);
            } else {
                ArenaScene::ArenaStaticSubBodyDef sb;
                sb.name = b.name;
                appendArenaColMesh(*colObj, b.tm, &out.startPoints, sb.verts, sb.idx, nullptr, nullptr, false);
                if (!sb.idx.empty()) {
                    obstacleStaticSubIdx[sl] = out.staticSubBodies.size();
                    obstacleBodyNamesLower.insert(sl);
                    out.staticSubBodies.push_back(std::move(sb));
                }
            }
        }
    }

    const std::string modelDir = fs::path(obstaclePath).parent_path().string();
    uploadGmfModel(model, modelDir, assets, shader, Mat4{}, out.gpu, nullptr, nullptr, &out.colVerts, &out.colIdx,
                   nullptr, false, &out.camTris, &out.camMeshes, {}, &out.startPoints, {}, {},
                   &out.staticOnlyColVerts, &out.staticOnlyColIdx, &obstacleBodyNamesLower,
                   false, false, &visualInstances, &bodyToDynIdx);
    out.finiteColVertCount = out.colVerts.size();

    if (out.dynBodies.size() > dynBase) {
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
        for (size_t gi = gpuBase; gi < out.gpu.size(); ++gi) {
            GpuPart& g = out.gpu[gi];
            if (g.arenaDynBodyIdx >= 0) continue;
            for (size_t di = dynBase; di < out.dynBodies.size(); ++di) {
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


bool loadBotScene(const std::string& botPath, const ComponentCatalog& catalog, const std::string& assets,
                         Shader shader, const ArenaScene& arena, int spawnIdx,
                         std::vector<GpuPart>& gpu, Bot& outBot, float& outChassisHeight, Vector3& outTarget,
                         Vector3& outHalf, float& outYaw, std::vector<SimHull>& outHulls,
                         Vector3& outOrigin, std::vector<AxleDef>& outAxles,
                         std::vector<BotZoneDef>& outZones,
                         std::vector<CompCombatGeom>* outCombatGeom,
                         ra2fx::ChassisDeform* outChassisDeform,
                         int* outChassisGpuIdx,
                         Mat4* outChassisInvRot,
                         Mat4* outChassisRot,
                         ra2fx::ChassisDecals* outChassisDecals) {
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
    for (const PlacedPart& p : assembled.parts) {
        if (!p.resolvedFile.empty() && p.componentIndex >= 0 &&
            p.componentIndex < static_cast<int>(bot.components.size())) {
            bot.components[p.componentIndex].file = p.resolvedFile;
        }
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
                h.combatDamageScale = 0.1f;
                h.combatPiercing = 0.f;
                h.combatConcussion = 1.f;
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
        const bool isNonCasterWheelHinge = ust && ust->base == "Wheel" && !p.model->hinges.empty() &&
                                           isWheelInternalHinge(p.model->hinges[0], ust->contactMesh);
        const std::string masterBody = (ust && !ust->masterBody.empty()) ? ust->masterBody : catalog.masterFor(comp.file);
        const bool mountedOnB2 = !isNonCasterWheelHinge && !p.model->hinges.empty() &&
                                 isHingedComponentMountedOnB2(*p.model, masterBody, p.model->hinges[0]);
        {
            const bool solid = !isSmartZone;
            uploadGmfModel(*p.model, modelDir, assets, shader, p.world, gpu,
                           isSmartZone ? nullptr : &botMinY, &p, nullptr, nullptr,
                           isSmartZone ? nullptr : &hulls, solid, nullptr, nullptr,
                           ust ? ust->prismaticBody : std::string(), nullptr,
                           (mountedOnB2 || !ust) ? std::string() : ust->attachingMesh,
                           ust ? ust->contactMesh : std::string(),
                           nullptr, nullptr, nullptr, isNonCasterWheelHinge, mountedOnB2);
        }
        const std::string compFileLow = [&]() {
            std::string s = comp.file;
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }();
        const bool hideInternal = (comp.parent <= 0) &&
            ((ust && (ust->hiddenLevel == 1 || ust->base == "Battery" || ust->base == "AirTank" || ust->base == "ControlBoard")) ||
             comp.type == "Battery" || comp.type == "AirTank" || comp.type == "ControlBoard" ||
             compFileLow.find("ballast") != std::string::npos);
        const bool isCannonComp = (comp.type == "Cannon") || (ust && ust->base == "Cannon");
        for (size_t k = before; k < gpu.size(); ++k) {
            partLocalWorlds.push_back(Mat4{});  // already baked into g.model.transform
            if (hideInternal && gpu[k].kind == 0) gpu[k].isInternalHidden = true;
            if (isCannonComp && ieqName(gpu[k].name, "ball")) gpu[k].isCannonBall = true;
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
            if (st) {
                const float hf = st->hitFrequency;
                const bool wep = (st->base == "Weapon");
                for (auto& h : hulls) {
                    if (h.comp == p.componentIndex) {
                        h.hitFrequency = hf;
                        h.isWeapon = wep;
                        h.combatDamageScale = st->damageScale;
                        h.combatPiercing = st->piercing;
                        h.combatConcussion = st->concussion;
                        h.isInternal = (comp.parent <= 0 && !h.isChassis);
                    }
                }
            }
            if (st && st->base == "Wheel") {
                const float wf = std::fabs(st->grip);
                for (auto& h : hulls) if (h.comp == p.componentIndex) h.friction = wf > 0.f ? wf : 1.f;
            }
            if (st && st->massOverride > 0.f) {
                const std::string masterName = !st->masterBody.empty() ? st->masterBody : catalog.masterFor(comp.file);
                const std::string activeHingeMoving = (!isNonCasterWheelHinge && !p.model->hinges.empty())
                    ? (mountedOnB2 ? p.model->hinges[0].b1 : p.model->hinges[0].b2)
                    : std::string();
                const bool masterIsAxle = !masterName.empty() && !activeHingeMoving.empty() &&
                                          ieqName(masterName, activeHingeMoving);
                bool hasMatch = false;
                for (const auto& h : hulls) {
                    if (h.comp == p.componentIndex && h.onAxle == masterIsAxle) {
                        hasMatch = true;
                        break;
                    }
                }
                const bool filterSide = hasMatch;
                float totM = 0.f;
                int cnt = 0;
                for (const auto& h : hulls) {
                    if (h.comp == p.componentIndex && (!filterSide || h.onAxle == masterIsAxle)) {
                        ++cnt;
                        if (h.mass > 0.f) totM += h.mass;
                    }
                }
                if (totM > 0.f) {
                    const float mScale = st->massOverride / totM;
                    for (auto& h : hulls) {
                        if (h.comp == p.componentIndex && (!filterSide || h.onAxle == masterIsAxle) && h.mass > 0.f)
                            h.mass *= mScale;
                    }
                } else if (cnt > 0) {
                    const float perHull = st->massOverride / static_cast<float>(cnt);
                    for (auto& h : hulls) {
                        if (h.comp == p.componentIndex && (!filterSide || h.onAxle == masterIsAxle))
                            h.mass = perHull;
                    }
                }
            }
            const bool rawDrain = (std::getenv("RA2_RAW_DRAIN") != nullptr);
            const bool isBurstMotor = st && st->base == "BurstMotor";
            const bool isMotorHinge = st && (st->base == "SpinMotor" || st->base == "AxleMount" || st->base == "ServoMotor" || isBurstMotor) && (st->speed > 0.f || st->base == "AxleMount" || isBurstMotor);
            const bool isCasterWheel = st && st->base == "Wheel" && !p.model->hinges.empty() &&
                                       !isWheelInternalHinge(p.model->hinges[0], st->contactMesh);
            if ((isMotorHinge || isCasterWheel) && !p.model->hinges.empty()) {
                const GmfHinge& hg = p.model->hinges[0];
                AxleDef a;
                a.comp = p.componentIndex;
                const Vec3 pt = transformPt(p.world, hg.point);
                Mat4 wr = p.world;
                wr.m[3][0] = wr.m[3][1] = wr.m[3][2] = 0.f;
                Vec3 localAxis = (!isBurstMotor && !isCasterWheel)
                    ? p.model->canonicalMotorAxis(hg, mountedOnB2, p.world)
                    : (mountedOnB2 ? Vec3{-hg.axis.x, -hg.axis.y, -hg.axis.z} : hg.axis);
                const float axDot = localAxis.x * hg.axis.x + localAxis.y * hg.axis.y + localAxis.z * hg.axis.z;
                const bool axisFlipped = axDot < 0.f;
                const Vec3 ax = transformPt(wr, localAxis);
                a.point = {pt.x, pt.y, pt.z};
                a.axis = {ax.x, ax.y, ax.z};
                a.speed = isCasterWheel ? 0.f : st->speed;
                a.gain = isCasterWheel ? 0.f : st->gain;
                a.isServo = (!isCasterWheel && st && st->base == "ServoMotor");
                a.freewheel = isCasterWheel || (st && (st->base == "SpinMotor" || st->base == "AxleMount"));
                a.isBurst = isBurstMotor;
                a.hingeLimited = !isBurstMotor && hg.isLimited;
                a.hingeLocked = !isBurstMotor && isLockedGmfHinge(hg);
                a.hingeFriction = hg.friction;
                if (a.hingeLimited && !a.hingeLocked) {
                    // Match wiring_editor.cpp: flip limit interval when canonicalMotorAxis negated the axis.
                    if (axisFlipped) {
                        a.hingeMinLimit = -hg.maxLimit;
                        a.hingeMaxLimit = -hg.minLimit;
                    } else {
                        a.hingeMinLimit = hg.minLimit;
                        a.hingeMaxLimit = hg.maxLimit;
                    }
                } else if (a.hingeLocked) {
                    a.hingeMinLimit = 0.f;
                    a.hingeMaxLimit = 0.f;
                }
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
                for (const GmfObject& ao : p.model->objects) {
                    if (ao.attachId >= 0 &&
                        isAttachPointOnFreeHingeBody(*p.model, masterBody, ao.attachId, hg,
                                                     st ? st->attachingMesh : std::string{})) {
                        a.axleMountIds.push_back(ao.attachId);
                    }
                }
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
                a.point = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
                a.axis = {ax.x, ax.y, ax.z};
                a.speed = st->speed;
                a.gain = st->gain;
                a.isSlider = true;
                a.isBurstPiston = isBurstPiston;
                a.isServoPiston = isServoPiston;
                a.isInvertedThruster = isBurstPiston && (st->prismaticHi > st->prismaticLo);
                a.stroke = std::fabs(st->prismaticHi - st->prismaticLo);
                a.slideDamp = st->prismaticDamp;
                a.airRate = std::fabs(st->airRate);
                if (isBurstPiston) a.fireSound = st->fireSound;
                for (const GmfObject& ao : p.model->objects) {
                    if (ao.attachId >= 0 &&
                        isAttachPointOnMovingBody(*p.model, ao.attachId, st->prismaticBody,
                                                  st ? st->attachingMesh : std::string{})) {
                        a.axleMountIds.push_back(ao.attachId);
                    }
                }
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
        bool hasWheel = false;
        a.noWheelSpin = a.hingeLocked;
        a.wheelAxisSign = 1.f;
        float resSum = 0.f;
        int resCnt = 0;
        for (size_t c = 0; c < bot.components.size(); ++c) {
            const ComponentStats* st = catalog.statsFor(bot.components[c].file);
            if (!st || st->base != "Wheel") continue;
            // Only wheels mounted directly on a powered motor axle (or matching Steering hub mount) get Magic Mobility drive/grip.
            if (a.isSteering) {
                if (bot.components[c].parent != a.comp) continue;
                if (a.mountId >= 0 && bot.components[c].parentMount != a.mountId) continue;
            } else if (static_cast<int>(c) != a.comp) {
                if (bot.components[c].parent != a.comp) continue;
                if (!a.isAxleMount(bot.components[c].parentMount)) continue;
            }
            for (const PlacedPart& pp : assembled.parts) {
                if (pp.componentIndex == static_cast<int>(c) && pp.model) {
                    if (!pp.model->hinges.empty() && isLockedGmfHinge(pp.model->hinges[0])) {
                        a.noWheelSpin = true;
                    }
                    if (const GmfObject* wMount = pp.model->attachPoint(bot.components[c].mount)) {
                        if (wMount->tm.m[2][2] < -0.5f) a.wheelAxisSign = -1.f;
                    }
                    for (const GmfObject& o : pp.model->objects) {
                        if ((o.type != 2 && o.type != 24) || o.mesh.faces.empty() || o.mesh.verts.size() < 4) continue;
                        std::string lname = o.name;
                        std::transform(lname.begin(), lname.end(), lname.begin(),
                                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                        if (debugKind(*pp.model, o, lname, false, st->contactMesh) != 2) continue;
                        const Mat4 ow = pp.objectWorld(o);
                        std::vector<float> xyz;
                        xyz.reserve(o.mesh.verts.size() * 3);
                        for (const Vec3& v : o.mesh.verts) {
                            const Vec3 wp = transformPt(ow, v);
                            const Vec3 q = transformPt(rot, wp);
                            xyz.insert(xyz.end(), {q.x, q.y, -q.z});
                        }
                        a.gripHulls.push_back(std::move(xyz));
                    }
                    break;
                }
            }
            hasWheel = true;
            const float gMag = std::fabs(st->grip);
            a.grip = std::max(a.grip, gMag > 0.f ? gMag : 1.f);
            resSum += st->resistance;
            ++resCnt;
            for (auto& h : hulls) if (h.comp == static_cast<int>(c)) h.friction = kRolledWheelFriction;
        }
        a.isWheel = hasWheel;
        if (hasWheel && !a.isSteering && !a.isBurst && !a.isServo && a.comp >= 0 &&
            a.comp < static_cast<int>(bot.components.size())) {
            // Drive-wheel Magic Mobility aligns with the motor's outward Axle_M normal so mixed-motor
            // drivetrains (e.g. NPC-fast + TWM3R2drive, TWM + TWM3Rdrive) push in the same direction
            // matching retail bot wiring (while weapon/non-wheel hinges keep retail 0x00481450 polarity).
            const ComponentStats* mSt = catalog.statsFor(bot.components[a.comp].file);
            const std::string mBody = (mSt && !mSt->masterBody.empty())
                                          ? mSt->masterBody
                                          : catalog.masterFor(bot.components[a.comp].file);
            for (const PlacedPart& pp : assembled.parts) {
                if (pp.componentIndex != a.comp || !pp.model || pp.model->hinges.empty()) continue;
                const GmfHinge& hg = pp.model->hinges[0];
                Vec3 axleMLocal = hg.axis;
                bool hasAxleM = false;
                for (const GmfObject& o : pp.model->objects) {
                    if (o.type != 21 || o.attachKind.empty()) continue;
                    std::string lk;
                    lk.reserve(o.attachKind.size());
                    for (char ch : o.attachKind) lk += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                    if (lk.find("axle_m") != std::string::npos) {
                        const float dot = hg.axis.x * o.tm.m[2][0] + hg.axis.y * o.tm.m[2][1] + hg.axis.z * o.tm.m[2][2];
                        if (dot < -1e-4f) axleMLocal = {-hg.axis.x, -hg.axis.y, -hg.axis.z};
                        hasAxleM = true;
                        break;
                    }
                }
                if (!hasAxleM) break;
                if (isHingedComponentMountedOnB2(*pp.model, mBody, hg)) {
                    axleMLocal = {-axleMLocal.x, -axleMLocal.y, -axleMLocal.z};
                }
                Mat4 wr = pp.world;
                wr.m[3][0] = wr.m[3][1] = wr.m[3][2] = 0.f;
                const Vec3 desiredAx = transformPt(wr, axleMLocal);
                const float axDot = a.axis.x * desiredAx.x + a.axis.y * desiredAx.y + a.axis.z * desiredAx.z;
                if (axDot < 0.f) {
                    a.axis = {-a.axis.x, -a.axis.y, -a.axis.z};
                    if (a.hingeLimited && !a.hingeLocked) {
                        const float oldMin = a.hingeMinLimit;
                        a.hingeMinLimit = -a.hingeMaxLimit;
                        a.hingeMaxLimit = -oldMin;
                    }
                }
                break;
            }
        }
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

