// RA2 front end: main menu, four-slot match setup and an arena/bot viewer, built from the original data files.
// Usage: ra2_viewer [file.bot] [--assets DIR] [--data DIR] [--arena FILE] [--shot out.png] [--yaw DEG] [--pitch DEG] [--dist M]
// With no bot argument the main menu opens; with a bot (or --shot) it opens that bot directly in the viewer.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <random>
#include <string>
#include <tuple>
#include <vector>

#include "raylib.h"
#include "rlgl.h"
#include "formats/bot.hpp"
#include "game/ai_data.hpp"
#include "scene/bot_assembly.hpp"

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
uniform int useEnvMap; uniform int useLightmap; uniform int useVertexColor;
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
  if (t.a < 0.01) discard;
  vec3 vc = (useVertexColor != 0) ? vCol.rgb : vec3(1.0);
  outColor = vec4(t.rgb * colDiffuse.rgb * vc * lightColor + spec, t.a * colDiffuse.a);
})";

struct GpuPart {
    Model model{};
    Texture2D tex{};
    bool ownsTex = false;
    bool isChassis = false;
    bool translucent = false;
    bool useEnvMap = false;
    bool useLightmap = false;
    bool useVertexColor = false;
    bool twoSided = false;
    int kind = 0;  // 0 visual, 1 smartzone, 2 wheel grip zone, 3 collision mesh; non-visual kinds only draw in "show meshes" mode
};

static int debugKind(const GmfModel& model, const GmfObject& o, const std::string& lname, bool arena = false) {
    if (lname.find("collision") != std::string::npos ||
        std::find(model.collisionProxies.begin(), model.collisionProxies.end(), o.name) != model.collisionProxies.end()) return 3;
    if (lname.find("traction") != std::string::npos) return 2;
    if (lname.find("zone") != std::string::npos || lname.find("_sim") != std::string::npos) return 1;
    if (!arena && model.isHiddenBodyCollisionMesh(o)) return 3;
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
    bool hasAlpha = false, anyAlpha = false;
    for (int y = 0; y < h; ++y) {
        int dy = topDown ? y : h - 1 - y;
        for (int x = 0; x < w; ++x) {
            const uint8_t* s = src + (static_cast<size_t>(y) * w + x) * bytes;
            uint8_t* o = px + (static_cast<size_t>(dy) * w + x) * 4;
            uint8_t a = (!forceOpaque && bytes == 4) ? s[3] : 255;
            if (a >= 16 && a <= 240) hasAlpha = true;
            if (a < 250) anyAlpha = true;
            o[0] = s[2]; o[1] = s[1]; o[2] = s[0]; o[3] = a;
        }
    }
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
    int cls = -1;   // weight class: 0 light, 1 middle, 2 heavy
    int team = -1;  // stock AI team index, -1 if outside the stock layout
    int bot = -1;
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

static const char* className(int c) { return c == 0 ? "Lightweight" : c == 1 ? "Middleweight" : c == 2 ? "Heavyweight" : "?"; }
static Color classColor(int c) {
    return c == 0 ? Color{120, 220, 140, 255} : c == 1 ? Color{240, 200, 90, 255} : c == 2 ? Color{240, 110, 100, 255} : GRAY;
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

static std::vector<BotEntry> scanAiBots(const std::string& assets) {
    std::vector<BotEntry> out;
    std::error_code ec;
    fs::path aiDir = fs::path(assets) / "AI";
    if (!fs::exists(aiDir, ec)) return out;
    for (const auto& entry : fs::recursive_directory_iterator(aiDir, ec)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
        if (ext != ".bot") continue;
        std::string rel = fs::relative(entry.path(), aiDir, ec).generic_string();
        std::string name = readBotName(entry.path());
        std::string label = name.empty() ? rel : (rel + "  (" + name + ")");
        BotEntry e{entry.path().string(), label, name, readBotClass(entry.path())};
        AiData::parseBotPath(e.path, e.team, e.bot);
        out.push_back(std::move(e));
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
        if (!entry.is_regular_file()) continue;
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
        try {
            GmfModel m = loadGmfFile(entry.path().string());
            int starts = 0;
            for (const GmfObject& o : m.objects)
                if (o.type == 21 && o.attachType == "startpoint") ++starts;
            if (starts < 2) continue;
        } catch (const std::exception&) {
            continue;
        }
        std::string rel = fs::relative(entry.path(), root, ec).generic_string();
        out.push_back({entry.path().string(), rel});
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
        if (o.type != 2 || o.mesh.faces.empty()) continue;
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

static void uploadGmfModel(const GmfModel& model, const std::string& modelDir, const std::string& assets,
                           Shader shader, const Mat4& worldTm, std::vector<GpuPart>& gpu,
                           float* minY = nullptr, const PlacedPart* part = nullptr,
                           std::vector<float>* colVerts = nullptr, std::vector<std::uint32_t>* colIdx = nullptr) {
    for (const GmfObject& o : model.objects) {
        if (o.type != 2 || o.mesh.faces.empty()) continue;
        std::string lname = o.name;
        std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return std::tolower(c); });
        const int kind = debugKind(model, o, lname, !part);

        std::vector<Mat4> worlds;
        if (kind == 3 && !part) {
            // A rigid body places its collision proxy with the body's own transform.
            for (const GmfBody& b : model.bodies)
                if (b.geoproxy == o.name) worlds.push_back(b.tm * worldTm);
        }
        if (worlds.empty()) worlds.push_back(part ? part->objectWorld(o) : o.tm * worldTm);
        const Mat4 objWorld0 = worlds[0];
        if (kind == 3 && !part && colVerts && colIdx) {
            // Physics-space (the same right-handed space the viewer draws in: z negated) triangle soup.
            for (const Mat4& w : worlds) {
                const std::uint32_t base = static_cast<std::uint32_t>(colVerts->size() / 3);
                std::vector<Vec3> pv;
                pv.reserve(o.mesh.verts.size());
                for (const Vec3& v : o.mesh.verts) {
                    Vec3 p = transformPt(w, v);
                    p.z = -p.z;
                    pv.push_back(p);
                    colVerts->insert(colVerts->end(), {p.x, p.y, p.z});
                }
                for (const auto& f : o.mesh.faces) {
                    const Vec3 &a = pv[f[0]], &b = pv[f[1]], &c = pv[f[2]];
                    const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
                    const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
                    const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;  // degenerate
                    colIdx->insert(colIdx->end(), {base + f[0], base + f[1], base + f[2]});
                }
            }
        }
        if (minY && kind == 0) {
            for (const Vec3& v : o.mesh.verts) {
                Vec3 wv = transformPt(objWorld0, v);
                if (wv.y < *minY) *minY = wv.y;
            }
        }
        for (const Mat4& objWorld : worlds) {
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
            for (size_t bi = 0; bi < buckets[s].size(); ++bi) {
                size_t f = buckets[s][bi];
                for (int c = 0; c < 3; ++c) {
                    size_t k = bi * 3 + c;
                    const Vec3& v = o.mesh.verts[o.mesh.faces[f][c]];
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
            gpu.push_back(g);
        }
        }
    }
}

struct ArenaScene {
    std::vector<GpuPart> gpu;
    std::vector<Mat4> startPoints;
    std::vector<float> startFloorY;
    std::vector<bool> startHasFloor;
    std::vector<float> colVerts;           // collision proxies as a triangle soup, in draw space
    std::vector<std::uint32_t> colIdx;
};

static bool loadArenaScene(const std::string& arenaPath, const std::string& assets, Shader shader, ArenaScene& out) {
    unloadGpuParts(out.gpu);
    out.startPoints.clear();
    out.startFloorY.clear();
    out.startHasFloor.clear();
    out.colVerts.clear();
    out.colIdx.clear();
    if (arenaPath.empty() || arenaPath == "none") return true;
    GmfModel model;
    try {
        model = loadGmfFile(arenaPath);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "failed to load arena %s: %s\n", arenaPath.c_str(), e.what());
        return false;
    }
    const std::string modelDir = fs::path(arenaPath).parent_path().string();
    uploadGmfModel(model, modelDir, assets, shader, Mat4{}, out.gpu, nullptr, nullptr, &out.colVerts, &out.colIdx);
    for (const GmfObject& o : model.objects) {
        if (o.type == 21 && o.attachType == "startpoint") {
            out.startPoints.push_back(o.tm);
            float fy = o.tm.m[3][1];
            bool hasFloor = raycastFloorDown(model, o.tm.m[3][0], o.tm.m[3][1] + 0.5f, o.tm.m[3][2], fy);
            out.startFloorY.push_back(fy);
            out.startHasFloor.push_back(hasFloor);
        }
    }
    return true;
}

static bool loadBotScene(const std::string& botPath, const ComponentCatalog& catalog, const std::string& assets,
                         Shader shader, const ArenaScene& arena, int spawnIdx,
                         std::vector<GpuPart>& gpu, Bot& outBot, float& outChassisHeight, Vector3& outTarget,
                         Vector3& outHalf, float& outYaw) {
    Bot bot;
    AssembledBot assembled;
    try {
        bot = loadBotFile(botPath);
        assembled = assembleBot(bot, catalog, assets + "/Components");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "failed to load %s: %s\n", botPath.c_str(), e.what());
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
            for (const Vec3& v : bm.points) {
                if (v.y < botMinY) botMinY = v.y;
                bbMin = {std::min(bbMin.x, v.x), std::min(bbMin.y, v.y), std::min(bbMin.z, v.z)};
                bbMax = {std::max(bbMax.x, v.x), std::max(bbMax.y, v.y), std::max(bbMax.z, v.z)};
            }
            Mesh m = newMesh(static_cast<int>(bm.indices.size() / 3));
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
                    m.vertices[k * 3] = bm.points[v].x; m.vertices[k * 3 + 1] = bm.points[v].y; m.vertices[k * 3 + 2] = bm.points[v].z;
                    m.normals[k * 3] = bm.normals[v].x; m.normals[k * 3 + 1] = bm.normals[v].y; m.normals[k * 3 + 2] = bm.normals[v].z;
                    m.texcoords[k * 2] = bm.uvs[v * 2]; m.texcoords[k * 2 + 1] = bm.uvs[v * 2 + 1];
                }
            }
            UploadMesh(&m, false);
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
            gpu.push_back(g);
            partLocalWorlds.push_back(Mat4{});
            continue;
        }
        const std::string modelDir = fs::path(p.modelPath).parent_path().string();
        size_t before = gpu.size();
        uploadGmfModel(*p.model, modelDir, assets, shader, p.world, gpu, &botMinY, &p);
        for (size_t k = before; k < gpu.size(); ++k) partLocalWorlds.push_back(Mat4{});  // already baked into g.model.transform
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
        gpu[i].model.transform = toRaylib(local * noseTm * spawnTm);
    }

    outBot = std::move(bot);
    outChassisHeight = chassisHeight;
    outTarget = {spawnTm.m[3][0], baseFloorY + chassisHeight * 0.5f, -spawnTm.m[3][2]};
    outHalf = bbMax.x > bbMin.x ? Vector3{(bbMax.x - bbMin.x) * 0.5f, (bbMax.y - bbMin.y) * 0.5f, (bbMax.z - bbMin.z) * 0.5f}
                                : Vector3{0.3f, chassisHeight * 0.5f, 0.3f};
    outYaw = std::atan2(spawnTm.m[0][2], spawnTm.m[0][0]);
    return true;
}

// One of the four opponent slots of an arena.
struct Slot {
    int mode = 0;  // 0 empty, 1 random AI bot, 2 chosen bot
    std::string path;
    int spawn = 0;
    std::vector<GpuPart> gpu;
    Bot bot;
    float chassisHeight = 0.5f;
    Vector3 target{0, 0.25f, 0};
    Vector3 half{0.3f, 0.15f, 0.3f};  // chassis bounding half-extents, for the physics drop test
    float yaw = 0.f;
    bool loaded = false;
};

static bool uiButton(Rectangle r, const char* label, bool selected = false, bool enabled = true, int fontSize = 18) {
    const bool hov = enabled && CheckCollisionPointRec(GetMousePosition(), r);
    Color bg = !enabled ? Color{30, 34, 42, 200} : selected ? Color{50, 110, 190, 240} : hov ? Color{60, 80, 115, 240} : Color{38, 48, 66, 235};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.f, selected ? Color{140, 190, 255, 255} : Color{90, 105, 130, 255});
    const int tw = MeasureText(label, fontSize);
    DrawText(label, static_cast<int>(r.x + (r.width - tw) / 2), static_cast<int>(r.y + (r.height - fontSize) / 2), fontSize,
             enabled ? RAYWHITE : GRAY);
    return hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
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
    if (CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - static_cast<int>(GetMouseWheelMove()), 0, std::max(0, static_cast<int>(items.size()) - rows));
    if (items.empty()) drawTextOutlined("Nothing found", static_cast<int>(r.x) + 10, top + 6, 16, LIGHTGRAY);
    int clicked = -1;
    const int end = std::min(static_cast<int>(items.size()), scroll + rows);
    for (int i = scroll; i < end; ++i) {
        Rectangle row{r.x + 6, static_cast<float>(top + (i - scroll) * rowH), r.width - 12, static_cast<float>(rowH - 2)};
        const bool hov = CheckCollisionPointRec(mouse, row);
        if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
        else if (samePath(items[i].path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
        drawTextOutlined(fitText(items[i].label, static_cast<int>(row.width) - 12, 15).c_str(), static_cast<int>(row.x) + 6,
                         static_cast<int>(row.y) + 4, 15, hov ? WHITE : RAYWHITE);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) clicked = i;
    }
    return clicked;
}

// Bot picker grouped by team: logo, team name and catchphrase headers, then one row per robot.
static int uiBotList(Rectangle r, const char* title, const std::vector<BotEntry>& items, float& scroll, const std::string& current,
                     const std::string& assets, int anchorClass) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{18, 22, 28, 240});
    DrawRectangleLinesEx(r, 1.f, Color{90, 105, 130, 255});
    drawTextOutlined(title, static_cast<int>(r.x) + 10, static_cast<int>(r.y) + 8, 16, SKYBLUE);
    const float hdrH = 56.f, rowH = 30.f;
    const Rectangle view{r.x + 1, r.y + 34, r.width - 2, r.height - 36};
    float total = 0.f;
    for (size_t i = 0; i < items.size(); ++i) total += (i == 0 || items[i].team != items[i - 1].team) ? hdrH + rowH : rowH;
    if (CheckCollisionPointRec(mouse, r))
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
            const bool hov = CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, view);
            const bool mismatch = anchorClass >= 0 && e.cls != anchorClass;
            if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
            else if (samePath(e.path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
            const char* cn = className(e.cls);
            const int cw = MeasureText(cn, 14);
            drawTextOutlined(fitText(e.name.empty() ? e.label : e.name, static_cast<int>(row.width) - cw - 28, 17).c_str(),
                             static_cast<int>(row.x) + 8, static_cast<int>(row.y) + 5, 17, mismatch ? GRAY : WHITE);
            drawTextOutlined(cn, static_cast<int>(row.x + row.width) - cw - 8, static_cast<int>(row.y) + 7, 14, classColor(e.cls));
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
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, hit)) dragging = true;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = false;
        if (dragging) {
            const float t = std::clamp((mouse.y - track.y - thumbH * 0.5f) / (track.height - thumbH), 0.f, 1.f);
            scroll = t * maxScroll;
            clicked = -1;
        }
    }
    return clicked;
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

static std::string installsFile(const fs::path& exeDir) { return (exeDir / "ra2_viewer_installs.txt").string(); }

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

// Teams = highest TeamN folder under Teams (0-based, so N+1); components = sub-folders of Components.
static Install describeInstall(const fs::path& root) {
    Install in;
    in.path = root.string();
    std::error_code ec;
    int maxTeam = -1;
    for (const auto& e : fs::directory_iterator(root / "Teams", ec)) {
        if (!e.is_directory(ec)) continue;
        std::string n = e.path().filename().string();
        if (n.size() > 4 && (n.compare(0, 4, "Team") == 0 || n.compare(0, 4, "team") == 0) &&
            std::all_of(n.begin() + 4, n.end(), [](unsigned char c) { return std::isdigit(c); }))
            maxTeam = std::max(maxTeam, std::atoi(n.c_str() + 4));
    }
    in.teams = maxTeam + 1;
    for (const auto& e : fs::directory_iterator(root / "Components", ec))
        if (e.is_directory(ec)) ++in.components;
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
    InitWindow(960, 560, "RA2 viewer - choose a game folder");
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
        for (const char* name : {"ra2_viewer_data", "data"})
            if (fs::exists(d / name / "teams.tsv", ec)) return (d / name).string();
        fs::path p = d.parent_path();
        if (p == d) break;
        d = p;
    }
    return {};
}

// Shown when the game folder can't be found, instead of exiting silently.
static void showFatal(const std::string& line1, const std::string& line2) {
    InitWindow(900, 220, "RA2 viewer");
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
    std::string botPath, arenaPath, assets, data, shot;
    float shotDist = 0.f;
    float shotYaw = 35, shotPitch = 25;
    int spawnIdx = 0;
    bool noChassis = false, explicitBot = false, menuShot = false, chooseShot = false, meshesShot = false, overviewShot = false, ghostShot = false, fourShot = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--assets" && i + 1 < argc) assets = argv[++i];
        else if (a == "--data" && i + 1 < argc) data = argv[++i];
        else if (a == "--arena" && i + 1 < argc) arenaPath = argv[++i];
        else if (a == "--spawn" && i + 1 < argc) spawnIdx = std::max(0, std::atoi(argv[++i]) - 1);
        else if (a == "--nochassis") noChassis = true;
        else if (a == "--shot" && i + 1 < argc) shot = argv[++i];
        else if (a == "--yaw" && i + 1 < argc) shotYaw = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--pitch" && i + 1 < argc) shotPitch = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--dist" && i + 1 < argc) shotDist = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--ghost") ghostShot = true;  // draw the arena semi-transparent
        else if (a == "--four") fourShot = true;  // with a bot: fill all 4 slots (slot 1 = bot, rest random)
        else if (a == "--overview") overviewShot = true;  // with a bot + --shot: frame the whole arena
        else if (a == "--meshes") meshesShot = true;  // start with zones/collision meshes visible
        else if (a == "--menu") menuShot = true;  // with --shot: capture the match setup screen
        else if (a == "--choose") { menuShot = true; chooseShot = true; }  // ...with the bot picker open
        else { botPath = a; explicitBot = true; }
    }

    const fs::path exeDir = fs::path(GetApplicationDirectory());
    if (assets.empty()) {
        std::vector<std::string> autoFound;
        std::vector<Install> installs = findGameInstalls(exeDir, autoFound);
        if (installs.size() == 1 || (!installs.empty() && !shot.empty())) assets = installs[0].path;
        else if (installs.size() > 1) {
            assets = pickInstall(installs, autoFound, exeDir);
            if (assets.empty()) return 0;
        }
    }
    if (data.empty()) data = findDataDir(exeDir);
    if (assets.empty() || !looksLikeGameRoot(assets)) {
        showFatal("Couldn't find the Robot Arena 2 folder.",
                  "Put this program inside your Robot Arena 2 folder (or a sub-folder of it), or run it with --assets \"<folder>\".");
        return 1;
    }
    if (data.empty()) {
        showFatal("Couldn't find the ra2_viewer_data folder.", "Keep the ra2_viewer_data folder next to ra2_viewer.exe.");
        return 1;
    }

    ComponentCatalog catalog;
    catalog.loadTsv(data + "/component_models.tsv");
    catalog.loadAllCfz(assets);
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
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
    InitWindow(1280, 720, "RA2 viewer");
    SetTargetFPS(1000);
    Shader shader = LoadShaderFromMemory(kVs, kFs);
    shader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(shader, "matModel");
    shader.locs[SHADER_LOC_MATRIX_VIEW] = GetShaderLocation(shader, "matView");
    shader.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(shader, "colDiffuse");
    shader.locs[SHADER_LOC_MAP_DIFFUSE] = GetShaderLocation(shader, "texture0");
    shader.locs[SHADER_LOC_MAP_OCCLUSION] = GetShaderLocation(shader, "textureLm");
    int envLoc = GetShaderLocation(shader, "useEnvMap");
    int lmLoc = GetShaderLocation(shader, "useLightmap");
    int vcLoc = GetShaderLocation(shader, "useVertexColor");

    SetExitKey(KEY_NULL);
    ArenaScene arena;
    std::vector<BotEntry> aiBots = scanAiBots(assets), arenas = scanArenas(arenaPath, assets);
    if (arenaPath.empty() && !arenas.empty()) {
        arenaPath = arenas[0].path;
        for (const BotEntry& a : arenas) if (a.label.find("clawtop") != std::string::npos) { arenaPath = a.path; break; }
    }
    loadArenaScene(arenaPath, assets, shader, arena);

    Slot slots[4];
    std::mt19937 rng{std::random_device{}()};
    auto loadSlot = [&](int i) {
        Slot& s = slots[i];
        unloadGpuParts(s.gpu);
        s.loaded = false;
        if (s.mode == 0 || s.path.empty()) return;
        s.loaded = loadBotScene(s.path, catalog, assets, shader, arena, s.spawn, s.gpu, s.bot, s.chassisHeight, s.target, s.half, s.yaw);
    };
    // Random slots only draw from the weight class of the first filled slot before them.
    auto anchorClass = [&](int i) {
        for (int j = 0; j < i; ++j) if (slots[j].mode != 0 && !slots[j].path.empty()) return classOf(slots[j].path);
        return -1;
    };
    auto reroll = [&](int i) {
        if (aiBots.empty()) return;
        const int cls = anchorClass(i);
        std::vector<const BotEntry*> fresh, any;
        for (const BotEntry& b : aiBots) {
            if (cls >= 0 && b.cls != cls) continue;
            any.push_back(&b);
            bool dup = false;
            for (int j = 0; j < 4; ++j) if (j != i && slots[j].mode != 0 && slots[j].path == b.path) dup = true;
            if (!dup) fresh.push_back(&b);
        }
        const auto& pool = fresh.empty() ? any : fresh;
        if (!pool.empty()) slots[i].path = pool[rng() % pool.size()]->path;
    };
    auto refreshRandoms = [&]() {
        for (int i = 1; i < 4; ++i) {
            const int cls = anchorClass(i);
            if (slots[i].mode == 1 && cls >= 0 && classOf(slots[i].path) != cls) { reroll(i); loadSlot(i); }
        }
    };
    for (int i = 0; i < 4; ++i) slots[i].spawn = i;

    enum class Scr { Main, Setup, Match } screen = Scr::Main;
    enum class PickMode { None, Arena, Bot } pick = PickMode::None;
    int pickSlot = 0, pickScroll = 0;
    float botScroll = 0.f;
    bool quit = false;
    const bool direct = (explicitBot || !shot.empty()) && !menuShot;
    if (botPath.empty()) {
        if (aiBots.empty()) { CloseWindow(); return 1; }
        botPath = aiBots[0].path;
    }
    if (direct) {
        slots[0].mode = 2; slots[0].path = botPath; slots[0].spawn = spawnIdx;
        if (fourShot) {
            slots[0].spawn = 0;
            for (int i = 1; i < 4; ++i) { slots[i].mode = 1; reroll(i); loadSlot(i); }
        }
        loadSlot(0);
        if (!slots[0].loaded) { CloseWindow(); return 1; }
        screen = Scr::Match;
    } else {
        for (int i = 0; i < 2; ++i) { slots[i].mode = 1; reroll(i); loadSlot(i); }
        if (menuShot) screen = Scr::Setup;
        if (chooseShot) { pick = PickMode::Bot; pickSlot = 2; }
    }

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

    int focus = (direct && !overviewShot) ? 0 : -1;
    float yaw = shot.empty() ? 35.f : shotYaw, pitch = shot.empty() ? 25.f : shotPitch;
    float dist = focus >= 0 ? 3.4f : overviewDist;
    if (shotDist > 0.f) dist = shotDist;
    auto applyFocus = [&](int f) { focus = f; dist = f < 0 ? overviewDist : 3.4f; };
    auto setArena = [&](int idx) {
        if (arenas.empty()) return;
        idx = (idx % static_cast<int>(arenas.size()) + static_cast<int>(arenas.size())) % static_cast<int>(arenas.size());
        if (!loadArenaScene(arenas[idx].path, assets, shader, arena)) return;
        arenaPath = arenas[idx].path;
        for (int i = 0; i < 4; ++i) loadSlot(i);
        computeOverview();
        applyFocus(-1);
    };
    bool autoOrbit = shot.empty();
    bool showChassis = !noChassis;
    bool showMeshes = meshesShot;
    int frame = 0;
    while (!quit && !WindowShouldClose()) {
        float dt = GetFrameTime();
        const Vector2 mouse = GetMousePosition();
        const float H = static_cast<float>(GetScreenHeight());
        const Rectangle panel{16.f, 16.f, 440.f, H - 32.f};
        const Rectangle pickRect{panel.x + panel.width + 8.f, 16.f, 480.f, H - 32.f};
        const bool overUi = screen != Scr::Match && (CheckCollisionPointRec(mouse, panel) ||
                            (screen == Scr::Setup && pick != PickMode::None && CheckCollisionPointRec(mouse, pickRect)));
        const float wheel = GetMouseWheelMove();
        if (!overUi) {
            dist = std::clamp(dist - wheel * (focus < 0 ? 0.75f : 0.25f), 0.8f, 60.f);
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                Vector2 d = GetMouseDelta();
                yaw -= d.x * 0.4f; pitch = std::clamp(pitch + d.y * 0.4f, -10.f, 89.f);
                autoOrbit = false;
            }
        }
        if (IsKeyPressed(KEY_M)) showMeshes = !showMeshes;
        if (screen == Scr::Match) {
            if (IsKeyPressed(KEY_SPACE)) autoOrbit = !autoOrbit;
            if (IsKeyPressed(KEY_C)) showChassis = !showChassis;
            if (IsKeyPressed(KEY_ZERO)) applyFocus(-1);
            for (int i = 0; i < 4; ++i) if (IsKeyPressed(KEY_ONE + i) && slots[i].loaded) applyFocus(i);
            if (IsKeyPressed(KEY_ESCAPE)) { screen = Scr::Setup; applyFocus(-1); autoOrbit = true; pitch = 28.f; }
        } else {
            autoOrbit = true;
            if (screen == Scr::Setup && IsKeyPressed(KEY_ESCAPE)) {
                if (pick != PickMode::None) pick = PickMode::None; else screen = Scr::Main;
            }
        }
        if (autoOrbit) yaw += dt * 25.f;

        const Vector3 target = (focus >= 0 && slots[focus].loaded) ? slots[focus].target : overviewTarget;
        // Menu screens push the scene right so it isn't hidden behind the panel.
        const float shift = screen == Scr::Match ? 0.f : dist * 0.3f;
        float yr = yaw * DEG2RAD, pr = pitch * DEG2RAD;
        Vector3 camTarget = {target.x - std::cos(yr) * shift, target.y, target.z + std::sin(yr) * shift};
        Camera3D cam{};
        cam.target = camTarget;
        cam.position = {camTarget.x + dist * std::cos(pr) * std::sin(yr), camTarget.y + dist * std::sin(pr),
                        camTarget.z + dist * std::cos(pr) * std::cos(yr)};
        cam.up = {0, 1, 0}; cam.fovy = 45; cam.projection = CAMERA_PERSPECTIVE;

        auto setPartUniforms = [&](const GpuPart& g) {
            int ev = g.useEnvMap ? 1 : 0;
            int lm = g.useLightmap ? 1 : 0;
            int vc = g.useVertexColor ? 1 : 0;
            SetShaderValue(shader, envLoc, &ev, SHADER_UNIFORM_INT);
            SetShaderValue(shader, lmLoc, &lm, SHADER_UNIFORM_INT);
            SetShaderValue(shader, vcLoc, &vc, SHADER_UNIFORM_INT);
            if (g.twoSided) rlDisableBackfaceCulling();
            else { rlEnableBackfaceCulling(); rlSetCullFace(RL_CULL_FACE_BACK); }
        };
        auto drawList = [&](const std::vector<GpuPart>& list, bool translucent, bool filterChassis) {
            for (const GpuPart& g : list) {
                if (g.translucent == translucent && (g.kind == 0 || showMeshes) && (!filterChassis || showChassis || !g.isChassis)) {
                    setPartUniforms(g);
                    DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);  // RA2 is left-handed
                }
            }
        };

        BeginDrawing();
        ClearBackground(Color{28, 32, 40, 255});
        BeginMode3D(cam);
        rlEnableBackfaceCulling();
        rlSetCullFace(RL_CULL_FACE_BACK);
        if (arena.gpu.empty()) DrawGrid(20, 0.25f);
        if (!ghostShot) drawList(arena.gpu, false, false);
        for (const Slot& s : slots) drawList(s.gpu, false, true);
        BeginBlendMode(BLEND_ALPHA);
        rlDisableDepthMask();
        if (ghostShot) {
            for (const GpuPart& g : arena.gpu) {
                if (g.translucent || (g.kind != 0 && !showMeshes)) continue;
                setPartUniforms(g);
                DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, Color{255, 255, 255, 60});
            }
        }
        std::vector<const GpuPart*> trans;
        for (const GpuPart& g : arena.gpu) if (g.translucent && (g.kind == 0 || showMeshes)) trans.push_back(&g);
        for (const Slot& s : slots) for (const GpuPart& g : s.gpu) if (g.translucent && (g.kind == 0 || showMeshes) && (showChassis || !g.isChassis)) trans.push_back(&g);
        std::sort(trans.begin(), trans.end(), [&](const GpuPart* a, const GpuPart* b) {
            auto distSq = [&](const GpuPart* p) {
                float dx = p->model.transform.m12 - cam.position.x;
                float dy = p->model.transform.m13 - cam.position.y;
                float dz = -p->model.transform.m14 - cam.position.z;
                return dx * dx + dy * dy + dz * dz;
            };
            return distSq(a) > distSq(b);
        });
        for (const GpuPart* g : trans) {
            setPartUniforms(*g);
            DrawModelEx(g->model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
        }
        rlEnableBackfaceCulling();
        rlSetCullFace(RL_CULL_FACE_BACK);
        rlEnableDepthMask();
        EndBlendMode();
        EndMode3D();
        const float px = panel.x + 16.f, bw = panel.width - 32.f;
        auto drawPanel = [&]() {
            DrawRectangleRec(panel, Color{14, 18, 24, 225});
            DrawRectangleLinesEx(panel, 1.f, Color{90, 105, 130, 255});
        };
        if (screen == Scr::Main) {
            drawPanel();
            drawTextOutlined("ROBOT ARENA 2", static_cast<int>(px), 44, 42, GOLD);
            drawTextOutlined("Engine rebuild", static_cast<int>(px), 94, 18, LIGHTGRAY);
            float y = 170.f;
            if (uiButton({px, y, bw, 54}, "NEW MATCH", false, true, 26)) screen = Scr::Setup;
            y += 70.f;
            uiButton({px, y, bw, 54}, "BOT LAB (coming soon)", false, false, 20);
            y += 70.f;
            uiButton({px, y, bw, 54}, "OPTIONS (coming soon)", false, false, 20);
            if (uiButton({px, panel.y + panel.height - 70.f, bw, 54}, "QUIT", false, true, 26)) quit = true;
        } else if (screen == Scr::Setup) {
            drawPanel();
            drawTextOutlined("MATCH SETUP", static_cast<int>(px), 30, 30, GOLD);
            drawTextOutlined("Arena", static_cast<int>(px), 72, 16, SKYBLUE);
            int curArena = -1;
            for (size_t i = 0; i < arenas.size(); ++i) if (samePath(arenas[i].path, arenaPath)) { curArena = static_cast<int>(i); break; }
            const std::string arenaLabel = curArena >= 0 ? arenas[curArena].label : fs::path(arenaPath).filename().string();
            if (uiButton({px, 92, 36, 36}, "<", false, !arenas.empty())) setArena(curArena - 1);
            if (uiButton({px + 44, 92, bw - 88, 36}, fitText(arenaLabel, static_cast<int>(bw) - 104, 16).c_str(),
                         pick == PickMode::Arena, !arenas.empty(), 16)) {
                pick = pick == PickMode::Arena ? PickMode::None : PickMode::Arena; pickScroll = std::max(0, curArena - 4);
            }
            if (uiButton({px + bw - 36, 92, 36, 36}, ">", false, !arenas.empty())) setArena(curArena + 1);

            drawTextOutlined(TextFormat("Opponents (%zu start points in this arena)", arena.startPoints.size()), static_cast<int>(px), 142, 16, SKYBLUE);
            const float bw3 = (bw - 16.f) / 3.f;
            for (int i = 0; i < 4; ++i) {
                Slot& s = slots[i];
                const float sy = 168.f + i * 92.f;
                drawTextOutlined(TextFormat("SLOT %d", i + 1), static_cast<int>(px), static_cast<int>(sy), 16, WHITE);
                if (uiButton({px, sy + 22, bw3, 30}, "Empty", s.mode == 0, true, 16)) { s.mode = 0; s.path.clear(); loadSlot(i); }
                if (uiButton({px + bw3 + 8, sy + 22, bw3, 30}, "Random", s.mode == 1, true, 16)) { s.mode = 1; reroll(i); loadSlot(i); }
                if (uiButton({px + 2 * (bw3 + 8), sy + 22, bw3, 30}, "Choose...", s.mode == 2 || (pick == PickMode::Bot && pickSlot == i), true, 16)) {
                    pick = PickMode::Bot; pickSlot = i;
                }
                std::string info = s.mode == 0 ? "(empty)" : s.loaded ? s.bot.name + "  -  " + className(s.bot.weightClass) : "(failed to load)";
                if (s.mode == 1 && s.loaded) info = "Random: " + info;
                drawTextOutlined(fitText(info, static_cast<int>(bw), 16).c_str(), static_cast<int>(px), static_cast<int>(sy + 58), 16,
                                 s.loaded ? RAYWHITE : GRAY);
            }
            bool anyBot = false;
            for (const Slot& s : slots) anyBot = anyBot || s.loaded;
            if (uiButton({px, panel.y + panel.height - 100.f, bw, 38}, "START MATCH", false, anyBot, 22)) {
                screen = Scr::Match; applyFocus(-1); autoOrbit = true; pitch = 28.f; pick = PickMode::None;
            }
            if (uiButton({px, panel.y + panel.height - 54.f, bw, 38}, "BACK", false, true, 22)) { screen = Scr::Main; pick = PickMode::None; }

            if (pick == PickMode::Arena) {
                int c = uiPickList(pickRect, TextFormat("Arenas (%zu)", arenas.size()), arenas, pickScroll, arenaPath);
                if (c >= 0) { setArena(c); pick = PickMode::None; }
            } else if (pick == PickMode::Bot) {
                int c = uiBotList(pickRect, TextFormat("Choose bot for slot %d", pickSlot + 1), aiBots, botScroll,
                                  slots[pickSlot].path, assets, anchorClass(pickSlot));
                if (c >= 0) {
                    slots[pickSlot].mode = 2; slots[pickSlot].path = aiBots[c].path; loadSlot(pickSlot);
                    pick = PickMode::None;
                }
            }
            refreshRandoms();
        } else {
            std::string who;
            for (int i = 0; i < 4; ++i) if (slots[i].loaded) who += TextFormat("[%d] %s   ", i + 1, slots[i].bot.name.c_str());
            drawTextOutlined(who.c_str(), 12, 10, 18, RAYWHITE);
            drawTextOutlined("LMB: orbit   wheel: zoom   space: auto-orbit   C: chassis   M: show meshes   0: overview   1-4: focus bot   Esc: back", 12, 34, 16, LIGHTGRAY);
            drawTextOutlined(TextFormat("%d FPS", GetFPS()), 12, 58, 16, GREEN);
        }
        EndDrawing();

        if (!shot.empty() && ++frame == 4) {
            if (std::getenv("RA2_DBG")) for (GpuPart& g : slots[0].gpu) {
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
    CloseWindow();
    return 0;
}
