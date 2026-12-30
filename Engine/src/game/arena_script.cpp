#include "game/arena_script.hpp"

#include <pocketpy.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <utility>

#include "scene/bot_assembly.hpp"

namespace fs = std::filesystem;

namespace ra2::script {

namespace {

std::string toLowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string normalizeSlashLower(std::string s) {
    s = toLowerCopy(std::move(s));
    for (char& c : s) {
        if (c == '\\') c = '/';
    }
    return s;
}

std::string readFileText(const fs::path& p, bool* okOut = nullptr) {
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs) {
        if (okOut) *okOut = false;
        return {};
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    if (okOut) *okOut = true;
    return oss.str();
}

std::string expandLeadingTabs8(const std::string& line) {
    size_t i = 0;
    int col = 0;
    while (i < line.size()) {
        const char ch = line[i];
        if (ch == ' ') {
            ++col;
            ++i;
        } else if (ch == '\t') {
            col += 8 - (col % 8);
            ++i;
        } else {
            break;
        }
    }
    if (i == 0) return line;
    std::string out(static_cast<size_t>(col), ' ');
    out.append(line, i, line.size() - i);
    return out;
}

// Replace whole-identifier tokens outside string literals and # comments.
void replaceOutsideStringsAndComments(std::string& line,
                                       const char* target,
                                       const char* replacement) {
    const size_t tlen = std::strlen(target);
    const size_t rlen = std::strlen(replacement);
    bool inSq = false, inDq = false, inTsq = false, inTdq = false;
    bool escaped = false;
    for (size_t i = 0; i < line.size();) {
        const char c = line[i];
        if (inTsq || inTdq) {
            if (escaped) {
                escaped = false;
                ++i;
                continue;
            }
            if (c == '\\') {
                escaped = true;
                ++i;
                continue;
            }
            const char q = inTsq ? '\'' : '"';
            if (i + 2 < line.size() && c == q && line[i + 1] == q && line[i + 2] == q) {
                inTsq = inTdq = false;
                i += 3;
                continue;
            }
            ++i;
            continue;
        }
        if (inSq || inDq) {
            if (escaped) {
                escaped = false;
                ++i;
                continue;
            }
            if (c == '\\') {
                escaped = true;
                ++i;
                continue;
            }
            if ((inSq && c == '\'') || (inDq && c == '"')) {
                inSq = inDq = false;
            }
            ++i;
            continue;
        }
        if (c == '#') break;
        if (c == '\'' && i + 2 < line.size() && line[i + 1] == '\'' && line[i + 2] == '\'') {
            inTsq = true;
            i += 3;
            continue;
        }
        if (c == '"' && i + 2 < line.size() && line[i + 1] == '"' && line[i + 2] == '"') {
            inTdq = true;
            i += 3;
            continue;
        }
        if (c == '\'') {
            inSq = true;
            ++i;
            continue;
        }
        if (c == '"') {
            inDq = true;
            ++i;
            continue;
        }
        if (i + tlen <= line.size() && line.compare(i, tlen, target) == 0) {
            const auto isIdent = [](char ch) {
                return std::isalnum(static_cast<unsigned char>(ch)) || ch == '_';
            };
            const bool prevOk = (i == 0) || !isIdent(line[i - 1]);
            const bool nextOk = (i + tlen == line.size()) || !isIdent(line[i + tlen]);
            if (prevOk && nextOk) {
                line.replace(i, tlen, replacement);
                i += rlen;
                continue;
            }
        }
        ++i;
    }
}

// Find comment `#` offset on a single line (outside quotes).
size_t findLineCommentStart(const std::string& line) {
    bool inSq = false, inDq = false, esc = false;
    for (size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (inSq || inDq) {
            if (esc) { esc = false; continue; }
            if (c == '\\') { esc = true; continue; }
            if ((inSq && c == '\'') || (inDq && c == '"')) { inSq = inDq = false; }
            continue;
        }
        if (c == '#') return i;
        if (c == '\'') inSq = true;
        else if (c == '"') inDq = true;
    }
    return std::string::npos;
}

std::string rewritePy2PrintLine(const std::string& line) {
    size_t indentEnd = 0;
    while (indentEnd < line.size() && (line[indentEnd] == ' ' || line[indentEnd] == '\t')) ++indentEnd;
    if (line.compare(indentEnd, 5, "print") != 0) return line;
    const size_t afterPrint = indentEnd + 5;
    if (afterPrint < line.size() &&
        (std::isalnum(static_cast<unsigned char>(line[afterPrint])) || line[afterPrint] == '_')) {
        return line;
    }
    size_t ws = afterPrint;
    while (ws < line.size() && (line[ws] == ' ' || line[ws] == '\t')) ++ws;
    if (ws < line.size() && (line[ws] == '(' || line[ws] == '=')) return line;

    const size_t cmtPos = findLineCommentStart(line);
    const std::string codePart = (cmtPos == std::string::npos) ? line.substr(ws) : line.substr(ws, cmtPos - ws);
    std::string trimmed = codePart;
    while (!trimmed.empty() && (trimmed.back() == ' ' || trimmed.back() == '\t')) trimmed.pop_back();
    const std::string commentPart = (cmtPos == std::string::npos) ? std::string() : (" " + line.substr(cmtPos));
    if (trimmed.empty()) return line.substr(0, indentEnd) + "print()" + commentPart;
    if (trimmed.compare(0, 2, ">>") == 0) return line.substr(0, indentEnd) + "pass" + commentPart;
    return line.substr(0, indentEnd) + "print(" + trimmed + ")" + commentPart;
}

ra2::MaterialKind parseMaterialKind(const std::string& s) {
    const std::string low = toLowerCopy(s);
    if (low == "rubber") return ra2::MaterialKind::Rubber;
    if (low == "arenium") return ra2::MaterialKind::Arenium;
    return ra2::MaterialKind::Metal;
}

bool castFloat(py_Ref r, float& out) {
    py_f64 d = 0.0;
    if (!py_castfloat(r, &d)) return false;
    out = static_cast<float>(d);
    return true;
}

bool castInt(py_Ref r, int& out) {
    py_i64 v = 0;
    if (!py_castint(r, &v)) return false;
    out = static_cast<int>(v);
    return true;
}

bool parseVec3(py_Ref r, ScriptVec3& out) {
    if (py_istuple(r)) {
        if (py_tuple_len(r) < 3) {
            TypeError("expected 3-tuple");
            return false;
        }
        return castFloat(py_tuple_getitem(r, 0), out.x) &&
               castFloat(py_tuple_getitem(r, 1), out.y) &&
               castFloat(py_tuple_getitem(r, 2), out.z);
    }
    if (py_islist(r)) {
        if (py_list_len(r) < 3) {
            TypeError("expected 3-list");
            return false;
        }
        return castFloat(py_list_getitem(r, 0), out.x) &&
               castFloat(py_list_getitem(r, 1), out.y) &&
               castFloat(py_list_getitem(r, 2), out.z);
    }
    if (py_getattr(r, py_name("x"))) {
        if (!castFloat(py_retval(), out.x)) return false;
        if (!py_getattr(r, py_name("y")) || !castFloat(py_retval(), out.y)) return false;
        if (!py_getattr(r, py_name("z")) || !castFloat(py_retval(), out.z)) return false;
        return true;
    }
    py_clearexc(nullptr);
    TypeError("expected (x, y, z) tuple or vector3");
    return false;
}

struct JointHandleData {
    ra2::sim::PhysicsWorld::ConstraintId cid = -1;
};

struct EmitterHandleData {
    int idx = -1;
};

// Static Python source for support modules + plus.Arena base class.
constexpr const char* kPySupportPrelude = R"PY(
import math
import builtins

class _RA2TextFile:
    def __init__(self, path, mode="r"):
        self._lines = []
        self._pos = 0
        self._write_path = None
        if "w" in mode or "a" in mode:
            self._write_path = path
            return
        txt = builtins._ra2_read_text(path)
        if txt is None:
            raise OSError("cannot open file: " + str(path))
        self._lines = txt.splitlines(True)
    def readline(self):
        if self._pos >= len(self._lines):
            return ""
        s = self._lines[self._pos]
        self._pos += 1
        return s
    def readlines(self):
        out = self._lines[self._pos:]
        self._pos = len(self._lines)
        return out
    def read(self):
        out = "".join(self._lines[self._pos:])
        self._pos = len(self._lines)
        return out
    def write(self, s):
        return len(str(s))
    def close(self):
        pass
    def __enter__(self):
        return self
    def __exit__(self, *args):
        self.close()

def _ra2_open_file(path, mode="r"):
    return _RA2TextFile(path, mode)

builtins.file = _ra2_open_file
builtins.open = _ra2_open_file
builtins.IOError = OSError
)PY";

constexpr const char* kPyStringMod = R"PY(
def replace(s, old, new, count=-1):
    if count >= 0:
        return str(s).replace(old, new, count)
    return str(s).replace(old, new)

def split(s, sep=None, maxsplit=-1):
    if sep is None:
        return str(s).split()
    return str(s).split(sep, maxsplit)

def rjust(s, width, fillchar=" "):
    s = str(s)
    pad = int(width) - len(s)
    if pad <= 0:
        return s
    return (fillchar * pad) + s

def ljust(s, width, fillchar=" "):
    s = str(s)
    pad = int(width) - len(s)
    if pad <= 0:
        return s
    return s + (fillchar * pad)

def strip(s):
    return str(s).strip()

def lower(s):
    return str(s).lower()

def upper(s):
    return str(s).upper()

def join(words, sep=" "):
    return str(sep).join(words)

def find(s, sub, start=0):
    return str(s).find(sub, start)
)PY";

constexpr const char* kPyTypesMod = R"PY(
TupleType = tuple
ListType = list
IntType = int
FloatType = float
StringType = str
)PY";

constexpr const char* kPyOsMod = R"PY(
class _StatResult:
    def __init__(self):
        self.st_ctime = 0.0
        self.st_mtime = 0.0
        self.st_atime = 0.0
        self.st_size = 0

def stat(path):
    return _StatResult()
)PY";

constexpr const char* kPyGooeyMod = R"PY(
class _DummyWidget:
    def __init__(self, *args, **kwargs):
        pass
    def __getattr__(self, name):
        return lambda *a, **k: _DummyWidget()
    def __call__(self, *a, **k):
        return _DummyWidget()

def get(name):
    return _DummyWidget()

def __getattr__(name):
    return _DummyWidget()
)PY";

constexpr const char* kPyAIMod = R"PY(
import math

class vector3:
    def __init__(self, *args):
        if len(args) == 3:
            self.x, self.y, self.z = float(args[0]), float(args[1]), float(args[2])
        elif len(args) == 1:
            a = args[0]
            if isinstance(a, (tuple, list)):
                self.x, self.y, self.z = float(a[0]), float(a[1]), float(a[2])
            elif hasattr(a, "x"):
                self.x, self.y, self.z = float(a.x), float(a.y), float(a.z)
            else:
                self.y = 0.0
                self.x = math.sin(a)
                self.z = math.cos(a)
        else:
            self.x = self.y = self.z = 0.0
    def __add__(a, b):
        return vector3(a.x + b.x, a.y + b.y, a.z + b.z)
    def __sub__(a, b):
        return vector3(a.x - b.x, a.y - b.y, a.z - b.z)
    def __mul__(a, b):
        if isinstance(b, (int, float)):
            return vector3(a.x * b, a.y * b, a.z * b)
        return vector3(a.x * b.x, a.y * b.y, a.z * b.z)
    def __rmul__(a, b):
        return a.__mul__(b)
    def __truediv__(a, b):
        if isinstance(b, (int, float)):
            return vector3(a.x / b, a.y / b, a.z / b)
        return vector3(a.x / b.x, a.y / b.y, a.z / b.z)
    def length(self):
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)
    def dot(self, other):
        return self.x * other.x + self.y * other.y + self.z * other.z
    def normalize(self):
        l = self.length()
        if l > 1e-8:
            self.x /= l
            self.y /= l
            self.z /= l
        return self
    def asTuple(self):
        return (self.x, self.y, self.z)
    def __repr__(self):
        return str(self.asTuple())
    def move(self, angle, distance):
        d = vector3(math.sin(angle), 0.0, math.cos(angle))
        self.x += d.x * distance
        self.y += d.y * distance
        self.z += d.z * distance
        return self
)PY";

constexpr const char* kPyPlusArenaClasses = R"PY(
class ArenaDetail:
    def __init__(self, *args, **kwargs):
        pass

class Arena:
    def __init__(self, modelfile=""):
        self.bHazardsOn = False
        self.tickInterval = 0.25
        self.modelfile = modelfile

    def Activate(self, bOn):
        return True

    def HazardsOn(self, bOn):
        self.bHazardsOn = bool(bOn)
        return True

    def Tick(self):
        return True

    def ZoneEvent(self, direction, id, robot, chassis):
        return None

    def RegisterZone(self, name, id):
        _arena_register_zone(str(name), int(id))

    def GetRobotsInPhantom(self, name):
        return _arena_robots_in_zone(str(name))

    def AddPrismatic(self, b1, b2, ax, ay, az, lo, hi, initOff=0.0):
        return _arena_add_prismatic(str(b1), str(b2), float(ax), float(ay), float(az),
                                    float(lo), float(hi), float(initOff))

    def GetHinge(self, name):
        return _arena_get_hinge(str(name))

    def SetPinned(self, name, pinned):
        _arena_set_pinned(str(name), bool(pinned))

    def SetActive(self, name, active):
        _arena_set_active(str(name), bool(active))

    def SetSubMaterial(self, name, mat, scale=0.5):
        _arena_set_submaterial(str(name), str(mat), float(scale), "")

    def SetSubMaterialSound(self, name, mat, scale, wav):
        _arena_set_submaterial(str(name), str(mat), float(scale), str(wav))

    def CreateLightning(self, id, p1, p2):
        _arena_create_lightning(int(id), p1, p2)

    def SetLightningVisible(self, id, vis):
        _arena_set_lightning_visible(int(id), bool(vis))

    def SetLightningStartEnd(self, id, p1, p2):
        _arena_set_lightning_pts(int(id), p1, p2)

    def AddXtra(self, *args):
        name = str(args[0]) if len(args) > 0 else ""
        modelfile = str(args[1]) if len(args) > 1 else ""
        mat = str(args[2]) if len(args) > 2 else "metal"
        _arena_add_xtra(name, modelfile, mat, "")

    def AddXtraSound(self, *args):
        name = str(args[0]) if len(args) > 0 else ""
        modelfile = str(args[1]) if len(args) > 1 else ""
        mat = str(args[2]) if len(args) > 2 else "metal"
        wav = str(args[3]) if len(args) > 3 else ""
        _arena_add_xtra(name, modelfile, mat, wav)

    def RemoveXtra(self, *args):
        name = str(args[0]) if len(args) > 0 else ""
        _arena_remove_xtra(name)

    def AddStaticCamera(self, *args):
        pass

    def AddWatchCamera(self, *args):
        pass

    def AddCollisionLine(self, *args):
        pass

    def AddPOV(self, *args):
        pass

    def SetShadowSource(self, *args):
        pass

    def AddShadowTriangle(self, *args):
        pass

    def AddShadowReceivers(self):
        pass

    def IsMapLoaded(self):
        return True

    def SetMapSize(self, *args):
        pass

    def SetMapExtent(self, *args):
        pass

    def SetMapResolution(self, *args):
        pass

    def SetMapAltitude(self, *args):
        pass

    def GetMapResolution(self):
        return 1.0

    def GetMapAltitude(self):
        return 0.0

    def SetMapWall(self, *args):
        pass

    def SetMapHazard(self, *args):
        pass

    def SetMapHazardHeight(self, *args):
        pass

    def SetMapEmpty(self, *args):
        pass

    def SetMapHeight(self, *args):
        pass

    def GetMapHeight(self, *args):
        return 0

    def SetMapHazardsOn(self, *args):
        pass

    def IsMapWall(self, *args):
        return False

    def IsMapHazard(self, *args):
        return False

    def IsMapEmpty(self, *args):
        return True
)PY";

}  // namespace

struct ArenaScriptRuntime::Impl {
    ArenaScriptHost* host = nullptr;
    bool loaded = false;
    bool activated = false;
    std::string modName;
    std::string lastErr;
    float tickAccum = 0.f;
    float tickInterval = 0.25f;
    int ticks = 0;

    py_Type tpPrismatic = 0;
    py_Type tpHinge = 0;
    py_Type tpEmitter = 0;

    std::vector<ScriptEmitterState> emitterStates;
    std::vector<ScriptLightningState> lightningStates;

    static bool ensureVmInitialized() {
        static bool s_inited = false;
        if (!s_inited) {
            py_initialize();
            s_inited = true;
        }
        return true;
    }

    static Impl* ctx() { return static_cast<Impl*>(py_getvmctx()); }

    static char* importCallback(const char* path, int* dataSize) {
        Impl* self = ctx();
        if (!self || !self->host || !path) return nullptr;
        std::string req = path;
        for (char& c : req) {
            if (c == '\\') c = '/';
        }

        auto tryRead = [&](const fs::path& full) -> std::string {
            bool ok = false;
            std::string raw = readFileText(full, &ok);
            if (!ok) return {};
            return preprocessPy2To3(raw);
        };

        std::string loadedSrc;
        // 1) Try direct asset lookup (`Arenas/__init__.py` etc.)
        const std::string resolvedDirect = self->host->resolveAssetPath(req);
        if (!resolvedDirect.empty()) {
            loadedSrc = tryRead(fs::path(resolvedDirect));
        }
        // 2) Try search roots (`<root>/<req>` then Python 2 implicit `<root>/Arenas/<req>`)
        if (loadedSrc.empty()) {
            for (const std::string& root : self->host->moduleSearchRoots()) {
                if (root.empty()) continue;
                const fs::path p1 = fs::path(root) / req;
                if (fs::is_regular_file(p1)) {
                    loadedSrc = tryRead(p1);
                    if (!loadedSrc.empty()) break;
                }
                const fs::path p2 = fs::path(root) / "Arenas" / req;
                if (fs::is_regular_file(p2)) {
                    loadedSrc = tryRead(p2);
                    if (!loadedSrc.empty()) break;
                }
            }
        }
        if (loadedSrc.empty()) {
            const std::string lowReq = toLowerCopy(req);
            if (lowReq == "practice.py" || lowReq == "arenas/practice.py") {
                loadedSrc = "# Practice.py absent in stock extract\n";
            }
        }
        if (loadedSrc.empty()) return nullptr;

        char* buf = static_cast<char*>(py_malloc(loadedSrc.size() + 1));
        std::memcpy(buf, loadedSrc.data(), loadedSrc.size());
        buf[loadedSrc.size()] = '\0';
        if (dataSize) *dataSize = static_cast<int>(loadedSrc.size());
        return buf;
    }

    static void printNoop(const char* text) { (void)text; }
    static void flushNoop() {}

    static bool pyReadTextFile(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        PY_CHECK_ARG_TYPE(0, tp_str);
        const char* rel = py_tostr(py_arg(0));
        Impl* self = ctx();
        if (!self || !self->host) {
            py_newnone(py_retval());
            return true;
        }
        std::string full = self->host->resolveAssetPath(rel);
        if (full.empty() || !fs::is_regular_file(full)) {
            py_newnone(py_retval());
            return true;
        }
        bool ok = false;
        std::string txt = readFileText(full, &ok);
        if (!ok) {
            py_newnone(py_retval());
            return true;
        }
        py_newstr(py_retval(), txt.c_str());
        return true;
    }

    // ---- PrismaticController methods ----
    static bool prismLock(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setPrismaticLock(d->cid, py_bool(py_arg(1)) == 1);
        py_newnone(py_retval());
        return true;
    }
    static bool prismSetAutoLock(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setPrismaticAutoLock(d->cid, py_bool(py_arg(1)) == 1);
        py_newnone(py_retval());
        return true;
    }
    static bool prismSetPower(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        float maxVel = 0.f, gain = 0.f;
        if (!castFloat(py_arg(1), maxVel) || !castFloat(py_arg(2), gain)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setPrismaticPower(d->cid, maxVel, gain);
        py_newnone(py_retval());
        return true;
    }
    static bool prismSetDir(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        int dir = 0;
        if (!castInt(py_arg(1), dir)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setPrismaticDirection(d->cid, dir);
        py_newnone(py_retval());
        return true;
    }
    static bool prismApplyForce(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        float f = 0.f;
        if (!castFloat(py_arg(1), f)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->applyPrismaticForce(d->cid, f);
        py_newnone(py_retval());
        return true;
    }

    // ---- HingeController methods ----
    static bool hingeLock(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setHingeLock(d->cid, py_bool(py_arg(1)) == 1);
        py_newnone(py_retval());
        return true;
    }
    static bool hingeSetAutoLocks(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) {
            self->host->setHingeAutoLocks(d->cid, py_bool(py_arg(1)) == 1, py_bool(py_arg(2)) == 1);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool hingeSetPower(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        float maxVel = 0.f, gain = 0.f;
        if (!castFloat(py_arg(1), maxVel) || !castFloat(py_arg(2), gain)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setHingePower(d->cid, maxVel, gain);
        py_newnone(py_retval());
        return true;
    }
    static bool hingeSetDir(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        int dir = 0;
        if (!castInt(py_arg(1), dir)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setHingeDirection(d->cid, dir);
        py_newnone(py_retval());
        return true;
    }
    static bool hingeSetLimits(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        float lo = 0.f, hi = 0.f;
        if (!castFloat(py_arg(1), lo) || !castFloat(py_arg(2), hi)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->setHingeLimits(d->cid, lo, hi);
        py_newnone(py_retval());
        return true;
    }
    static bool hingeApplyTorque(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<JointHandleData*>(py_touserdata(py_arg(0)));
        float t = 0.f;
        if (!castFloat(py_arg(1), t)) return false;
        Impl* self = ctx();
        if (self && self->host && d->cid >= 0) self->host->applyHingeTorque(d->cid, t);
        py_newnone(py_retval());
        return true;
    }

    // ---- ParticleEmitter ----
    static bool emitterSetEmitting(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        auto* d = static_cast<EmitterHandleData*>(py_touserdata(py_arg(0)));
        Impl* self = ctx();
        if (self && d->idx >= 0 && d->idx < static_cast<int>(self->emitterStates.size())) {
            self->emitterStates[d->idx].emitting = (py_bool(py_arg(1)) == 1);
        }
        py_newnone(py_retval());
        return true;
    }

    // ---- plus module native functions ----
    static bool plusCreateSound(int argc, py_Ref argv) {
        if (argc < 3) return TypeError("createSound expected 3 args");
        PY_CHECK_ARG_TYPE(0, tp_str);
        const bool threeD = (py_bool(py_arg(1)) == 1);
        ScriptVec3 pos{};
        if (!parseVec3(py_arg(2), pos)) return false;
        Impl* self = ctx();
        const int h = (self && self->host) ? self->host->createSound(py_tostr(py_arg(0)), threeD, ra2PointToPhys(pos)) : 0;
        py_newint(py_retval(), h);
        return true;
    }
    static bool plusPlaySound(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int h = 0;
        if (castInt(py_arg(0), h)) {
            if (Impl* self = ctx(); self && self->host) self->host->playSound(h);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusLoopSound(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int h = 0;
        if (castInt(py_arg(0), h)) {
            if (Impl* self = ctx(); self && self->host) self->host->loopSound(h);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusStopSound(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int h = 0;
        if (castInt(py_arg(0), h)) {
            if (Impl* self = ctx(); self && self->host) self->host->stopSound(h);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusRemoveSound(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int h = 0;
        if (castInt(py_arg(0), h)) {
            if (Impl* self = ctx(); self && self->host) self->host->removeSound(h);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusFadeInToLoop(int argc, py_Ref argv) {
        if (argc < 3) { py_newnone(py_retval()); return true; }
        int h = 0, vol = 0, ms = 0;
        if (castInt(py_arg(0), h) && castInt(py_arg(1), vol) && castInt(py_arg(2), ms)) {
            if (Impl* self = ctx(); self && self->host) self->host->fadeInSound(h, vol, ms);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusFadeOutLoop(int argc, py_Ref argv) {
        if (argc < 2) { py_newnone(py_retval()); return true; }
        int h = 0, ms = 0;
        if (castInt(py_arg(0), h) && castInt(py_arg(1), ms)) {
            if (Impl* self = ctx(); self && self->host) self->host->fadeOutSound(h, ms);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusSetVolume(int argc, py_Ref argv) {
        if (argc < 3) { py_newnone(py_retval()); return true; }
        int h = 0, vol = 0, ms = 0;
        if (castInt(py_arg(0), h) && castInt(py_arg(1), vol) && castInt(py_arg(2), ms)) {
            if (Impl* self = ctx(); self && self->host) self->host->setSoundVolume(h, vol, ms);
        } else {
            py_clearexc(nullptr);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusNoopNone(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        py_newnone(py_retval());
        return true;
    }
    static bool plusNoopFalse(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        py_newbool(py_retval(), false);
        return true;
    }
    static bool plusNoopZero(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        py_newfloat(py_retval(), 0.0);
        return true;
    }

    static bool plusGetPlayers(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        Impl* self = ctx();
        std::vector<int> players = (self && self->host) ? self->host->getActivePlayers() : std::vector<int>{};
        py_ObjectRef slots = py_newtuple(py_retval(), static_cast<int>(players.size()));
        for (size_t i = 0; i < players.size(); ++i) {
            py_newint(&slots[i], players[i]);
        }
        return true;
    }
    static bool plusIsMatchOver(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        Impl* self = ctx();
        py_newbool(py_retval(), self && self->host && self->host->isMatchOver());
        return true;
    }
    static bool plusIsMatchPaused(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        Impl* self = ctx();
        py_newbool(py_retval(), self && self->host && self->host->isMatchPaused());
        return true;
    }
    static bool plusIsEliminated(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        Impl* self = ctx();
        py_newbool(py_retval(), !self || !self->host || self->host->isEliminated(bot));
        return true;
    }
    static bool plusIsDefeated(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        Impl* self = ctx();
        py_newbool(py_retval(), !self || !self->host || self->host->isDefeated(bot));
        return true;
    }
    static bool plusEliminatePlayer(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        if (Impl* self = ctx(); self && self->host) self->host->eliminatePlayer(bot);
        py_newnone(py_retval());
        return true;
    }
    static bool plusAddPoints(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        int bot = 0, pts = 0;
        if (!castInt(py_arg(0), bot) || !castInt(py_arg(1), pts)) return false;
        if (Impl* self = ctx(); self && self->host) self->host->addPoints(bot, pts);
        py_newnone(py_retval());
        return true;
    }
    static bool plusGetLocation(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        Impl* self = ctx();
        const ScriptVec3 r = (self && self->host) ? physPointToRa2(self->host->getBotLocationPhys(bot)) : ScriptVec3{};
        py_ObjectRef slots = py_newtuple(py_retval(), 3);
        py_newfloat(&slots[0], r.x);
        py_newfloat(&slots[1], r.y);
        py_newfloat(&slots[2], r.z);
        return true;
    }
    static bool plusGetWeight(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        Impl* self = ctx();
        py_newfloat(py_retval(), (self && self->host) ? self->host->getBotWeightKg(bot) : 0.0);
        return true;
    }
    static bool plusGetHealth(int argc, py_Ref argv) {
        if (argc < 1) return TypeError("getHealth expected 1 or 2 args");
        int bot = 0, comp = 0;
        if (!castInt(py_arg(0), bot)) return false;
        if (argc >= 2 && !castInt(py_arg(1), comp)) return false;
        Impl* self = ctx();
        py_newfloat(py_retval(), (self && self->host) ? self->host->getBotCompHealthRatio(bot, comp) : 1.0);
        return true;
    }
    static bool plusGetGameType(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        Impl* self = ctx();
        const std::string gt = (self && self->host) ? self->host->getGameTypeName() : "DEATHMATCH";
        py_newstr(py_retval(), gt.c_str());
        return true;
    }
    static bool plusGetHeading(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        int bot = 0;
        if (!castInt(py_arg(0), bot)) return false;
        Impl* self = ctx();
        py_newfloat(py_retval(), (self && self->host) ? self->host->getBotHeadingRad(bot) : 0.0);
        return true;
    }
    static bool plusGetDirection(int argc, py_Ref argv) {
        return plusGetHeading(argc, argv);
    }
    static bool plusGetTimeElapsed(int argc, py_Ref argv) {
        (void)argc; (void)argv;
        Impl* self = ctx();
        py_newfloat(py_retval(), (self && self->host) ? self->host->getTimeElapsedSec() : 0.0);
        return true;
    }
    static bool plusDamage(int argc, py_Ref argv) {
        PY_CHECK_ARGC(4);
        int bot = 0, comp = 0;
        float dmg = 0.f;
        ScriptVec3 hit{};
        if (!castInt(py_arg(0), bot) || !castInt(py_arg(1), comp) ||
            !castFloat(py_arg(2), dmg) || !parseVec3(py_arg(3), hit)) {
            return false;
        }
        if (Impl* self = ctx(); self && self->host) {
            self->host->applyBotDamage(bot, comp, dmg, ra2PointToPhys(hit));
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusForce(int argc, py_Ref argv) {
        PY_CHECK_ARGC(4);
        int bot = 0;
        ScriptVec3 f{};
        if (!castInt(py_arg(0), bot) || !castFloat(py_arg(1), f.x) ||
            !castFloat(py_arg(2), f.y) || !castFloat(py_arg(3), f.z)) {
            return false;
        }
        if (Impl* self = ctx(); self && self->host) {
            self->host->applyBotForce(bot, ra2PointToPhys(f));
        }
        py_newnone(py_retval());
        return true;
    }
    static bool plusZap(int argc, py_Ref argv) {
        if (argc < 2) return TypeError("zap expected 2 or 3 args");
        int bot = 0, count = 10;
        float dur = 3.0f;
        if (!castInt(py_arg(0), bot) || !castInt(py_arg(1), count)) return false;
        if (argc >= 3 && !castFloat(py_arg(2), dur)) return false;
        if (Impl* self = ctx(); self && self->host) self->host->applyBotZap(bot, count, dur);
        py_newnone(py_retval());
        return true;
    }
    static bool plusRayTest(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        ScriptVec3 p0{}, p1{};
        if (!parseVec3(py_arg(0), p0) || !parseVec3(py_arg(1), p1)) return false;
        int hitBot = -1, hitComp = -1;
        ra2::sim::V3 hitPhys{};
        Impl* self = ctx();
        if (self && self->host && self->host->raycastBots(ra2PointToPhys(p0), ra2PointToPhys(p1), hitBot, hitComp, hitPhys)) {
            const ScriptVec3 hitRa2 = physPointToRa2(hitPhys);
            py_ObjectRef slots = py_newtuple(py_retval(), 5);
            py_newint(&slots[0], hitBot);
            py_newint(&slots[1], hitComp);
            py_newfloat(&slots[2], hitRa2.x);
            py_newfloat(&slots[3], hitRa2.y);
            py_newfloat(&slots[4], hitRa2.z);
        } else {
            py_ObjectRef slots = py_newtuple(py_retval(), 5);
            py_newint(&slots[0], -1);
            py_newint(&slots[1], -1);
            py_newfloat(&slots[2], 0.0);
            py_newfloat(&slots[3], 0.0);
            py_newfloat(&slots[4], 0.0);
        }
        return true;
    }
    static bool plusAddParticleEmitter(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        ScriptVec3 pos{}, vel{}, var{};
        if (!parseVec3(py_arg(0), pos) || !parseVec3(py_arg(1), vel) || !parseVec3(py_arg(2), var)) {
            return false;
        }
        Impl* self = ctx();
        int idx = -1;
        if (self) {
            idx = static_cast<int>(self->emitterStates.size());
            self->emitterStates.push_back({idx, pos, vel, var, false});
        }
        auto* ud = static_cast<EmitterHandleData*>(py_newobject(py_retval(), self->tpEmitter, 0, sizeof(EmitterHandleData)));
        ud->idx = idx;
        return true;
    }

    // ---- Internal Arena bridge functions ----
    static bool arenaRegisterZone(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        PY_CHECK_ARG_TYPE(0, tp_str);
        int cbId = 0;
        if (!castInt(py_arg(1), cbId)) return false;
        if (Impl* self = ctx(); self && self->host) self->host->registerZoneCallback(py_tostr(py_arg(0)), cbId);
        py_newnone(py_retval());
        return true;
    }
    static bool arenaRobotsInZone(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        PY_CHECK_ARG_TYPE(0, tp_str);
        Impl* self = ctx();
        std::vector<int> bots = (self && self->host) ? self->host->getRobotsInZone(py_tostr(py_arg(0))) : std::vector<int>{};
        py_ObjectRef slots = py_newtuple(py_retval(), static_cast<int>(bots.size()));
        for (size_t i = 0; i < bots.size(); ++i) {
            py_newint(&slots[i], bots[i]);
        }
        return true;
    }
    static bool arenaAddPrismatic(int argc, py_Ref argv) {
        PY_CHECK_ARGC(8);
        PY_CHECK_ARG_TYPE(0, tp_str);
        PY_CHECK_ARG_TYPE(1, tp_str);
        ScriptVec3 ax{};
        float lo = 0.f, hi = 0.f, initOff = 0.f;
        if (!castFloat(py_arg(2), ax.x) || !castFloat(py_arg(3), ax.y) || !castFloat(py_arg(4), ax.z) ||
            !castFloat(py_arg(5), lo) || !castFloat(py_arg(6), hi) || !castFloat(py_arg(7), initOff)) {
            return false;
        }
        Impl* self = ctx();
        ra2::sim::PhysicsWorld::ConstraintId cid = -1;
        if (self && self->host) {
            cid = self->host->createArenaPrismatic(
                py_tostr(py_arg(0)), py_tostr(py_arg(1)), ra2PointToPhys(ax), lo, hi, initOff);
        }
        auto* ud = static_cast<JointHandleData*>(py_newobject(py_retval(), self->tpPrismatic, 0, sizeof(JointHandleData)));
        ud->cid = cid;
        return true;
    }
    static bool arenaGetHinge(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        PY_CHECK_ARG_TYPE(0, tp_str);
        Impl* self = ctx();
        ra2::sim::PhysicsWorld::ConstraintId cid = -1;
        if (self && self->host) cid = self->host->getOrCreateArenaHinge(py_tostr(py_arg(0)));
        auto* ud = static_cast<JointHandleData*>(py_newobject(py_retval(), self->tpHinge, 0, sizeof(JointHandleData)));
        ud->cid = cid;
        return true;
    }
    static bool arenaSetPinned(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        PY_CHECK_ARG_TYPE(0, tp_str);
        Impl* self = ctx();
        if (self && self->host) {
            const ra2::sim::BodyId bid = self->host->findArenaBody(py_tostr(py_arg(0)));
            if (bid != ra2::sim::kInvalidBody) self->host->setBodyPinned(bid, py_bool(py_arg(1)) == 1);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaSetActive(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        PY_CHECK_ARG_TYPE(0, tp_str);
        Impl* self = ctx();
        if (self && self->host) {
            const ra2::sim::BodyId bid = self->host->findArenaBody(py_tostr(py_arg(0)));
            if (bid != ra2::sim::kInvalidBody) self->host->setBodyActive(bid, py_bool(py_arg(1)) == 1);
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaSetSubMaterial(int argc, py_Ref argv) {
        PY_CHECK_ARGC(4);
        PY_CHECK_ARG_TYPE(0, tp_str);
        PY_CHECK_ARG_TYPE(1, tp_str);
        PY_CHECK_ARG_TYPE(3, tp_str);
        float scale = 0.5f;
        if (!castFloat(py_arg(2), scale)) return false;
        Impl* self = ctx();
        if (self && self->host) {
            ra2::sim::PhysicsWorld::ArenaSubMaterial mat;
            mat.hasOverride = true;
            mat.materialKind = static_cast<int>(parseMaterialKind(py_tostr(py_arg(1))));
            mat.damageScale = scale;
            const char* wav = py_tostr(py_arg(3));
            if (wav && wav[0] != '\0') mat.soundTag = self->host->registerSoundTag(wav);
            const std::string targetName = py_tostr(py_arg(0));
            const ra2::sim::BodyId bid = self->host->findArenaBody(targetName);
            if (bid != ra2::sim::kInvalidBody) {
                self->host->setBodySubMaterial(bid, mat);
            } else {
                const std::string low = toLowerCopy(targetName);
                if (low == "floor" || low == "ufloor" || low.find("arena") != std::string::npos ||
                    low.find("wall") != std::string::npos || low.find("zone") != std::string::npos) {
                    self->host->setStaticSubMaterial(mat);
                }
            }
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaCreateLightning(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        int id = 0;
        ScriptVec3 p1{}, p2{};
        if (!castInt(py_arg(0), id) || !parseVec3(py_arg(1), p1) || !parseVec3(py_arg(2), p2)) return false;
        Impl* self = ctx();
        if (self) {
            auto it = std::find_if(self->lightningStates.begin(), self->lightningStates.end(),
                                   [id](const ScriptLightningState& s) { return s.id == id; });
            if (it == self->lightningStates.end()) {
                self->lightningStates.push_back({id, p1, p2, true});
            } else {
                it->start = p1;
                it->end = p2;
                it->visible = true;
            }
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaSetLightningVisible(int argc, py_Ref argv) {
        PY_CHECK_ARGC(2);
        int id = 0;
        if (!castInt(py_arg(0), id)) return false;
        Impl* self = ctx();
        if (self) {
            const bool vis = (py_bool(py_arg(1)) == 1);
            for (auto& s : self->lightningStates) {
                if (s.id == id) { s.visible = vis; break; }
            }
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaSetLightningPts(int argc, py_Ref argv) {
        PY_CHECK_ARGC(3);
        int id = 0;
        ScriptVec3 p1{}, p2{};
        if (!castInt(py_arg(0), id) || !parseVec3(py_arg(1), p1) || !parseVec3(py_arg(2), p2)) return false;
        Impl* self = ctx();
        if (self) {
            for (auto& s : self->lightningStates) {
                if (s.id == id) { s.start = p1; s.end = p2; break; }
            }
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaAddXtra(int argc, py_Ref argv) {
        PY_CHECK_ARGC(4);
        PY_CHECK_ARG_TYPE(0, tp_str);
        PY_CHECK_ARG_TYPE(1, tp_str);
        PY_CHECK_ARG_TYPE(2, tp_str);
        PY_CHECK_ARG_TYPE(3, tp_str);
        if (Impl* self = ctx(); self && self->host) {
            self->host->addArenaXtra(py_tostr(py_arg(0)), py_tostr(py_arg(1)),
                                     py_tostr(py_arg(2)), py_tostr(py_arg(3)));
        }
        py_newnone(py_retval());
        return true;
    }
    static bool arenaRemoveXtra(int argc, py_Ref argv) {
        PY_CHECK_ARGC(1);
        PY_CHECK_ARG_TYPE(0, tp_str);
        if (Impl* self = ctx(); self && self->host) {
            self->host->removeArenaXtra(py_tostr(py_arg(0)));
        }
        py_newnone(py_retval());
        return true;
    }

    bool recordExc(const char* stage) {
        if (py_checkexc()) {
            char* txt = py_formatexc();
            lastErr = std::string(stage) + ": " + (txt ? txt : "python error");
            if (txt) py_free(txt);
            py_clearexc(nullptr);
        } else {
            lastErr = std::string(stage) + ": failed";
        }
        return false;
    }

    bool setupVmBindings() {
        ensureVmInitialized();
        py_resetvm();
        py_setvmctx(this);

        py_Callbacks* cb = py_callbacks();
        cb->importfile = &Impl::importCallback;
        cb->print = &Impl::printNoop;
        cb->flush = &Impl::flushNoop;

        // Builtin file/open resolver
        py_GlobalRef builtinsMod = py_getmodule("builtins");
        py_bindfunc(builtinsMod, "_ra2_read_text", &Impl::pyReadTextFile);
        if (!py_exec(kPySupportPrelude, "<ra2_prelude>", EXEC_MODE, nullptr)) return recordExc("prelude");

        // Auxiliary Python 2 support modules
        py_GlobalRef modString = py_newmodule("string");
        if (!py_exec(kPyStringMod, "string.py", EXEC_MODE, modString)) return recordExc("string");
        py_GlobalRef modTypes = py_newmodule("types");
        if (!py_exec(kPyTypesMod, "types.py", EXEC_MODE, modTypes)) return recordExc("types");
        py_GlobalRef modOs = py_newmodule("os");
        if (!py_exec(kPyOsMod, "os.py", EXEC_MODE, modOs)) return recordExc("os");
        py_GlobalRef modGooey = py_newmodule("Gooey");
        if (!py_exec(kPyGooeyMod, "Gooey.py", EXEC_MODE, modGooey)) return recordExc("Gooey");
        py_GlobalRef modAI = py_newmodule("AI");
        if (!py_exec(kPyAIMod, "AI/__init__.py", EXEC_MODE, modAI)) return recordExc("AI");

        // Native plus module
        py_GlobalRef modPlus = py_newmodule("plus");

        tpPrismatic = py_newtype("PrismaticController", tp_object, modPlus, nullptr);
        py_bindmethod(tpPrismatic, "Lock", &Impl::prismLock);
        py_bindmethod(tpPrismatic, "SetAutoLock", &Impl::prismSetAutoLock);
        py_bindmethod(tpPrismatic, "SetPowerSettings", &Impl::prismSetPower);
        py_bindmethod(tpPrismatic, "SetDirection", &Impl::prismSetDir);
        py_bindmethod(tpPrismatic, "ApplyForce", &Impl::prismApplyForce);

        tpHinge = py_newtype("HingeController", tp_object, modPlus, nullptr);
        py_bindmethod(tpHinge, "Lock", &Impl::hingeLock);
        py_bindmethod(tpHinge, "SetAutoLocks", &Impl::hingeSetAutoLocks);
        py_bindmethod(tpHinge, "SetPowerSettings", &Impl::hingeSetPower);
        py_bindmethod(tpHinge, "SetDirection", &Impl::hingeSetDir);
        py_bindmethod(tpHinge, "SetLimits", &Impl::hingeSetLimits);
        py_bindmethod(tpHinge, "ApplyTorque", &Impl::hingeApplyTorque);

        tpEmitter = py_newtype("ParticleEmitter", tp_object, modPlus, nullptr);
        py_bindmethod(tpEmitter, "SetEmitting", &Impl::emitterSetEmitting);

        py_bindfunc(modPlus, "createSound", &Impl::plusCreateSound);
        py_bindfunc(modPlus, "playSound", &Impl::plusPlaySound);
        py_bindfunc(modPlus, "loopSound", &Impl::plusLoopSound);
        py_bindfunc(modPlus, "stopSound", &Impl::plusStopSound);
        py_bindfunc(modPlus, "removeSound", &Impl::plusRemoveSound);
        py_bindfunc(modPlus, "fadeInToLoop", &Impl::plusFadeInToLoop);
        py_bindfunc(modPlus, "fadeOutLoop", &Impl::plusFadeOutLoop);
        py_bindfunc(modPlus, "setVolume", &Impl::plusSetVolume);
        py_bindfunc(modPlus, "playOnce", &Impl::plusPlaySound);

        py_bindfunc(modPlus, "setBackColor", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "fadeFromBlack", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setCameraPosition", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setCameraRotation", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setCameraFOV", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setCameraFOVRange", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "animateCamera", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "introComplete", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "enumArena", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setArena", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "refreshAI", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "caughtError", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "disable", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setTimestep", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "setSubsteps", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "showFPS", &Impl::plusNoopNone);
        py_bindfunc(modPlus, "getFPS", &Impl::plusNoopZero);
        py_bindfunc(modPlus, "isDebugMode", &Impl::plusNoopFalse);
        py_bindfunc(modPlus, "getContacts", [](int argc, py_Ref argv) {
            (void)argc; (void)argv;
            py_newtuple(py_retval(), 0);
            return true;
        });

        py_bindfunc(modPlus, "getPlayers", &Impl::plusGetPlayers);
        py_bindfunc(modPlus, "isMatchOver", &Impl::plusIsMatchOver);
        py_bindfunc(modPlus, "isMatchPaused", &Impl::plusIsMatchPaused);
        py_bindfunc(modPlus, "isEliminated", &Impl::plusIsEliminated);
        py_bindfunc(modPlus, "isDefeated", &Impl::plusIsDefeated);
        py_bindfunc(modPlus, "eliminatePlayer", &Impl::plusEliminatePlayer);
        py_bindfunc(modPlus, "addPoints", &Impl::plusAddPoints);
        py_bindfunc(modPlus, "getLocation", &Impl::plusGetLocation);
        py_bindfunc(modPlus, "getWeight", &Impl::plusGetWeight);
        py_bindfunc(modPlus, "getHealth", &Impl::plusGetHealth);
        py_bindfunc(modPlus, "getGameType", &Impl::plusGetGameType);
        py_bindfunc(modPlus, "getHeading", &Impl::plusGetHeading);
        py_bindfunc(modPlus, "getDirection", &Impl::plusGetDirection);
        py_bindfunc(modPlus, "getTimeElapsed", &Impl::plusGetTimeElapsed);
        py_bindfunc(modPlus, "damage", &Impl::plusDamage);
        py_bindfunc(modPlus, "force", &Impl::plusForce);
        py_bindfunc(modPlus, "zap", &Impl::plusZap);
        py_bindfunc(modPlus, "rayTest", &Impl::plusRayTest);
        py_bindfunc(modPlus, "AddParticleEmitter", &Impl::plusAddParticleEmitter);

        py_bindfunc(modPlus, "_arena_register_zone", &Impl::arenaRegisterZone);
        py_bindfunc(modPlus, "_arena_robots_in_zone", &Impl::arenaRobotsInZone);
        py_bindfunc(modPlus, "_arena_add_prismatic", &Impl::arenaAddPrismatic);
        py_bindfunc(modPlus, "_arena_get_hinge", &Impl::arenaGetHinge);
        py_bindfunc(modPlus, "_arena_set_pinned", &Impl::arenaSetPinned);
        py_bindfunc(modPlus, "_arena_set_active", &Impl::arenaSetActive);
        py_bindfunc(modPlus, "_arena_set_submaterial", &Impl::arenaSetSubMaterial);
        py_bindfunc(modPlus, "_arena_create_lightning", &Impl::arenaCreateLightning);
        py_bindfunc(modPlus, "_arena_set_lightning_visible", &Impl::arenaSetLightningVisible);
        py_bindfunc(modPlus, "_arena_set_lightning_pts", &Impl::arenaSetLightningPts);
        py_bindfunc(modPlus, "_arena_add_xtra", &Impl::arenaAddXtra);
        py_bindfunc(modPlus, "_arena_remove_xtra", &Impl::arenaRemoveXtra);

        if (!py_exec(kPyPlusArenaClasses, "plus_arena.py", EXEC_MODE, modPlus)) return recordExc("plus.Arena");
        return true;
    }

    bool callInstMethod(const char* name, int argc, py_Ref argv0, bool optional = false) {
        py_ItemRef inst = py_getglobal(py_name("_ra2_arena_inst"));
        if (!inst) return optional;
        py_push(inst);
        if (!py_pushmethod(py_name(name))) {
            py_pop();
            return optional;
        }
        for (int i = 0; i < argc; ++i) py_push(py_offset(argv0, i));
        if (!py_vectorcall(static_cast<uint16_t>(argc), 0)) {
            return recordExc(name);
        }
        return true;
    }
};

std::string escapeInvalidPy2StringEscapes(const std::string& src) {
    std::string out;
    out.reserve(src.size() + 16);
    bool inSq = false, inDq = false, inTsq = false, inTdq = false, isRaw = false, inComment = false;
    auto isValidPocketPyEscape = [](char ch) {
        switch (ch) {
            case '"': case '\'': case '\\': case 'n': case 'r': case 't':
            case 'a': case 'b': case 'f': case 'v': case '0': case 'x': case '\n':
                return true;
            default:
                return false;
        }
    };
    for (size_t i = 0; i < src.size(); ++i) {
        const char c = src[i];
        if (inComment) {
            out.push_back(c);
            if (c == '\n') inComment = false;
            continue;
        }
        if (inTsq || inTdq) {
            const char q = inTsq ? '\'' : '"';
            if (!isRaw && c == '\\' && i + 1 < src.size()) {
                const char next = src[i + 1];
                out.push_back('\\');
                if (!isValidPocketPyEscape(next)) out.push_back('\\');
                out.push_back(next);
                ++i;
                continue;
            }
            if (c == q && i + 2 < src.size() && src[i + 1] == q && src[i + 2] == q) {
                out.append(3, q);
                i += 2;
                inTsq = inTdq = false;
                isRaw = false;
                continue;
            }
            out.push_back(c);
            continue;
        }
        if (inSq || inDq) {
            const char q = inSq ? '\'' : '"';
            if (!isRaw && c == '\\' && i + 1 < src.size()) {
                const char next = src[i + 1];
                out.push_back('\\');
                if (!isValidPocketPyEscape(next)) out.push_back('\\');
                out.push_back(next);
                ++i;
                continue;
            }
            if (isRaw && c == '\\' && i + 1 < src.size()) {
                out.push_back('\\');
                out.push_back(src[i + 1]);
                ++i;
                continue;
            }
            if (c == q || c == '\n') {
                inSq = inDq = false;
                isRaw = false;
            }
            out.push_back(c);
            continue;
        }
        if (c == '#') {
            inComment = true;
            out.push_back(c);
            continue;
        }
        if (c == '\'' || c == '"') {
            // Detect raw string prefix r/R (optionally with b/u/f prefix before or after).
            bool rawPrefix = false;
            if (i > 0) {
                const auto isIdent = [](char ch) {
                    return std::isalnum(static_cast<unsigned char>(ch)) || ch == '_';
                };
                size_t p = i;
                while (p > 0 && (src[p - 1] == 'r' || src[p - 1] == 'R' ||
                                 src[p - 1] == 'b' || src[p - 1] == 'B' ||
                                 src[p - 1] == 'u' || src[p - 1] == 'U' ||
                                 src[p - 1] == 'f' || src[p - 1] == 'F')) {
                    if (src[p - 1] == 'r' || src[p - 1] == 'R') rawPrefix = true;
                    --p;
                }
                if (p > 0 && isIdent(src[p - 1])) rawPrefix = false;
            }
            isRaw = rawPrefix;
            if (i + 2 < src.size() && src[i + 1] == c && src[i + 2] == c) {
                out.append(3, c);
                i += 2;
                if (c == '\'') inTsq = true;
                else inTdq = true;
            } else {
                out.push_back(c);
                if (c == '\'') inSq = true;
                else inDq = true;
            }
            continue;
        }
        out.push_back(c);
    }
    return out;
}

std::string preprocessPy2To3(const std::string& source) {
    std::string normalized;
    normalized.reserve(source.size());
    size_t start = 0;
    if (source.size() >= 3 &&
        static_cast<unsigned char>(source[0]) == 0xEF &&
        static_cast<unsigned char>(source[1]) == 0xBB &&
        static_cast<unsigned char>(source[2]) == 0xBF) {
        start = 3;
    }
    for (size_t i = start; i < source.size(); ++i) {
        const char c = source[i];
        if (c == '\r') continue;
        normalized.push_back(c);
    }

    std::string out;
    out.reserve(normalized.size() + 128);
    size_t pos = 0;
    while (pos <= normalized.size()) {
        const size_t nl = normalized.find('\n', pos);
        const size_t end = (nl == std::string::npos) ? normalized.size() : nl;
        std::string line = expandLeadingTabs8(normalized.substr(pos, end - pos));

        // Strip Python 2 `from __future__ import ...`
        {
            size_t ws = 0;
            while (ws < line.size() && line[ws] == ' ') ++ws;
            if (line.compare(ws, 15, "from __future__") == 0) {
                line = line.substr(0, ws) + "pass";
            }
        }
        replaceOutsideStringsAndComments(line, "iteritems", "items");
        replaceOutsideStringsAndComments(line, "itervalues", "values");
        replaceOutsideStringsAndComments(line, "iterkeys", "keys");
        replaceOutsideStringsAndComments(line, "types.TupleType", "tuple");
        replaceOutsideStringsAndComments(line, "types.ListType", "list");
        replaceOutsideStringsAndComments(line, "types.IntType", "int");
        replaceOutsideStringsAndComments(line, "types.FloatType", "float");
        replaceOutsideStringsAndComments(line, "types.StringType", "str");
        line = rewritePy2PrintLine(line);

        out.append(line);
        if (nl == std::string::npos) break;
        out.push_back('\n');
        pos = nl + 1;
    }
    return escapeInvalidPy2StringEscapes(out);
}

std::string findArenaScriptModule(const std::string& arenaGmfPath,
                                  const std::vector<std::string>& searchRoots) {
    if (arenaGmfPath.empty()) return {};
    const std::string normGmf = normalizeSlashLower(arenaGmfPath);

    // Derive target relative suffix from ".../arenas/<rel>" (e.g. "arenas/box/boxarena.gmf" or "<folder>/<file>.gmf")
    std::string targetSuffix;
    const size_t arPos = normGmf.rfind("/arenas/");
    if (arPos != std::string::npos) {
        targetSuffix = normGmf.substr(arPos + 1);  // "arenas/..."
    } else {
        fs::path gp(arenaGmfPath);
        targetSuffix = toLowerCopy("arenas/" + gp.parent_path().filename().string() + "/" + gp.filename().string());
    }
    std::string shortSuffix = targetSuffix;
    if (shortSuffix.compare(0, 7, "arenas/") == 0) shortSuffix = shortSuffix.substr(7);

    const std::string gmfStem = toLowerCopy(fs::path(arenaGmfPath).stem().string());
    const std::string parentName = toLowerCopy(fs::path(arenaGmfPath).parent_path().filename().string());

    auto isHelperScript = [](const std::string& lowStem) {
        return lowStem == "__init__" || lowStem == "hazards" || lowStem == "hazards2" ||
               lowStem == "dslhaz" || lowStem == "hazardsblueray" || lowStem == "elec2haz" ||
               lowStem == "testhaz" || lowStem == "obshaz" || lowStem == "lutze" ||
               lowStem == "smhazards" || lowStem == "snahaz" || lowStem == "practice" ||
               lowStem == "practicef";
    };

    // Pass 1: Match GMF path reference inside top-level Arenas/*.py across roots in priority order.
    for (const std::string& root : searchRoots) {
        if (root.empty()) continue;
        const fs::path arDir = fs::path(root) / "Arenas";
        std::error_code ec;
        if (!fs::is_directory(arDir, ec)) continue;
        for (const auto& entry : fs::directory_iterator(arDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const fs::path p = entry.path();
            if (toLowerCopy(p.extension().string()) != ".py") continue;
            const std::string stem = p.stem().string();
            if (isHelperScript(toLowerCopy(stem))) continue;
            const std::string content = normalizeSlashLower(readFileText(p));
            if ((!targetSuffix.empty() && content.find(targetSuffix) != std::string::npos) ||
                (!shortSuffix.empty() && content.find(shortSuffix) != std::string::npos)) {
                return stem;
            }
        }
    }

    // Pass 2: Filename fallback (<parentDirName>.py or <gmfStem>.py).
    for (const std::string& root : searchRoots) {
        if (root.empty()) continue;
        const fs::path arDir = fs::path(root) / "Arenas";
        std::error_code ec;
        if (!fs::is_directory(arDir, ec)) continue;
        for (const auto& entry : fs::directory_iterator(arDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const fs::path p = entry.path();
            if (toLowerCopy(p.extension().string()) != ".py") continue;
            const std::string stem = p.stem().string();
            const std::string lowStem = toLowerCopy(stem);
            if (isHelperScript(lowStem)) continue;
            if (lowStem == parentName || lowStem == gmfStem) return stem;
        }
    }
    return {};
}

ArenaScriptRuntime::ArenaScriptRuntime() : m_(std::make_unique<Impl>()) {}
ArenaScriptRuntime::~ArenaScriptRuntime() { shutdown(); }

bool ArenaScriptRuntime::loadModule(ArenaScriptHost* host, const std::string& moduleName, bool hazardsEnabled) {
    shutdown();
    if (!host || moduleName.empty()) return false;
    m_->host = host;
    m_->modName = moduleName;

    if (!m_->setupVmBindings()) return false;

    // Import Arenas/__init__.py first, snapshot Arenas.arenas count, then import the arena module.
    if (py_import("Arenas") < 0) return m_->recordExc("import Arenas");
    if (!py_exec("import Arenas\n_ra2_prev_n = len(Arenas.arenas)\n", "<ra2_snap>", EXEC_MODE, nullptr)) {
        return m_->recordExc("snapshot Arenas.arenas");
    }

    // Import directly via C API so arena filenames with spaces (e.g. "Honey I Shrunk the Bots.py")
    // work without producing invalid `import ...` syntax.
    if (py_import(moduleName.c_str()) < 0) {
        const std::string what = "import " + moduleName;
        return m_->recordExc(what.c_str());
    }

    const std::string importSrc = "import Arenas\n"
                                  "if len(Arenas.arenas) > _ra2_prev_n:\n"
                                  "    _ra2_arena_cls = Arenas.arenas[-1]\n"
                                  "elif len(Arenas.arenas) > 0:\n"
                                  "    _ra2_arena_cls = Arenas.arenas[-1]\n"
                                  "else:\n"
                                  "    raise RuntimeError('no arena class registered')\n"
                                  "_ra2_arena_inst = _ra2_arena_cls()\n";
    if (!py_exec(importSrc.c_str(), "<ra2_load>", EXEC_MODE, nullptr)) {
        return m_->recordExc("instantiate");
    }

    // Patch stock Hazards.Electricity in-memory so the grate electrocutes any/all bots actively on it
    // (instead of only when NumBotsInRange()==1) and clears zapping immediately when bots leave.
    static constexpr const char* kElectricPatch =
        "try:\n"
        "    import plus as _ra2_plus\n"
        "    import Hazards as _ra2_hz\n"
        "    import Arenas as _ra2_ar\n"
        "    if hasattr(_ra2_hz, 'Electricity'):\n"
        "        def _ra2_elec_alive(self):\n"
        "            return [b for b, c in self.sensors.items() if c > 0 and not _ra2_plus.isDefeated(b)]\n"
        "        def _ra2_elec_tick(self):\n"
        "            active = [b for b, c in self.sensors.items() if c > 0 and not _ra2_plus.isDefeated(b)]\n"
        "            if self.chargetimer == 0.0 and len(active) >= 1:\n"
        "                self.Zap()\n"
        "            if self.zaptimer > 0.0:\n"
        "                self.zaptimer -= 0.25\n"
        "                if self.zaptimer <= 0.0 or not active:\n"
        "                    self.zaptimer = 0.0\n"
        "                    self.zapping = []\n"
        "                    _ra2_plus.stopSound(self.zapsound)\n"
        "                    if hasattr(_ra2_ar.currentArena, 'SetAllLightningVisible'):\n"
        "                        _ra2_ar.currentArena.SetAllLightningVisible(False)\n"
        "                    if hasattr(_ra2_ar.currentArena, 'ResetLightningPositions'):\n"
        "                        _ra2_ar.currentArena.ResetLightningPositions()\n"
        "                else:\n"
        "                    self.zapping = active\n"
        "                    if not _ra2_plus.isMatchPaused() and not _ra2_plus.isMatchOver():\n"
        "                        for bot in active:\n"
        "                            _ra2_plus.damage(bot, 0, 25, _ra2_plus.getLocation(bot))\n"
        "                            _ra2_plus.force(bot, 0, 115 * _ra2_plus.getWeight(bot), 0)\n"
        "            if self.chargetimer > 0.0:\n"
        "                self.chargetimer -= 0.25\n"
        "            elif self.chargetimer < 0.0:\n"
        "                self.chargetimer = 0.0\n"
        "        def _ra2_elec_zap(self):\n"
        "            if not _ra2_plus.isMatchPaused() and not _ra2_plus.isMatchOver():\n"
        "                if self.chargetimer == 0.0:\n"
        "                    active = [b for b, c in self.sensors.items() if c > 0 and not _ra2_plus.isDefeated(b)]\n"
        "                    if active:\n"
        "                        self.zapping = list(active)\n"
        "                        for bot in active:\n"
        "                            _ra2_plus.zap(bot, 10, 3.0)\n"
        "                        self.zaptimer = 3.0\n"
        "                        self.chargetimer = 5.0\n"
        "                        _ra2_ar.currentArena.Charge(self.chargetimer, self.sensors)\n"
        "                        _ra2_plus.loopSound(self.zapsound)\n"
        "                        _ra2_plus.playSound(self.chargesound)\n"
        "        def _ra2_elec_zone_event(self, direction, robot, chassis):\n"
        "            r = robot - 1\n"
        "            if r not in self.sensors:\n"
        "                self.sensors[r] = 0\n"
        "            if direction == 1:\n"
        "                self.sensors[r] += 1\n"
        "            elif direction == -1:\n"
        "                self.sensors[r] = max(0, self.sensors[r] - 1)\n"
        "        _ra2_hz.Electricity.Tick = _ra2_elec_tick\n"
        "        _ra2_hz.Electricity.Zap = _ra2_elec_zap\n"
        "        _ra2_hz.Electricity.ZoneEvent = _ra2_elec_zone_event\n"
        "    if hasattr(_ra2_hz, 'Flame'):\n"
        "        def _ra2_flame_tick(self):\n"
        "            if self.emitting == True:\n"
        "                if _ra2_plus.isMatchOver():\n"
        "                    self.FlameOff()\n"
        "                elif self.timeEmitting < 1:\n"
        "                    self.timeEmitting += 0.25\n"
        "        _ra2_hz.Flame.Tick = _ra2_flame_tick\n"
        "    if hasattr(_ra2_arena_inst, 'Charge') and hasattr(_ra2_arena_inst, 'SetLightningStartEnd'):\n"
        "        def _ra2_elec_charge(self, time, bots):\n"
        "            self.chargetimer = time\n"
        "            self.zaptimer = 0.5\n"
        "            self.SetAllLightningVisible(False)\n"
        "            n = 0\n"
        "            for bot, in_range in bots.items():\n"
        "                if in_range > 0 and not _ra2_plus.isDefeated(bot) and n < 12:\n"
        "                    loc = _ra2_plus.getLocation(bot)\n"
        "                    self.SetLightningStartEnd(n, (0, -2.2, 0), loc)\n"
        "                    self.SetLightningStartEnd(n + 1, loc, (0, -2.1, 0))\n"
        "                    self.SetLightningStartEnd(n + 2, (0, -2.0, 0), loc)\n"
        "                    self.SetLightningVisible(n, True)\n"
        "                    self.SetLightningVisible(n + 1, True)\n"
        "                    self.SetLightningVisible(n + 2, True)\n"
        "                    n += 3\n"
        "        _ra2_arena_inst.__class__.Charge = _ra2_elec_charge\n"
        "except Exception:\n"
        "    pass\n";
    if (!py_exec(kElectricPatch, "<ra2_elec_patch>", EXEC_MODE, nullptr)) {
        py_clearexc(nullptr);
    }

    // Extend BBEANS_2's hardcoded 4-bot (0..3) flipper/weight checks to all Rumble slots >= 4.
    static constexpr const char* kBbeans2RumblePatch =
        "import plus as _ra2_bb2_plus\n"
        "if hasattr(_ra2_arena_inst, 'floormaster') and hasattr(_ra2_arena_inst, 'botinne') and hasattr(_ra2_arena_inst, 'flipperpower'):\n"
        "    _ra2_bb2_cls = type(_ra2_arena_inst)\n"
        "    _ra2_orig_bb2_tick = _ra2_bb2_cls.Tick\n"
        "    _ra2_orig_bb2_haz = _ra2_bb2_cls.HazardsOn\n"
        "    def _ra2_bb2_haz(self, on):\n"
        "        _res = _ra2_orig_bb2_haz(self, on)\n"
        "        if on and hasattr(self, 'spinner'):\n"
        "            for _p in _ra2_bb2_plus.getPlayers():\n"
        "                if _p >= 4 and _ra2_bb2_plus.getWeight(_p) > 250:\n"
        "                    self.spinner.SetPowerSettings(200, 68)\n"
        "                    break\n"
        "        return _res\n"
        "    def _ra2_bb2_tick(self):\n"
        "        if self.bHazardsOn and self.floormaster >= 329:\n"
        "            for _p in _ra2_bb2_plus.getPlayers():\n"
        "                if _p >= 4:\n"
        "                    _loc = _ra2_bb2_plus.getLocation(_p)\n"
        "                    if _loc[1] < -0.25:\n"
        "                        if _loc[0] > 8 and _loc[0] < 12 and _loc[2] > 8 and _loc[2] < 12:\n"
        "                            self.botinne = 1\n"
        "                        elif _loc[0] > 8 and _loc[0] < 12 and _loc[2] < -8 and _loc[2] > -12:\n"
        "                            self.botinse = 1\n"
        "                        elif _loc[0] < -8 and _loc[0] > -12 and _loc[2] < -8 and _loc[2] > -12:\n"
        "                            self.botinsw = 1\n"
        "                        elif _loc[0] < -8 and _loc[0] > -12 and _loc[2] > 8 and _loc[2] < 12:\n"
        "                            self.botinnw = 1\n"
        "        _res = _ra2_orig_bb2_tick(self)\n"
        "        if self.bHazardsOn and self.floormaster == 329 and self.flipperpower < 2000:\n"
        "            for _p in _ra2_bb2_plus.getPlayers():\n"
        "                if _p >= 4 and _ra2_bb2_plus.getWeight(_p) > 650:\n"
        "                    self.flipperpower = 2000\n"
        "                    break\n"
        "        return _res\n"
        "    _ra2_bb2_cls.HazardsOn = _ra2_bb2_haz\n"
        "    _ra2_bb2_cls.Tick = _ra2_bb2_tick\n";
    if (!py_exec(kBbeans2RumblePatch, "<ra2_bb2_patch>", EXEC_MODE, nullptr)) {
        if (py_checkexc()) {
            char* txt = py_formatexc();
            std::fprintf(stderr, "[SCRIPT] bbeans2 patch failed: %s\n", txt ? txt : "unknown");
            if (txt) py_free(txt);
            py_clearexc(nullptr);
        }
    }

    // Extend hardcoded 4-bot (0..3) logic in DSLDrumArena, oceanarena, and stuntarena to all Rumble slots >= 4.
    static constexpr const char* kDslRumblePatches =
        "import plus as _ra2_rum_plus\n"
        "if hasattr(_ra2_arena_inst, 'robone') and hasattr(_ra2_arena_inst, 'robfor') and not hasattr(_ra2_arena_inst, 'robfiv'):\n"
        "    _ra2_drum_cls = type(_ra2_arena_inst)\n"
        "    _ra2_orig_drum_zone = _ra2_drum_cls.ZoneEvent\n"
        "    _ra2_orig_drum_tick = _ra2_drum_cls.Tick\n"
        "    _ra2_arena_inst._ra2_extra_fly = {}\n"
        "    def _ra2_drum_zone(self, direction, id, robot, chassis):\n"
        "        _res = _ra2_orig_drum_zone(self, direction, id, robot, chassis)\n"
        "        if robot >= 5:\n"
        "            if direction == 1:\n"
        "                self._ra2_extra_fly[robot - 1] = 1\n"
        "            elif direction == -1:\n"
        "                self._ra2_extra_fly[robot - 1] = 0\n"
        "        return _res\n"
        "    def _ra2_drum_tick(self):\n"
        "        _res = _ra2_orig_drum_tick(self)\n"
        "        for _r, _in in self._ra2_extra_fly.items():\n"
        "            if _in == 1:\n"
        "                _ra2_rum_plus.force(_r, 0, 240 * _ra2_rum_plus.getWeight(_r), 0)\n"
        "        return _res\n"
        "    _ra2_drum_cls.ZoneEvent = _ra2_drum_zone\n"
        "    _ra2_drum_cls.Tick = _ra2_drum_tick\n"
        "elif hasattr(_ra2_arena_inst, 'modelfile') and 'oceanarena' in str(_ra2_arena_inst.modelfile).lower():\n"
        "    _ra2_ocn_cls = type(_ra2_arena_inst)\n"
        "    _ra2_orig_ocn_tick = _ra2_ocn_cls.Tick\n"
        "    def _ra2_ocn_tick(self):\n"
        "        _res = _ra2_orig_ocn_tick(self)\n"
        "        for _p in _ra2_rum_plus.getPlayers():\n"
        "            if _p >= 4 and _ra2_rum_plus.getLocation(_p)[1] < -4:\n"
        "                _ra2_rum_plus.force(_p, 0, 170 * _ra2_rum_plus.getWeight(_p), 0)\n"
        "        return _res\n"
        "    _ra2_ocn_cls.Tick = _ra2_ocn_tick\n"
        "elif hasattr(_ra2_arena_inst, 'robone') and hasattr(_ra2_arena_inst, 'robfiv') and hasattr(_ra2_arena_inst, 'robeig'):\n"
        "    _ra2_stunt_cls = type(_ra2_arena_inst)\n"
        "    _ra2_orig_stunt_zone = _ra2_stunt_cls.ZoneEvent\n"
        "    _ra2_orig_stunt_tick = _ra2_stunt_cls.Tick\n"
        "    _ra2_arena_inst._ra2_extra_z1 = {}\n"
        "    _ra2_arena_inst._ra2_extra_z2 = {}\n"
        "    def _ra2_stunt_zone(self, direction, id, robot, chassis):\n"
        "        _res = _ra2_orig_stunt_zone(self, direction, id, robot, chassis)\n"
        "        if robot >= 5:\n"
        "            if id == 1:\n"
        "                if direction == 1:\n"
        "                    self._ra2_extra_z1[robot - 1] = 1\n"
        "                elif direction == -1:\n"
        "                    self._ra2_extra_z1[robot - 1] = 0\n"
        "            elif id == 2:\n"
        "                if direction == 1:\n"
        "                    self._ra2_extra_z2[robot - 1] = 1\n"
        "                elif direction == -1:\n"
        "                    self._ra2_extra_z2[robot - 1] = 0\n"
        "        return _res\n"
        "    def _ra2_stunt_tick(self):\n"
        "        _res = _ra2_orig_stunt_tick(self)\n"
        "        for _r, _in in self._ra2_extra_z1.items():\n"
        "            if _in == 1:\n"
        "                _ra2_rum_plus.force(_r, 0, 183 * _ra2_rum_plus.getWeight(_r), 0)\n"
        "        for _r, _in in self._ra2_extra_z2.items():\n"
        "            if _in == 1:\n"
        "                _ra2_rum_plus.force(_r, 0, 3000 * _ra2_rum_plus.getWeight(_r), 0)\n"
        "        return _res\n"
        "    _ra2_stunt_cls.ZoneEvent = _ra2_stunt_zone\n"
        "    _ra2_stunt_cls.Tick = _ra2_stunt_tick\n"
        "elif hasattr(_ra2_arena_inst, 'nextrock') and hasattr(_ra2_arena_inst, 'boltimer'):\n"
        "    _ra2_cave_cls = type(_ra2_arena_inst)\n"
        "    def _ra2_cave_zone(self, direction, id, robot, chassis):\n"
        "        if robot >= 1 and direction == 1:\n"
        "            if self.bHazardsOn:\n"
        "                if id == 1 and self.nextrock < 31 and 19 < self.boltimer:\n"
        "                    self.SetActive('boulder' + str(self.nextrock), True)\n"
        "                    if self.nextrock > 15:\n"
        "                        self.SetActive('boulder' + str(self.nextrock - 5), False)\n"
        "                    self.nextrock += 1\n"
        "                    _ra2_rum_plus.playSound(self.rocksound)\n"
        "                    self.boltimer = 0\n"
        "            elif id == 2:\n"
        "                _ra2_rum_plus.damage(robot - 1, 0, 25000, _ra2_rum_plus.getLocation(robot - 1))\n"
        "                _ra2_rum_plus.playSound(self.spikesound)\n"
        "        return True\n"
        "    _ra2_cave_cls.ZoneEvent = _ra2_cave_zone\n";
    if (!py_exec(kDslRumblePatches, "<ra2_dsl_rumble_patches>", EXEC_MODE, nullptr)) {
        if (py_checkexc()) {
            char* txt = py_formatexc();
            std::fprintf(stderr, "[SCRIPT] dsl rumble patch failed: %s\n", txt ? txt : "unknown");
            if (txt) py_free(txt);
            py_clearexc(nullptr);
        }
    }

    py_newbool(py_r0(), hazardsEnabled);
    if (!m_->callInstMethod("HazardsOn", 1, py_r0(), false)) return false;

    py_ItemRef inst = py_getglobal(py_name("_ra2_arena_inst"));
    if (inst && py_getattr(inst, py_name("tickInterval"))) {
        float ti = 0.25f;
        if (castFloat(py_retval(), ti) && ti > 0.01f) m_->tickInterval = ti;
    } else {
        py_clearexc(nullptr);
    }

    m_->loaded = true;
    m_->ticks = 0;
    m_->tickAccum = 0.f;
    return true;
}

void ArenaScriptRuntime::shutdown() {
    if (m_->loaded) {
        if (m_->activated) {
            py_newbool(py_r0(), false);
            m_->callInstMethod("Activate", 1, py_r0(), true);
        }
        m_->host = nullptr;
        py_setvmctx(nullptr);
        py_resetvm();
    } else {
        m_->host = nullptr;
    }
    m_->loaded = false;
    m_->activated = false;
    m_->modName.clear();
    m_->lastErr.clear();
    m_->tickAccum = 0.f;
    m_->tickInterval = 0.25f;
    m_->ticks = 0;
    m_->emitterStates.clear();
    m_->lightningStates.clear();
}

bool ArenaScriptRuntime::isLoaded() const { return m_->loaded; }
const std::string& ArenaScriptRuntime::moduleName() const { return m_->modName; }
const std::string& ArenaScriptRuntime::lastError() const { return m_->lastErr; }
int ArenaScriptRuntime::tickCount() const { return m_->ticks; }
const std::vector<ScriptEmitterState>& ArenaScriptRuntime::emitters() const { return m_->emitterStates; }
const std::vector<ScriptLightningState>& ArenaScriptRuntime::lightnings() const { return m_->lightningStates; }

bool ArenaScriptRuntime::activate(bool on) {
    if (!m_->loaded) return false;
    m_->activated = on;
    py_newbool(py_r0(), on);
    return m_->callInstMethod("Activate", 1, py_r0(), true);
}

bool ArenaScriptRuntime::sendZoneEvent(int direction, int callbackId, int robotOneBased, bool hitChassis) {
    if (!m_->loaded) return false;
    py_newint(py_r0(), direction);
    py_newint(py_r1(), callbackId);
    py_newint(py_r2(), robotOneBased);
    py_newbool(py_r3(), hitChassis);
    return m_->callInstMethod("ZoneEvent", 4, py_r0(), true);
}

bool ArenaScriptRuntime::step(float dtSec) {
    if (!m_->loaded) return false;
    m_->tickAccum += std::max(0.f, dtSec);
    bool ok = true;
    while (m_->tickAccum >= m_->tickInterval) {
        m_->tickAccum -= m_->tickInterval;
        if (!tickNow()) ok = false;
    }
    return ok;
}

bool ArenaScriptRuntime::tickNow() {
    if (!m_->loaded) return false;
    ++m_->ticks;
    return m_->callInstMethod("Tick", 0, py_r0(), true);
}

}  // namespace ra2::script
