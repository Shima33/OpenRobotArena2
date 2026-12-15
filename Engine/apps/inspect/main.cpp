#include <algorithm>
#include <cstdio>
#include <string>

#include "formats/bot.hpp"
#include "scene/bot_assembly.hpp"

int main(int argc, char** argv) {
    if (argc < 4) { std::puts("usage: ra2_inspect <file.bot> <data-dir> <assets-root>"); return 2; }
    try {
        ra2::Bot bot = ra2::loadBotFile(argv[1]);
        ra2::ComponentCatalog cat;
        cat.loadTsv(std::string(argv[2]) + "/component_models.tsv");
        cat.loadCfz(std::string(argv[3]) + "/Components.cfz");
        cat.loadStatsDir(std::string(argv[3]) + "/Components");
        auto assembled = ra2::assembleBot(bot, cat, std::string(argv[3]) + "/Components");
        std::printf("%s v%s: %zu components, %zu placed parts\n", bot.name.c_str(), bot.version.c_str(),
                    bot.components.size(), assembled.parts.size());
        for (const auto& p : assembled.parts) {
            const auto& c = bot.components[p.componentIndex];
            std::printf("  [%d] %-12s %s  t=(%.3f %.3f %.3f)\n", p.componentIndex, c.type.c_str(),
                        c.file.c_str(), p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]);
            if (argc > 4 && std::string(argv[4]) == "rot")
                for (int r = 0; r < 3; ++r)
                    std::printf("      row%d (%.2f %.2f %.2f)\n", r, p.world.m[r][0], p.world.m[r][1], p.world.m[r][2]);
            if (!p.model) continue;
            float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
            for (const auto& o : p.model->objects) {
                if (o.type != 2) continue;
                ra2::Mat4 m = p.objectWorld(o);
                for (const auto& v : o.mesh.verts) {
                    float q[3];
                    for (int j = 0; j < 3; ++j) q[j] = v.x * m.m[0][j] + v.y * m.m[1][j] + v.z * m.m[2][j] + m.m[3][j];
                    for (int j = 0; j < 3; ++j) { lo[j] = std::min(lo[j], q[j]); hi[j] = std::max(hi[j], q[j]); }
                }
            }
            std::printf("        bbox x[%.2f %.2f] y[%.2f %.2f] z[%.2f %.2f]\n", lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
        }
        for (const auto& w : assembled.warnings) std::printf("  warning: %s\n", w.c_str());
        return 0;
    } catch (const std::exception& e) {
        std::printf("error: %s\n", e.what());
        return 1;
    }
}
