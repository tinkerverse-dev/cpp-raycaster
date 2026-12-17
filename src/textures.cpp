#include "raycaster.hpp"

#include <algorithm>
#include <cmath>

namespace rc {

ProceduralAtlas::ProceduralAtlas() {
    for (int y = 0; y < TEX_DIM; y++) {
        for (int x = 0; x < TEX_DIM; x++) {
            size_t idx = static_cast<size_t>(y * TEX_DIM + x);

            // Texture 0: ashlar stone masonry
            int mortar = (y % 8 == 0) || (((y / 8) % 2 == 0) ? (x % 16 == 0) : ((x + 8) % 16 == 0));
            uint8_t shade0 = mortar ? 62U : static_cast<uint8_t>(118 + ((x * 5 + y * 3) % 25));
            textures_[0][idx] = {shade0, static_cast<uint8_t>(shade0 + 4U), static_cast<uint8_t>(shade0 + 10U)};

            // Texture 1: diagonal terracotta brickwork
            int bevel = ((x + y) % 8 == 0);
            textures_[1][idx] = bevel ? Rgb{92, 42, 34} : Rgb{164, 72, 54};

            // Texture 2: vertical timber slats
            uint8_t grain = static_cast<uint8_t>(95 + ((x % 4 == 0) ? -25 : ((y * 3 + x) % 18)));
            textures_[2][idx] = {grain, static_cast<uint8_t>(grain * 7 / 10), static_cast<uint8_t>(grain * 4 / 10)};

            // Texture 3: sliding steel gate ribs
            bool rib = (x % 4 == 0) || y == 0 || y == TEX_DIM - 1;
            textures_[3][idx] = rib ? Rgb{75, 92, 110} : Rgb{148, 168, 188};

            // Texture 4: glowing beacon sprite disk (0,0,0 transparent sentinel)
            double dx = (static_cast<double>(x) + 0.5) - static_cast<double>(TEX_DIM) * 0.5;
            double dy = (static_cast<double>(y) + 0.5) - static_cast<double>(TEX_DIM) * 0.5;
            double r = std::sqrt(dx * dx + dy * dy);
            if (r > static_cast<double>(TEX_DIM) * 0.36) {
                textures_[4][idx] = {0, 0, 0};
            } else {
                uint8_t core = static_cast<uint8_t>(255.0 - std::min(150.0, r * 12.0));
                textures_[4][idx] = {245U, core, 45U};
            }
        }
    }
}

Rgb ProceduralAtlas::sample(int tex_id, int u, int v) const {
    int id = std::clamp(tex_id, 0, 4);
    int su = ((u % TEX_DIM) + TEX_DIM) % TEX_DIM;
    int sv = ((v % TEX_DIM) + TEX_DIM) % TEX_DIM;
    return textures_[static_cast<size_t>(id)][static_cast<size_t>(sv * TEX_DIM + su)];
}

}  // namespace rc
