#include "raycaster.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

static void test_perpendicular_dda_and_wall_sliding() {
    auto scene = rc::make_demo_arena();
    // Viewer at (1.5, 1.5) facing +X toward cell (4,1) brick wall at x=4.0 -> distance 2.5
    auto hit = rc::trace_column_dda(scene, 1.5, 1.5, 1.0, 0.0);
    assert(hit.hit && hit.tile_value == 2);
    assert(std::fabs(hit.perp_dist - 2.5) < 1e-6);

    rc::Viewer v{1.5, 1.5, 0.0, 0.62};
    rc::move_viewer_sliding(scene, v, -10.0, 0.4);
    assert(v.x >= 1.2 && v.y > 1.8);  // blocked in X by wall, slid along Y
}

static void test_sliding_door_and_zbuffer_sprites() {
    auto scene = rc::make_demo_arena();
    // Door at (4, 3) starts closed (open_ratio = 0.0)
    assert(scene.is_solid_for_body(4, 3));
    if (auto* door = scene.find_door(4, 3)) {
        door->opening = true;
    }
    scene.step_doors(1.0);
    assert(!scene.is_solid_for_body(4, 3));

    rc::ProceduralAtlas atlas;
    rc::Viewer viewer{2.0, 5.5, 0.0, 0.62};
    auto frame = rc::render_frame(scene, viewer, atlas, 120, 80);
    auto ppm = frame.to_ppm_p6();
    auto bmp = frame.to_bmp();
    assert(ppm.size() == 14U + 120U * 80U * 3U && ppm[0] == 'P' && ppm[1] == '6');
    assert(bmp.size() == 54U + 120U * 80U * 3U && bmp[0] == 'B' && bmp[1] == 'M');
    assert(frame.zbuf_cols[60] > 0.5 && frame.zbuf_cols[60] < 10.0);
}

int main() {
    test_perpendicular_dda_and_wall_sliding();
    test_sliding_door_and_zbuffer_sprites();
    std::cout << "cpp-raycaster: 2/2 suites passed\n";
    return 0;
}
