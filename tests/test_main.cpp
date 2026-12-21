#include "raycaster.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace {

int g_tests_run = 0;

void require(bool cond, const char* expr, int line) {
    if (!cond) {
        std::cerr << "FAIL at line " << line << ": " << expr << "\n";
        std::exit(1);
    }
}

#define CHECK(cond) require((cond), #cond, __LINE__)

uint32_t read_le32(const std::vector<uint8_t>& buf, size_t off) {
    return static_cast<uint32_t>(buf[off]) |
           (static_cast<uint32_t>(buf[off + 1U]) << 8) |
           (static_cast<uint32_t>(buf[off + 2U]) << 16) |
           (static_cast<uint32_t>(buf[off + 3U]) << 24);
}

rc::GridScene make_open_room(int w, int h) {
    std::vector<uint8_t> cells(static_cast<size_t>(w * h), 0U);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (x == 0 || y == 0 || x == w - 1 || y == h - 1) {
                cells[static_cast<size_t>(y * w + x)] = 1U;
            }
        }
    }
    return rc::GridScene(w, h, std::move(cells));
}

void test_dda_cardinal_and_diagonal_directions() {
    auto room = make_open_room(9, 7);
    // Viewer at (3.5, 2.5): walls at x=1 (+left), x=8 (+right), y=1 (top), y=6 (bottom).
    auto east = rc::trace_column_dda(room, 3.5, 2.5, 1.0, 0.0);
    CHECK(east.hit && east.axis_hit == 0 && std::fabs(east.perp_dist - 4.5) < 1e-6);

    auto west = rc::trace_column_dda(room, 3.5, 2.5, -1.0, 0.0);
    CHECK(west.hit && west.axis_hit == 0 && std::fabs(west.perp_dist - 2.5) < 1e-6);

    auto south = rc::trace_column_dda(room, 3.5, 2.5, 0.0, 1.0);
    CHECK(south.hit && south.axis_hit == 1 && std::fabs(south.perp_dist - 3.5) < 1e-6);

    auto north = rc::trace_column_dda(room, 3.5, 2.5, 0.0, -1.0);
    CHECK(north.hit && north.axis_hit == 1 && std::fabs(north.perp_dist - 1.5) < 1e-6);

    // 45-degree diagonal (+1, +1) from (3.5, 2.5) hits y=6 first at t=3.5 (x=7.0).
    auto diag_se = rc::trace_column_dda(room, 3.5, 2.5, 1.0, 1.0);
    CHECK(diag_se.hit && diag_se.axis_hit == 1 && std::fabs(diag_se.perp_dist - 3.5) < 1e-6);
    CHECK(diag_se.tex_u >= 0.0 && diag_se.tex_u < 1.0);

    // 45-degree diagonal (-1, -1) from (3.5, 2.5) hits y=1 first at t=1.5 (x=2.0).
    auto diag_nw = rc::trace_column_dda(room, 3.5, 2.5, -1.0, -1.0);
    CHECK(diag_nw.hit && diag_nw.axis_hit == 1 && std::fabs(diag_nw.perp_dist - 1.5) < 1e-6);

    // Degenerate zero-direction ray returns miss cleanly.
    CHECK(!rc::trace_column_dda(room, 3.5, 2.5, 0.0, 0.0).hit);
}

void test_fisheye_elimination_flat_wall() {
    // Wide corridor so every camera ray hits the flat east wall at x = 7.0.
    auto room = make_open_room(8, 12);
    rc::ProceduralAtlas atlas;
    rc::Viewer viewer{3.0, 6.0, 0.0, 0.62};  // facing straight +X toward x=7.0 -> perp_dist == 4.0
    auto frame = rc::render_frame(room, viewer, atlas, 100, 60);

    for (int x : {5, 25, 50, 75, 94}) {
        CHECK(std::fabs(frame.zbuf_cols[static_cast<size_t>(x)] - 4.0) < 1e-6);
    }
}

void test_wall_sliding_and_oob_clamping() {
    auto scene = rc::make_demo_arena();
    rc::Viewer v{1.5, 1.5, 0.0, 0.62};
    // Moving strongly -X into west wall while +Y is open must block X and slide along Y.
    rc::move_viewer_sliding(scene, v, -10.0, 0.4, 0.22);
    CHECK(std::fabs(v.x - 1.5) < 1e-9);
    CHECK(std::fabs(v.y - 1.9) < 1e-9);

    // Massive out-of-bounds leap is rejected on both axes.
    double prev_x = v.x;
    double prev_y = v.y;
    rc::move_viewer_sliding(scene, v, 500.0, -500.0, 0.22);
    CHECK(v.x == prev_x && v.y == prev_y);

    // Undersized grid cells are padded safely with solid walls (no OOB read).
    rc::GridScene short_grid(4, 4, {0, 0});
    CHECK(short_grid.cell(0, 0) == 0U);
    CHECK(short_grid.cell(3, 3) == 1U);
    CHECK(short_grid.cell(-1, 0) == 1U);
}

void test_sliding_doors_open_close_occlusion() {
    auto scene = rc::make_demo_arena();
    // Duplicate add_door updates in-place instead of pushing a duplicate door record.
    size_t door_count_before = scene.doors.size();
    scene.add_door(4, 3, 0.0);
    CHECK(scene.doors.size() == door_count_before);

    // Closed door at (4, 3) blocks movement and stops DDA ray at x = 4.0 (dist = 2.0 from x = 2.0).
    CHECK(scene.is_solid_for_body(4, 3));
    auto closed_hit = rc::trace_column_dda(scene, 2.0, 3.5, 1.0, 0.0);
    CHECK(closed_hit.hit && closed_hit.tile_value == 4 && std::fabs(closed_hit.perp_dist - 2.0) < 1e-6);

    // Non-positive dt does not move door.
    if (auto* door = scene.find_door(4, 3)) {
        door->opening = true;
    }
    scene.step_doors(0.0);
    scene.step_doors(-1.0);
    CHECK(scene.is_solid_for_body(4, 3));

    // Fully open door lets viewer pass and lets DDA ray pass through to the far east wall at x = 9.0.
    scene.step_doors(1.0);
    CHECK(!scene.is_solid_for_body(4, 3));
    auto open_hit = rc::trace_column_dda(scene, 2.0, 3.5, 1.0, 0.0);
    CHECK(open_hit.hit && open_hit.tile_value == 1 && std::fabs(open_hit.perp_dist - 7.0) < 1e-6);

    // Half-open door (open_ratio = 0.5): rays from exact integer grid line (2.0, 3.0)
    // split cleanly between open half (u < 0.5 -> passes through) and closed half (u >= 0.5 -> hits door).
    scene.add_door(4, 3, 0.5);
    auto open_half = rc::trace_column_dda(scene, 2.0, 3.0, 1.0, 0.15);
    CHECK(open_half.hit && open_half.tile_value != 4 && open_half.perp_dist > 2.5);
    auto closed_half = rc::trace_column_dda(scene, 2.0, 3.0, 1.0, 0.35);
    CHECK(closed_half.hit && closed_half.tile_value == 4 && std::fabs(closed_half.perp_dist - 2.0) < 1e-6);

    // Closing the door restores occlusion.
    if (auto* door = scene.find_door(4, 3)) {
        door->opening = false;
    }
    scene.step_doors(1.0);
    CHECK(scene.is_solid_for_body(4, 3));
    auto reclosed_hit = rc::trace_column_dda(scene, 2.0, 3.5, 1.0, 0.0);
    CHECK(reclosed_hit.hit && reclosed_hit.tile_value == 4);
}

void test_zbuffer_sprite_occlusion_and_sorting() {
    rc::ProceduralAtlas atlas;
    // Room with a dividing solid wall at x=4; viewer at (2.0, 3.5) facing +X.
    auto room = make_open_room(9, 7);
    std::vector<uint8_t> cells(9U * 7U, 0U);
    for (int y = 0; y < 7; y++) {
        for (int x = 0; x < 9; x++) {
            if (x == 0 || y == 0 || x == 8 || y == 6 || x == 4) {
                cells[static_cast<size_t>(y * 9 + x)] = 1U;
            }
        }
    }
    rc::GridScene occluded_scene(9, 7, cells);
    occluded_scene.sprites.push_back({6.0, 3.5, 4});  // behind wall at x=4

    rc::Viewer viewer{2.0, 3.5, 0.0, 0.62};
    auto frame_no_sp = rc::render_frame(rc::GridScene(9, 7, cells), viewer, atlas, 96, 64);
    auto frame_occ = rc::render_frame(occluded_scene, viewer, atlas, 96, 64);
    // Sprite behind wall must be completely occluded by column Z-buffer -> identical pixels!
    CHECK(frame_no_sp.rgb == frame_occ.rgb);

    // Two visible sprites in front of wall: near sprite (x=3.0, tex 4 orange/yellow) must beat far sprite (x=5.0, tex 1).
    auto open_room = make_open_room(9, 7);
    open_room.sprites.push_back({3.0, 3.5, 4});  // nearer (R=245)
    open_room.sprites.push_back({5.5, 3.5, 3});  // farther (steel blue R<160)
    auto frame_sorted = rc::render_frame(open_room, viewer, atlas, 96, 64);
    size_t mid = (32U * 96U + 48U) * 3U;
    CHECK(frame_sorted.rgb[mid] == 245U);  // nearer beacon core wins over farther sprite

    // Extreme off-screen sprite at grazing depth must clip safely without float-to-int overflow UB.
    open_room.sprites.push_back({2.25, 1e9, 4});
    auto frame_extreme = rc::render_frame(open_room, viewer, atlas, 96, 64);
    CHECK(frame_extreme.rgb == frame_sorted.rgb);
}

void test_procedural_textures_bounds_and_transparency() {
    rc::ProceduralAtlas atlas;
    for (int tid = 0; tid <= 4; tid++) {
        std::set<uint32_t> cols;
        for (int v = 0; v < rc::TEX_DIM; v++) {
            for (int u = 0; u < rc::TEX_DIM; u++) {
                rc::Rgb c = atlas.sample(tid, u, v);
                cols.insert((uint32_t(c.r) << 16) | (uint32_t(c.g) << 8) | c.b);
            }
        }
        CHECK(cols.size() >= 2U);
    }
    // Negative and out-of-range coordinates wrap safely; out-of-range tex_id clamps safely.
    rc::Rgb wrapped = atlas.sample(0, -1, -1);
    rc::Rgb corner = atlas.sample(0, rc::TEX_DIM - 1, rc::TEX_DIM - 1);
    CHECK(wrapped.r == corner.r && wrapped.g == corner.g && wrapped.b == corner.b);
    rc::Rgb clamped = atlas.sample(99, 16, 16);
    CHECK(clamped.r == 245U);  // clamped to texture 4 center core
    rc::Rgb trans = atlas.sample(4, 0, 0);
    CHECK(trans.r == 0U && trans.g == 0U && trans.b == 0U);
}

void test_ppm_and_bmp_binary_padding_and_bgr() {
    // 5x3 surface -> row_bytes = 15 -> pad = 1 -> stride = 16 -> img_bytes = 48 -> total = 102.
    rc::Surface surf;
    surf.width = 5;
    surf.height = 3;
    surf.rgb.assign(5U * 3U * 3U, 0U);
    surf.rgb[0] = 11U; surf.rgb[1] = 22U; surf.rgb[2] = 33U;
    size_t br = (2U * 5U + 4U) * 3U;
    surf.rgb[br] = 210U; surf.rgb[br + 1U] = 120U; surf.rgb[br + 2U] = 60U;

    auto ppm = surf.to_ppm_p6();
    std::string hdr = "P6\n5 3\n255\n";
    CHECK(ppm.size() == hdr.size() + 45U);
    CHECK(std::string(ppm.begin(), ppm.begin() + static_cast<std::ptrdiff_t>(hdr.size())) == hdr);
    CHECK(ppm[hdr.size()] == 11U && ppm[hdr.size() + 1U] == 22U && ppm[hdr.size() + 2U] == 33U);

    auto bmp = surf.to_bmp();
    CHECK(bmp.size() == 102U);
    CHECK(bmp[0] == 'B' && bmp[1] == 'M');
    CHECK(read_le32(bmp, 2U) == 102U && read_le32(bmp, 18U) == 5U && read_le32(bmp, 22U) == 3U);
    CHECK(read_le32(bmp, 34U) == 48U);
    // Bottom-right pixel is at first BMP row, column 4, stored BGR.
    size_t bmp_br = 54U + 4U * 3U;
    CHECK(bmp[bmp_br] == 60U && bmp[bmp_br + 1U] == 120U && bmp[bmp_br + 2U] == 210U);
    CHECK(bmp[54U + 15U] == 0U);

    // Invalid 0x0 render returns empty surface cleanly.
    auto empty = rc::render_frame(rc::make_demo_arena(), rc::Viewer{}, rc::ProceduralAtlas{}, 0, 0);
    CHECK(empty.rgb.empty() && empty.to_ppm_p6().empty() && empty.to_bmp().empty());
}

void test_demo_arena_render_and_minimap() {
    auto scene = rc::make_demo_arena();
    rc::ProceduralAtlas atlas;
    rc::Viewer viewer{2.0, 5.5, 0.0, 0.62};
    auto frame = rc::render_frame(scene, viewer, atlas, 120, 80);

    CHECK(frame.zbuf_cols[60] > 0.5 && frame.zbuf_cols[60] < 10.0);
    auto ppm = frame.to_ppm_p6();
    auto bmp = frame.to_bmp();
    CHECK(ppm.size() == 14U + 120U * 80U * 3U && ppm[0] == 'P' && ppm[1] == '6');
    CHECK(bmp.size() == 54U + 120U * 80U * 3U && bmp[0] == 'B' && bmp[1] == 'M');

    std::set<uint32_t> distinct;
    for (size_t i = 0; i + 2U < frame.rgb.size(); i += 3U) {
        distinct.insert((uint32_t(frame.rgb[i]) << 16) | (uint32_t(frame.rgb[i + 1U]) << 8) | frame.rgb[i + 2U]);
    }
    CHECK(distinct.size() > 25U);

    // Top-left minimap border cell (0,0) is drawn at pixel (4, 4) with wall color (180, 190, 200).
    size_t mm = (4U * 120U + 4U) * 3U;
    CHECK(frame.rgb[mm] == 180U && frame.rgb[mm + 1U] == 190U && frame.rgb[mm + 2U] == 200U);
}

#define RUN_TEST(fn)                                       \
    do {                                                   \
        fn();                                              \
        g_tests_run++;                                     \
        std::cout << "  [PASS] " << #fn << "\n";           \
    } while (false)

}  // namespace

int main() {
    RUN_TEST(test_dda_cardinal_and_diagonal_directions);
    RUN_TEST(test_fisheye_elimination_flat_wall);
    RUN_TEST(test_wall_sliding_and_oob_clamping);
    RUN_TEST(test_sliding_doors_open_close_occlusion);
    RUN_TEST(test_zbuffer_sprite_occlusion_and_sorting);
    RUN_TEST(test_procedural_textures_bounds_and_transparency);
    RUN_TEST(test_ppm_and_bmp_binary_padding_and_bgr);
    RUN_TEST(test_demo_arena_render_and_minimap);
    std::cout << "cpp-raycaster: " << g_tests_run << "/" << g_tests_run << " tests passed\n";
    return 0;
}
