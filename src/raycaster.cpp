#include "raycaster.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rc {

void Viewer::forward_x_y(double& fx, double& fy) const {
    fx = std::cos(heading_rad);
    fy = std::sin(heading_rad);
}

void Viewer::plane_x_y(double& px, double& py) const {
    // Clockwise 90-degree screen plane scaled by half-FOV tangent
    px = -std::sin(heading_rad) * fov_half_tan;
    py = std::cos(heading_rad) * fov_half_tan;
}

std::vector<uint8_t> Surface::to_ppm_p6() const {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    if (rgb.size() < expected) {
        return {};
    }
    char hdr[64];
    int hlen = std::snprintf(hdr, sizeof(hdr), "P6\n%d %d\n255\n", width, height);
    if (hlen <= 0 || static_cast<size_t>(hlen) >= sizeof(hdr)) {
        return {};
    }
    std::vector<uint8_t> out(static_cast<size_t>(hlen) + expected);
    std::copy(hdr, hdr + hlen, out.begin());
    std::copy_n(rgb.begin(), expected, out.begin() + hlen);
    return out;
}

std::vector<uint8_t> Surface::to_bmp() const {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    if (rgb.size() < expected) {
        return {};
    }
    const int row_bytes = width * 3;
    const int pad = (4 - (row_bytes % 4)) % 4;
    const uint32_t img_bytes = static_cast<uint32_t>((row_bytes + pad) * height);
    const uint32_t file_bytes = 54U + img_bytes;

    std::vector<uint8_t> out(file_bytes, 0U);
    out[0] = 'B';
    out[1] = 'M';
    auto put32 = [&out](size_t off, uint32_t v) {
        out[off] = static_cast<uint8_t>(v & 0xFFU);
        out[off + 1U] = static_cast<uint8_t>((v >> 8) & 0xFFU);
        out[off + 2U] = static_cast<uint8_t>((v >> 16) & 0xFFU);
        out[off + 3U] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    };
    put32(2U, file_bytes);
    put32(10U, 54U);
    put32(14U, 40U);
    put32(18U, static_cast<uint32_t>(width));
    put32(22U, static_cast<uint32_t>(height));
    out[26] = 1U;
    out[28] = 24U;
    put32(34U, img_bytes);

    size_t p = 54U;
    for (int y = height - 1; y >= 0; y--) {
        for (int x = 0; x < width; x++) {
            size_t i = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            out[p++] = rgb[i + 2U];
            out[p++] = rgb[i + 1U];
            out[p++] = rgb[i];
        }
        p += static_cast<size_t>(pad);
    }
    return out;
}

GridScene::GridScene(int w, int h, std::vector<uint8_t> cells)
    : width_(std::max(0, w)), height_(std::max(0, h)), grid_(std::move(cells)) {
    const size_t needed = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    if (grid_.size() < needed) {
        grid_.resize(needed, 1U);
    }
}

uint8_t GridScene::cell(int gx, int gy) const {
    if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) {
        return 1U;
    }
    return grid_[static_cast<size_t>(gy * width_ + gx)];
}

void GridScene::add_door(int gx, int gy, double initial_open) {
    if (gx >= 0 && gx < width_ && gy >= 0 && gy < height_) {
        grid_[static_cast<size_t>(gy * width_ + gx)] = 4U;
        double clamped = std::clamp(initial_open, 0.0, 1.0);
        if (DoorCell* existing = find_door(gx, gy)) {
            existing->open_ratio = clamped;
            existing->opening = false;
            return;
        }
        doors.push_back({gx, gy, clamped, false});
    }
}

DoorCell* GridScene::find_door(int gx, int gy) {
    for (auto& d : doors) {
        if (d.gx == gx && d.gy == gy) return &d;
    }
    return nullptr;
}

const DoorCell* GridScene::find_door(int gx, int gy) const {
    for (const auto& d : doors) {
        if (d.gx == gx && d.gy == gy) return &d;
    }
    return nullptr;
}

bool GridScene::is_solid_for_body(int gx, int gy) const {
    uint8_t v = cell(gx, gy);
    if (v == 0U) return false;
    if (v == 4U) {
        if (const DoorCell* d = find_door(gx, gy)) {
            return d->open_ratio < 0.85;
        }
    }
    return true;
}

void GridScene::step_doors(double dt) {
    if (dt <= 0.0) {
        return;
    }
    for (auto& d : doors) {
        if (d.opening && d.open_ratio < 1.0) {
            d.open_ratio = std::min(1.0, d.open_ratio + dt * 1.5);
        } else if (!d.opening && d.open_ratio > 0.0) {
            d.open_ratio = std::max(0.0, d.open_ratio - dt * 1.5);
        }
    }
}

void move_viewer_sliding(const GridScene& scene, Viewer& viewer, double dx, double dy, double radius) {
    double r = std::max(0.0, radius);
    auto fits = [&scene, r](double px, double py) -> bool {
        int x0 = static_cast<int>(std::floor(px - r));
        int x1 = static_cast<int>(std::floor(px + r));
        int y0 = static_cast<int>(std::floor(py - r));
        int y1 = static_cast<int>(std::floor(py + r));
        for (int gy = y0; gy <= y1; gy++) {
            for (int gx = x0; gx <= x1; gx++) {
                if (scene.is_solid_for_body(gx, gy)) {
                    return false;
                }
            }
        }
        return true;
    };

    if (fits(viewer.x + dx, viewer.y)) {
        viewer.x += dx;
    }
    if (fits(viewer.x, viewer.y + dy)) {
        viewer.y += dy;
    }
}

ColumnSample trace_column_dda(const GridScene& scene, double ox, double oy, double rx, double ry) {
    if (std::fabs(rx) <= 1e-12 && std::fabs(ry) <= 1e-12) {
        return {};
    }

    int gx = static_cast<int>(std::floor(ox));
    int gy = static_cast<int>(std::floor(oy));

    double delta_x = (std::fabs(rx) > 1e-12) ? std::fabs(1.0 / rx) : 1e30;
    double delta_y = (std::fabs(ry) > 1e-12) ? std::fabs(1.0 / ry) : 1e30;

    int step_x = (rx < 0.0) ? -1 : 1;
    int step_y = (ry < 0.0) ? -1 : 1;

    double side_x = (rx < 0.0) ? ((ox - static_cast<double>(gx)) * delta_x)
                               : ((static_cast<double>(gx + 1) - ox) * delta_x);
    double side_y = (ry < 0.0) ? ((oy - static_cast<double>(gy)) * delta_y)
                               : ((static_cast<double>(gy + 1) - oy) * delta_y);

    int axis = 0;
    int max_steps = std::max(128, (scene.width() + scene.height()) * 2);
    for (int iter = 0; iter < max_steps; iter++) {
        if (side_x < side_y) {
            side_x += delta_x;
            gx += step_x;
            axis = 0;
        } else {
            side_y += delta_y;
            gy += step_y;
            axis = 1;
        }

        uint8_t tile = scene.cell(gx, gy);
        if (tile == 0U) {
            continue;
        }

        double raw_perp = std::max(0.0, (axis == 0) ? (side_x - delta_x) : (side_y - delta_y));
        double hit_coord = (axis == 0) ? (oy + raw_perp * ry) : (ox + raw_perp * rx);
        double u = hit_coord - std::floor(hit_coord);
        double perp = std::max(raw_perp, 1e-4);

        if (tile == 4U) {
            if (const DoorCell* d = scene.find_door(gx, gy)) {
                if (u < d->open_ratio) {
                    continue;
                }
                u -= d->open_ratio;
            }
        }
        return {true, perp, static_cast<int>(tile), axis, u};
    }
    return {};
}

Surface render_frame(const GridScene& scene, const Viewer& viewer, const ProceduralAtlas& atlas, int width, int height) {
    Surface surf;
    if (width <= 0 || height <= 0) {
        return surf;
    }
    surf.width = width;
    surf.height = height;
    surf.rgb.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3U, 0U);
    surf.zbuf_cols.assign(static_cast<size_t>(width), 1e30);

    for (int y = 0; y < height; y++) {
        bool ceiling = (y < height / 2);
        uint8_t cval = ceiling ? static_cast<uint8_t>(42 + (y * 28) / std::max(1, height / 2))
                               : static_cast<uint8_t>(38 + ((height - y) * 34) / std::max(1, height / 2));
        for (int x = 0; x < width; x++) {
            size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            surf.rgb[idx] = ceiling ? static_cast<uint8_t>(cval / 2) : cval;
            surf.rgb[idx + 1U] = cval;
            surf.rgb[idx + 2U] = ceiling ? static_cast<uint8_t>(cval + 25U) : static_cast<uint8_t>(cval / 2);
        }
    }

    double fx = 0.0, fy = 0.0, px = 0.0, py = 0.0;
    viewer.forward_x_y(fx, fy);
    viewer.plane_x_y(px, py);

    for (int x = 0; x < width; x++) {
        double cam_x = (2.0 * (static_cast<double>(x) + 0.5) / static_cast<double>(width)) - 1.0;
        double rx = fx + px * cam_x;
        double ry = fy + py * cam_x;

        ColumnSample hit = trace_column_dda(scene, viewer.x, viewer.y, rx, ry);
        if (!hit.hit) continue;
        surf.zbuf_cols[static_cast<size_t>(x)] = hit.perp_dist;

        int line_h = static_cast<int>(static_cast<double>(height) / hit.perp_dist);
        int y0 = std::max(0, (height - line_h) / 2);
        int y1 = std::min(height - 1, (height + line_h) / 2);
        int tex_id = std::clamp(hit.tile_value - 1, 0, 3);
        int tu = std::clamp(static_cast<int>(hit.tex_u * TEX_DIM), 0, TEX_DIM - 1);
        double dim = (hit.axis_hit == 1) ? 0.72 : 1.0;

        for (int y = y0; y <= y1; y++) {
            double v_frac = static_cast<double>(y - ((height - line_h) / 2)) / static_cast<double>(std::max(1, line_h));
            int tv = std::clamp(static_cast<int>(v_frac * TEX_DIM), 0, TEX_DIM - 1);
            Rgb col = atlas.sample(tex_id, tu, tv);
            size_t pidx = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            surf.rgb[pidx] = static_cast<uint8_t>(col.r * dim);
            surf.rgb[pidx + 1U] = static_cast<uint8_t>(col.g * dim);
            surf.rgb[pidx + 2U] = static_cast<uint8_t>(col.b * dim);
        }
    }

    // Billboard sprite projection sorted back-to-front clipped against column Z-buffer
    struct OrderItem {
        size_t idx;
        double dist2;
    };
    std::vector<OrderItem> order;
    for (size_t i = 0U; i < scene.sprites.size(); i++) {
        double dx = scene.sprites[i].x - viewer.x;
        double dy = scene.sprites[i].y - viewer.y;
        order.push_back({i, dx * dx + dy * dy});
    }
    std::sort(order.begin(), order.end(), [](const OrderItem& a, const OrderItem& b) {
        return a.dist2 > b.dist2;
    });

    double det = px * fy - fx * py;
    if (std::fabs(det) > 1e-12) {
        double inv_det = 1.0 / det;
        for (const auto& item : order) {
            const auto& sp = scene.sprites[item.idx];
            double sx = sp.x - viewer.x;
            double sy = sp.y - viewer.y;
            double cam_u = inv_det * (fy * sx - fx * sy);
            double cam_z = inv_det * (-py * sx + px * sy);
            if (cam_z <= 0.2) continue;

            double screen_x_d = (static_cast<double>(width) * 0.5) * (1.0 + cam_u / cam_z);
            double size_d = std::fabs(static_cast<double>(height) / cam_z);
            if (!std::isfinite(screen_x_d) || !std::isfinite(size_d) || size_d < 1.0) continue;

            double half_d = size_d * 0.5;
            double x_start_d = screen_x_d - half_d;
            double x_end_d = screen_x_d + half_d;
            if (x_end_d < 0.0 || x_start_d >= static_cast<double>(width)) continue;

            double y_start_d = (static_cast<double>(height) - size_d) * 0.5;
            double y_end_d = (static_cast<double>(height) + size_d) * 0.5;
            int sx0 = std::max(0, static_cast<int>(std::floor(x_start_d)));
            int sx1 = std::min(width - 1, static_cast<int>(std::ceil(x_end_d)));
            int sy0 = std::max(0, static_cast<int>(std::floor(y_start_d)));
            int sy1 = std::min(height - 1, static_cast<int>(std::ceil(y_end_d)));

            for (int col_x = sx0; col_x <= sx1; col_x++) {
                if (cam_z >= surf.zbuf_cols[static_cast<size_t>(col_x)]) continue;
                double u_norm = (static_cast<double>(col_x) - x_start_d) / size_d;
                int tu = std::clamp(static_cast<int>(u_norm * TEX_DIM), 0, TEX_DIM - 1);
                for (int row_y = sy0; row_y <= sy1; row_y++) {
                    double v_norm = (static_cast<double>(row_y) - y_start_d) / size_d;
                    int tv = std::clamp(static_cast<int>(v_norm * TEX_DIM), 0, TEX_DIM - 1);
                    Rgb col = atlas.sample(sp.texture_id, tu, tv);
                    if (col.r == 0U && col.g == 0U && col.b == 0U) continue;
                    size_t pidx = (static_cast<size_t>(row_y) * static_cast<size_t>(width) + static_cast<size_t>(col_x)) * 3U;
                    surf.rgb[pidx] = col.r;
                    surf.rgb[pidx + 1U] = col.g;
                    surf.rgb[pidx + 2U] = col.b;
                }
            }
        }
    }

    // Top-left minimap overlay
    int cell_px = std::max(2, std::min(6, width / 40));
    for (int gy = 0; gy < scene.height(); gy++) {
        for (int gx = 0; gx < scene.width(); gx++) {
            uint8_t tile = scene.cell(gx, gy);
            Rgb mc = (tile == 0U) ? Rgb{25, 28, 34} : ((tile == 4U) ? Rgb{200, 180, 60} : Rgb{180, 190, 200});
            for (int py_m = 0; py_m < cell_px; py_m++) {
                for (int px_m = 0; px_m < cell_px; px_m++) {
                    int sx = 4 + gx * cell_px + px_m;
                    int sy = 4 + gy * cell_px + py_m;
                    if (sx < width && sy < height) {
                        size_t pidx = (static_cast<size_t>(sy) * static_cast<size_t>(width) + static_cast<size_t>(sx)) * 3U;
                        surf.rgb[pidx] = mc.r;
                        surf.rgb[pidx + 1U] = mc.g;
                        surf.rgb[pidx + 2U] = mc.b;
                    }
                }
            }
        }
    }
    return surf;
}

GridScene make_demo_arena() {
    std::vector<uint8_t> map = {
        1,1,1,1,1,1,1,1,1,1,
        1,0,0,0,2,0,0,0,0,1,
        1,0,0,0,2,0,3,3,0,1,
        1,0,0,0,0,0,0,0,0,1,
        1,2,2,0,1,1,0,2,2,1,
        1,0,0,0,0,0,0,0,0,1,
        1,0,3,0,0,0,0,3,0,1,
        1,0,0,0,0,0,0,0,0,1,
        1,1,1,1,1,1,1,1,1,1,
    };
    GridScene scene(10, 9, std::move(map));
    scene.add_door(4, 3, 0.0);
    scene.sprites.push_back({6.5, 5.5, 4});
    scene.sprites.push_back({2.5, 7.2, 4});
    return scene;
}

}  // namespace rc
