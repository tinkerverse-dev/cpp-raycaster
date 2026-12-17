#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rc {

inline constexpr int TEX_DIM = 32;

struct Rgb {
    uint8_t r{0};
    uint8_t g{0};
    uint8_t b{0};
};

struct SpriteItem {
    double x{0.0};
    double y{0.0};
    int texture_id{4};
};

struct DoorCell {
    int gx{0};
    int gy{0};
    double open_ratio{0.0};  // 0.0 closed .. 1.0 fully open
    bool opening{false};
};

struct Viewer {
    double x{2.5};
    double y{2.5};
    double heading_rad{0.0};
    double fov_half_tan{0.62};

    void forward_x_y(double& fx, double& fy) const;
    void plane_x_y(double& px, double& py) const;
};

class ProceduralAtlas {
public:
    ProceduralAtlas();
    Rgb sample(int tex_id, int u, int v) const;

private:
    std::array<std::array<Rgb, TEX_DIM * TEX_DIM>, 5> textures_{};
};

struct Surface {
    int width{0};
    int height{0};
    std::vector<uint8_t> rgb;
    std::vector<double> zbuf_cols;

    std::vector<uint8_t> to_ppm_p6() const;
    std::vector<uint8_t> to_bmp() const;
};

class GridScene {
public:
    GridScene(int w, int h, std::vector<uint8_t> cells);

    int width() const { return width_; }
    int height() const { return height_; }
    uint8_t cell(int gx, int gy) const;
    void add_door(int gx, int gy, double initial_open = 0.0);
    DoorCell* find_door(int gx, int gy);
    const DoorCell* find_door(int gx, int gy) const;
    bool is_solid_for_body(int gx, int gy) const;
    void step_doors(double dt);

    std::vector<SpriteItem> sprites;
    std::vector<DoorCell> doors;

private:
    int width_;
    int height_;
    std::vector<uint8_t> grid_;
};

void move_viewer_sliding(const GridScene& scene, Viewer& viewer, double dx, double dy, double radius = 0.22);

struct ColumnSample {
    bool hit{false};
    double perp_dist{1e9};
    int tile_value{0};
    int axis_hit{0};
    double tex_u{0.0};
};

ColumnSample trace_column_dda(const GridScene& scene, double ox, double oy, double rx, double ry);
Surface render_frame(const GridScene& scene, const Viewer& viewer, const ProceduralAtlas& atlas, int width, int height);
GridScene make_demo_arena();

}  // namespace rc
