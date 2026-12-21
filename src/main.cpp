#include "raycaster.hpp"

#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string out_path = "raycast.ppm";
    if (argc == 2) {
        std::string arg = argv[1];
        if (arg == "-h" || arg == "--help") {
            std::cout << "Usage: raycaster [output.ppm|output.bmp]\n";
            return 0;
        }
        if (!arg.empty() && arg[0] == '-') {
            std::cerr << "Unknown option: " << arg << "\n";
            return 1;
        }
        out_path = arg;
    } else if (argc > 2) {
        std::cerr << "Usage: raycaster [output.ppm|output.bmp]\n";
        return 1;
    }

    auto scene = rc::make_demo_arena();
    rc::Viewer viewer{2.0, 2.5, 0.25, 0.62};
    rc::ProceduralAtlas atlas;
    auto frame = rc::render_frame(scene, viewer, atlas, 240, 135);
    bool as_bmp = out_path.size() >= 4U && out_path.substr(out_path.size() - 4U) == ".bmp";
    auto bytes = as_bmp ? frame.to_bmp() : frame.to_ppm_p6();

    std::ofstream out(out_path, std::ios::binary);
    if (!out) {
        std::cerr << "Failed to open output file: " << out_path << "\n";
        return 1;
    }
    out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!out) {
        std::cerr << "Failed to write image bytes to: " << out_path << "\n";
        return 1;
    }
    std::cout << "Rendered raycast frame 240x135 (" << (as_bmp ? "BMP" : "PPM") << ") to " << out_path << "\n";
    return 0;
}
