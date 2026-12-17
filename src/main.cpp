#include "raycaster.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    std::string out_path = (argc >= 2) ? argv[1] : "raycast.ppm";
    auto scene = rc::make_demo_arena();
    rc::Viewer viewer{2.0, 2.5, 0.25, 0.62};
    rc::ProceduralAtlas atlas;
    auto frame = rc::render_frame(scene, viewer, atlas, 240, 135);
    auto ppm = frame.to_ppm_p6();
    std::ofstream out(out_path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(ppm.data()), static_cast<std::streamsize>(ppm.size()));
    std::cout << "Rendered clean-room raycast frame 240x135 to " << out_path << "\n";
    return 0;
}
