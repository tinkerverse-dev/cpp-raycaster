# cpp-raycaster

[![CI](https://github.com/tinkerverse-dev/cpp-raycaster/actions/workflows/ci.yml/badge.svg)](https://github.com/tinkerverse-dev/cpp-raycaster/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A software 2D DDA raycasting engine implemented from first principles in pure C++20 STL. It casts vertical screen columns across a discrete tile grid, projects perpendicular wall heights free of radial fish-eye distortion, resolves axis-independent sliding wall collisions and animated sliding doors, composites depth-sorted billboard sprites against a 1D column Z-buffer, draws a top-down minimap overlay, synthesizes procedural wall/sprite textures, and exports `PPM` (`P6`) and 24-bit `BMP` frames.

## Architecture

```text
  Viewer (x, y, heading_rad, fov_half_tan)
           |
           v
  Per-Column Ray (fx + px * cam_x, fy + py * cam_x)
           |
           v
  +-----------------------+     step grid cells + sliding door open_ratio
  |   trace_column_dda    |---> perp_dist (fish-eye free) + tex_u + axis_hit
  +-----------------------+
           |
           v
  +-----------------------+     record zbuf_cols[x] = perp_dist
  | Wall Column Renderer  |---> ProceduralAtlas sample + Y-side shading
  +-----------------------+
           |
           v
  +-----------------------+     back-to-front distance sort
  |  Billboard Sprites    |---> column Z-buffer clip + color-key (0,0,0)
  +-----------------------+
           |
           v
  Minimap Overlay ---> Surface::to_ppm_p6() / Surface::to_bmp()
```

## Module Layout

- `include/raycaster.hpp`: `Viewer`, `GridScene`, `DoorCell`, `SpriteItem`, `ProceduralAtlas`, `Surface`, and `ColumnSample` APIs
- `src/raycaster.cpp`: 2D DDA grid traversal, sliding collision solver, animated doors, wall/sprite/minimap renderer, and `PPM`/`BMP` encoders
- `src/textures.cpp`: 32x32 procedural texture atlas (ashlar masonry, diagonal brickwork, timber slats, steel gate ribs, beacon sprite)
- `src/main.cpp`: CLI demo binary exporting `240x135` `.ppm` or `.bmp` frames
- `tests/test_main.cpp`: 8 unit tests covering cardinal/diagonal DDA, fish-eye elimination, wall sliding, door occlusion, Z-buffer sprite sorting, procedural textures, and BMP/PPM binary layout

## Algorithmic References

- Amanatides, J. and Woo, A. (1987), *A Fast Voxel Traversal Algorithm for Ray Tracing* (2D grid DDA specialization)
- Standard Euclidean projection and painter depth-buffering fundamentals

## Build, Run, and Test

```sh
make all
./build/raycaster frame.ppm
./build/raycaster frame.bmp
make test
make sanitize
```

Sample output:

```text
Rendered raycast frame 240x135 (PPM) to frame.ppm
```

## Design Trade-offs

- **Offline `PPM`/`BMP` frame output for headless CI**: rendering into an in-memory `Surface` avoids SDL/X11/OpenGL dependencies so every column ray, door state, and sprite Z-buffer test runs deterministically under ASan/UBSan on headless servers.
- **Unnormalized camera-plane rays**: keeping `(rx, ry) = forward + plane * cam_x` yields perpendicular distance directly from `side - delta`, eliminating fish-eye curvature without trigonometric corrections per column.
- **Static 32x32 procedural atlas**: synthesizing textures mathematically keeps the repository binary-free while providing distinct visual patterns for walls, gates, and transparent sprites.

## License

MIT
