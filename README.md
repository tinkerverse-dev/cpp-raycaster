# cpp-raycaster

A clean-room software 2D DDA raycasting engine implemented from first principles in pure C++20 STL. It casts vertical screen columns across a discrete tile grid, projects perpendicular wall heights free of fish-eye distortion, handles axis-independent sliding collisions and animated sliding doors, renders billboarded sprites clipped against a 1D depth buffer, overlays a top-down minimap, synthesizes procedural wall and sprite textures, and exports `PPM` (`P6`) and 24-bit `BMP` frames.

## Features

- Independent 2D Digital Differential Analyzer (`DDA`) grid traversal
- Exact perpendicular wall distance projection without radial fish-eye distortion
- Radius-padded sliding wall collision and interactive sliding door traversal
- Column Z-buffer occlusion for depth-sorted billboard sprites
- Procedural mathematical textures (stone mortar, brickwork, timber panel, steel gate)
- Built-in top-down minimap overlay and `PPM` (`P6`) / `BMP` image output

## Algorithmic References

- Amanatides, J. and Woo, A. (1987), *A Fast Voxel Traversal Algorithm for Ray Tracing* (2D grid DDA specialization)
- Standard Euclidean projection and painter depth-buffering fundamentals

## Build and Test

```sh
make all
./build/raycaster frame.ppm
make test
make sanitize
```

## License

MIT
