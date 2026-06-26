# Mini Graphics Render Game

## Module Status: COMPLETE ✅

**From-scratch, zero-dependency C implementations** of computer graphics, rendering APIs, game engines, and spatial computing concepts. Modules cover rasterization, ray tracing, GPU pipeline simulation, ECS game architecture, physics, and XR spatial computing.

## Modules

| Module | Topics | Key References |
|--------|--------|----------------|
| [mini-computer-graphics](mini-computer-graphics/) | Rasterization (line/Bresenham, triangle fill), ray tracing (BVH, Phong), clipping, projection | MIT 6.837, Shirley "Fundamentals" |
| [mini-graphics-api](mini-graphics-api/) | GPU pipeline (vertex/fragment/mesh shader), OpenGL sim, Vulkan descriptor sets, texture/mipmap, framebuffer | OpenGL 4.6, Vulkan 1.3 |
| [mini-game-engine](mini-game-engine/) | ECS (entity/component/system), scene graph, physics (rigid body/collision), animation (skeletal/blend), game loop | Unity, Unreal, ECS pattern |
| [mini-data-visualization](mini-data-visualization/) | Charting (bar/line/pie/scatter), D3-like data join, SVG path builder, canvas 2D sim, color scales | D3.js, Vega-Lite |
| [mini-xr-spatial](mini-xr-spatial/) | VR stereo rendering (two views), AR camera/tracking, spatial mapping, gesture input, WebXR model | Khronos OpenXR, WebXR |

## Design Philosophy

- **Zero external dependencies** — pure C (C99/C11), only `libc` and `libm`
- **Self-contained modules** — each directory has its own `Makefile`, `include/`, `src/`, `examples/`, `demos/`, `tests/`
- **Software-rendered graphics** — educational models of GPU pipelines, ray tracing, and game engines
- **Theory-to-code mapping** — every module includes `docs/` with course-alignment notes
- **Practical demos** — rasterization renderer, ray tracer, ECS game engine, VR stereo renderer, and more

## Building

Each module is standalone. Navigate to a module directory and run:

```bash
cd mini-computer-graphics
make all    # build everything
make test   # run tests
```

Requires **GCC** and **GNU Make**.

## Project Structure

```
mini-graphics-render-game/
├── mini-computer-graphics/      # Computer Graphics
├── mini-graphics-api/           # Graphics API
├── mini-game-engine/            # Game Engine
├── mini-data-visualization/     # Data Visualization
└── mini-xr-spatial/             # XR Spatial Computing
```

## License

MIT
