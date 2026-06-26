# mini-xr-spatial Developer Guide

## Getting Started

mini-xr-spatial is a header-only-friendly **C99** library. Every `.c` file can be compiled
directly alongside your application, or linked as a static library. No dependencies beyond
the C standard library (`math.h`, `stdlib.h`, `string.h`).

### Quick Build

```bash
make
```

This compiles all examples and demos. Output binaries appear in `./build/`.

### Integrating Into Your Project

**Option A — Direct Compilation:**
```bash
gcc -std=c99 -O2 your_app.c vr_stereo.c ar_tracking.c spatial_map.c gesture_input.c webxr_model.c -lm -o your_app
```

**Option B — Static Library:**
```bash
make lib
# produces libminixr.a
gcc -std=c99 your_app.c -L. -lminixr -lm -o your_app
```

## Architecture

```
┌─────────────────────────────────────────────────────┐
│                  Your Application                    │
├─────────────────────────────────────────────────────┤
│  vr_stereo   │ ar_tracking │ spatial_map │ gesture  │
│  (display)   │  (camera)   │  (mapping)  │ (input)  │
├─────────────────────────────────────────────────────┤
│                  webxr_model (session mgmt)          │
├─────────────────────────────────────────────────────┤
│              C99 stdlib (math, stdlib, string)       │
└─────────────────────────────────────────────────────┘
```

### Module Dependencies

| Module | Depends On |
|---|---|
| `vr_stereo` | nothing |
| `ar_tracking` | nothing |
| `spatial_map` | nothing |
| `gesture_input` | nothing |
| `webxr_model` | nothing |
| Examples | any combination |

All modules are independent and can be used in isolation.

## Design Principles

### 1. Zero Allocation by Default

Context structs are stack-allocated by the caller. Heap allocations only occur
for dynamically-sized containers (point clouds, meshes) and are explicitly
freed via `*_shutdown()` or `*_free()`.

```c
vr_stereo_context_t vr;  // stack allocation
vr_stereo_init(&vr);
// ... use ...
vr_stereo_shutdown(&vr);
```

### 2. No External Math Library

All matrix/vector operations are inlined. Quaternions are stored as `{x,y,z,w}`.
Matrices are stored as 16-element float arrays (column-major for OpenGL
compatibility).

### 3. Data-Oriented Design

Large collections (point clouds, meshes) use struct-of-arrays layouts
and contiguous memory for cache locality.

### 4. Platform Agnostic

No OS-specific calls. Rendering backend, image capture, and display integration
are the application's responsibility. The library provides the math and data
structures; you provide the I/O.

## VR Rendering Pipeline

```
 ┌──────────┐
 │ Head Pose │─────► vr_stereo_update_eye_poses()
 └──────────┘              │
                     ┌─────▼──────┐
                     │ Left Eye   │  Right Eye
                     │ View+Proj  │
                     └─────┬──────┘
              ┌─────────────▼─────────────┐
              │  Render Scene to Texture  │
              │  (application-provided)   │
              └─────────────┬─────────────┘
              ┌─────────────▼─────────────┐
              │  Lens Distortion +        │
              │  Chromatic Aberration     │
              │  Timewarp Reprojection    │
              └─────────────┬─────────────┘
              ┌─────────────▼─────────────┐
              │  Blit to Display          │
              └───────────────────────────┘
```

### Single-Pass Stereo vs Instanced Stereo

- **Multi-pass** (default): render left eye, then right eye. Simple but doubles
  draw calls and state changes.
- **Single-pass**: use geometry shader or multiview extension to render both
  eyes in one pass. Call `vr_single_pass_stereo_begin/end()` to bracket.
- **Instanced**: use `glDraw*Instanced` with `gl_InstanceID` to select eye.
  Call `vr_instanced_stereo_draw()` per mesh.

### Timewarp

Asynchronous TimeWarp (ATW) reprojects the previous frame using the latest
head pose. This reduces perceived latency:

```c
vr_timewarp_update(&vr.timewarp, &latest_head_pose);
vr_matrix4_t reproj = vr_timewarp_get_reprojection(&vr.timewarp);
// Use reprojection matrix in compositor warp pass
```

## AR Tracking Pipeline

```
 ┌────────┐    ┌──────────────────┐
 │ Camera │───►│ FAST Corner      │
 │ Image  │    │ Detection        │
 └────────┘    └────────┬─────────┘
                        │
                  ┌─────▼─────────┐
                  │ Feature        │
                  │ Description    │
                  └─────┬─────────┘
                        │
              ┌─────────▼─────────┐
              │ Feature Matching  │◄── Previous Frame Map
              └─────────┬─────────┘
                        │
              ┌─────────▼─────────┐
              │ PnP Pose          │
              │ Estimation        │
              └─────────┬─────────┘
         ┌──────────────┼──────────────┐
   ┌─────▼─────┐  ┌──────▼──────┐  ┌───▼──────┐
   │ IMU       │  │ Marker      │  │ Plane    │
   │ Integrate │  │ Tracking    │  │ Detection│
   └─────┬─────┘  └──────┬──────┘  └───┬──────┘
         └───────────────┼──────────────┘
                   ┌─────▼─────┐
                   │ Fused 6DOF │
                   │ Pose + Map │
                   └───────────┘
```

## Gesture Recognition

The gesture system classifies hand poses into 8 types:

| Gesture | Detection Criteria |
|---|---|
| Pinch | Thumb tip < 2cm from index tip |
| Grab | Fingertips significantly closer to palm than MCPs |
| Poke | Extended index finger, other fingers curled |
| Point | Extended index, others clearly below |
| Open Hand | All fingers extended |
| Fist | All fingertips close to palm |

Hand data follows the 21-joint convention (wrist, 4 thumb joints, 4 index,
4 middle, 4 ring, 4 pinky, palm).

## Spatial Mapping

### Point Cloud → Mesh Pipeline

1. Accumulate depth frames into `sm_point_cloud_t`
2. `sm_point_cloud_downsample()` — decimate by voxel grid
3. `sm_point_cloud_filter()` — statistical outlier removal
4. `sm_surface_reconstruct()` — TSDF integration + Marching Cubes
5. `sm_surface_smooth()` — Laplacian smoothing (optional)
6. `sm_mesh_simplify()` — edge collapse decimation (optional)

### Collision Detection

Uses Möller–Trumbore ray-triangle intersection. For performance, consider
adding a spatial acceleration structure (BVH, octree) for large meshes.
The current implementation does a linear sweep over all triangles.

## WebXR Session Model

The WebXR module mirrors the browser WebXR Device API:

```
Session states: IDLE → REQUESTED → ENTERED → VISIBLE → FOCUSED → EXITING → ENDED
```

Each frame:
1. `wxr_frame_begin()` — set predicted display time
2. `wxr_frame_get_viewer_pose()` — get XRViewerPose
3. App renders scene using pose data
4. `wxr_frame_end()` — submit frame

Input sources model controllers (grip/aim poses) and hand tracking.
Reference spaces transform poses between coordinate systems.

## Best Practices

1. **Coordinate Systems**: Y-up, right-handed. Units in meters.
2. **IPD**: Default 63mm. Override for individual users.
3. **Frame Timing**: VR targets 90 Hz (~11.1ms), AR typically 60 Hz (~16.7ms).
4. **Memory**: Call `*_shutdown()` for every `*_init()` to avoid leaks.
5. **Thread Safety**: All functions are NOT thread-safe by default. Use
   separate contexts per thread or add your own synchronization.

## Extending

- To add a new gesture: add enum value, implement detector in `gesture_input.c`,
  add to `gi_gesture_classify()`.
- To add a new layer type: add to `wxr_layer_type_t`, handle in rendering
  backend.
- To add a new tracking algorithm: extend `ar_tracking_context_t` and add
  processing to `ar_tracking_update()`.

## License

This code is provided for educational purposes. See LICENSE file if included.
