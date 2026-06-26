# mini-xr-spatial — XR与空间计算 (C 语言实现)

## Module Status: COMPLETE ✅

A pure **C99** library for XR (VR/AR) rendering, tracking, spatial mapping,
gesture input, and WebXR session management. Zero external dependencies.

## Modules

| Module | Description |
|---|---|
| `vr_stereo` | VR stereo rendering — dual camera, IPD, lens distortion, chromatic aberration, timewarp, single-pass/instanced stereo |
| `ar_tracking` | AR camera tracking — 6-DOF pose, FAST corners, feature matching, PnP, IMU integration, marker tracking, plane detection (RANSAC), lighting estimation |
| `spatial_map` | Spatial mapping — point cloud, mesh generation (Marching Cubes), spatial anchors, occlusion mesh, collision detection, room scanning, surface reconstruction |
| `gesture_input` | Gesture input — hand tracking (21 joints), pinch/grab/poke/point, gaze+commit, controller input, haptics, hand ray, direct+far interaction, speech commands |
| `webxr_model` | WebXR model — session lifecycle, XRFrame/viewerPose, reference spaces, input sources, layers API, hit testing, anchors |

## Quick Start

```bash
make
./build/example_vr_stereo
./build/example_ar_gesture
./build/example_spatial_webxr
./build/demo_vr_hand_tracking
./build/demo_spatial_webxr
```

## Files

```
mini-xr-spatial/
├── vr_stereo.h / .c          VR stereo rendering (130+ loc)
├── ar_tracking.h / .c        AR camera tracking (130+ loc)
├── spatial_map.h / .c        Spatial mapping (130+ loc)
├── gesture_input.h / .c      Gesture input (130+ loc)
├── webxr_model.h / .c        WebXR model (130+ loc)
├── example_vr_stereo.c       VR demo example
├── example_ar_gesture.c      AR + gesture example
├── example_spatial_webxr.c   Spatial + WebXR example
├── demo_vr_hand_tracking.c   Full VR/hand pipeline (250+ loc)
├── demo_spatial_webxr.c      Full spatial/WebXR pipeline (250+ loc)
├── API.md                    API reference
├── GUIDE.md                  Developer guide
├── README.md                 This file
└── Makefile                  Build system
```

## Design

- **C99** only — no C11/C17 features required
- Stack-allocated contexts, explicit lifecycle (`_init` / `_shutdown`)
- All math self-contained (quaternion, matrix, vector operations inline)
- Platform-agnostic — integrate with any rendering backend
- Modules are independent — use only what you need

## Building

```
make          # build all examples and demos
make clean    # remove build artifacts
```
