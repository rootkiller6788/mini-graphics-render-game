# mini-xr-spatial API Reference

## Overview

`mini-xr-spatial` is a C99 library providing XR (VR/AR) and spatial computing primitives.
It includes VR stereo rendering, AR tracking, spatial mapping, gesture input, and a WebXR model.

## Modules

### 1. vr_stereo.h — VR Stereoscopic Rendering

Dual-camera (left/right eye) VR rendering pipeline.

**Types:**
- `vr_stereo_context_t` — main stereo rendering context
- `vr_eye_t` — `VR_EYE_LEFT`, `VR_EYE_RIGHT`
- `vr_stereo_mode_t` — `VR_STEREO_SINGLE_PASS`, `VR_STEREO_INSTANCED`, `VR_STEREO_MULTI_PASS`
- `vr_stereo_config_t` — eye config (IPD, FOV, view/proj matrices)
- `vr_lens_distortion_t` — barrel distortion parameters (k1, k2, k3)
- `vr_chromatic_aberration_t` — chromatic aberration (RGB scale & offset)
- `vr_timewarp_t` — asynchronous timewarp/reprojection

**Core Functions:**
| Function | Description |
|---|---|
| `vr_stereo_init(ctx)` | Initialize stereo context with defaults |
| `vr_stereo_set_ipd(ctx, ipd)` | Set inter-pupillary distance in meters |
| `vr_stereo_set_resolution(ctx, w, h)` | Set per-eye resolution |
| `vr_stereo_update_eye_poses(ctx, head_pose)` | Compute left/right eye poses from head |
| `vr_stereo_compute_view_matrices(ctx)` | Build view matrices from eye poses |
| `vr_stereo_compute_projection(ctx, near, far)` | Build projection matrices from FOV |

**Distortion / Correction:**
| Function | Description |
|---|---|
| `vr_lens_distort(lens, u, v)` | Apply barrel distortion to UV coords |
| `vr_chromatic_correct(chroma, ...)` | Correct chromatic aberration |

**Timewarp:**
| Function | Description |
|---|---|
| `vr_timewarp_init(tw)` | Initialize timewarp tracker |
| `vr_timewarp_update(tw, new_pose)` | Feed new head pose for reprojection |
| `vr_timewarp_get_reprojection(tw)` | Get current reprojection matrix |

**Rendering:**
| Function | Description |
|---|---|
| `vr_single_pass_stereo_begin/end(ctx)` | Enter/exit single-pass stereo mode |
| `vr_instanced_stereo_draw(ctx, mesh, count)` | Draw instanced stereo geometry |
| `vr_create_eye_texture(ctx, eye, w, h)` | Allocate render target per eye |
| `vr_blit_eye_to_screen(ctx, eye)` | Blit eye texture to display |

---

### 2. ar_tracking.h — AR Camera & Tracking

6-DOF pose estimation, SLAM basics, IMU integration, marker/plane detection.

**Types:**
- `ar_tracking_context_t` — tracking state (pose, features, IMU, markers, planes, lighting)
- `ar_pose_6dof_t` — position + orientation quaternion
- `ar_fast_corner_t` — FAST corner with score/level/angle
- `ar_feature_map_t` — feature points with 64-float descriptors
- `ar_match_set_t` — feature match pairs
- `ar_imu_tracker_t` — IMU integrator with bias and velocity
- `ar_marker_t` — square marker (4 corners + pose)
- `ar_plane_t` — plane (normal, center, corners, confidence)
- `ar_lighting_estimate_t` — ambient/directional light estimate

**Core Functions:**

*Feature Detection:*
- `ar_fast_detect(image, w, h, threshold, features)` — FAST corner detection
- `ar_fast_score(image, w, h, pt, score)` — score a single corner
- `ar_feature_describe(image, w, h, features, map)` — compute 8x8 descriptors
- `ar_feature_match(prev, curr, matches, max_dist)` — ratio-test matching

*Pose Estimation:*
- `ar_pose_estimate_pnp(map3d, pts2d, camera, pose)` — PnP pose solve
- `ar_pose_refine(matches, camera, pose, iterations)` — pose refinement

*IMU:*
- `ar_imu_init(imu)` — initialize IMU tracker
- `ar_imu_integrate(imu, sample)` — integrate accel/gyro sample
- `ar_imu_predict_pose(imu, dt, pose)` — predict pose forward
- `ar_imu_fuse_vision(imu, vision_pose)` — complementary filter fusion

*Marker/Plane:*
- `ar_marker_detect(image, w, h, markers)` — detect square markers
- `ar_marker_estimate_pose(marker, camera, size, pose)` — marker pose
- `ar_plane_detect_ransac(map, pose, planes, iter, thresh)` — RANSAC plane detection

*Lighting:*
- `ar_lighting_estimate(image, w, h, lighting)` — ambient + directional estimate

*Cycle:*
- `ar_tracking_update(ctx, image, w, h, timestamp)` — full frame update

---

### 3. spatial_map.h — Spatial Mapping

Point cloud, mesh generation (Marching Cubes), spatial anchors, occlusion, collision.

**Types:**
- `sm_spatial_map_t` — combined spatial map (cloud, meshes, anchors, occlusion, collision)
- `sm_point_cloud_t` — dynamically-allocated point cloud
- `sm_mesh_t` — triangle mesh with bounds tracking
- `sm_spatial_anchor_t` — named persistent world-locked anchor
- `sm_occlusion_mesh_t` — mesh for occluding virtual behind real
- `sm_collision_geom_t` — collision geometry (AABB + mesh)

**Core Functions:**

*Point Cloud:*
- `sm_point_cloud_init/free/add/filter/downsample`

*Mesh:*
- `sm_mesh_init/free/add_triangle/simplify`
- `sm_mesh_generate_from_cloud(cloud, mesh, voxel_size)`
- `sm_surface_reconstruct(map, voxel_size)` — TSDF → mesh

*Marching Cubes:*
- `sm_march_cubes_cell(grid, x, y, z, iso, cell)` — single cell polygonization

*Smoothing:*
- `sm_surface_smooth(mesh, iterations, lambda)` — Laplacian smoothing

*Anchors:*
- `sm_anchor_create/get/update/remove/find_nearest`

*Occlusion:*
- `sm_occlusion_generate/set_opacity`

*Collision:*
- `sm_collision_raycast` — Möller–Trumbore ray-triangle intersection
- `sm_collision_sphere` — sphere vs mesh
- `sm_collision_aabb` — get AABB

*Scanning:*
- `sm_scanning_begin/update/finish/get_progress`

---

### 4. gesture_input.h — Gesture Input

Hand tracking (21 joints), gesture recognition, controller input, gaze, speech, haptics.

**Types:**
- `gi_input_context_t` — combined input state
- `gi_hand_t` — 21 joints per hand (FreiHAND/MediaPipe-style)
- `gi_gesture_t` — recognized gesture (pinch, grab, poke, point, etc.)
- `gi_controller_t` — VR controller (buttons, trigger, grip, joystick)
- `gi_hand_ray_t` — far-interaction ray from hand
- `gi_gaze_t` — gaze origin+direction

**Core Functions:**

*Hand:*
- `gi_hand_update/get_joint/get_palm_normal/get_palm_center`
- `gi_hand_get_fingertip/get_point_direction/get_pinch_center`

*Gestures:*
- `gi_gesture_detect_pinch/grab/poke/point` — individual detectors
- `gi_gesture_classify(hand)` — classify into best gesture

*Controller:*
- `gi_controller_update/button_pressed/button_down/trigger/forward`

*Ray & Gaze:*
- `gi_hand_ray_compute/cast/update`
- `gi_gaze_update/commit_check`

*Interaction:*
- `gi_direct_manipulation_check(hand, obj_pos, radius, gesture)` — near interaction
- `gi_far_interaction_check(ctx, hit)` — far ray interaction

*Haptics:*
- `gi_haptic_trigger/pulse/stop`

*Speech:*
- `gi_speech_init/add_command/recognize/shutdown`

---

### 5. webxr_model.h — WebXR Model

WebXR-compatible session, frame, input, layers, hit testing, anchors model.

**Types:**
- `wxr_session_t` — full session state (views, input, layers, anchors)
- `wxr_session_mode_t` — `WXR_SESSION_AR`, `WXR_SESSION_VR`
- `wxr_reference_space_t` — local, local-floor, bounded-floor, unbounded, viewer
- `wxr_input_source_t` — controller/hand input (grip, aim, trigger, buttons)
- `wxr_layer_t` — quad, cylinder, equirect, cube layers
- `wxr_anchor_t` — world-locked persistent anchor

**Core Functions:**

*Session:*
- `wxr_session_request(mode)` — request AR/VR session
- `wxr_session_enter/exit` — enter/exit immersive session
- `wxr_session_poll_events/shutdown`

*Frame:*
- `wxr_frame_begin(predicted_time)` / `wxr_frame_end`
- `wxr_frame_get_viewer_pose(session, space)` — get XRViewerPose
- `wxr_frame_get_pose(session, space, source)` — get XRPose

*Reference Spaces:*
- `wxr_ref_space_create(type)` — create reference space
- `wxr_ref_space_transform(from, to, pose)` — transform pose between spaces

*Input:*
- `wxr_input_update/get_by_hand`
- `wxr_ray_from_input(source, target)` — compute ray from input pose

*Layers:*
- `wxr_layer_add/update_pose/remove`

*Hit Testing:*
- `wxr_hit_test(session, ray)` — ray-based hit test

*Anchors:*
- `wxr_anchor_create/detach/get_pose`

---

## Building

```
make
```

Requires a C99 compiler (GCC, Clang, MSVC).
No external dependencies.

## File Layout

```
mini-xr-spatial/
  vr_stereo.h/.c        VR stereo rendering
  ar_tracking.h/.c      AR camera tracking
  spatial_map.h/.c      Spatial mapping
  gesture_input.h/.c    Gesture input
  webxr_model.h/.c      WebXR model
  example_vr_stereo.c   Stereo rendering example
  example_ar_gesture.c  AR + gesture example
  example_spatial_webxr.c Spatial + WebXR example
  demo_vr_hand_tracking.c Full VR/hand pipeline demo
  demo_spatial_webxr.c  Full spatial/WebXR pipeline demo
  API.md                This file
  GUIDE.md              Developer guide
  README.md             Project overview
  Makefile              Build system
```
