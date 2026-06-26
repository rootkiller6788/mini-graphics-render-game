#include "spatial_map.h"
#include "webxr_model.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(void) {
    printf("=== mini-xr-spatial: Spatial Mapping + WebXR Example ===\n\n");

    printf("-- Spatial Map --\n");
    sm_spatial_map_t smap;
    sm_spatial_map_init(&smap);

    printf("  Initialized. Point cloud capacity: %d\n", smap.point_cloud.capacity);

    printf("\n  Adding points to cloud...\n");
    for (int i = 0; i < 200; i++) {
        sm_vec3_t pos = {
            (float)(rand() % 100) / 50.0f - 1.0f,
            (float)(rand() % 100) / 50.0f - 1.0f,
            (float)(rand() % 100) / 50.0f - 1.0f
        };
        sm_vec3_t normal = {0, 1, 0};
        uint32_t color = (uint32_t)(rand() % 0xFFFFFF);
        sm_point_cloud_add(&smap.point_cloud, pos, normal, color, 0.9f);
    }
    printf("  Cloud has %d points\n", smap.point_cloud.count);

    printf("  Cleaning up points...\n");
    sm_point_cloud_downsample(&smap.point_cloud, 0.5f);
    printf("  After downsample: %d points\n", smap.point_cloud.count);
    sm_point_cloud_filter(&smap.point_cloud, 0.3f, 2);
    printf("  After filter: %d points\n", smap.point_cloud.count);

    printf("\n-- Mesh Operations --\n");
    sm_mesh_t mesh;
    sm_mesh_init(&mesh, 1024);

    sm_vec3_t v0 = {0,0,0}, v1 = {1,0,0}, v2 = {0,1,0};
    sm_mesh_add_triangle(&mesh, v0, v1, v2, 1);
    sm_mesh_add_triangle(&mesh, v1, (sm_vec3_t){1,1,0}, v2, 1);

    printf("  Mesh has %d triangles\n", mesh.count);
    printf("  Mesh bounds: min=(%.2f,%.2f,%.2f) max=(%.2f,%.2f,%.2f)\n",
           mesh.bounds_min.x, mesh.bounds_min.y, mesh.bounds_min.z,
           mesh.bounds_max.x, mesh.bounds_max.y, mesh.bounds_max.z);

    for (int i = 0; i < 20; i++) {
        sm_vec3_t a = {(float)i*0.05f, 0, 0};
        sm_vec3_t b = {(float)i*0.05f, 0.1f, 0};
        sm_vec3_t c = {(float)(i+1)*0.05f, 0, 0};
        sm_mesh_add_triangle(&mesh, a, b, c, 1);
    }
    printf("  After adding: %d triangles\n", mesh.count);
    sm_mesh_simplify(&mesh, 0.5f);
    printf("  After simplify (50%%): %d triangles\n", mesh.count);

    sm_surface_smooth(&mesh, 3, 0.3f);
    printf("  Surface smoothed (3 iterations, lambda=0.3)\n");

    printf("\n-- Spatial Anchors --\n");
    sm_pose_t anc_pose = {{0,0,0},{0,0,0,1}};
    int aid1 = sm_anchor_create(&smap.anchors, &anc_pose, "table_corner");
    anc_pose.position.x = 1.0f;
    int aid2 = sm_anchor_create(&smap.anchors, &anc_pose, "door_frame");
    printf("  Created anchors: %d (table_corner), %d (door_frame)\n", aid1, aid2);
    printf("  Total anchors: %d\n", smap.anchors.count);

    sm_spatial_anchor_t retrieved;
    if (sm_anchor_get(&smap.anchors, aid1, &retrieved)) {
        printf("  Retrieved '%s' at (%.2f, %.2f, %.2f)\n",
               retrieved.name, retrieved.pose.position.x,
               retrieved.pose.position.y, retrieved.pose.position.z);
    }

    sm_vec3_t query = {0.8f, 0.0f, 0.0f};
    int nearest = sm_anchor_find_nearest(&smap.anchors, &query, 5.0f);
    printf("  Nearest anchor to (%.1f,%.1f,%.1f): %d\n", query.x, query.y, query.z, nearest);

    printf("\n-- Collision Detection --\n");
    sm_collision_geom_t col = {0};
    col.mesh = &mesh;
    col.aabb_min = mesh.bounds_min;
    col.aabb_max = mesh.bounds_max;

    sm_vec3_t ray_origin = {0.5f, 0.05f, -1.0f};
    sm_vec3_t ray_dir = {0.0f, 0.0f, 1.0f};
    sm_vec3_t hit_pt, hit_nm;
    bool hit = sm_collision_raycast(&col, &ray_origin, &ray_dir, &hit_pt, &hit_nm);
    printf("  Raycast hit: %d\n", hit);
    if (hit) printf("    hit=(%.2f,%.2f,%.2f) normal=(%.2f,%.2f,%.2f)\n",
                     hit_pt.x, hit_pt.y, hit_pt.z, hit_nm.x, hit_nm.y, hit_nm.z);

    sm_vec3_t sphere = {0.5f, 0.05f, 0.0f};
    printf("  Sphere collision: %d\n", sm_collision_sphere(&col, &sphere, 0.2f));

    printf("\n-- Scanning Simulation --\n");
    sm_point_cloud_t scan_frame;
    sm_point_cloud_init(&scan_frame, 100);
    for (int i = 0; i < 50; i++) {
        sm_vec3_t p = {(float)i*0.01f, 0, 0};
        sm_point_cloud_add(&scan_frame, p, (sm_vec3_t){0,1,0}, 0xFFFFFF, 1.0f);
    }
    sm_scanning_begin(&smap, (sm_vec3_t){0,0,0}, (sm_vec3_t){5,5,5});
    for (int s = 0; s < 10; s++) {
        sm_pose_t spose = {{(float)s*0.1f, 0, 0},{0,0,0,1}};
        sm_scanning_update(&smap, &scan_frame, &spose);
    }
    sm_scanning_finish(&smap);
    float progress;
    sm_scanning_get_progress(&smap, &progress);
    printf("  Scan progress: %.1f %%\n", progress * 100.0f);

    printf("\n-- WebXR Session --\n");
    wxr_session_t session;
    wxr_session_request(&session, WXR_SESSION_VR);
    printf("  Session mode: %d, state: %d\n", session.mode, session.state);

    if (wxr_session_enter(&session)) {
        printf("  Entered session. State: %d\n", session.state);
    }

    wxr_frame_begin(&session, 0.016);
    wxr_viewer_pose_t vp = wxr_frame_get_viewer_pose(&session, &session.ref_space);
    printf("  Frame %d, views: %d\n", session.frame_id, vp.view_count);
    wxr_frame_end(&session);

    printf("\n-- Reference Spaces --\n");
    wxr_reference_space_t local = wxr_ref_space_create(WXR_REF_SPACE_LOCAL);
    wxr_reference_space_t floor = wxr_ref_space_create(WXR_REF_SPACE_LOCAL_FLOOR);
    wxr_reference_space_t bounded = wxr_ref_space_create(WXR_REF_SPACE_BOUNDED_FLOOR);
    printf("  Local: y-offset=%.2f\n", local.origin_offset.position.y);
    printf("  Floor: y-offset=%.2f\n", floor.origin_offset.position.y);
    printf("  Bounded: bounds=(%.1f,%.1f,%.1f)-(%.1f,%.1f,%.1f)\n",
           bounded.bounds_min.x, bounded.bounds_min.y, bounded.bounds_min.z,
           bounded.bounds_max.x, bounded.bounds_max.y, bounded.bounds_max.z);

    printf("\n-- WebXR Input --\n");
    wxr_input_source_t left_src = {0};
    left_src.id = 0;
    left_src.handedness = WXR_HAND_LEFT;
    left_src.grip_pose.position = (wxr_vec3_t){-0.2f, 0.0f, -0.5f};
    left_src.trigger = 0.5f;
    wxr_input_update(&session.input, &left_src);

    wxr_input_source_t *src = wxr_input_get_by_hand(&session.input, WXR_HAND_LEFT);
    if (src) printf("  Left hand input found, trigger=%.2f\n", src->trigger);

    printf("\n-- WebXR Layers --\n");
    wxr_layer_t quad = {WXR_LAYER_QUAD, 1, {{0,0,-1},{0,0,0,1}}, 1.0f, 1.0f, 0,0, 3, 1.0f, 0};
    wxr_layer_add(&session.layers, &quad);
    printf("  Layers: %d\n", session.layers.count);

    printf("\n-- WebXR Anchors --\n");
    wxr_pose_t wax = {{3,0,-5},{0,0,0,1}};
    int waid = wxr_anchor_create(&session.anchors, &wax);
    printf("  Created anchor %d\n", waid);
    wxr_pose_t ret_pose = wxr_anchor_get_pose(&session.anchors, waid);
    printf("  Anchor pose: (%.1f,%.1f,%.1f)\n",
           ret_pose.position.x, ret_pose.position.y, ret_pose.position.z);
    wxr_anchor_detach(&session.anchors, waid);
    printf("  Anchor detached\n");

    printf("\n-- Session Lifecycle --\n");
    wxr_session_poll_events(&session);
    wxr_session_exit(&session);
    printf("  Exited. Final state: %d (0=ended)\n", session.state);

    sm_mesh_free(&mesh);
    sm_point_cloud_free(&scan_frame);
    sm_spatial_map_shutdown(&smap);

    printf("\n=== Example Complete ===\n");
    return 0;
}
