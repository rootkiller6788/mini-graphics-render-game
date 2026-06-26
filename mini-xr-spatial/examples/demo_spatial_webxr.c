#include "spatial_map.h"
#include "webxr_model.h"
#include "ar_tracking.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static wxr_ray_t make_ray(float ox, float oy, float oz, float dx, float dy, float dz) {
    wxr_ray_t r = {{ox, oy, oz}, {dx, dy, dz}};
    return r;
}

static void print_matrix(const char *label, const wxr_matrix4_t *m) {
    printf("  %s:\n", label);
    for (int row = 0; row < 4; row++) {
        printf("    ");
        for (int col = 0; col < 4; col++)
            printf("%7.3f ", m->elements[row * 4 + col]);
        printf("\n");
    }
}

int main(void) {
    printf("=============================================\n");
    printf("  mini-xr-spatial: Spatial + WebXR Full Demo\n");
    printf("=============================================\n\n");

    printf("--- Part 1: Spatial Mapping Pipeline ---\n");

    sm_spatial_map_t smap;
    sm_spatial_map_init(&smap);

    printf("\n[1.1] Building point cloud...\n");

    for (int i = 0; i < 500; i++) {
        float angle = (float)(i % 100) * 0.0628f;
        float radius = 1.5f + 0.5f * sinf(angle * 3.0f);
        sm_vec3_t pos = {radius * cosf(angle), sinf(angle * 5.0f) * 0.3f + 0.5f, radius * sinf(angle)};
        sm_vec3_t normal = {0, 1, 0};
        uint32_t color = (uint32_t)((i * 5000) % 0xFFFFFF);
        sm_point_cloud_add(&smap.point_cloud, pos, normal, color, 0.75f + 0.25f * sinf(angle));
    }
    printf("  Cloud: %d points\n", smap.point_cloud.count);
    printf("  Bounds: min=(%.2f,%.2f,%.2f) max=(%.2f,%.2f,%.2f)\n",
           smap.point_cloud.bounds_min.x, smap.point_cloud.bounds_min.y,
           smap.point_cloud.bounds_min.z, smap.point_cloud.bounds_max.x,
           smap.point_cloud.bounds_max.y, smap.point_cloud.bounds_max.z);

    printf("\n[1.2] Cleaning point cloud...\n");
    sm_point_cloud_downsample(&smap.point_cloud, 0.3f);
    printf("  After downsample: %d points\n", smap.point_cloud.count);
    sm_point_cloud_filter(&smap.point_cloud, 0.2f, 3);
    printf("  After filter: %d points\n", smap.point_cloud.count);

    printf("\n[1.3] Mesh generation simulation...\n");
    sm_mesh_init(&smap.meshes[smap.mesh_count], 2048);
    sm_mesh_t *room = &smap.meshes[smap.mesh_count];
    smap.mesh_count++;

    sm_vec3_t floor_corners[4] = {{-2,0,-2},{2,0,-2},{2,0,2},{-2,0,2}};
    sm_mesh_add_triangle(room, floor_corners[0], floor_corners[1], floor_corners[2], 1);
    sm_mesh_add_triangle(room, floor_corners[0], floor_corners[2], floor_corners[3], 1);

    sm_vec3_t wall1[4] = {{-2,0,2},{-2,3,2},{2,3,2},{2,0,2}};
    sm_mesh_add_triangle(room, wall1[0], wall1[1], wall1[2], 2);
    sm_mesh_add_triangle(room, wall1[0], wall1[2], wall1[3], 2);

    sm_vec3_t table_top[4] = {{-0.5f,0.8f,-0.5f},{0.5f,0.8f,-0.5f},
                               {0.5f,0.8f,0.5f},{-0.5f,0.8f,0.5f}};
    sm_mesh_add_triangle(room, table_top[0], table_top[1], table_top[2], 3);
    sm_mesh_add_triangle(room, table_top[0], table_top[2], table_top[3], 3);
    printf("  Room mesh: %d triangles\n", room->count);

    printf("\n[1.4] Surface smoothing...\n");
    sm_surface_smooth(room, 5, 0.3f);
    printf("  Smoothed (5 iterations)\n");

    sm_mesh_simplify(room, 0.8f);
    printf("  Simplified: %d triangles remain\n", room->count);

    printf("\n[1.5] Spatial Anchors...\n");
    sm_pose_t anchors_to_create[] = {
        {{-2,0,2},{0,0,0,1}},
        {{2,0,2},{0,0,0,1}},
        {{0,0.8f,0},{0,0,0,1}},
        {{-1,0,-1},{0,0,0,1}},
        {{1,0,-1},{0,0,0,1}},
    };
    const char *anchor_names[] = {"corner_sw", "corner_se", "table_center",
                                   "wall_front_left", "wall_front_right"};
    int n_anchors = sizeof(anchors_to_create) / sizeof(anchors_to_create[0]);
    printf("  Creating %d anchors:\n", n_anchors);
    for (int i = 0; i < n_anchors; i++) {
        int id = sm_anchor_create(&smap.anchors, &anchors_to_create[i], anchor_names[i]);
        printf("    [%d] '%s' at (%.1f,%.1f,%.1f)\n",
               id, anchor_names[i],
               anchors_to_create[i].position.x,
               anchors_to_create[i].position.y,
               anchors_to_create[i].position.z);
    }

    sm_vec3_t qpos = {0.5f, 1.0f, 0.5f};
    int nearest = sm_anchor_find_nearest(&smap.anchors, &qpos, 5.0f);
    if (nearest >= 0) {
        printf("  Nearest to (%.1f,%.1f,%.1f): '%s' (id=%d)\n",
               qpos.x, qpos.y, qpos.z, smap.anchors.anchors[nearest].name, nearest);
    }

    printf("\n[1.6] Collision tests...\n");
    sm_collision_geom_t col = {0};
    col.mesh = room;
    col.aabb_min = room->bounds_min;
    col.aabb_max = room->bounds_max;

    struct { sm_vec3_t o; sm_vec3_t d; const char *name; } rays[] = {
        {{0, 1.5f, 0}, {0, -1, 0}, "looking down at floor"},
        {{0, 1.0f, 1.5f}, {0, 0, -1}, "looking at table"},
        {{0, 2.0f, 0}, {0, 0, -1}, "looking at back wall"},
        {{-3, 1.5f, 0}, {1, 0, 0}, "outside looking in"},
    };
    int n_rays = sizeof(rays) / sizeof(rays[0]);
    for (int i = 0; i < n_rays; i++) {
        sm_vec3_t hp, hn;
        bool h = sm_collision_raycast(&col, &rays[i].o, &rays[i].d, &hp, &hn);
        printf("  Ray %d '%s': hit=%d", i, rays[i].name, h);
        if (h) printf(" at (%.2f,%.2f,%.2f)", hp.x, hp.y, hp.z);
        printf("\n");
    }

    sm_vec3_t spheres[] = {{0,0.85f,0}, {0,0,0}, {1,1,1}};
    for (int i = 0; i < 3; i++) {
        printf("  Sphere (%.1f,%.1f,%.1f) r=0.2: collision=%d\n",
               spheres[i].x, spheres[i].y, spheres[i].z,
               sm_collision_sphere(&col, &spheres[i], 0.2f));
    }

    printf("\n[1.7] Scanning simulation...\n");
    sm_scanning_begin(&smap, (sm_vec3_t){-3,-0.5f,-3}, (sm_vec3_t){6,4,6});
    sm_point_cloud_t scan;
    sm_point_cloud_init(&scan, 200);

    for (int step = 0; step < 20; step++) {
        sm_pose_t sp = {{(float)(step)*0.15f - 1.5f, 1.5f, -1.5f},{0,0,0,1}};
        for (int p = 0; p < 10; p++) {
            sm_vec3_t pt = {
                (float)(rand() % 100) / 100.0f - 0.5f + sp.position.x,
                (float)(rand() % 100) / 100.0f - 0.5f + sp.position.y,
                (float)(rand() % 100) / 100.0f - 0.5f + sp.position.z
            };
            sm_point_cloud_add(&scan, pt, (sm_vec3_t){0,1,0}, 0xFFFFFF, 0.8f);
        }
        sm_scanning_update(&smap, &scan, &sp);
    }
    sm_scanning_finish(&smap);
    float progress;
    sm_scanning_get_progress(&smap, &progress);
    printf("  Scan complete: %.0f%%\n", progress * 100.0f);

    printf("\n=============================================\n");
    printf("  Part 2: WebXR Session Model\n");
    printf("=============================================\n\n");

    printf("[2.1] VR Session Lifecycle...\n");
    wxr_session_t session;
    wxr_session_request(&session, WXR_SESSION_VR);
    printf("  Requested: mode=%d, state=%d\n", session.mode, session.state);

    if (wxr_session_enter(&session)) {
        printf("  Entered: state=%d, IPD=%.1fmm\n",
               session.state, session.ipd * 1000.0f);
    }
    printf("  Ref space type: %d\n", session.ref_space.type);

    printf("\n[2.2] Frame rendering loop (5 frames)...\n");
    for (int f = 0; f < 5; f++) {
        double pt = (double)f * 0.011111;
        wxr_frame_begin(&session, pt);

        wxr_viewer_pose_t vp = wxr_frame_get_viewer_pose(&session, &session.ref_space);
        if (f == 0) {
            printf("  Frame %d: views=%d, predicted_time=%.3f\n",
                   session.frame_id, vp.view_count, pt);
            for (int v = 0; v < vp.view_count && v < 2; v++) {
                print_matrix(v == 0 ? "Left view matrix" : "Right view matrix",
                             &vp.views[v].view);
            }
        }

        wxr_frame_end(&session);
    }
    printf("  Rendered %d frames\n", session.frame_id);

    printf("\n[2.3] Reference Space Tests...\n");
    wxr_reference_space_t spaces[] = {
        wxr_ref_space_create(WXR_REF_SPACE_LOCAL),
        wxr_ref_space_create(WXR_REF_SPACE_LOCAL_FLOOR),
        wxr_ref_space_create(WXR_REF_SPACE_BOUNDED_FLOOR),
        wxr_ref_space_create(WXR_REF_SPACE_UNBOUNDED),
        wxr_ref_space_create(WXR_REF_SPACE_VIEWER),
    };
    const char *space_names[] = {"local","local-floor","bounded-floor",
                                  "unbounded","viewer"};
    for (int s = 0; s < 5; s++) {
        printf("  %-15s: y-offset=%.1f", space_names[s], spaces[s].origin_offset.position.y);
        if (spaces[s].has_bounds)
            printf(" bounds=[(%.1f,%.1f,%.1f)-(%.1f,%.1f,%.1f)]",
                   spaces[s].bounds_min.x, spaces[s].bounds_min.y, spaces[s].bounds_min.z,
                   spaces[s].bounds_max.x, spaces[s].bounds_max.y, spaces[s].bounds_max.z);
        printf("\n");
    }

    printf("\n[2.4] Input Sources...\n");
    for (int h = 0; h < 2; h++) {
        wxr_input_source_t src = {0};
        src.id = h;
        src.handedness = h == 0 ? WXR_HAND_LEFT : WXR_HAND_RIGHT;
        src.grip_pose.position = (wxr_vec3_t){h == 0 ? -0.3f : 0.3f, 0.0f, -0.5f};
        src.grip_pose.orientation = (wxr_quat_t){0,0,0,1};
        src.aim_pose.position = (wxr_vec3_t){h == 0 ? -0.3f : 0.3f, 0.0f, -0.3f};
        src.aim_pose.orientation = (wxr_quat_t){0,0,0,1};
        src.trigger = 0.5f + 0.5f * (float)h;
        src.squeeze = 0.3f;
        src.primary_clicked = h == 0;
        wxr_input_update(&session.input, &src);
    }

    for (int h = 0; h < 2; h++) {
        wxr_handedness_t hand = h == 0 ? WXR_HAND_LEFT : WXR_HAND_RIGHT;
        wxr_input_source_t *s = wxr_input_get_by_hand(&session.input, hand);
        if (s) {
            printf("  %s: trigger=%.2f, squeeze=%.2f, clicked=%d\n",
                   hand == WXR_HAND_LEFT ? "Left " : "Right",
                   s->trigger, s->squeeze, s->primary_clicked);
        }

        wxr_ray_t ray = wxr_ray_from_input(s, WXR_INPUT_AIM);
        printf("       aim ray: o=(%.2f,%.2f,%.2f) d=(%.2f,%.2f,%.2f)\n",
               ray.origin.x, ray.origin.y, ray.origin.z,
               ray.direction.x, ray.direction.y, ray.direction.z);
    }

    printf("\n[2.5] Hit Testing...\n");
    wxr_ray_t test_rays[] = {
        make_ray(0, 1.6f, 0, 0, -0.2f, -1),
        make_ray(0, 1.6f, 0, 0.1f, -0.3f, -1),
        make_ray(0, 1.6f, 0, 0, -1, 0),
    };
    for (int r = 0; r < 3; r++) {
        wxr_hit_result_t hr = wxr_hit_test(&session, &test_rays[r]);
        printf("  Ray %d: hit=%d", r, hr.hit);
        if (hr.hit) printf(" at (%.2f,%.2f,%.2f) dist=%.2f",
                           hr.point.x, hr.point.y, hr.point.z, hr.distance);
        printf("\n");
    }

    printf("\n[2.6] WebXR Layers...\n");
    wxr_layer_t layers[] = {
        {WXR_LAYER_QUAD, 10, {{0,1.5f,-2},{0,0,0,1}}, 1.2f, 0.8f, 0,0, 3, 1.0f, 1},
        {WXR_LAYER_CYLINDER, 11, {{0,1.5f,-3},{0,0,0,1}}, 0,0, 1.5f, 1.2f, 3, 0.8f, 0},
        {WXR_LAYER_EQUIRECT, 12, {{0,1.5f,0},{0,0,0,1}}, 0,0, 0,0, 3, 1.0f, 1},
        {WXR_LAYER_CUBE, 13, {{0,1.5f,-1.5f},{0,0,0,1}}, 0.5f, 0.5f, 0,0, 3, 0.9f, 1},
    };
    int n_layers = sizeof(layers) / sizeof(layers[0]);
    for (int l = 0; l < n_layers; l++) {
        wxr_layer_add(&session.layers, &layers[l]);
    }
    printf("  Added %d layers (total: %d)\n", n_layers, session.layers.count);

    printf("\n[2.7] WebXR Anchors...\n");
    wxr_pose_t anchor_poses[] = {
        {{-1.5f, 0, -1.5f}, {0,0,0,1}},
        {{ 1.5f, 0, -1.5f}, {0,0,0,1}},
        {{ 0, 0.8f, 0}, {0,0,0,1}},
        {{-2, 1.5f, 0}, {0,0,0,1}},
        {{ 2, 1.5f, 0}, {0,0,0,1}},
    };
    const char *wxr_anchor_names[] = {"left_corner","right_corner","table",
                                       "left_wall","right_wall"};
    int n_wa = sizeof(anchor_poses) / sizeof(anchor_poses[0]);
    for (int i = 0; i < n_wa; i++) {
        int id = wxr_anchor_create(&session.anchors, &anchor_poses[i]);
        printf("  [%d] '%s' at (%.1f,%.1f,%.1f)\n",
               id, wxr_anchor_names[i],
               anchor_poses[i].position.x,
               anchor_poses[i].position.y,
               anchor_poses[i].position.z);
    }

    printf("\n  Retrieving anchor poses:\n");
    for (int i = 0; i < session.anchors.count; i++) {
        wxr_pose_t p = wxr_anchor_get_pose(&session.anchors, i);
        printf("    [%d] pos=(%.1f,%.1f,%.1f) attached=%d\n",
               i, p.position.x, p.position.y, p.position.z,
               session.anchors.anchors[i].attached);
    }

    wxr_anchor_detach(&session.anchors, 0);
    wxr_anchor_detach(&session.anchors, 2);
    printf("  Detached anchors 0 and 2\n");

    printf("\n[2.8] Session lifecycle complete...\n");
    wxr_session_exit(&session);
    printf("  State: %d (ended=%d)\n",
           session.state, session.state == WXR_SESSION_ENDED);

    sm_mesh_free(room);
    sm_point_cloud_free(&scan);
    sm_spatial_map_shutdown(&smap);

    printf("\n=============================================\n");
    printf("  Demo Complete!\n");
    printf("=============================================\n");
    return 0;
}
