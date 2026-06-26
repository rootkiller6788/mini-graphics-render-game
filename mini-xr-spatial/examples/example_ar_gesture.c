#include "ar_tracking.h"
#include "gesture_input.h"
#include <stdio.h>
#include <stdlib.h>

static void print_pose(const ar_pose_6dof_t *p) {
    printf("  pos=(%.4f, %.4f, %.4f)  quat=(%.4f, %.4f, %.4f, %.4f)\n",
           p->position.x, p->position.y, p->position.z,
           p->orientation.x, p->orientation.y, p->orientation.z, p->orientation.w);
}

int main(void) {
    printf("=== mini-xr-spatial: AR Tracking + Gesture Input Example ===\n\n");

    printf("-- AR Tracking --\n");
    ar_tracking_context_t ar;
    ar_tracking_init(&ar);

    int w = 640, h = 480;
    uint8_t *image = (uint8_t *)calloc(w * h, 1);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float dx = (float)(x - w / 2);
            float dy = (float)(y - h / 2);
            image[y * w + x] = (uint8_t)(128 + 80 * sinf(dx * dy * 0.0001f));
        }
    }

    ar_feature_set_t features;
    ar_fast_detect(image, w, h, 30, &features);
    printf("  FAST corners detected: %d\n", features.count);

    ar_feature_map_t map;
    ar_feature_describe(image, w, h, &features, &map);
    printf("  Feature map size: %d descriptors\n", map.count);

    if (features.count > 0) {
        uint8_t score;
        ar_fast_score(image, w, h, &features.corners[0].pt, &score);
        printf("  First corner score: %u\n", score);
    }

    ar_tracking_update(&ar, image, w, h, 1.0);
    printf("  Tracking state: %d\n", ar.tracking_state);

    printf("\n  Simulating tracking loop...\n");
    for (int frame = 1; frame <= 4; frame++) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                image[y * w + x] = (uint8_t)(128 + 80 * sinf((x + frame * 5.0f) * (y + frame * 3.0f) * 0.0001f));
            }
        }
        ar_tracking_update(&ar, image, w, h, (double)(frame + 1));
        printf("  Frame %d: state=%d, matches=%d\n", frame, ar.tracking_state, ar.current_matches.count);
    }

    printf("\n  Lighting: ambient=%.3f, temp=%.0fK, directional=%.3f, shadow=%.3f\n",
           ar.lighting.ambient_intensity, ar.lighting.ambient_color_temp,
           ar.lighting.directional_intensity, ar.lighting.shadow_strength);

    printf("\n-- Marker Tracking --\n");
    ar_marker_set_t markers;
    ar_marker_detect(image, w, h, &markers);
    printf("  Markers detected: %d\n", markers.count);

    printf("\n-- Plane Detection (RANSAC) --\n");
    ar_plane_set_t planes;
    ar_plane_detect_ransac(&map, &ar.current_pose, &planes, 50, 0.1f);
    printf("  Planes found: %d\n", planes.count);
    for (int i = 0; i < planes.count; i++) {
        printf("    Plane %d: normal=(%.2f,%.2f,%.2f), conf=%.2f\n",
               i, planes.planes[i].normal.x, planes.planes[i].normal.y,
               planes.planes[i].normal.z, planes.planes[i].confidence);
    }

    printf("\n-- IMU Integration --\n");
    ar_imu_tracker_t imu;
    ar_imu_init(&imu);
    printf("  Integrating IMU samples...\n");
    for (int i = 0; i < 5; i++) {
        ar_imu_sample_t s = {{0.1f, -9.8f, 0.0f}, {0.01f, 0.02f, -0.01f}, (double)i * 0.01};
        ar_imu_integrate(&imu, &s);
        ar_pose_6dof_t pred;
        ar_imu_predict_pose(&imu, 0.02, &pred);
        printf("  t=%.3f: ", s.timestamp); print_pose(&pred);
    }
    ar_imu_fuse_vision(&imu, &ar.current_pose);
    printf("  After vision fusion: "); print_pose(&imu.integrated_pose);

    printf("\n-- Gesture Input --\n");
    gi_input_context_t gi;
    gi_input_init(&gi);

    gi_joint_t joints[GESTURE_HAND_JOINTS];
    memset(joints, 0, sizeof(joints));
    joints[GI_JOINT_WRIST].position = (gi_vec3_t){0.0f, 0.0f, 0.0f};
    joints[GI_JOINT_INDEX_MCP].position = (gi_vec3_t){0.02f, -0.01f, 0.05f};
    joints[GI_JOINT_INDEX_PIP].position = (gi_vec3_t){0.03f, -0.02f, 0.08f};
    joints[GI_JOINT_INDEX_DIP].position = (gi_vec3_t){0.03f, -0.02f, 0.10f};
    joints[GI_JOINT_INDEX_TIP].position = (gi_vec3_t){0.03f, -0.02f, 0.12f};
    joints[GI_JOINT_THUMB_TIP].position = (gi_vec3_t){0.01f, 0.01f, 0.11f};
    joints[GI_JOINT_MIDDLE_TIP].position = (gi_vec3_t){0.04f, -0.03f, 0.08f};
    joints[GI_JOINT_RING_TIP].position = (gi_vec3_t){0.04f, -0.04f, 0.05f};
    joints[GI_JOINT_PINKY_TIP].position = (gi_vec3_t){0.04f, -0.05f, 0.03f};
    joints[GI_JOINT_PINKY_MCP].position = (gi_vec3_t){0.02f, -0.04f, 0.02f};

    gi_hand_update(&gi, 0, joints, true);

    gi_gesture_t g = gi_gesture_classify(&gi.hands[0]);
    const char *gesture_names[] = {"None","Pinch","Grab","Poke","Point","Open","ThumbsUp","Fist"};
    printf("  Gesture: %s (conf=%.2f)\n", gesture_names[g.type], g.confidence);

    g = gi_gesture_detect_pinch(&gi.hands[0]);
    printf("  Pinch: type=%d, conf=%.2f, strength=%.2f\n", g.type, g.confidence, g.strength);

    g = gi_gesture_detect_grab(&gi.hands[0]);
    printf("  Grab:  type=%d, conf=%.2f\n", g.type, g.confidence);

    gi_vec3_t palm = gi_hand_get_palm_center(&gi.hands[0]);
    printf("  Palm center: (%.3f, %.3f, %.3f)\n", palm.x, palm.y, palm.z);

    gi_controller_t ctrl = {0};
    ctrl.connected = true;
    ctrl.tracked = true;
    ctrl.trigger_value = 0.5f;
    ctrl.buttons[GI_BUTTON_TRIGGER] = true;
    gi_controller_update(&gi, 0, &ctrl);
    printf("  Controller trigger: %.2f, pressed: %d\n",
           gi_controller_trigger(&gi.controllers[0]),
           gi_controller_button_pressed(&gi.controllers[0], GI_BUTTON_TRIGGER));

    gi_gaze_update(&gi, (gi_vec3_t){0,0,0}, (gi_vec3_t){0,0,-1});
    gi_gaze_commit_check(&gi, 2.0);
    printf("  Gaze commit triggered: %d\n", gi.commit_triggered);

    printf("\n-- Direct vs Far Interaction --\n");
    gi_vec3_t obj = {0.03f, -0.02f, 0.10f};
    gi_gesture_t inter_g;
    if (gi_direct_manipulation_check(&gi.hands[0], obj, 0.03f, &inter_g)) {
        printf("  Direct manipulation: gesture=%s\n", gesture_names[inter_g.type]);
    }

    gi_ray_hit_t hit;
    if (gi_far_interaction_check(&gi, &hit)) {
        printf("  Far interaction: hit at (%.2f,%.2f,%.2f)\n", hit.point.x, hit.point.y, hit.point.z);
    }

    printf("\n-- Haptics --\n");
    gi_haptic_trigger(0, GI_HAPTIC_MEDIUM, 0.1f);
    gi_haptic_pulse(0, 0.8f, 0.05f);
    printf("  Medium haptic + pulse sent\n");

    ar_tracking_shutdown(&ar);
    gi_input_shutdown(&gi);
    free(image);

    printf("\n=== Example Complete ===\n");
    return 0;
}
