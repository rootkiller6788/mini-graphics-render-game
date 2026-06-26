#include "vr_stereo.h"
#include "ar_tracking.h"
#include "gesture_input.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static uint8_t *generate_test_image(int w, int h, int frame) {
    uint8_t *img = (uint8_t *)calloc(w * h, 1);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float dx = (float)(x - w / 2) / (w / 2);
            float dy = (float)(y - h / 2) / (h / 2);
            float val = 0.5f + 0.5f * sinf(dx * 4.0f + frame * 0.5f) *
                                 cosf(dy * 4.0f - frame * 0.3f);
            if (dx * dx + dy * dy < 0.3f) val += 0.2f;
            img[y * w + x] = (uint8_t)(val * 255.0f);
        }
    }
    return img;
}

static void demo_render_frame(vr_stereo_context_t *vr, const vr_pose_t *head, int f) {
    vr_stereo_update_eye_poses(vr, head);
    vr_stereo_compute_view_matrices(vr);
    vr_timewarp_update(&vr->timewarp, head);

    for (int eye = 0; eye < 2; eye++) {
        const char *en = eye == VR_EYE_LEFT ? "L" : "R";
        printf("  [%s] view[12]=%.3f proj[0]=%.3f",
               en, vr->config.view[eye].m[12], vr->config.proj[eye].m[0]);
    }
    printf("\n");
    (void)f;
}

int main(void) {
    printf("=============================================\n");
    printf("  mini-xr-spatial: Full VR XR Pipeline Demo\n");
    printf("=============================================\n\n");

    vr_stereo_context_t vr;
    vr_stereo_init(&vr);
    vr_stereo_set_ipd(&vr, 0.064f);
    vr_stereo_set_resolution(&vr, 1832, 1920);

    vr.config.fov[VR_EYE_LEFT] = (vr_fov_t){45,45,45,45};
    vr.config.fov[VR_EYE_RIGHT] = (vr_fov_t){45,45,45,45};
    vr_stereo_compute_projection(&vr, 0.1f, 100.0f);

    vr_create_eye_texture(&vr, VR_EYE_LEFT, 1832, 1920);
    vr_create_eye_texture(&vr, VR_EYE_RIGHT, 1832, 1920);

    vr.lens.k1 = 0.22f; vr.lens.k2 = 0.12f; vr.lens.k3 = 0.08f;
    vr.lens.cx = 0.5f; vr.lens.cy = 0.5f;

    ar_tracking_context_t ar;
    ar_tracking_init(&ar);

    gi_input_context_t gi;
    gi_input_init(&gi);

    int img_w = 640, img_h = 480;

    printf("--- VR Stereo Configuration ---\n");
    printf("  IPD: %.1f mm\n", vr.config.ipd * 1000.0f);
    printf("  Resolution: %ux%u per eye\n", vr.config.width, vr.config.height);
    printf("  Near/Far: %.1f / %.1f\n", vr.config.near_plane, vr.config.far_plane);

    printf("\n--- Lens Distortion Map (sample) ---\n");
    for (int v = 0; v <= 4; v++) {
        float uv = (float)v / 4.0f;
        for (int u = 0; u <= 4; u++) {
            float uu = (float)u / 4.0f;
            vr_vec3_t d = vr_lens_distort(&vr.lens, uu, uv);
            printf("  (%.2f,%.2f)->(%.3f,%.3f)  ", uu, uv, d.x, d.y);
        }
        printf("\n");
    }

    printf("\n--- Chromatic Aberration ---\n");
    vr.chroma.r_scale = 0.996f; vr.chroma.b_scale = 1.004f;
    vr.chroma.r_offset = -0.004f; vr.chroma.b_offset = 0.004f;
    for (int i = 0; i < 3; i++) {
        float u = 0.25f + 0.25f * i;
        vr_vec3_t c = vr_chromatic_correct(&vr.chroma, u, 0.5f, u, 0.5f, u, 0.5f);
        printf("  u=%.2f: R=%.4f G=%.4f B=%.4f\n", u, c.x, c.y, c.z);
    }

    printf("\n=============================================\n");
    printf("  Main Loop Simulation (30 frames)\n");
    printf("=============================================\n");

    vr_pose_t head_pose = {{0, 1.6f, 0}, {0, 0, 0, 1}};
    vr_pose_t prev_pose;

    for (int frame = 0; frame < 30; frame++) {
        double t = frame * 0.016666;

        head_pose.position.x = 0.05f * sinf((float)t * 0.5f);
        head_pose.position.y = 1.6f + 0.02f * cosf((float)t * 0.7f);
        head_pose.position.z = 0.03f * cosf((float)t * 0.6f);

        float angle = (float)t * 0.3f;
        head_pose.orientation.x = 0;
        head_pose.orientation.y = sinf(angle * 0.5f);
        head_pose.orientation.z = 0;
        head_pose.orientation.w = cosf(angle * 0.5f);

        demo_render_frame(&vr, &head_pose, frame);

        uint8_t *img = generate_test_image(img_w, img_h, frame);
        ar_tracking_update(&ar, img, img_w, img_h, t);

        if (frame % 10 == 0) {
            printf("\n  -- Frame %d --\n", frame);
            printf("  Head pose: (%.3f, %.3f, %.3f)\n",
                   head_pose.position.x, head_pose.position.y, head_pose.position.z);
            printf("  AR state: %d, matches: %d, features: %d\n",
                   ar.tracking_state, ar.current_matches.count,
                   ar.current_features.count);
            printf("  IMU velocity: (%.3f, %.3f, %.3f)\n",
                   ar.imu.velocity.x, ar.imu.velocity.y, ar.imu.velocity.z);
        }

        if (frame == 10 || frame == 20) {
            ar_pose_6dof_t pred;
            ar_imu_predict_pose(&ar.imu, 0.016, &pred);
            ar_imu_fuse_vision(&ar.imu, &ar.current_pose);
            printf("  IMU fusion at frame %d: pred_pos=(%.3f,%.3f,%.3f)\n",
                   frame, pred.position.x, pred.position.y, pred.position.z);
        }

        free(img);
    }

    printf("\n=============================================\n");
    printf("  Gesture Recognition Test\n");
    printf("=============================================\n");

    gi_joint_t joints[GESTURE_HAND_JOINTS];
    memset(joints, 0, sizeof(joints));

    float finger_lengths[] = {0.06f, 0.09f, 0.10f, 0.09f, 0.07f};
    float finger_spread[] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    const char *gesture_names[] = {"None","Pinch","Grab","Poke","Point",
                                    "Open Hand","Thumbs Up","Fist"};

    struct { const char *name; float thumb_x; float index_y; float mid_y;
             float ring_y; float pinky_y; } test_configs[] = {
        {"Open Hand",  0.04f, 0.12f, 0.13f, 0.12f, 0.10f},
        {"Pinch",      0.025f, 0.03f, 0.13f, 0.12f, 0.10f},
        {"Point",      0.04f, 0.12f, 0.06f, 0.05f, 0.04f},
        {"Grab/Fist",  0.01f, 0.03f, 0.04f, 0.03f, 0.02f},
    };

    int n_tests = sizeof(test_configs) / sizeof(test_configs[0]);
    for (int t = 0; t < n_tests; t++) {
        memset(joints, 0, sizeof(joints));
        joints[GI_JOINT_WRIST].position = (gi_vec3_t){0, 0, 0};
        joints[GI_JOINT_INDEX_MCP].position = (gi_vec3_t){0.02f, -0.01f, 0.05f};
        joints[GI_JOINT_INDEX_PIP].position = (gi_vec3_t){0.02f, -0.01f, 0.08f};
        joints[GI_JOINT_INDEX_TIP].position =
            (gi_vec3_t){0.02f, test_configs[t].index_y, 0.11f};
        joints[GI_JOINT_THUMB_TIP].position =
            (gi_vec3_t){0.02f, test_configs[t].thumb_x, 0.105f};
        joints[GI_JOINT_MIDDLE_TIP].position =
            (gi_vec3_t){0.03f, test_configs[t].mid_y, 0.10f};
        joints[GI_JOINT_RING_TIP].position =
            (gi_vec3_t){0.03f, test_configs[t].ring_y, 0.09f};
        joints[GI_JOINT_PINKY_TIP].position =
            (gi_vec3_t){0.04f, test_configs[t].pinky_y, 0.07f};
        joints[GI_JOINT_PINKY_MCP].position = (gi_vec3_t){0.02f, -0.04f, 0.02f};

        gi_hand_update(&gi, 0, joints, true);
        gi_gesture_t g = gi_gesture_classify(&gi.hands[0]);

        printf("  Test '%s': classified as '%s' (conf=%.2f)\n",
               test_configs[t].name, gesture_names[g.type], g.confidence);

        gi_gesture_t pinch = gi_gesture_detect_pinch(&gi.hands[0]);
        gi_gesture_t grab = gi_gesture_detect_grab(&gi.hands[0]);
        gi_gesture_t poke = gi_gesture_detect_poke(&gi.hands[0]);
        gi_gesture_t point = gi_gesture_detect_point(&gi.hands[0]);
        printf("    Pinch=%.2f Grab=%.2f Poke=%.2f Point=%.2f\n",
               pinch.confidence, grab.confidence, poke.confidence, point.confidence);
    }

    printf("\n=============================================\n");
    printf("  Controller & Haptics Test\n");
    printf("=============================================\n");

    gi_controller_t left_ctrl = {0};
    left_ctrl.connected = true;
    left_ctrl.tracked = true;
    left_ctrl.id = 0;
    left_ctrl.position = (gi_vec3_t){-0.3f, 0.0f, -0.5f};
    left_ctrl.rotation = (gi_quat_t){0,0,0,1};
    left_ctrl.trigger_value = 0.75f;
    left_ctrl.grip_value = 0.4f;
    left_ctrl.buttons[GI_BUTTON_TRIGGER] = true;

    gi_controller_update(&gi, 0, &left_ctrl);

    printf("  Left controller:\n");
    printf("    Trigger: %.2f, Grip: %.2f\n",
           gi_controller_trigger(&gi.controllers[0]),
           gi.controllers[0].grip_value);
    printf("    Forward: (%.2f, %.2f, %.2f)\n",
           gi_controller_forward(&gi.controllers[0]).x,
           gi_controller_forward(&gi.controllers[0]).y,
           gi_controller_forward(&gi.controllers[0]).z);

    printf("\n  Haptics sequence:\n");
    gi_haptic_trigger(0, GI_HAPTIC_LIGHT, 0.1f);
    printf("    Light haptic (0.1s)\n");
    gi_haptic_trigger(0, GI_HAPTIC_MEDIUM, 0.2f);
    printf("    Medium haptic (0.2s)\n");
    gi_haptic_trigger(0, GI_HAPTIC_HEAVY, 0.3f);
    printf("    Heavy haptic (0.3s)\n");
    gi_haptic_pulse(0, 0.9f, 0.05f);
    printf("    Pulse (0.05s, 0.9 intensity)\n");

    printf("\n=============================================\n");
    printf("  Gaze + Commit Interaction\n");
    printf("=============================================\n");

    gi_gaze_update(&gi, (gi_vec3_t){0, 0, 0}, (gi_vec3_t){0, 0, -1});
    printf("  Gaze: origin=(0,0,0), direction=(0,0,-1)\n");

    double dwell_times[] = {0.5, 1.0, 1.5, 2.0};
    for (int d = 0; d < 4; d++) {
        gi.commit_triggered = false;
        gi_gaze_commit_check(&gi, dwell_times[d]);
        printf("  Dwell %.1fs: commit=%d\n", dwell_times[d], gi.commit_triggered);
    }

    printf("\n=============================================\n");
    printf("  Interaction Modes\n");
    printf("=============================================\n");

    gi_vec3_t obj_pos = {0.03f, -0.02f, 0.10f};
    gi_gesture_t ig;
    if (gi_direct_manipulation_check(&gi.hands[0], obj_pos, 0.05f, &ig)) {
        printf("  Direct: gesture=%s at obj(%.2f,%.2f,%.2f)\n",
               gesture_names[ig.type], obj_pos.x, obj_pos.y, obj_pos.z);
    } else {
        printf("  Direct: no interaction (object too far)\n");
    }

    gi_ray_hit_t rhit;
    if (gi_far_interaction_check(&gi, &rhit)) {
        printf("  Far: hit at (%.2f, %.2f, %.2f)\n", rhit.point.x, rhit.point.y, rhit.point.z);
    } else {
        printf("  Far: no ray hit\n");
    }

    printf("\n=============================================\n");
    printf("  Speech Recognition (dictionary setup)\n");
    printf("=============================================\n");

    gi_speech_init();
    gi_speech_add_command("select", 1);
    gi_speech_add_command("cancel", 2);
    gi_speech_add_command("menu",   3);
    gi_speech_add_command("next",   4);
    gi_speech_add_command("back",   5);
    printf("  Added 5 voice commands\n");

    float dummy_audio[256] = {0};
    int cmd_id;
    float conf;
    gi_speech_recognize(dummy_audio, 256, &cmd_id, &conf);
    printf("  Recognize result: cmd=%d, conf=%.2f\n", cmd_id, conf);
    gi_speech_shutdown();

    ar_tracking_shutdown(&ar);
    gi_input_shutdown(&gi);
    vr_stereo_shutdown(&vr);

    printf("\n=============================================\n");
    printf("  Demo Complete!\n");
    printf("=============================================\n");
    return 0;
}
