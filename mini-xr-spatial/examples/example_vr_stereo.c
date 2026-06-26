#include "vr_stereo.h"
#include <stdio.h>
#include <math.h>

int main(void) {
    printf("=== mini-xr-spatial: VR Stereo Rendering Example ===\n\n");

    vr_stereo_context_t ctx;
    vr_stereo_init(&ctx);

    vr_stereo_set_ipd(&ctx, 0.064f);
    vr_stereo_set_resolution(&ctx, 1832, 1920);

    ctx.config.fov[VR_EYE_LEFT].left = 45.0f;
    ctx.config.fov[VR_EYE_LEFT].right = 45.0f;
    ctx.config.fov[VR_EYE_LEFT].top = 45.0f;
    ctx.config.fov[VR_EYE_LEFT].bottom = 45.0f;
    ctx.config.fov[VR_EYE_RIGHT].left = 45.0f;
    ctx.config.fov[VR_EYE_RIGHT].right = 45.0f;
    ctx.config.fov[VR_EYE_RIGHT].top = 45.0f;
    ctx.config.fov[VR_EYE_RIGHT].bottom = 45.0f;

    printf("IPD: %.3f mm\n", ctx.config.ipd * 1000.0f);
    printf("Resolution: %ux%u per eye\n", ctx.config.width, ctx.config.height);

    vr_pose_t head_pose = {
        {0.0f, 1.6f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f}
    };

    vr_stereo_update_eye_poses(&ctx, &head_pose);
    vr_stereo_compute_projection(&ctx, 0.1f, 100.0f);
    vr_stereo_compute_view_matrices(&ctx);

    printf("\nEye poses:\n");
    for (int eye = 0; eye < 2; eye++) {
        const char *name = eye == VR_EYE_LEFT ? "Left " : "Right";
        printf("  %s: pos=(%.3f, %.3f, %.3f)\n",
               name,
               ctx.config.eye_pose[eye].position.x,
               ctx.config.eye_pose[eye].position.y,
               ctx.config.eye_pose[eye].position.z);

        printf("       view matrix:\n");
        for (int row = 0; row < 4; row++) {
            printf("         ");
            for (int col = 0; col < 4; col++) {
                printf("%7.3f ", ctx.config.view[eye].m[row * 4 + col]);
            }
            printf("\n");
        }
    }

    printf("\n-- Lens Distortion Test --\n");
    vr_lens_distortion_t lens = {0.22f, 0.12f, 0.08f, 0.5f, 0.5f};
    float test_uv[][2] = {{0.0f,0.0f},{0.5f,0.5f},{0.2f,0.3f},{0.8f,0.7f}};
    for (int i = 0; i < 4; i++) {
        vr_vec3_t d = vr_lens_distort(&lens, test_uv[i][0], test_uv[i][1]);
        printf("  UV(%.2f,%.2f) -> distorted(%.4f, %.4f), factor=%.4f\n",
               test_uv[i][0], test_uv[i][1], d.x, d.y, d.z);
    }

    printf("\n-- Chromatic Aberration Correction --\n");
    vr_chromatic_aberration_t chroma = {0.996f, 1.0f, 1.004f, -0.004f, 0.0f, 0.004f};
    vr_vec3_t corrected = vr_chromatic_correct(&chroma, 0.4f, 0.5f, 0.4f, 0.5f, 0.4f, 0.5f);
    printf("  Corrected RGB u-offsets: R=%.4f G=%.4f B=%.4f\n",
           corrected.x, corrected.y, corrected.z);

    printf("\n-- Timewarp / Reprojection --\n");
    vr_pose_t pose1 = {{0,0,0},{0,0,0,1}};
    vr_pose_t pose2 = {{0.1f,0,0.05f},{0,0.05f,0,0.9987f}};
    vr_timewarp_update(&ctx.timewarp, &pose1);
    vr_timewarp_update(&ctx.timewarp, &pose2);
    vr_matrix4_t reproj = vr_timewarp_get_reprojection(&ctx.timewarp);
    printf("  Reprojection matrix:\n");
    for (int row = 0; row < 4; row++) {
        printf("    ");
        for (int col = 0; col < 4; col++) {
            printf("%7.3f ", reproj.m[row * 4 + col]);
        }
        printf("\n");
    }

    printf("\n-- Eye Texture RTT --\n");
    vr_create_eye_texture(&ctx, VR_EYE_LEFT, 1832, 1920);
    vr_create_eye_texture(&ctx, VR_EYE_RIGHT, 1832, 1920);
    printf("  Left  texture: id=%u, %ux%u\n",
           ctx.eye_textures[0].texture_id,
           ctx.eye_textures[0].width, ctx.eye_textures[0].height);
    printf("  Right texture: id=%u, %ux%u\n",
           ctx.eye_textures[1].texture_id,
           ctx.eye_textures[1].width, ctx.eye_textures[1].height);

    printf("\n-- Rendering Loop Simulation --\n");
    for (int frame = 0; frame < 5; frame++) {
        head_pose.position.x += 0.01f;
        vr_stereo_update_eye_poses(&ctx, &head_pose);
        vr_stereo_compute_view_matrices(&ctx);
        vr_timewarp_update(&ctx.timewarp, &head_pose);
        printf("  Frame %d: head pos=(%.3f, %.3f, %.3f)\n",
               frame, head_pose.position.x, head_pose.position.y,
               head_pose.position.z);
    }

    printf("\n-- Stereo Modes --\n");
    vr_single_pass_stereo_begin(&ctx);
    printf("  Single-pass stereo: active\n");
    vr_instanced_stereo_draw(&ctx, 1, 2);
    vr_single_pass_stereo_end(&ctx);
    printf("  Multi-pass stereo: restored\n");

    vr_stereo_shutdown(&ctx);
    printf("\n=== Example Complete ===\n");
    return 0;
}
