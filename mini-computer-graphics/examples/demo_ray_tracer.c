#include "ray_tracer.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define DEMO_WIDTH  800
#define DEMO_HEIGHT 600
#define DEMO_SPHERES 5

int main(void)
{
    MiniCGSphere spheres[DEMO_SPHERES];

    MiniCGMaterial red_matte   = { {0.1f,0.02f,0.02f}, {0.8f,0.1f,0.1f}, {0.5f,0.3f,0.3f}, 32.0f, 0.0f, 0.0f, 1.0f };
    MiniCGMaterial green_matte = { {0.02f,0.1f,0.02f}, {0.1f,0.8f,0.1f}, {0.3f,0.5f,0.3f}, 32.0f, 0.0f, 0.0f, 1.0f };
    MiniCGMaterial blue_gloss  = { {0.02f,0.02f,0.1f}, {0.1f,0.1f,0.8f}, {0.8f,0.8f,0.8f}, 128.0f, 0.3f, 0.0f, 1.0f };
    MiniCGMaterial yellow_diff = { {0.1f,0.1f,0.02f}, {0.8f,0.8f,0.1f}, {0.3f,0.3f,0.2f}, 16.0f, 0.0f, 0.0f, 1.0f };
    MiniCGMaterial floor_mat   = { {0.05f,0.05f,0.05f}, {0.6f,0.6f,0.6f}, {0.2f,0.2f,0.2f}, 8.0f, 0.1f, 0.0f, 1.0f };

    spheres[0].center   = mini_cg_vec3(0.0f, 0.0f, 0.0f);
    spheres[0].radius   = 0.8f;
    spheres[0].material = red_matte;
    spheres[0].id       = 0;

    spheres[1].center   = mini_cg_vec3(2.0f, 0.3f, -1.0f);
    spheres[1].radius   = 0.6f;
    spheres[1].material = green_matte;
    spheres[1].id       = 1;

    spheres[2].center   = mini_cg_vec3(-2.0f, -0.2f, -1.0f);
    spheres[2].radius   = 0.7f;
    spheres[2].material = blue_gloss;
    spheres[2].id       = 2;

    spheres[3].center   = mini_cg_vec3(0.0f, -1.5f, -2.0f);
    spheres[3].radius   = 1.2f;
    spheres[3].material = yellow_diff;
    spheres[3].id       = 3;

    spheres[4].center   = mini_cg_vec3(0.0f, -1001.0f, 0.0f);
    spheres[4].radius   = 1000.0f;
    spheres[4].material = floor_mat;
    spheres[4].id       = 4;

    MiniCGBVHNode *bvh = mini_cg_bvh_build(spheres, DEMO_SPHERES);

    MiniCGLight lights[2];
    lights[0].position  = mini_cg_vec3(5.0f, 5.0f, 5.0f);
    lights[0].color     = mini_cg_vec3(1.0f, 1.0f, 1.0f);
    lights[0].intensity = 1.0f;
    lights[1].position  = mini_cg_vec3(-3.0f, 2.0f, 3.0f);
    lights[1].color     = mini_cg_vec3(0.7f, 0.5f, 0.9f);
    lights[1].intensity = 0.6f;

    MiniCGRayTracerConfig cfg;
    cfg.background_color = mini_cg_vec3(0.05f, 0.05f, 0.15f);
    cfg.ambient_color    = mini_cg_vec3(0.1f, 0.1f, 0.1f);
    cfg.max_depth        = 3;

    MiniCGVec3 cam_pos    = mini_cg_vec3(0.0f, 0.0f, 5.0f);
    MiniCGVec3 cam_target = mini_cg_vec3(0.0f, 0.0f, 0.0f);
    MiniCGVec3 cam_up     = mini_cg_vec3(0.0f, 1.0f, 0.0f);

    MiniCGVec3 forward = mini_cg_vec3_normalize(mini_cg_vec3_sub(cam_target, cam_pos));
    MiniCGVec3 right   = mini_cg_vec3_normalize(mini_cg_vec3_cross(forward, cam_up));
    MiniCGVec3 up      = mini_cg_vec3_cross(right, forward);

    float fov = 60.0f * 3.1415926535f / 180.0f;
    float scale = tanf(fov * 0.5f);
    float aspect = (float)DEMO_WIDTH / (float)DEMO_HEIGHT;

    int hit_count = 0;
    int miss_count = 0;

    for (int y = 0; y < DEMO_HEIGHT; y++) {
        for (int x = 0; x < DEMO_WIDTH; x++) {
            float ndc_x = (2.0f * (float)x / (float)DEMO_WIDTH - 1.0f) * aspect * scale;
            float ndc_y = (1.0f - 2.0f * (float)y / (float)DEMO_HEIGHT) * scale;
            MiniCGRay ray;
            ray.origin = cam_pos;
            ray.direction = mini_cg_vec3_normalize(
                mini_cg_vec3_add(
                    mini_cg_vec3_add(
                        mini_cg_vec3_mul(right, ndc_x),
                        mini_cg_vec3_mul(up, ndc_y)),
                    forward));

            MiniCGVec3 color = mini_cg_trace(spheres, DEMO_SPHERES, bvh, ray,
                                              lights, 2, cfg, 0);
            if (color.x > 0.05f || color.y > 0.05f || color.z > 0.05f) {
                hit_count++;
            } else {
                miss_count++;
            }
        }
    }

    printf("Ray tracer demo: %dx%d, %d spheres, BVH acceleration\n",
           DEMO_WIDTH, DEMO_HEIGHT, DEMO_SPHERES);
    printf("Rays traced: %d, hits: %d, misses: %d\n",
           DEMO_WIDTH * DEMO_HEIGHT, hit_count, miss_count);

    mini_cg_bvh_free(bvh);
    return 0;
}
