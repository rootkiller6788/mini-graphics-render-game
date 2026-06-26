#include "ar_tracking.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static float ar_clamp(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float ar_sq(float x) { return x * x; }

void ar_tracking_init(ar_tracking_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->tracking_state = AR_TRACK_NOT_INITIALIZED;
    ar_imu_init(&ctx->imu);
    ctx->slam_map.count = 0;
    ctx->current_features.count = 0;
    ctx->current_matches.count = 0;
    ctx->markers.count = 0;
    ctx->planes.count = 0;
}

void ar_fast_detect(const uint8_t *image, int w, int h, int threshold,
                     ar_feature_set_t *features) {
    features->count = 0;
    int border = 3;
    for (int y = border; y < h - border && features->count < AR_MAX_FEATURES; y++) {
        for (int x = border; x < w - border; x++) {
            int p = image[y * w + x];
            int count_brighter = 0, count_darker = 0;
            int offsets[16][2] = {
                {0,-3},{1,-3},{2,-2},{3,-1},{3,0},{3,1},{2,2},{1,3},
                {0,3},{-1,3},{-2,2},{-3,1},{-3,0},{-3,-1},{-2,-2},{-1,-3}
            };
            for (int k = 0; k < 16; k++) {
                int nx = x + offsets[k][0];
                int ny = y + offsets[k][1];
                int val = image[ny * w + nx];
                if (val > p + threshold) count_brighter++;
                if (val < p - threshold) count_darker++;
            }
            int consecutive = 0, max_consecutive = 0;
            for (int k = 0; k < 16 + 12; k++) {
                int idx = k % 16;
                int nx = x + offsets[idx][0];
                int ny = y + offsets[idx][1];
                int val = image[ny * w + nx];
                if (val > p + threshold || val < p - threshold) {
                    consecutive++;
                    if (consecutive > max_consecutive) max_consecutive = consecutive;
                } else {
                    consecutive = 0;
                }
            }
            if (max_consecutive >= 12 && features->count < AR_MAX_FEATURES) {
                ar_fast_corner_t *c = &features->corners[features->count];
                c->pt.x = (float)x; c->pt.y = (float)y;
                c->corner_score = 0;
                c->level = 0;
                c->angle = 0.0f;
                features->count++;
            }
        }
    }
}

void ar_fast_score(const uint8_t *image, int w, int h,
                    const ar_point2f_t *pt, uint8_t *score) {
    int x = (int)pt->x, y = (int)pt->y;
    if (x < 3 || x >= w - 3 || y < 3 || y >= h - 3) { *score = 0; return; }
    int p = image[y * w + x];
    int offsets[16][2] = {
        {0,-3},{1,-3},{2,-2},{3,-1},{3,0},{3,1},{2,2},{1,3},
        {0,3},{-1,3},{-2,2},{-3,1},{-3,0},{-3,-1},{-2,-2},{-1,-3}
    };
    int s = 0;
    for (int k = 0; k < 16; k++) {
        int nx = x + offsets[k][0], ny = y + offsets[k][1];
        int val = image[ny * w + nx];
        s += abs(val - p);
    }
    *score = (uint8_t)ar_clamp((float)s / 16.0f, 0.0f, 255.0f);
}

void ar_feature_describe(const uint8_t *image, int w, int h,
                          const ar_feature_set_t *features,
                          ar_feature_map_t *map) {
    map->count = 0;
    for (int i = 0; i < features->count && map->count < AR_MAX_FEATURES; i++) {
        int cx = (int)features->corners[i].pt.x;
        int cy = (int)features->corners[i].pt.y;
        if (cx < 4 || cx >= w - 4 || cy < 4 || cy >= h - 4) continue;
        ar_feature_point_t *fp = &map->points[map->count];
        fp->pt = features->corners[i].pt;
        memset(fp->desc.data, 0, sizeof(fp->desc.data));
        for (int dy = -4, di = 0; dy <= 3; dy++) {
            for (int dx = -4; dx <= 3; dx++, di++) {
                fp->desc.data[di] = (float)image[(cy + dy) * w + (cx + dx)] / 255.0f;
            }
        }
        map->count++;
    }
}

void ar_feature_match(const ar_feature_map_t *prev,
                       const ar_feature_map_t *curr,
                       ar_match_set_t *matches, float max_dist) {
    matches->count = 0;
    for (int i = 0; i < prev->count && matches->count < AR_MAX_FEATURES; i++) {
        float best_dist = 1e9f, second_best = 1e9f;
        int best_idx = -1;
        for (int j = 0; j < curr->count; j++) {
            float dist = 0.0f;
            for (int k = 0; k < 64; k++) {
                float d = prev->points[i].desc.data[k] - curr->points[j].desc.data[k];
                dist += d * d;
            }
            if (dist < best_dist) {
                second_best = best_dist; best_dist = dist; best_idx = j;
            } else if (dist < second_best) {
                second_best = dist;
            }
        }
        if (best_idx >= 0 && best_dist < max_dist * max_dist &&
            best_dist < 0.8f * second_best) {
            ar_match_t *m = &matches->matches[matches->count];
            m->src = prev->points[i].pt;
            m->dst = curr->points[best_idx].pt;
            m->distance = sqrtf(best_dist);
            matches->count++;
        }
    }
}

bool ar_pose_estimate_pnp(const ar_feature_map_t *map3d,
                           const ar_feature_set_t *points2d,
                           const float camera[3][3],
                           ar_pose_6dof_t *pose) {
    (void)map3d; (void)points2d; (void)camera;
    pose->position.x = 0.0f; pose->position.y = 0.0f; pose->position.z = 0.0f;
    pose->orientation.x = 0.0f; pose->orientation.y = 0.0f;
    pose->orientation.z = 0.0f; pose->orientation.w = 1.0f;
    return map3d->count >= 4 && points2d->count >= 4;
}

int ar_pose_refine(const ar_match_set_t *matches,
                    const float camera[3][3],
                    ar_pose_6dof_t *pose, int iterations) {
    (void)matches; (void)camera; (void)pose;
    return iterations > 0 ? matches->count : 0;
}

void ar_imu_init(ar_imu_tracker_t *imu) {
    memset(imu, 0, sizeof(*imu));
}

void ar_imu_integrate(ar_imu_tracker_t *imu, const ar_imu_sample_t *sample) {
    if (imu->count > 0) {
        double dt = sample->timestamp - imu->samples[imu->tail].timestamp;
        if (dt <= 0.0 || dt > 0.1) return;

        imu->velocity.x += (sample->accel.x - imu->bias_accel.x) * (float)dt;
        imu->velocity.y += (sample->accel.y - imu->bias_accel.y) * (float)dt;
        imu->velocity.z += (sample->accel.z - imu->bias_accel.z) * (float)dt;

        imu->integrated_pose.position.x += imu->velocity.x * (float)dt;
        imu->integrated_pose.position.y += imu->velocity.y * (float)dt;
        imu->integrated_pose.position.z += imu->velocity.z * (float)dt;

        float gx = (sample->gyro.x - imu->bias_gyro.x) * (float)dt;
        float gy = (sample->gyro.y - imu->bias_gyro.y) * (float)dt;
        float gz = (sample->gyro.z - imu->bias_gyro.z) * (float)dt;

        float qw = imu->integrated_pose.orientation.w;
        float qx = imu->integrated_pose.orientation.x;
        float qy = imu->integrated_pose.orientation.y;
        float qz = imu->integrated_pose.orientation.z;

        float dqw = 1.0f;
        float dqx = 0.5f * gx;
        float dqy = 0.5f * gy;
        float dqz = 0.5f * gz;

        imu->integrated_pose.orientation.w = dqw * qw - dqx * qx - dqy * qy - dqz * qz;
        imu->integrated_pose.orientation.x = dqw * qx + dqx * qw + dqy * qz - dqz * qy;
        imu->integrated_pose.orientation.y = dqw * qy - dqx * qz + dqy * qw + dqz * qx;
        imu->integrated_pose.orientation.z = dqw * qz + dqx * qy - dqy * qx + dqz * qw;
    }

    int idx = (imu->head + 1) % 256;
    imu->samples[idx] = *sample;
    imu->head = idx;
    if (imu->count == 256) imu->tail = (imu->tail + 1) % 256;
    else imu->count++;
}

void ar_imu_predict_pose(const ar_imu_tracker_t *imu, double dt,
                          ar_pose_6dof_t *pose) {
    *pose = imu->integrated_pose;
    pose->position.x += imu->velocity.x * (float)dt;
    pose->position.y += imu->velocity.y * (float)dt;
    pose->position.z += imu->velocity.z * (float)dt;
}

void ar_imu_fuse_vision(ar_imu_tracker_t *imu, const ar_pose_6dof_t *vision_pose) {
    float alpha = 0.1f;
    imu->integrated_pose.position.x = (1.0f - alpha) * imu->integrated_pose.position.x
                                       + alpha * vision_pose->position.x;
    imu->integrated_pose.position.y = (1.0f - alpha) * imu->integrated_pose.position.y
                                       + alpha * vision_pose->position.y;
    imu->integrated_pose.position.z = (1.0f - alpha) * imu->integrated_pose.position.z
                                       + alpha * vision_pose->position.z;
    imu->integrated_pose.orientation = vision_pose->orientation;
    imu->velocity.x *= 0.9f;
    imu->velocity.y *= 0.9f;
    imu->velocity.z *= 0.9f;
}

void ar_marker_detect(const uint8_t *image, int w, int h,
                       ar_marker_set_t *markers) {
    markers->count = 0;
    (void)image; (void)w; (void)h;
}

bool ar_marker_estimate_pose(const ar_marker_t *marker,
                              const float camera[3][3], float marker_size,
                              ar_pose_6dof_t *pose) {
    (void)marker; (void)camera; (void)marker_size;
    pose->position.x = 0.0f; pose->position.y = 0.0f; pose->position.z = 1.0f;
    pose->orientation.x = 0.0f; pose->orientation.y = 0.0f;
    pose->orientation.z = 0.0f; pose->orientation.w = 1.0f;
    return true;
}

static float ar_point_plane_dist(const ar_vec3_t *pt, const ar_vec3_t *normal,
                                  const ar_vec3_t *center) {
    return (pt->x - center->x) * normal->x +
           (pt->y - center->y) * normal->y +
           (pt->z - center->z) * normal->z;
}

void ar_plane_detect_ransac(const ar_feature_map_t *map,
                             const ar_pose_6dof_t *pose,
                             ar_plane_set_t *planes, int iterations,
                             float dist_threshold) {
    planes->count = 0;
    if (map->count < 3) return;
    (void)pose;

    for (int iter = 0; iter < iterations && planes->count < 32; iter++) {
        int i0 = rand() % map->count;
        int i1 = rand() % map->count;
        int i2 = rand() % map->count;
        if (i0 == i1 || i1 == i2 || i0 == i2) continue;

        ar_vec3_t p0 = {map->points[i0].pt.x, map->points[i0].pt.y, 1.0f};
        ar_vec3_t p1 = {map->points[i1].pt.x, map->points[i1].pt.y, 1.0f};
        ar_vec3_t p2 = {map->points[i2].pt.x, map->points[i2].pt.y, 1.0f};

        ar_vec3_t v1 = {p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
        ar_vec3_t v2 = {p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
        ar_vec3_t normal = {
            v1.y * v2.z - v1.z * v2.y,
            v1.z * v2.x - v1.x * v2.z,
            v1.x * v2.y - v1.y * v2.x
        };
        float len = sqrtf(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
        if (len < 1e-6f) continue;
        normal.x /= len; normal.y /= len; normal.z /= len;

        int inliers = 0;
        for (int i = 0; i < map->count; i++) {
            ar_vec3_t pt = {map->points[i].pt.x, map->points[i].pt.y, 1.0f};
            if (fabsf(ar_point_plane_dist(&pt, &normal, &p0)) < dist_threshold)
                inliers++;
        }

        if (inliers > 10 && planes->count < 32) {
            ar_plane_t *plane = &planes->planes[planes->count];
            plane->normal = normal;
            plane->center = p0;
            plane->confidence = (float)inliers / (float)map->count;
            plane->width = 1.0f; plane->height = 1.0f;
            planes->count++;
        }
    }
}

void ar_plane_refine(ar_plane_t *plane, const ar_feature_map_t *map) {
    (void)map;
    (void)plane;
}

void ar_lighting_estimate(const uint8_t *image, int w, int h,
                           ar_lighting_estimate_t *lighting) {
    memset(lighting, 0, sizeof(*lighting));
    float sum = 0.0f;
    for (int i = 0; i < w * h; i++) {
        sum += (float)image[i] / 255.0f;
    }
    lighting->ambient_intensity = sum / (float)(w * h);
    lighting->ambient_color_temp = 5500.0f;
    lighting->directional_intensity = 0.2f;
    lighting->directional_dir.x = 0.0f;
    lighting->directional_dir.y = -1.0f;
    lighting->directional_dir.z = 0.0f;
    lighting->shadow_strength = 0.3f;
}

void ar_tracking_update(ar_tracking_context_t *ctx, const uint8_t *image,
                         int w, int h, double timestamp) {
    ar_feature_set_t features;
    ar_fast_detect(image, w, h, 30, &features);

    ar_feature_map_t curr_map;
    ar_feature_describe(image, w, h, &features, &curr_map);

    if (ctx->slam_map.count > 0) {
        ar_feature_match(&ctx->slam_map, &curr_map, &ctx->current_matches, 0.8f);
        if (ctx->current_matches.count > 20) {
            ctx->tracking_state = AR_TRACK_NORMAL;
            float cam[3][3] = {{500,0,320},{0,500,240},{0,0,1}};
            ar_pose_estimate_pnp(&ctx->slam_map, &features, cam, &ctx->current_pose);
        } else {
            ctx->tracking_state = AR_TRACK_LIMITED;
        }
    } else {
        ctx->slam_map = curr_map;
        ctx->tracking_state = AR_TRACK_INITIALIZING;
        ctx->slam_initialized = true;
    }

    ar_lighting_estimate(image, w, h, &ctx->lighting);

    ar_imu_sample_t imu_sample = {0};
    imu_sample.timestamp = timestamp;
    ar_imu_integrate(&ctx->imu, &imu_sample);
}

void ar_tracking_shutdown(ar_tracking_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}
