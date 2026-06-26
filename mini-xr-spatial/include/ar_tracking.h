#ifndef AR_TRACKING_H
#define AR_TRACKING_H

#include <stdint.h>
#include <stdbool.h>

#define AR_MAX_FEATURES      1024
#define AR_MAX_MARKERS       64
#define AR_SLAM_MAP_POINTS   4096
#define AR_PLANE_SAMPLE_ITER 200

typedef struct {
    float x, y, z;
} ar_vec3_t;

typedef struct {
    float x, y, z, w;
} ar_quat_t;

typedef struct {
    ar_vec3_t position;
    ar_quat_t orientation;
} ar_pose_6dof_t;

typedef struct {
    float x, y;
} ar_point2f_t;

typedef struct {
    ar_point2f_t pt;
    uint8_t corner_score;
    int level;
    float angle;
} ar_fast_corner_t;

typedef struct {
    ar_fast_corner_t corners[AR_MAX_FEATURES];
    int count;
} ar_feature_set_t;

typedef struct {
    float data[64];
} ar_descriptor_t;

typedef struct {
    ar_point2f_t pt;
    ar_descriptor_t desc;
} ar_feature_point_t;

typedef struct {
    ar_feature_point_t points[AR_MAX_FEATURES];
    int count;
} ar_feature_map_t;

typedef struct {
    ar_point2f_t src;
    ar_point2f_t dst;
    float distance;
} ar_match_t;

typedef struct {
    ar_match_t matches[AR_MAX_FEATURES];
    int count;
} ar_match_set_t;

typedef struct {
    ar_vec3_t accel;
    ar_vec3_t gyro;
    double timestamp;
} ar_imu_sample_t;

typedef struct {
    ar_imu_sample_t samples[256];
    int head, tail;
    int count;
    ar_pose_6dof_t integrated_pose;
    ar_vec3_t velocity;
    ar_vec3_t bias_accel;
    ar_vec3_t bias_gyro;
} ar_imu_tracker_t;

typedef struct {
    int id;
    float size;
    ar_point2f_t corners[4];
    ar_pose_6dof_t pose;
    bool detected;
} ar_marker_t;

typedef struct {
    ar_marker_t markers[AR_MAX_MARKERS];
    int count;
} ar_marker_set_t;

typedef struct {
    ar_vec3_t normal;
    ar_vec3_t center;
    float width, height;
    ar_vec3_t corners[4];
    float confidence;
} ar_plane_t;

typedef struct {
    ar_plane_t planes[32];
    int count;
} ar_plane_set_t;

typedef struct {
    float ambient_intensity;
    float ambient_color_temp;
    float directional_intensity;
    ar_vec3_t directional_dir;
    float shadow_strength;
} ar_lighting_estimate_t;

typedef struct {
    ar_pose_6dof_t current_pose;
    ar_pose_6dof_t predicted_pose;
    ar_feature_map_t slam_map;
    ar_feature_set_t current_features;
    ar_match_set_t current_matches;
    ar_imu_tracker_t imu;
    ar_marker_set_t markers;
    ar_plane_set_t planes;
    ar_lighting_estimate_t lighting;
    int tracking_state;
    bool slam_initialized;
} ar_tracking_context_t;

typedef enum {
    AR_TRACK_NOT_INITIALIZED,
    AR_TRACK_INITIALIZING,
    AR_TRACK_NORMAL,
    AR_TRACK_LIMITED,
    AR_TRACK_LOST
} ar_tracking_state_t;

void ar_tracking_init(ar_tracking_context_t *ctx);

void ar_fast_detect(const uint8_t *image, int w, int h, int threshold,
                     ar_feature_set_t *features);
void ar_fast_score(const uint8_t *image, int w, int h,
                    const ar_point2f_t *pt, uint8_t *score);

void ar_feature_describe(const uint8_t *image, int w, int h,
                          const ar_feature_set_t *features,
                          ar_feature_map_t *map);
void ar_feature_match(const ar_feature_map_t *prev,
                       const ar_feature_map_t *curr,
                       ar_match_set_t *matches, float max_dist);

bool ar_pose_estimate_pnp(const ar_feature_map_t *map3d,
                           const ar_feature_set_t *points2d,
                           const float camera[3][3],
                           ar_pose_6dof_t *pose);
int  ar_pose_refine(const ar_match_set_t *matches,
                     const float camera[3][3],
                     ar_pose_6dof_t *pose, int iterations);

void ar_imu_init(ar_imu_tracker_t *imu);
void ar_imu_integrate(ar_imu_tracker_t *imu, const ar_imu_sample_t *sample);
void ar_imu_predict_pose(const ar_imu_tracker_t *imu, double dt,
                          ar_pose_6dof_t *pose);
void ar_imu_fuse_vision(ar_imu_tracker_t *imu, const ar_pose_6dof_t *vision_pose);

void ar_marker_detect(const uint8_t *image, int w, int h,
                       ar_marker_set_t *markers);
bool ar_marker_estimate_pose(const ar_marker_t *marker,
                              const float camera[3][3], float marker_size,
                              ar_pose_6dof_t *pose);

void ar_plane_detect_ransac(const ar_feature_map_t *map,
                             const ar_pose_6dof_t *pose,
                             ar_plane_set_t *planes, int iterations,
                             float dist_threshold);
void ar_plane_refine(ar_plane_t *plane, const ar_feature_map_t *map);

void ar_lighting_estimate(const uint8_t *image, int w, int h,
                           ar_lighting_estimate_t *lighting);

void ar_tracking_update(ar_tracking_context_t *ctx, const uint8_t *image,
                         int w, int h, double timestamp);

void ar_tracking_shutdown(ar_tracking_context_t *ctx);

#endif
