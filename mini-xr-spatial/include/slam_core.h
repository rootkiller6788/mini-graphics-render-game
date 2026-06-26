#ifndef MINI_XR_SLAM_CORE_H
#define MINI_XR_SLAM_CORE_H

#include <stdbool.h>
#include <stdint.h>

/* ================================================================
 *  SLAM Core — Simultaneous Localization and Mapping
 *
 *  L1: Core types — keyframe, landmark, pose graph, sensor model
 *  L2: Core concepts — SLAM problem (joint estimation of pose + map),
 *      frontend (VO), backend (optimization), loop closure
 *  L3: Engineering structures — keyframe-based sparse map,
 *      co-visibility graph, factor graph
 *  L4: Theorems — Bayes filter, MAP estimation, Lie algebra se(3)
 *  L5: Algorithms — ORB feature extraction, PnP, bundle adjustment,
 *      pose graph optimization, loop closure detection
 *  L6: Canonical problems — monocular/stereo/RGB-D SLAM
 *  L7: Applications — AR tracking, robot navigation, autonomous driving
 *  L8: Advanced — IMU preintegration, dense SLAM, learning-based SLAM
 *  L9: Industry — ORB-SLAM3, VINS-Mono, DSO, Kimera
 *
 *  References:
 *  - Mur-Artal et al., "ORB-SLAM: A Versatile and Accurate Monocular
 *    SLAM System" (IEEE T-RO 2015)
 *  - Kummerle et al., "g2o: A General Framework for Graph Optimization"
 *    (ICRA 2011)
 *  - Dellaert & Kaess, "Factor Graphs for Robot Perception" (2017)
 *  - Hartley & Zisserman, "Multiple View Geometry" (2004)
 * ================================================================ */

#define MXR_SLAM_MAX_KEYFRAMES   1024
#define MXR_SLAM_MAX_LANDMARKS   16384
#define MXR_SLAM_MAX_OBSERVATIONS 65536
#define MXR_SLAM_ORB_FEATURES    1000
#define MXR_SLAM_PATCH_SIZE      31
#define MXR_SLAM_MAX_POSE_EDGES  2048
#define MXR_SLAM_MIN_TRACKED      15

/* ---- L1: 3D Point ---- */

typedef struct {
    float x, y, z;
} MXR_Point3;

typedef struct {
    float x, y;
} MXR_Point2;

/* ---- L1: Camera Intrinsics ---- */

typedef struct {
    float fx, fy;      /* focal length in pixels */
    float cx, cy;      /* principal point */
    float k1, k2, p1, p2, k3; /* distortion coefficients (radial-tangential) */
    int   width, height;
} MXR_CameraIntrinsics;

/* ---- L1: SE(3) Pose (Lie Group) ---- */

typedef struct {
    float R[9];        /* rotation matrix (row-major) */
    float t[3];        /* translation vector */
} MXR_Pose;

/* ---- L1: Map Landmark (L2: sparse feature-based map) ---- */

typedef struct {
    int     id;
    MXR_Point3 position;      /* world coordinates */
    MXR_Point3 normal;        /* mean viewing direction */
    uint8_t *descriptor;      /* ORB descriptor (32 bytes = 256 bits) */
    int     num_observations;
    int     first_keyframe;
    int     last_keyframe;
    bool    is_valid;
    float   min_distance;     /* distance invariance */
    float   max_distance;
} MXR_Landmark;

/* ---- L1: Keyframe (L2: sparse keyframe-based SLAM) ---- */

typedef struct {
    int       id;
    MXR_Pose   pose;           /* world-from-camera transform */
    MXR_Point2 *keypoints;     /* 2D feature locations */
    uint8_t   *descriptors;    /* ORB descriptors for all keypoints */
    int        num_keypoints;
    int        *landmark_ids;  /* associated landmark per keypoint */
    double     timestamp;
    bool       is_valid;
    int        covisibility[MXR_SLAM_MAX_KEYFRAMES]; /* connected KFs */
    int        num_covisible;
    int        *loop_candidates;
    bool       loop_detected;
} MXR_Keyframe;

/* ---- L1: Observation (L2: data association) ---- */

typedef struct {
    int      keyframe_id;
    int      landmark_id;
    MXR_Point2 pixel;          /* observed pixel location */
    float    depth;            /* stereo/RGB-D depth (negative if unknown) */
    float    angle_x;          /* viewing angle */
    bool     is_inlier;
} MXR_Observation;

/* ---- L1: Pose Graph Edge ---- */

typedef struct {
    int      from_kf;
    int      to_kf;
    MXR_Pose relative_pose;    /* SE(3) constraint */
    float    information[6][6]; /* 6×6 information matrix */
    bool     is_loop_closure;
} MXR_PoseEdge;

/* ---- L1: ORB Feature Descriptor ---- */

typedef struct {
    MXR_Point2 pt;
    float     angle;            /* orientation */
    float     response;         /* Harris/Fast score */
    int       octave;
    uint8_t   desc[32];         /* 256-bit descriptor */
} MXR_ORBFeature;

/* ---- L1: SLAM Map Container ---- */

typedef struct {
    MXR_Keyframe       keyframes[MXR_SLAM_MAX_KEYFRAMES];
    MXR_Landmark       landmarks[MXR_SLAM_MAX_LANDMARKS];
    MXR_Observation    observations[MXR_SLAM_MAX_OBSERVATIONS];
    MXR_PoseEdge       pose_edges[MXR_SLAM_MAX_POSE_EDGES];
    int                num_keyframes;
    int                num_landmarks;
    int                num_observations;
    int                num_pose_edges;
    MXR_CameraIntrinsics camera;
    MXR_Pose            current_pose;
    bool               initialized;
    int                last_loop_kf;
} MXR_SlamMap;

/* ---- L1: SLAM System Config ---- */

typedef struct {
    int     orb_num_features;
    float   orb_scale_factor;
    int     orb_num_levels;
    int     orb_fast_threshold;
    int     min_tracked_points;
    float   keyframe_rotation_thresh;  /* radians */
    float   keyframe_translation_thresh;
    float   epipolar_threshold;
    float   reprojection_error_thresh;
    int     pnp_min_inliers;
    int     loop_detection_interval;
    float   loop_consistency_thresh;
    bool    use_imu;
    bool    use_depth;
} MXR_SlamConfig;

/* ================================================================
 *  API: SLAM Initialization & Configuration
 * ================================================================ */

/** Create and initialize a SLAM map */
MXR_SlamMap* mxr_slam_create(const MXR_CameraIntrinsics *camera,
                              const MXR_SlamConfig *config);
void mxr_slam_destroy(MXR_SlamMap *map);

/** Set default configuration */
MXR_SlamConfig mxr_slam_default_config(void);

/* ================================================================
 *  API: Visual Odometry (Frontend) — L5
 * ================================================================ */

/**
 * Extract ORB features from an image.
 * ORB = Oriented FAST + Rotated BRIEF.
 * Uses scale pyramid for scale invariance.
 * Returns number of features extracted.
 */
int  mxr_orb_extract(const uint8_t *image, int width, int height,
                      MXR_ORBFeature *features, int max_features,
                      const MXR_SlamConfig *config);

/**
 * Match ORB descriptors using Hamming distance with ratio test.
 * Lowe's ratio test: keep match only if best_dist < ratio * second_best_dist.
 * Reference: Lowe, "Distinctive Image Features" (IJCV 2004)
 */
int  mxr_orb_match(const MXR_ORBFeature *feat1, int n1,
                    const MXR_ORBFeature *feat2, int n2,
                    int *matches_idx, float ratio_thresh);

/**
 * Estimate relative pose using PnP (Perspective-n-Point) with RANSAC.
 * Given 2D-3D correspondences, solves for camera pose.
 * Uses EPnP as initial guess, refined by non-linear optimization.
 * Reference: Lepetit et al., "EPnP: An Accurate O(n) Solution to the PnP Problem" (IJCV 2009)
 */
bool mxr_pnp_solve(const MXR_Point3 *world_pts, const MXR_Point2 *pixels,
                    int num_correspondences, const MXR_CameraIntrinsics *cam,
                    MXR_Pose *pose_out, int *inlier_count);

/**
 * Triangulate a 3D point from two views.
 * Uses DLT (Direct Linear Transform) with SVD.
 * Reference: Hartley & Zisserman, MVG §12.2
 */
MXR_Point3 mxr_triangulate(const MXR_Pose *pose1, const MXR_Pose *pose2,
                             MXR_Point2 px1, MXR_Point2 px2,
                             const MXR_CameraIntrinsics *cam);

/**
 * Track frame: estimate current pose, add new landmarks.
 * Main frontend pipeline:
 * 1. Extract ORB features
 * 2. Match with reference keyframe
 * 3. PnP pose estimation
 * 4. Triangulate new points
 * 5. Decide if new keyframe needed
 */
int  mxr_slam_track_frame(MXR_SlamMap *map, const uint8_t *image,
                           int width, int height, double timestamp);

/* ================================================================
 *  API: Local Mapping (Backend Thread)
 * ================================================================ */

/**
 * Local bundle adjustment: optimize recent keyframes and landmarks.
 * Minimizes reprojection error:
 *   argmin_{P_i, X_j} Σ ρ(||π(P_i, X_j) - p_ij||²)
 * where π is the projection function, ρ is Huber loss.
 * Uses Levenberg-Marquardt optimization on SE(3) manifold.
 * Reference: Triggs et al., "Bundle Adjustment - A Modern Synthesis" (1999)
 */
void mxr_slam_local_ba(MXR_SlamMap *map, int window_size);

/**
 * Manage keyframe culling and redundant landmark removal.
 * Cull keyframes with >90% points seen in other keyframes.
 */
void mxr_slam_culling(MXR_SlamMap *map);

/* ================================================================
 *  API: Loop Closure Detection & Correction (L5)
 * ================================================================ */

/**
 * Detect loop closures using bag-of-words place recognition.
 * Computes similarity score between current KF and all past KFs.
 * Returns KF index of best candidate, or -1 if none.
 */
int  mxr_slam_detect_loop(const MXR_SlamMap *map, int current_kf);

/**
 * Compute Sim(3) transformation between loop KFs.
 * Uses Horn's method or Umeyama for similarity transform.
 * Reference: Horn, "Closed-form solution of absolute orientation
 * using unit quaternions" (JOSA 1987)
 */
bool mxr_slam_compute_sim3(const MXR_SlamMap *map, int kf1, int kf2,
                             float *scale, MXR_Pose *relative_pose);

/**
 * Correct the pose graph after loop closure.
 * Distributes the loop error along the graph using pose graph optimization.
 * Reference: Kummerle et al., "g2o" (ICRA 2011)
 */
void mxr_slam_correct_loop(MXR_SlamMap *map, int loop_kf,
                             const MXR_Pose *loop_pose);

/* ================================================================
 *  API: Pose Graph Optimization (L5, L8)
 * ================================================================ */

/**
 * Add a relative pose constraint between two keyframes.
 */
void mxr_slam_add_pose_edge(MXR_SlamMap *map, int kf_from, int kf_to,
                              const MXR_Pose *relative, bool is_loop);

/**
 * Full pose graph optimization (after loop closure).
 * Minimizes: Σ ||log(T_ij * T_i^{-1} * T_j)||²_Σ
 * where T_i, T_j are keyframe poses and T_ij is the relative constraint.
 * Uses Gauss-Newton or Levenberg-Marquardt on SE(3) manifold.
 */
void mxr_slam_optimize_pose_graph(MXR_SlamMap *map, int max_iterations);

/**
 * Global Bundle Adjustment (full map optimization).
 * Optimizes all keyframes and landmarks simultaneously.
 */
void mxr_slam_global_ba(MXR_SlamMap *map);

/* ================================================================
 *  API: Utilities & IO
 * ================================================================ */

/** Project a 3D world point to pixel coordinates */
MXR_Point2 mxr_project(const MXR_Point3 *pt, const MXR_Pose *pose,
                         const MXR_CameraIntrinsics *cam);

/** Undistort pixel coordinates */
MXR_Point2 mxr_undistort(MXR_Point2 px, const MXR_CameraIntrinsics *cam);

/** Compute SE(3) logarithm map (pose → twist vector) */
void mxr_se3_log(const MXR_Pose *pose, float twist[6]);

/** Compute SE(3) exponential map (twist vector → pose) */
void mxr_se3_exp(const float twist[6], MXR_Pose *pose);

/** Compose two SE(3) poses: T_a * T_b */
MXR_Pose mxr_pose_compose(MXR_Pose a, MXR_Pose b);

/** Invert an SE(3) pose */
MXR_Pose mxr_pose_inverse(MXR_Pose pose);

/** Save SLAM map to file */
int  mxr_slam_save(const MXR_SlamMap *map, const char *filename);

/** Load SLAM map from file */
int  mxr_slam_load(MXR_SlamMap *map, const char *filename);

/** Get map statistics */
void mxr_slam_stats(const MXR_SlamMap *map,
                     int *kfs, int *lm, int *obs, int *edges);

#endif /* MINI_XR_SLAM_CORE_H */
