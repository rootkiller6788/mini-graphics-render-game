#ifndef WEBXR_MODEL_H
#define WEBXR_MODEL_H

#include <stdint.h>
#include <stdbool.h>

#define WXR_MAX_VIEWS          4
#define WXR_MAX_INPUT_SOURCES  8
#define WXR_MAX_LAYERS         4
#define WXR_MAX_ANCHORS        64

typedef struct {
    float x, y, z;
} wxr_vec3_t;

typedef struct {
    float x, y, z, w;
} wxr_quat_t;

typedef struct {
    float elements[16];
} wxr_matrix4_t;

typedef struct {
    wxr_vec3_t position;
    wxr_quat_t orientation;
} wxr_pose_t;

typedef struct {
    wxr_matrix4_t view;
    wxr_matrix4_t projection;
    int eye_index;
} wxr_view_t;

typedef struct {
    wxr_view_t views[WXR_MAX_VIEWS];
    int view_count;
} wxr_viewer_pose_t;

typedef enum {
    WXR_SESSION_AR,
    WXR_SESSION_VR,
    WXR_SESSION_NONE
} wxr_session_mode_t;

typedef enum {
    WXR_REF_SPACE_LOCAL,
    WXR_REF_SPACE_LOCAL_FLOOR,
    WXR_REF_SPACE_BOUNDED_FLOOR,
    WXR_REF_SPACE_UNBOUNDED,
    WXR_REF_SPACE_VIEWER
} wxr_ref_space_type_t;

typedef struct {
    wxr_ref_space_type_t type;
    wxr_pose_t origin_offset;
    wxr_vec3_t bounds_min;
    wxr_vec3_t bounds_max;
    bool has_bounds;
} wxr_reference_space_t;

typedef enum {
    WXR_INPUT_GRIP,
    WXR_INPUT_AIM,
    WXR_INPUT_HEAD,
    WXR_INPUT_TOUCHPAD,
    WXR_INPUT_THUMBSTICK
} wxr_input_target_t;

typedef enum {
    WXR_HAND_NONE,
    WXR_HAND_LEFT,
    WXR_HAND_RIGHT
} wxr_handedness_t;

typedef struct {
    int id;
    wxr_handedness_t handedness;
    wxr_input_target_t target;
    wxr_pose_t grip_pose;
    wxr_pose_t aim_pose;
    float trigger;
    float squeeze;
    float thumbstick_x, thumbstick_y;
    bool primary_clicked;
    bool primary_touched;
    int profile_id;
} wxr_input_source_t;

typedef struct {
    wxr_input_source_t sources[WXR_MAX_INPUT_SOURCES];
    int count;
} wxr_input_state_t;

typedef enum {
    WXR_LAYER_QUAD,
    WXR_LAYER_CYLINDER,
    WXR_LAYER_EQUIRECT,
    WXR_LAYER_CUBE
} wxr_layer_type_t;

typedef struct {
    wxr_layer_type_t type;
    uint32_t texture_id;
    wxr_pose_t pose;
    float width, height;
    float radius, central_angle;
    int eye_visibility;
    float opacity;
    bool is_stereo;
} wxr_layer_t;

typedef struct {
    wxr_layer_t layers[WXR_MAX_LAYERS];
    int count;
} wxr_layer_state_t;

typedef struct {
    wxr_vec3_t origin;
    wxr_vec3_t direction;
} wxr_ray_t;

typedef struct {
    bool hit;
    wxr_vec3_t point;
    wxr_vec3_t normal;
    float distance;
    wxr_pose_t hit_pose;
} wxr_hit_result_t;

typedef struct {
    int id;
    wxr_pose_t pose;
    wxr_vec3_t anchor_position;
    bool attached;
    double created_at;
} wxr_anchor_t;

typedef struct {
    wxr_anchor_t anchors[WXR_MAX_ANCHORS];
    int count;
} wxr_anchor_state_t;

typedef enum {
    WXR_SESSION_IDLE,
    WXR_SESSION_REQUESTED,
    WXR_SESSION_ENTERED,
    WXR_SESSION_VISIBLE,
    WXR_SESSION_FOCUSED,
    WXR_SESSION_EXITING,
    WXR_SESSION_ENDED
} wxr_session_state_t;

typedef struct {
    wxr_session_mode_t mode;
    wxr_session_state_t state;
    wxr_reference_space_t ref_space;
    wxr_viewer_pose_t viewer_pose;
    wxr_input_state_t input;
    wxr_layer_state_t layers;
    wxr_anchor_state_t anchors;
    double predicted_display_time;
    double frame_duration;
    int frame_id;
    bool depth_supported;
    float ipd;
} wxr_session_t;

typedef struct {
    wxr_session_t *session;
    wxr_session_mode_t requested_mode;
    bool immersive;
    bool stereo_enabled;
    bool hand_tracking_enabled;
    int required_features;
    int optional_features;
} wxr_session_init_t;

void wxr_session_request(wxr_session_t *session, wxr_session_mode_t mode);
bool wxr_session_enter(wxr_session_t *session);
void wxr_session_exit(wxr_session_t *session);

void wxr_frame_begin(wxr_session_t *session, double predicted_time);
wxr_viewer_pose_t wxr_frame_get_viewer_pose(const wxr_session_t *session,
                                              const wxr_reference_space_t *space);
wxr_pose_t wxr_frame_get_pose(const wxr_session_t *session,
                                const wxr_reference_space_t *space,
                                const wxr_input_source_t *source);
void wxr_frame_end(wxr_session_t *session);

wxr_reference_space_t wxr_ref_space_create(wxr_ref_space_type_t type);
wxr_pose_t wxr_ref_space_transform(const wxr_reference_space_t *from,
                                     const wxr_reference_space_t *to,
                                     const wxr_pose_t *pose);

void wxr_input_update(wxr_input_state_t *state, const wxr_input_source_t *source);
wxr_input_source_t *wxr_input_get_by_hand(wxr_input_state_t *state,
                                            wxr_handedness_t hand);

void wxr_layer_add(wxr_layer_state_t *state, const wxr_layer_t *layer);
void wxr_layer_update_pose(wxr_layer_state_t *state, int index,
                             const wxr_pose_t *pose);
void wxr_layer_remove(wxr_layer_state_t *state, int index);

wxr_hit_result_t wxr_hit_test(wxr_session_t *session, const wxr_ray_t *ray);
wxr_ray_t wxr_ray_from_input(const wxr_input_source_t *source,
                               wxr_input_target_t target);

int  wxr_anchor_create(wxr_anchor_state_t *state, const wxr_pose_t *pose);
bool wxr_anchor_detach(wxr_anchor_state_t *state, int anchor_id);
wxr_pose_t wxr_anchor_get_pose(const wxr_anchor_state_t *state, int anchor_id);

void wxr_session_poll_events(wxr_session_t *session);
void wxr_session_shutdown(wxr_session_t *session);

#endif
