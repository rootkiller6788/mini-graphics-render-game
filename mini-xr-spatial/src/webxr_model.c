#include "webxr_model.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static void wxr_mat4_identity(wxr_matrix4_t *m) {
    memset(m->elements, 0, sizeof(m->elements));
    m->elements[0] = m->elements[5] = m->elements[10] = m->elements[15] = 1.0f;
}

static void wxr_mat4_multiply(wxr_matrix4_t *out, const wxr_matrix4_t *a,
                                const wxr_matrix4_t *b) {
    wxr_matrix4_t r;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            r.elements[i * 4 + j] = 0;
            for (int k = 0; k < 4; k++) {
                r.elements[i * 4 + j] += a->elements[i * 4 + k] * b->elements[k * 4 + j];
            }
        }
    }
    *out = r;
}

static void wxr_mat4_invert_pose(wxr_matrix4_t *m, const wxr_matrix4_t *pose) {
    float r00 = pose->elements[0], r01 = pose->elements[1], r02 = pose->elements[2];
    float r10 = pose->elements[4], r11 = pose->elements[5], r12 = pose->elements[6];
    float r20 = pose->elements[8], r21 = pose->elements[9], r22 = pose->elements[10];
    float tx = pose->elements[12], ty = pose->elements[13], tz = pose->elements[14];
    memset(m->elements, 0, sizeof(m->elements));
    m->elements[0] = r00; m->elements[1] = r10; m->elements[2] = r20;
    m->elements[4] = r01; m->elements[5] = r11; m->elements[6] = r21;
    m->elements[8] = r02; m->elements[9] = r12; m->elements[10] = r22;
    m->elements[12] = -(r00 * tx + r10 * ty + r20 * tz);
    m->elements[13] = -(r01 * tx + r11 * ty + r21 * tz);
    m->elements[14] = -(r02 * tx + r12 * ty + r22 * tz);
    m->elements[15] = 1.0f;
}

static void wxr_pose_to_matrix(const wxr_pose_t *pose, wxr_matrix4_t *m) {
    wxr_mat4_identity(m);
    float x = pose->orientation.x, y = pose->orientation.y;
    float z = pose->orientation.z, w = pose->orientation.w;
    float xx = x * x, yy = y * y, zz = z * z;
    float xy = x * y, xz = x * z, yz = y * z;
    float wx = w * x, wy = w * y, wz = w * z;
    m->elements[0] = 1.0f - 2.0f * (yy + zz);
    m->elements[1] = 2.0f * (xy + wz);
    m->elements[2] = 2.0f * (xz - wy);
    m->elements[4] = 2.0f * (xy - wz);
    m->elements[5] = 1.0f - 2.0f * (xx + zz);
    m->elements[6] = 2.0f * (yz + wx);
    m->elements[8] = 2.0f * (xz + wy);
    m->elements[9] = 2.0f * (yz - wx);
    m->elements[10] = 1.0f - 2.0f * (xx + yy);
    m->elements[12] = pose->position.x;
    m->elements[13] = pose->position.y;
    m->elements[14] = pose->position.z;
}

static void wxr_matrix_to_pose(const wxr_matrix4_t *m, wxr_pose_t *pose) {
    pose->position.x = m->elements[12];
    pose->position.y = m->elements[13];
    pose->position.z = m->elements[14];
    float trace = m->elements[0] + m->elements[5] + m->elements[10];
    if (trace > 0.0f) {
        float s = 0.5f / sqrtf(trace + 1.0f);
        pose->orientation.w = 0.25f / s;
        pose->orientation.x = (m->elements[6] - m->elements[9]) * s;
        pose->orientation.y = (m->elements[8] - m->elements[2]) * s;
        pose->orientation.z = (m->elements[1] - m->elements[4]) * s;
    } else if (m->elements[0] > m->elements[5] && m->elements[0] > m->elements[10]) {
        float s = 2.0f * sqrtf(1.0f + m->elements[0] - m->elements[5] - m->elements[10]);
        pose->orientation.w = (m->elements[6] - m->elements[9]) / s;
        pose->orientation.x = 0.25f * s;
        pose->orientation.y = (m->elements[4] + m->elements[1]) / s;
        pose->orientation.z = (m->elements[8] + m->elements[2]) / s;
    } else if (m->elements[5] > m->elements[10]) {
        float s = 2.0f * sqrtf(1.0f + m->elements[5] - m->elements[0] - m->elements[10]);
        pose->orientation.w = (m->elements[8] - m->elements[2]) / s;
        pose->orientation.x = (m->elements[4] + m->elements[1]) / s;
        pose->orientation.y = 0.25f * s;
        pose->orientation.z = (m->elements[9] + m->elements[6]) / s;
    } else {
        float s = 2.0f * sqrtf(1.0f + m->elements[10] - m->elements[0] - m->elements[5]);
        pose->orientation.w = (m->elements[1] - m->elements[4]) / s;
        pose->orientation.x = (m->elements[8] + m->elements[2]) / s;
        pose->orientation.y = (m->elements[9] + m->elements[6]) / s;
        pose->orientation.z = 0.25f * s;
    }
}

void wxr_session_request(wxr_session_t *session, wxr_session_mode_t mode) {
    memset(session, 0, sizeof(*session));
    session->mode = mode;
    session->state = WXR_SESSION_REQUESTED;
    session->ipd = 0.063f;
    session->frame_duration = 1.0 / 90.0;
    session->predicted_display_time = 0;
    session->frame_id = 0;
    session->viewer_pose.view_count = 2;
    for (int i = 0; i < 2; i++) {
        wxr_mat4_identity(&session->viewer_pose.views[i].view);
        wxr_mat4_identity(&session->viewer_pose.views[i].projection);
        session->viewer_pose.views[i].eye_index = i;
    }
}

bool wxr_session_enter(wxr_session_t *session) {
    if (session->state != WXR_SESSION_REQUESTED) return false;
    session->state = WXR_SESSION_ENTERED;
    session->ref_space = wxr_ref_space_create(WXR_REF_SPACE_LOCAL_FLOOR);
    return true;
}

void wxr_session_exit(wxr_session_t *session) {
    session->state = WXR_SESSION_EXITING;
    wxr_session_shutdown(session);
    session->state = WXR_SESSION_ENDED;
}

void wxr_frame_begin(wxr_session_t *session, double predicted_time) {
    session->predicted_display_time = predicted_time;
    session->frame_id++;
    session->state = WXR_SESSION_FOCUSED;
}

wxr_viewer_pose_t wxr_frame_get_viewer_pose(const wxr_session_t *session,
                                              const wxr_reference_space_t *space) {
    wxr_viewer_pose_t vp = session->viewer_pose;
    (void)space;
    return vp;
}

wxr_pose_t wxr_frame_get_pose(const wxr_session_t *session,
                                const wxr_reference_space_t *space,
                                const wxr_input_source_t *source) {
    (void)session; (void)space;
    return source->grip_pose;
}

void wxr_frame_end(wxr_session_t *session) {
    session->state = WXR_SESSION_VISIBLE;
}

wxr_reference_space_t wxr_ref_space_create(wxr_ref_space_type_t type) {
    wxr_reference_space_t space;
    memset(&space, 0, sizeof(space));
    space.type = type;
    space.origin_offset.position.x = 0;
    space.origin_offset.position.y = 0;
    space.origin_offset.position.z = 0;
    space.origin_offset.orientation.x = 0;
    space.origin_offset.orientation.y = 0;
    space.origin_offset.orientation.z = 0;
    space.origin_offset.orientation.w = 1;
    if (type == WXR_REF_SPACE_LOCAL_FLOOR) {
        space.origin_offset.position.y = -1.6f;
    }
    if (type == WXR_REF_SPACE_BOUNDED_FLOOR) {
        space.has_bounds = true;
        space.bounds_min = (wxr_vec3_t){-2, 0, -2};
        space.bounds_max = (wxr_vec3_t){ 2, 3,  2};
    }
    return space;
}

wxr_pose_t wxr_ref_space_transform(const wxr_reference_space_t *from,
                                     const wxr_reference_space_t *to,
                                     const wxr_pose_t *pose) {
    (void)from; (void)to;
    return *pose;
}

void wxr_input_update(wxr_input_state_t *state, const wxr_input_source_t *source) {
    for (int i = 0; i < state->count; i++) {
        if (state->sources[i].id == source->id) {
            state->sources[i] = *source;
            return;
        }
    }
    if (state->count < WXR_MAX_INPUT_SOURCES) {
        state->sources[state->count++] = *source;
    }
}

wxr_input_source_t *wxr_input_get_by_hand(wxr_input_state_t *state,
                                            wxr_handedness_t hand) {
    for (int i = 0; i < state->count; i++) {
        if (state->sources[i].handedness == hand) return &state->sources[i];
    }
    return NULL;
}

void wxr_layer_add(wxr_layer_state_t *state, const wxr_layer_t *layer) {
    if (state->count < WXR_MAX_LAYERS) {
        state->layers[state->count++] = *layer;
    }
}

void wxr_layer_update_pose(wxr_layer_state_t *state, int index,
                             const wxr_pose_t *pose) {
    if (index >= 0 && index < state->count) {
        state->layers[index].pose = *pose;
    }
}

void wxr_layer_remove(wxr_layer_state_t *state, int index) {
    if (index < 0 || index >= state->count) return;
    for (int i = index; i < state->count - 1; i++) {
        state->layers[i] = state->layers[i + 1];
    }
    state->count--;
}

wxr_hit_result_t wxr_hit_test(wxr_session_t *session, const wxr_ray_t *ray) {
    (void)session;
    wxr_hit_result_t result;
    memset(&result, 0, sizeof(result));
    return result;
}

wxr_ray_t wxr_ray_from_input(const wxr_input_source_t *source,
                               wxr_input_target_t target) {
    wxr_ray_t ray;
    ray.origin = target == WXR_INPUT_GRIP ? source->grip_pose.position
                                            : source->aim_pose.position;
    float w, x, y, z;
    if (target == WXR_INPUT_GRIP) {
        w = source->grip_pose.orientation.w;
        x = source->grip_pose.orientation.x;
        y = source->grip_pose.orientation.y;
        z = source->grip_pose.orientation.z;
    } else {
        w = source->aim_pose.orientation.w;
        x = source->aim_pose.orientation.x;
        y = source->aim_pose.orientation.y;
        z = source->aim_pose.orientation.z;
    }
    ray.direction.x = -2.0f * (x * z + w * y);
    ray.direction.y = -2.0f * (y * z - w * x);
    ray.direction.z = -1.0f + 2.0f * (x * x + y * y);
    return ray;
}

int wxr_anchor_create(wxr_anchor_state_t *state, const wxr_pose_t *pose) {
    if (state->count >= WXR_MAX_ANCHORS) return -1;
    int id = state->count;
    wxr_anchor_t *a = &state->anchors[id];
    a->id = id;
    a->pose = *pose;
    a->anchor_position = pose->position;
    a->attached = true;
    a->created_at = (double)time(NULL);
    state->count++;
    return id;
}

bool wxr_anchor_detach(wxr_anchor_state_t *state, int anchor_id) {
    if (anchor_id < 0 || anchor_id >= state->count) return false;
    state->anchors[anchor_id].attached = false;
    return true;
}

wxr_pose_t wxr_anchor_get_pose(const wxr_anchor_state_t *state, int anchor_id) {
    wxr_pose_t identity = {{0,0,0},{0,0,0,1}};
    if (anchor_id < 0 || anchor_id >= state->count) return identity;
    return state->anchors[anchor_id].pose;
}

void wxr_session_poll_events(wxr_session_t *session) {
    if (session->state == WXR_SESSION_FOCUSED) {
    }
}

void wxr_session_shutdown(wxr_session_t *session) {
    session->state = WXR_SESSION_ENDED;
}
