#include "gesture_input.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static float gi_vec3_dist(const gi_vec3_t *a, const gi_vec3_t *b) {
    float dx = a->x - b->x, dy = a->y - b->y, dz = a->z - b->z;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

static gi_vec3_t gi_vec3_sub(const gi_vec3_t *a, const gi_vec3_t *b) {
    return (gi_vec3_t){a->x - b->x, a->y - b->y, a->z - b->z};
}

static gi_vec3_t gi_vec3_add(const gi_vec3_t *a, const gi_vec3_t *b) {
    return (gi_vec3_t){a->x + b->x, a->y + b->y, a->z + b->z};
}

static gi_vec3_t gi_vec3_scale(const gi_vec3_t *v, float s) {
    return (gi_vec3_t){v->x * s, v->y * s, v->z * s};
}

static gi_vec3_t gi_vec3_mid(const gi_vec3_t *a, const gi_vec3_t *b) {
    return (gi_vec3_t){(a->x + b->x) * 0.5f, (a->y + b->y) * 0.5f, (a->z + b->z) * 0.5f};
}

void gi_input_init(gi_input_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}

void gi_hand_update(gi_input_context_t *ctx, int hand_id,
                     const gi_joint_t *joints, bool tracked) {
    if (hand_id < 0 || hand_id >= GESTURE_MAX_HANDS) return;
    gi_hand_t *hand = &ctx->hands[hand_id];
    hand->id = hand_id;
    hand->tracked = tracked;
    if (tracked && joints) {
        memcpy(hand->joints, joints, sizeof(gi_joint_t) * GESTURE_HAND_JOINTS);
    }
    hand->confidence = tracked ? 1.0f : 0.0f;
    if (hand_id + 1 > ctx->hand_count) ctx->hand_count = hand_id + 1;
}

gi_vec3_t gi_hand_get_joint(const gi_hand_t *hand, gi_joint_id_t joint) {
    return hand->joints[(int)joint].position;
}

gi_vec3_t gi_hand_get_palm_normal(const gi_hand_t *hand) {
    gi_vec3_t wrist = hand->joints[GI_JOINT_WRIST].position;
    gi_vec3_t index_mcp = hand->joints[GI_JOINT_INDEX_MCP].position;
    gi_vec3_t pinky_mcp = hand->joints[GI_JOINT_PINKY_MCP].position;
    gi_vec3_t a = gi_vec3_sub(&index_mcp, &wrist);
    gi_vec3_t b = gi_vec3_sub(&pinky_mcp, &wrist);
    gi_vec3_t normal = {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
    float len = sqrtf(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    if (len > 1e-6f) { normal.x /= len; normal.y /= len; normal.z /= len; }
    return normal;
}

gi_vec3_t gi_hand_get_palm_center(const gi_hand_t *hand) {
    gi_vec3_t wrist = hand->joints[GI_JOINT_WRIST].position;
    gi_vec3_t index_mcp = hand->joints[GI_JOINT_INDEX_MCP].position;
    gi_vec3_t pinky_mcp = hand->joints[GI_JOINT_PINKY_MCP].position;
    gi_vec3_t mid_base = gi_vec3_mid(&index_mcp, &pinky_mcp);
    return gi_vec3_mid(&wrist, &mid_base);
}

gi_vec3_t gi_hand_get_fingertip(const gi_hand_t *hand, int finger) {
    gi_joint_id_t tips[] = {
        GI_JOINT_THUMB_TIP, GI_JOINT_INDEX_TIP, GI_JOINT_MIDDLE_TIP,
        GI_JOINT_RING_TIP, GI_JOINT_PINKY_TIP
    };
    if (finger < 0 || finger > 4) return (gi_vec3_t){0, 0, 0};
    return hand->joints[tips[finger]].position;
}

gi_vec3_t gi_hand_get_point_direction(const gi_hand_t *hand) {
    gi_vec3_t index_tip = gi_hand_get_fingertip(hand, 1);
    gi_vec3_t index_mcp = hand->joints[GI_JOINT_INDEX_MCP].position;
    gi_vec3_t dir = gi_vec3_sub(&index_tip, &index_mcp);
    float len = sqrtf(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z);
    if (len > 1e-6f) { dir.x /= len; dir.y /= len; dir.z /= len; }
    return dir;
}

gi_vec3_t gi_hand_get_pinch_center(const gi_hand_t *hand) {
    gi_vec3_t thumb_tip = gi_hand_get_fingertip(hand, 0);
    gi_vec3_t index_tip = gi_hand_get_fingertip(hand, 1);
    return gi_vec3_mid(&thumb_tip, &index_tip);
}

gi_gesture_t gi_gesture_detect_pinch(const gi_hand_t *hand) {
    gi_gesture_t g = {0};
    gi_vec3_t thumb_tip = gi_hand_get_fingertip(hand, 0);
    gi_vec3_t index_tip = gi_hand_get_fingertip(hand, 1);
    float dist = gi_vec3_dist(&thumb_tip, &index_tip);
    float pinch_threshold = 0.02f;
    if (dist < pinch_threshold) {
        g.type = GI_GESTURE_PINCH;
        g.confidence = 1.0f - dist / pinch_threshold;
        g.strength = g.confidence;
        g.position = gi_vec3_mid(&thumb_tip, &index_tip);
        g.direction = (gi_vec3_t){0, 0, -1};
    }
    return g;
}

gi_gesture_t gi_gesture_detect_grab(const gi_hand_t *hand) {
    gi_gesture_t g = {0};
    float avg_flex = 0;
    gi_joint_id_t mcp[] = {GI_JOINT_INDEX_MCP, GI_JOINT_MIDDLE_MCP,
                            GI_JOINT_RING_MCP, GI_JOINT_PINKY_MCP};
    gi_joint_id_t tip[] = {GI_JOINT_INDEX_TIP, GI_JOINT_MIDDLE_TIP,
                            GI_JOINT_RING_TIP, GI_JOINT_PINKY_TIP};
    gi_vec3_t palm = gi_hand_get_palm_center(hand);
    for (int i = 0; i < 4; i++) {
        float d_mcp = gi_vec3_dist(&hand->joints[mcp[i]].position, &palm);
        float d_tip = gi_vec3_dist(&hand->joints[tip[i]].position, &palm);
        if (d_mcp > 0.001f) avg_flex += d_tip / d_mcp;
    }
    avg_flex /= 4.0f;
    if (avg_flex < 0.6f) {
        g.type = GI_GESTURE_GRAB;
        g.confidence = 1.0f - avg_flex;
        g.strength = g.confidence;
        g.position = palm;
    }
    return g;
}

gi_gesture_t gi_gesture_detect_poke(const gi_hand_t *hand) {
    gi_gesture_t g = {0};
    gi_vec3_t index_tip = gi_hand_get_fingertip(hand, 1);
    gi_vec3_t index_pip = hand->joints[GI_JOINT_INDEX_PIP].position;
    gi_vec3_t dir = gi_vec3_sub(&index_tip, &index_pip);
    float len = sqrtf(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z);
    if (len > 1e-6f) { dir.x /= len; dir.y /= len; dir.z /= len; }
    gi_vec3_t thumb_tip = gi_hand_get_fingertip(hand, 0);
    gi_vec3_t mid_tip = gi_hand_get_fingertip(hand, 2);
    float thumb_dist = gi_vec3_dist(&thumb_tip, &index_tip);
    float mid_dist = gi_vec3_dist(&mid_tip, &index_tip);
    if (thumb_dist > 0.03f && mid_dist > 0.02f) {
        g.type = GI_GESTURE_POKE;
        g.confidence = 1.0f;
        g.position = index_tip;
        g.direction = dir;
    }
    return g;
}

gi_gesture_t gi_gesture_detect_point(const gi_hand_t *hand) {
    gi_gesture_t g = {0};
    gi_vec3_t tip = gi_hand_get_fingertip(hand, 1);
    gi_vec3_t palm = gi_hand_get_palm_center(hand);
    gi_vec3_t dir = gi_vec3_sub(&tip, &palm);
    float len = sqrtf(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z);
    if (len > 1e-6f) { dir.x /= len; dir.y /= len; dir.z /= len; }
    float mid_tip_y = gi_hand_get_fingertip(hand, 2).y;
    float ring_tip_y = gi_hand_get_fingertip(hand, 3).y;
    float pinky_tip_y = gi_hand_get_fingertip(hand, 4).y;
    if (mid_tip_y < tip.y && ring_tip_y < tip.y && pinky_tip_y < tip.y) {
        g.type = GI_GESTURE_POINT;
        g.confidence = 0.8f;
        g.position = tip;
        g.direction = dir;
    }
    return g;
}

gi_gesture_t gi_gesture_classify(const gi_hand_t *hand) {
    gi_gesture_t g = gi_gesture_detect_pinch(hand);
    if (g.confidence > 0.5f) return g;

    g = gi_gesture_detect_grab(hand);
    if (g.confidence > 0.5f) return g;

    g = gi_gesture_detect_poke(hand);
    if (g.confidence > 0.5f) return g;

    g = gi_gesture_detect_point(hand);
    if (g.confidence > 0.5f) return g;

    gi_gesture_t open = {GI_GESTURE_OPEN_HAND, 0.6f, 0.0f};
    open.position = gi_hand_get_palm_center(hand);
    return open;
}

void gi_controller_update(gi_input_context_t *ctx, int id,
                           const gi_controller_t *state) {
    if (id < 0 || id >= 2) return;
    ctx->controllers[id] = *state;
    if (id + 1 > ctx->controller_count) ctx->controller_count = id + 1;
}

bool gi_controller_button_pressed(const gi_controller_t *c, gi_controller_button_t b) {
    return c->connected && c->buttons[b];
}

bool gi_controller_button_down(const gi_controller_t *c, gi_controller_button_t b) {
    return c->connected && c->buttons[b];
}

float gi_controller_trigger(const gi_controller_t *c) {
    return c->connected ? c->trigger_value : 0.0f;
}

gi_vec3_t gi_controller_forward(const gi_controller_t *c) {
    float w = c->rotation.w, x = c->rotation.x, y = c->rotation.y, z = c->rotation.z;
    gi_vec3_t fwd = {
        -2.0f * (x * z + w * y),
        -2.0f * (y * z - w * x),
        -1.0f + 2.0f * (x * x + y * y)
    };
    return fwd;
}

void gi_hand_ray_compute(const gi_hand_t *hand, gi_hand_ray_t *ray) {
    ray->origin = gi_hand_get_palm_center(hand);
    ray->direction = gi_hand_get_point_direction(hand);
    ray->max_distance = GESTURE_RAY_MAX_DIST;
}

bool gi_hand_ray_cast(const gi_hand_ray_t *ray, gi_ray_hit_t *hit) {
    memset(hit, 0, sizeof(*hit));
    hit->distance = ray->max_distance;
    gi_vec3_t scaled_dir = gi_vec3_scale(&ray->direction, ray->max_distance);
    hit->point = gi_vec3_add(&ray->origin, &scaled_dir);
    return false;
}

void gi_hand_ray_update(gi_input_context_t *ctx) {
    for (int i = 0; i < ctx->hand_count; i++) {
        gi_hand_ray_compute(&ctx->hands[i], &ctx->hand_rays[i]);
    }
}

void gi_gaze_update(gi_input_context_t *ctx, gi_vec3_t origin, gi_vec3_t dir) {
    ctx->gaze.origin = origin;
    ctx->gaze.direction = dir;
    ctx->gaze.active = true;
    gi_ray_hit_t hit = {0};
    hit.distance = GESTURE_RAY_MAX_DIST;
    ctx->gaze_hit = hit;
}

void gi_gaze_commit_check(gi_input_context_t *ctx, double dwell_time) {
    if (!ctx->gaze.active) return;
    if (dwell_time > 1.5 && !ctx->commit_triggered) {
        ctx->commit_triggered = true;
        ctx->last_commit_time = dwell_time;
    }
}

bool gi_direct_manipulation_check(const gi_hand_t *hand, gi_vec3_t obj_pos,
                                   float obj_radius, gi_gesture_t *gesture) {
    gi_vec3_t pinch = gi_hand_get_pinch_center(hand);
    float dist = gi_vec3_dist(&pinch, &obj_pos);
    if (dist < obj_radius * 1.5f) {
        *gesture = gi_gesture_detect_pinch(hand);
        if (gesture->type == GI_GESTURE_PINCH) return true;
        *gesture = gi_gesture_detect_grab(hand);
        if (gesture->type == GI_GESTURE_GRAB) return true;
    }
    return false;
}

bool gi_far_interaction_check(gi_input_context_t *ctx, gi_ray_hit_t *hit) {
    for (int i = 0; i < ctx->hand_count; i++) {
        gi_hand_ray_cast(&ctx->hand_rays[i], hit);
        if (hit->hit) return true;
    }
    return false;
}

void gi_haptic_trigger(int controller_id, gi_haptic_strength_t strength,
                        float duration) {
    (void)controller_id;
    float intensity = strength == GI_HAPTIC_LIGHT ? 0.3f :
                      strength == GI_HAPTIC_MEDIUM ? 0.6f :
                      strength == GI_HAPTIC_HEAVY ? 1.0f : 0.5f;
    (void)intensity; (void)duration;
}

void gi_haptic_pulse(int controller_id, float intensity, float duration) {
    (void)controller_id; (void)intensity; (void)duration;
}

void gi_haptic_stop(int controller_id) {
    (void)controller_id;
}

static int gi_speech_initialized = 0;
static struct { char word[32]; int id; } gi_speech_dict[128];
static int gi_speech_dict_count = 0;

int gi_speech_init(void) {
    gi_speech_initialized = 1;
    gi_speech_dict_count = 0;
    return 0;
}

int gi_speech_add_command(const char *word, int command_id) {
    if (gi_speech_dict_count >= 128) return -1;
    strncpy(gi_speech_dict[gi_speech_dict_count].word, word, 31);
    gi_speech_dict[gi_speech_dict_count].word[31] = '\0';
    gi_speech_dict[gi_speech_dict_count].id = command_id;
    gi_speech_dict_count++;
    return 0;
}

int gi_speech_recognize(const float *audio_buffer, int sample_count,
                          int *command_id, float *confidence) {
    (void)audio_buffer; (void)sample_count;
    *command_id = -1;
    *confidence = 0.0f;
    return 0;
}

void gi_speech_shutdown(void) {
    gi_speech_initialized = 0;
    gi_speech_dict_count = 0;
}

void gi_input_poll(gi_input_context_t *ctx, double dt) {
    gi_hand_ray_update(ctx);
    for (int i = 0; i < ctx->hand_count; i++) {
        ctx->active_gesture = gi_gesture_classify(&ctx->hands[i]);
    }
    (void)dt;
}

void gi_input_shutdown(gi_input_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}
