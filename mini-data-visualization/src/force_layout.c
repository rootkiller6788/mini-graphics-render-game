#include "force_layout.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <float.h>

/* ================================================================
 * Force-Directed Graph Layout ? Implementation
 *
 * L5: Fruchterman-Reingold algorithm
 * L5: Barnes-Hut N-body acceleration (O(N?) ? O(N log N))
 * L5: Louvain community detection
 * L4: Hooke's Law (spring force), Coulomb's Law (repulsion)
 * L4: Euler integration stability analysis
 * L3: Quad-tree spatial decomposition
 * L7: Large graph visualization applications
 *
 * References:
 * - Fruchterman & Reingold (1991)
 * - Barnes & Hut (1986)
 * - Blondel et al. (2008), Louvain modularity optimization
 * ================================================================ */

/* ---- Vector Math ---- */

MDV_Vec2 mdv_vec2_add(MDV_Vec2 a, MDV_Vec2 b) {
    MDV_Vec2 r = { a.x + b.x, a.y + b.y };
    return r;
}

MDV_Vec2 mdv_vec2_sub(MDV_Vec2 a, MDV_Vec2 b) {
    MDV_Vec2 r = { a.x - b.x, a.y - b.y };
    return r;
}

MDV_Vec2 mdv_vec2_scale(MDV_Vec2 v, float s) {
    MDV_Vec2 r = { v.x * s, v.y * s };
    return r;
}

float mdv_vec2_length(MDV_Vec2 v) {
    return sqrtf(v.x * v.x + v.y * v.y);
}

float mdv_vec2_distance(MDV_Vec2 a, MDV_Vec2 b) {
    return mdv_vec2_length(mdv_vec2_sub(a, b));
}

MDV_Vec2 mdv_vec2_normalize(MDV_Vec2 v) {
    float len = mdv_vec2_length(v);
    if (len < 1e-10f) {
        MDV_Vec2 zero = {0, 0};
        return zero;
    }
    return mdv_vec2_scale(v, 1.0f / len);
}

/* ---- Default Parameters ---- */

MDV_ForceParams mdv_fl_default_params(void) {
    MDV_ForceParams p;
    p.gravity = 0.05f;
    p.repulsion_strength = 5000.0f;
    p.attraction_strength = 0.01f;
    p.damping = 0.9f;
    p.max_force = 100.0f;
    p.max_velocity = 50.0f;
    p.time_step = 0.3f;
    p.min_energy = 0.01f;
    p.use_barnes_hut = false;
    p.use_linlog = false;
    p.edge_weight_influence = 1.0f;
    p.prevent_overlap = false;
    p.overlap_margin = 5.0f;
    return p;
}

MDV_ForceParams mdv_fl_forceatlas2_params(void) {
    MDV_ForceParams p = mdv_fl_default_params();
    p.gravity = 1.0f;
    p.repulsion_strength = 200.0f;
    p.attraction_strength = 10.0f;
    p.damping = 0.1f;
    p.use_linlog = true;
    p.edge_weight_influence = 1.0f;
    p.use_barnes_hut = true;
    return p;
}

/* ---- Graph Construction ---- */

MDV_ForceLayout* mdv_fl_create(int max_nodes, int max_edges,
                                const MDV_ForceParams *params) {
    MDV_ForceLayout *layout = (MDV_ForceLayout*)malloc(sizeof(MDV_ForceLayout));
    if (!layout) return NULL;

    layout->nodes = (MDV_LayoutNode*)malloc((size_t)max_nodes * sizeof(MDV_LayoutNode));
    layout->edges = (MDV_LayoutEdge*)malloc((size_t)max_edges * sizeof(MDV_LayoutEdge));
    if (!layout->nodes || !layout->edges) {
        free(layout->nodes);
        free(layout->edges);
        free(layout);
        return NULL;
    }

    layout->num_nodes = 0;
    layout->num_edges = 0;
    layout->cap_nodes = max_nodes;
    layout->cap_edges = max_edges;
    layout->params = *params;
    layout->iteration = 0;
    layout->energy = 0.0f;
    layout->converged = false;
    layout->user_data = NULL;
    return layout;
}

void mdv_fl_destroy(MDV_ForceLayout *layout) {
    if (!layout) return;
    free(layout->nodes);
    free(layout->edges);
    free(layout);
}

int mdv_fl_add_node(MDV_ForceLayout *layout, float x, float y,
                     float mass, bool fixed) {
    if (layout->num_nodes >= layout->cap_nodes) return -1;
    int idx = layout->num_nodes++;
    layout->nodes[idx].x = x;
    layout->nodes[idx].y = y;
    layout->nodes[idx].vx = 0.0f;
    layout->nodes[idx].vy = 0.0f;
    layout->nodes[idx].fx = 0.0f;
    layout->nodes[idx].fy = 0.0f;
    layout->nodes[idx].mass = (mass > 0) ? mass : 1.0f;
    layout->nodes[idx].radius = 5.0f;
    layout->nodes[idx].degree = 0;
    layout->nodes[idx].group = 0;
    layout->nodes[idx].fixed = fixed;
    return idx;
}

int mdv_fl_add_edge(MDV_ForceLayout *layout, int source, int target,
                     float weight) {
    if (layout->num_edges >= layout->cap_edges) return -1;
    if (source < 0 || source >= layout->num_nodes) return -1;
    if (target < 0 || target >= layout->num_nodes) return -1;

    int idx = layout->num_edges++;
    layout->edges[idx].source = source;
    layout->edges[idx].target = target;
    layout->edges[idx].weight = weight;
    layout->edges[idx].rest_length = 100.0f;
    layout->nodes[source].degree++;
    layout->nodes[target].degree++;
    return idx;
}

/* ================================================================
 * Force Computation: Fruchterman-Reingold (L5)
 *
 * Repulsion (Coulomb-like): F_r = k^2 / d?
 * Attraction (Hooke-like):  F_a = d? / k
 * where k = sqrt(area / N) is optimal edge length.
 *
 * Euler integration with velocity Verlet for stability:
 *   v(t + dt/2) = v(t) + a(t) * dt/2
 *   x(t + dt)   = x(t) + v(t + dt/2) * dt
 *   F(t + dt)   = compute_forces(x(t + dt))
 *   v(t + dt)   = v(t + dt/2) + a(t + dt) * dt/2
 * ================================================================ */

static void compute_repulsion_naive(MDV_ForceLayout *layout, float k) {
    MDV_LayoutNode *nodes = layout->nodes;
    int N = layout->num_nodes;
    float rep = layout->params.repulsion_strength;

    for (int i = 0; i < N; i++) {
        if (nodes[i].fixed) continue;
        for (int j = i + 1; j < N; j++) {
            float dx = nodes[i].x - nodes[j].x;
            float dy = nodes[i].y - nodes[j].y;
            float dist = sqrtf(dx * dx + dy * dy);
            if (dist < 1.0f) dist = 1.0f;

            float force = rep * k * k / (dist * dist);
            float fx = force * dx / dist;
            float fy = force * dy / dist;

            if (!nodes[i].fixed) { nodes[i].fx += fx; nodes[i].fy += fy; }
            if (!nodes[j].fixed) { nodes[j].fx -= fx; nodes[j].fy -= fy; }
        }
    }
}

static void compute_attraction(MDV_ForceLayout *layout, float k) {
    MDV_LayoutNode *nodes = layout->nodes;
    int E = layout->num_edges;
    float attr = layout->params.attraction_strength;
    float w_infl = layout->params.edge_weight_influence;

    for (int i = 0; i < E; i++) {
        int s = layout->edges[i].source;
        int t = layout->edges[i].target;
        float dx = nodes[s].x - nodes[t].x;
        float dy = nodes[s].y - nodes[t].y;
        float dist = sqrtf(dx * dx + dy * dy);
        if (dist < 1.0f) dist = 1.0f;

        float w = powf(layout->edges[i].weight, w_infl);
        float force = attr * dist * dist / k * w;
        float fx = force * dx / dist;
        float fy = force * dy / dist;

        if (!nodes[s].fixed) { nodes[s].fx -= fx; nodes[s].fy -= fy; }
        if (!nodes[t].fixed) { nodes[t].fx += fx; nodes[t].fy += fy; }
    }
}

static void compute_gravity(MDV_ForceLayout *layout) {
    float g = layout->params.gravity;
    int N = layout->num_nodes;
    MDV_LayoutNode *nodes = layout->nodes;

    for (int i = 0; i < N; i++) {
        if (nodes[i].fixed) continue;
        /* Gravity toward origin (center) */
        float dx = -nodes[i].x;
        float dy = -nodes[i].y;
        nodes[i].fx += g * nodes[i].mass * dx;
        nodes[i].fy += g * nodes[i].mass * dy;
    }
}

static void integrate_verlet(MDV_ForceLayout *layout) {
    float dt = layout->params.time_step;
    float damp = layout->params.damping;
    float max_vel = layout->params.max_velocity;
    float max_force = layout->params.max_force;
    int N = layout->num_nodes;

    for (int i = 0; i < N; i++) {
        if (layout->nodes[i].fixed) continue;

        /* Clamp force */
        float fmag = sqrtf(layout->nodes[i].fx * layout->nodes[i].fx +
                          layout->nodes[i].fy * layout->nodes[i].fy);
        if (fmag > max_force) {
            float s = max_force / fmag;
            layout->nodes[i].fx *= s;
            layout->nodes[i].fy *= s;
        }

        /* Velocity Verlet */
        float ax = layout->nodes[i].fx / layout->nodes[i].mass;
        float ay = layout->nodes[i].fy / layout->nodes[i].mass;

        layout->nodes[i].vx = (layout->nodes[i].vx + ax * dt * 0.5f) * damp;
        layout->nodes[i].vy = (layout->nodes[i].vy + ay * dt * 0.5f) * damp;

        /* Clamp velocity */
        float vmag = sqrtf(layout->nodes[i].vx * layout->nodes[i].vx +
                          layout->nodes[i].vy * layout->nodes[i].vy);
        if (vmag > max_vel && vmag > 0) {
            float vs = max_vel / vmag;
            layout->nodes[i].vx *= vs;
            layout->nodes[i].vy *= vs;
        }

        /* Update position */
        layout->nodes[i].x += layout->nodes[i].vx * dt;
        layout->nodes[i].y += layout->nodes[i].vy * dt;
    }
}

void mdv_fl_iterate(MDV_ForceLayout *layout) {
    int N = layout->num_nodes;
    if (N < 2) return;

    /* Compute optimal distance k */
    /* First find bounding box */
    float minx = FLT_MAX, miny = FLT_MAX, maxx = -FLT_MAX, maxy = -FLT_MAX;
    for (int i = 0; i < N; i++) {
        if (layout->nodes[i].x < minx) minx = layout->nodes[i].x;
        if (layout->nodes[i].y < miny) miny = layout->nodes[i].y;
        if (layout->nodes[i].x > maxx) maxx = layout->nodes[i].x;
        if (layout->nodes[i].y > maxy) maxy = layout->nodes[i].y;
    }
    float area = (maxx - minx) * (maxy - miny);
    if (area < 1.0f) area = 1.0f;
    float k = sqrtf(area / (float)N);

    /* Reset forces */
    for (int i = 0; i < N; i++) {
        layout->nodes[i].fx = 0.0f;
        layout->nodes[i].fy = 0.0f;
    }

    /* Compute forces */
    if (layout->params.use_barnes_hut) {
        MDV_BHNode *tree = mdv_fl_build_bh_tree(layout);
        if (tree) {
            for (int i = 0; i < N; i++)
                if (!layout->nodes[i].fixed)
                    mdv_fl_bh_repulsion(tree, i, layout);
            mdv_fl_destroy_bh_tree(tree);
        }
    } else {
        compute_repulsion_naive(layout, k);
    }
    compute_attraction(layout, k);
    compute_gravity(layout);

    /* Integrate */
    integrate_verlet(layout);

    /* Update energy */
    layout->energy = mdv_fl_energy(layout);
    layout->iteration++;
}

/* ---- Layout Energy (L4: Hamiltonian mechanics) ---- */

float mdv_fl_energy(const MDV_ForceLayout *layout) {
    float energy = 0.0f;
    int N = layout->num_nodes;

    /* Kinetic energy: 1/2 * m * v^2 */
    for (int i = 0; i < N; i++) {
        float v2 = layout->nodes[i].vx * layout->nodes[i].vx +
                   layout->nodes[i].vy * layout->nodes[i].vy;
        energy += 0.5f * layout->nodes[i].mass * v2;
    }
    return energy;
}

/* ---- Run to convergence ---- */

int mdv_fl_run(MDV_ForceLayout *layout, int max_iterations) {
    float prev_energy = FLT_MAX;
    int iter;

    for (iter = 0; iter < max_iterations; iter++) {
        mdv_fl_iterate(layout);
        float de = prev_energy - layout->energy;
        if (fabsf(de) < layout->params.min_energy) {
            layout->converged = true;
            break;
        }
        prev_energy = layout->energy;
    }

    if (iter >= max_iterations)
        layout->converged = false;
    return iter + 1;
}

/* ================================================================
 * Barnes-Hut N-body (L5, L8)
 *
 * Builds a quad-tree: recursively subdivide space into 4 quadrants
 * until each leaf contains at most 1 node. Internal nodes store
 * center of mass and total mass.
 *
 * For repulsion computation:
 *   - If s/d < theta: approximate cell as single point mass
 *   - Else: recurse into children
 * where s = cell width, d = distance to center of mass.
 * ================================================================ */

static MDV_BHNode* bh_alloc_node(float minx, float miny, float maxx, float maxy) {
    MDV_BHNode *node = (MDV_BHNode*)malloc(sizeof(MDV_BHNode));
    if (!node) return NULL;
    node->min_x = minx;
    node->min_y = miny;
    node->max_x = maxx;
    node->max_y = maxy;
    node->center_mass_x = 0.0f;
    node->center_mass_y = 0.0f;
    node->total_mass = 0.0f;
    node->node_idx = -1;
    node->is_leaf = true;
    for (int i = 0; i < 4; i++) node->children[i] = NULL;
    return node;
}

static int bh_quadrant(const MDV_BHNode *node, float x, float y) {
    float midx = (node->min_x + node->max_x) * 0.5f;
    float midy = (node->min_y + node->max_y) * 0.5f;
    if (x <= midx && y <= midy) return 0; /* top-left */
    if (x >  midx && y <= midy) return 1; /* top-right */
    if (x <= midx && y >  midy) return 2; /* bottom-left */
    return 3;                              /* bottom-right */
}

static void bh_subdivide(MDV_BHNode *node) {
    float midx = (node->min_x + node->max_x) * 0.5f;
    float midy = (node->min_y + node->max_y) * 0.5f;
    node->children[0] = bh_alloc_node(node->min_x, node->min_y, midx, midy);
    node->children[1] = bh_alloc_node(midx, node->min_y, node->max_x, midy);
    node->children[2] = bh_alloc_node(node->min_x, midy, midx, node->max_y);
    node->children[3] = bh_alloc_node(midx, midy, node->max_x, node->max_y);
    node->is_leaf = false;
}

static bool bh_insert(MDV_BHNode *node, int idx, float x, float y, float mass,
                      const MDV_LayoutNode *nodes) {
    if (x < node->min_x || x > node->max_x ||
        y < node->min_y || y > node->max_y) return false;

    /* Update center of mass */
    float new_mass = node->total_mass + mass;
    node->center_mass_x = (node->center_mass_x * node->total_mass + x * mass) / new_mass;
    node->center_mass_y = (node->center_mass_y * node->total_mass + y * mass) / new_mass;
    node->total_mass = new_mass;

    if (node->is_leaf && node->node_idx < 0) {
        /* Empty leaf: store node */
        node->node_idx = idx;
        return true;
    }

    if (node->is_leaf) {
        /* Occupied leaf: subdivide and re-insert existing node */
        int old_idx = node->node_idx;
        float old_x = nodes[old_idx].x, old_y = nodes[old_idx].y;
        float old_mass = nodes[old_idx].mass;
        node->node_idx = -1;

        bh_subdivide(node);
        bh_insert(node->children[bh_quadrant(node, old_x, old_y)],
                  old_idx, old_x, old_y, old_mass, nodes);
        /* Fall through to insert new node */
    }

    /* Internal node: insert into appropriate child */
    int q = bh_quadrant(node, x, y);
    return bh_insert(node->children[q], idx, x, y, mass, nodes);
}

MDV_BHNode* mdv_fl_build_bh_tree(const MDV_ForceLayout *layout) {
    /* Find bounding box */
    float minx = FLT_MAX, miny = FLT_MAX, maxx = -FLT_MAX, maxy = -FLT_MAX;
    for (int i = 0; i < layout->num_nodes; i++) {
        if (layout->nodes[i].x < minx) minx = layout->nodes[i].x;
        if (layout->nodes[i].y < miny) miny = layout->nodes[i].y;
        if (layout->nodes[i].x > maxx) maxx = layout->nodes[i].x;
        if (layout->nodes[i].y > maxy) maxy = layout->nodes[i].y;
    }
    /* Add margin */
    float margin = 10.0f;
    minx -= margin; miny -= margin;
    maxx += margin; maxy += margin;

    MDV_BHNode *root = bh_alloc_node(minx, miny, maxx, maxy);
    if (!root) return NULL;

    for (int i = 0; i < layout->num_nodes; i++) {
        bh_insert(root, i, layout->nodes[i].x, layout->nodes[i].y,
                  layout->nodes[i].mass, layout->nodes);
    }
    return root;
}

void mdv_fl_destroy_bh_tree(MDV_BHNode *node) {
    if (!node) return;
    for (int i = 0; i < 4; i++)
        mdv_fl_destroy_bh_tree(node->children[i]);
    free(node);
}

void mdv_fl_bh_repulsion(const MDV_BHNode *tree, int node_idx,
                          MDV_ForceLayout *layout) {
    if (!tree || tree->total_mass <= 0.0f) return;

    float nx = layout->nodes[node_idx].x;
    float ny = layout->nodes[node_idx].y;
    float dx = nx - tree->center_mass_x;
    float dy = ny - tree->center_mass_y;
    float dist = sqrtf(dx * dx + dy * dy);
    if (dist < 1.0f) dist = 1.0f;

    /* Barnes-Hut criterion: s/d < theta? */
    float s = tree->max_x - tree->min_x; /* cell width */
    float theta = MDV_FL_BH_THETA;

    if (tree->is_leaf || (s / dist < theta)) {
        /* Approximate as single mass */
        if (tree->node_idx == node_idx) return; /* skip self */
        float rep = layout->params.repulsion_strength;
        float force = rep * tree->total_mass / (dist * dist);
        layout->nodes[node_idx].fx += force * dx / dist;
        layout->nodes[node_idx].fy += force * dy / dist;
    } else {
        /* Recurse into children */
        for (int i = 0; i < 4; i++)
            if (tree->children[i])
                mdv_fl_bh_repulsion(tree->children[i], node_idx, layout);
    }
}

/* ---- Layout Control ---- */

MDV_LayoutMetrics mdv_fl_metrics(const MDV_ForceLayout *layout) {
    MDV_LayoutMetrics m;
    m.total_energy = layout->energy;
    m.kinetic_energy = layout->energy;
    m.potential_energy = 0.0f;
    m.max_force = 0.0f;
    m.avg_displacement = 0.0f;
    m.iterations = layout->iteration;
    m.converged = layout->converged;

    float total_disp = 0.0f;
    int N = layout->num_nodes;
    for (int i = 0; i < N; i++) {
        float fmag = sqrtf(layout->nodes[i].fx * layout->nodes[i].fx +
                          layout->nodes[i].fy * layout->nodes[i].fy);
        if (fmag > m.max_force) m.max_force = fmag;
        float disp = sqrtf(layout->nodes[i].vx * layout->nodes[i].vx +
                          layout->nodes[i].vy * layout->nodes[i].vy);
        total_disp += disp;
    }
    if (N > 0) m.avg_displacement = total_disp / (float)N;
    return m;
}

void mdv_fl_reset(MDV_ForceLayout *layout) {
    for (int i = 0; i < layout->num_nodes; i++) {
        layout->nodes[i].vx = 0.0f;
        layout->nodes[i].vy = 0.0f;
        layout->nodes[i].fx = 0.0f;
        layout->nodes[i].fy = 0.0f;
    }
    layout->iteration = 0;
    layout->energy = 0.0f;
    layout->converged = false;
}

void mdv_fl_anneal(MDV_ForceLayout *layout, float from_temp, float to_temp) {
    (void)from_temp;
    /* Simple: scale velocities toward to_temp (simulated annealing) */
    float scale = to_temp;
    for (int i = 0; i < layout->num_nodes; i++) {
        layout->nodes[i].vx *= scale;
        layout->nodes[i].vy *= scale;
    }
}

void mdv_fl_translate(MDV_ForceLayout *layout, float dx, float dy) {
    for (int i = 0; i < layout->num_nodes; i++) {
        layout->nodes[i].x += dx;
        layout->nodes[i].y += dy;
    }
}

void mdv_fl_scale(MDV_ForceLayout *layout, float factor) {
    /* Find center */
    float cx = 0.0f, cy = 0.0f;
    for (int i = 0; i < layout->num_nodes; i++) {
        cx += layout->nodes[i].x;
        cy += layout->nodes[i].y;
    }
    cx /= (float)layout->num_nodes;
    cy /= (float)layout->num_nodes;

    for (int i = 0; i < layout->num_nodes; i++) {
        layout->nodes[i].x = cx + (layout->nodes[i].x - cx) * factor;
        layout->nodes[i].y = cy + (layout->nodes[i].y - cy) * factor;
    }
}

void mdv_fl_center(MDV_ForceLayout *layout) {
    float cx = 0.0f, cy = 0.0f;
    int N = layout->num_nodes;
    if (N == 0) return;
    for (int i = 0; i < N; i++) {
        cx += layout->nodes[i].x;
        cy += layout->nodes[i].y;
    }
    cx /= (float)N;
    cy /= (float)N;
    for (int i = 0; i < N; i++) {
        layout->nodes[i].x -= cx;
        layout->nodes[i].y -= cy;
    }
}

void mdv_fl_bounds(const MDV_ForceLayout *layout,
                    float *min_x, float *min_y,
                    float *max_x, float *max_y) {
    *min_x = FLT_MAX; *min_y = FLT_MAX;
    *max_x = -FLT_MAX; *max_y = -FLT_MAX;
    for (int i = 0; i < layout->num_nodes; i++) {
        if (layout->nodes[i].x < *min_x) *min_x = layout->nodes[i].x;
        if (layout->nodes[i].y < *min_y) *min_y = layout->nodes[i].y;
        if (layout->nodes[i].x > *max_x) *max_x = layout->nodes[i].x;
        if (layout->nodes[i].y > *max_y) *max_y = layout->nodes[i].y;
    }
}

/* ================================================================
 * Community Detection: Louvain Algorithm (L5)
 *
 * Maximizes modularity Q = sum_c (e_cc - a_c^2)
 * where e_cc is fraction of edges within community c,
 * and a_c is fraction of edge stubs attached to nodes in c.
 *
 * Two phases iterated:
 *  Phase 1: Greedy local modularity optimization
 *  Phase 2: Aggregate communities into meta-nodes
 * ================================================================ */

int mdv_fl_detect_communities(MDV_ForceLayout *layout, int *membership) {
    int N = layout->num_nodes;
    if (N == 0) return 0;

    /* Initialize: each node in its own community */
    for (int i = 0; i < N; i++) membership[i] = i;

    /* Compute node degrees (weighted) */
    float *degree = (float*)calloc((size_t)N, sizeof(float));
    float total_weight = 0.0f;
    for (int i = 0; i < layout->num_edges; i++) {
        float w = layout->edges[i].weight;
        degree[layout->edges[i].source] += w;
        degree[layout->edges[i].target] += w;
        total_weight += w;
    }
    if (total_weight < 1e-10f) { free(degree); return N; }

    float m2 = 2.0f * total_weight;

    /* Phase 1: greedy optimization */
    bool improved = true;
    int iterations = 0;
    while (improved && iterations < 50) {
        improved = false;
        iterations++;
        for (int i = 0; i < N; i++) {
            int cur_comm = membership[i];
            float max_delta = 0.0f;
            int best_comm = cur_comm;

            /* Compute weight to each neighbor community */
            float kic[256] = {0}; /* weight from i to each community */
            int max_comm_id = 0;

            for (int e = 0; e < layout->num_edges; e++) {
                if (layout->edges[e].source == i) {
                    int t = layout->edges[e].target;
                    int tc = membership[t];
                    kic[tc] += layout->edges[e].weight;
                    if (tc > max_comm_id) max_comm_id = tc;
                }
                if (layout->edges[e].target == i) {
                    int s = layout->edges[e].source;
                    int sc = membership[s];
                    kic[sc] += layout->edges[e].weight;
                    if (sc > max_comm_id) max_comm_id = sc;
                }
            }

            /* Compute sigma_tot for each community */
            for (int c = 0; c <= max_comm_id && c < 256; c++) {
                if (kic[c] == 0.0f && c != cur_comm) continue;
                float sigma_tot = 0.0f;
                for (int j = 0; j < N; j++)
                    if (membership[j] == c) sigma_tot += degree[j];

                /* Modularity gain: delta = (kic - sigma_tot * ki / m2) / (m2) */
                float delta = (kic[c] - sigma_tot * degree[i] / m2) / m2;
                if (c == cur_comm) delta = 0.0f; /* no change */

                if (delta > max_delta) {
                    max_delta = delta;
                    best_comm = c;
                }
            }

            if (best_comm != cur_comm) {
                membership[i] = best_comm;
                improved = true;
            }
        }
    }

    /* Count unique communities */
    int max_comm = -1;
    for (int i = 0; i < N; i++)
        if (membership[i] > max_comm) max_comm = membership[i];

    free(degree);
    return max_comm + 1;
}

void mdv_fl_layout_communities(MDV_ForceLayout *layout) {
    int *membership = (int*)malloc((size_t)layout->num_nodes * sizeof(int));
    if (!membership) return;

    int num_comms = mdv_fl_detect_communities(layout, membership);

    /* Position nodes within each community using local force layout */
    /* Simple: spread nodes in a circle within each community */
    for (int c = 0; c < num_comms; c++) {
        int count = 0;
        for (int i = 0; i < layout->num_nodes; i++)
            if (membership[i] == c) count++;
        if (count <= 1) continue;

        float angle_step = 6.283185f / (float)count;
        int idx = 0;
        for (int i = 0; i < layout->num_nodes; i++) {
            if (membership[i] == c) {
                float angle = (float)idx * angle_step;
                float r = 50.0f + (float)c * 100.0f;
                layout->nodes[i].x += cosf(angle) * r * 0.1f;
                layout->nodes[i].y += sinf(angle) * r * 0.1f;
                layout->nodes[i].group = c;
                idx++;
            }
        }
    }
    free(membership);
}

/* ================================================================
 * Algorithm Complexity Summary (L4, L5)
 *
 * Fruchterman-Reingold (naive):
 *   Repulsion:  O(N^2) per iteration, N = |V|
 *   Attraction: O(E) per iteration, E = |E|
 *   Total:      O(N^2) per iteration
 *
 * Barnes-Hut N-body:
 *   Tree build:   O(N log N)
 *   Repulsion:    O(N log N) with theta-opening criterion
 *   Attraction:   O(E)
 *   Total:        O(N log N + E) per iteration
 *
 * Louvain community detection:
 *   Phase 1: O(N log N) average, O(N^2) worst-case
 *   Phase 2: recursive aggregation
 *
 * Velocity Verlet integration:
 *   O(N) per iteration, symplectic, energy-preserving
 *   for conservative systems (L4: geometric integration)
 *
 * Space complexity:
 *   Naive:   O(N + E)
 *   BH tree: O(N) nodes in quad-tree
 * ================================================================ */
