#ifndef MINI_DV_FORCE_LAYOUT_H
#define MINI_DV_FORCE_LAYOUT_H

#include <stdbool.h>
#include <stdint.h>

/* ================================================================
 *  Force-Directed Graph Layout
 *
 *  L1: Core types — graph, node, edge, force model
 *  L2: Core concepts — energy minimization, spring-electric model
 *  L3: Engineering structures — Barnes-Hut tree, velocity Verlet
 *  L4: Theorems — Hooke's law, Coulomb's law, Euler method stability
 *  L5: Algorithms — Fruchterman-Reingold, ForceAtlas2, Barnes-Hut N-body
 *  L6: Canonical problems — large graph visualization
 *  L7: Applications — social network viz, knowledge graphs, package deps
 *  L8: Advanced — GPU-accelerated layout, dimensionality reduction (t-SNE)
 *
 *  References:
 *  - Fruchterman & Reingold, "Graph Drawing by Force-Directed Placement"
 *    (Software: Practice and Experience 1991)
 *  - Barnes & Hut, "A Hierarchical O(n log n) Force Calculation Algorithm"
 *    (Nature 1986)
 *  - Jacomy et al., "ForceAtlas2" (PLOS ONE 2014)
 *  - Eades, "A Heuristic for Graph Drawing" (Congressus Numerantium 1984)
 * ================================================================ */

#define MDV_FL_MAX_NODES    65536
#define MDV_FL_MAX_EDGES    262144
#define MDV_FL_MAX_ITER     10000
#define MDV_FL_BH_THETA     0.5f  /* Barnes-Hut opening angle */

/* ---- L1: Graph Elements ---- */

typedef struct {
    float x, y, z;   /* position */
} MDV_Vec2;

typedef struct {
    float x, y;        /* position */
    float vx, vy;      /* velocity */
    float fx, fy;      /* net force accumulator */
    float mass;
    float radius;
    int   degree;
    int   group;
    bool  fixed;        /* fixed position (anchor) */
} MDV_LayoutNode;

typedef struct {
    int   source;
    int   target;
    float weight;
    float rest_length;
} MDV_LayoutEdge;

/* ---- L1: Force Model Parameters ---- */

typedef struct {
    float gravity;          /* global gravity (attraction to center) */
    float repulsion_strength; /* Coulomb repulsion constant */
    float attraction_strength; /* Hooke spring constant */
    float damping;          /* velocity damping (0-1) */
    float max_force;        /* force clamp to prevent explosion */
    float max_velocity;     /* velocity clamp for stability */
    float time_step;        /* integration step size */
    float min_energy;       /* convergence threshold */
    bool  use_barnes_hut;   /* enable Barnes-Hut N-body */
    bool  use_linlog;       /* ForceAtlas2 lin-log mode */
    float edge_weight_influence;
    bool  prevent_overlap;
    float overlap_margin;
} MDV_ForceParams;

/* ---- L1: Barnes-Hut Quad-Tree Node ---- */

typedef struct MDV_BHNode {
    float  min_x, min_y;
    float  max_x, max_y;
    float  center_mass_x;   /* center of mass */
    float  center_mass_y;
    float  total_mass;
    int    node_idx;        /* -1 for internal nodes */
    struct MDV_BHNode *children[4];
    bool   is_leaf;
} MDV_BHNode;

/* ---- L1: Layout Container ---- */

typedef struct {
    MDV_LayoutNode *nodes;
    MDV_LayoutEdge *edges;
    int    num_nodes;
    int    num_edges;
    int    cap_nodes;
    int    cap_edges;
    MDV_ForceParams params;
    int    iteration;
    float  energy;          /* current system energy */
    bool   converged;
    void  *user_data;
} MDV_ForceLayout;

/* ---- L1: Layout Metrics ---- */

typedef struct {
    float total_energy;
    float kinetic_energy;
    float potential_energy;
    float max_force;
    float avg_displacement;
    int   iterations;
    bool  converged;
} MDV_LayoutMetrics;

/* ================================================================
 *  API: Graph Construction
 * ================================================================ */

MDV_ForceLayout* mdv_fl_create(int max_nodes, int max_edges,
                                const MDV_ForceParams *params);
void mdv_fl_destroy(MDV_ForceLayout *layout);

/** Add a node at position (x, y) */
int  mdv_fl_add_node(MDV_ForceLayout *layout, float x, float y,
                      float mass, bool fixed);

/** Add an edge between nodes */
int  mdv_fl_add_edge(MDV_ForceLayout *layout, int source, int target,
                      float weight);

/** Get default force parameters (Fruchterman-Reingold tuned) */
MDV_ForceParams mdv_fl_default_params(void);

/** Get ForceAtlas2-style parameters */
MDV_ForceParams mdv_fl_forceatlas2_params(void);

/* ================================================================
 *  API: Force Computation & Layout (L5)
 * ================================================================ */

/**
 * Single iteration of Fruchterman-Reingold.
 *
 * Forces:
 * - Repulsion (Coulomb): F_r = k² / d   (all node pairs)
 * - Attraction (Hooke):  F_a = d² / k   (connected nodes)
 * - Gravity:             F_g = m * g * (center - pos)
 *
 * where k = sqrt(area / N) is the optimal distance.
 *
 * Complexity: O(N²) naive, O(N log N) with Barnes-Hut
 */
void mdv_fl_iterate(MDV_ForceLayout *layout);

/**
 * Run layout until convergence or max iterations.
 * Convergence: energy change < min_energy or max_iter reached.
 * Returns number of iterations performed.
 */
int  mdv_fl_run(MDV_ForceLayout *layout, int max_iterations);

/**
 * Compute current layout energy:
 * E = E_repulsion + E_attraction + E_gravity
 */
float mdv_fl_energy(const MDV_ForceLayout *layout);

/* ================================================================
 *  API: Barnes-Hut N-Body (L5, L8)
 * ================================================================ */

/**
 * Build Barnes-Hut quad-tree for O(N log N) repulsion.
 * Recursively subdivides space into quadrants until each
 * leaf contains ≤ 1 node.
 */
MDV_BHNode* mdv_fl_build_bh_tree(const MDV_ForceLayout *layout);

/** Destroy Barnes-Hut tree */
void mdv_fl_destroy_bh_tree(MDV_BHNode *node);

/**
 * Compute repulsion force on a node using Barnes-Hut tree.
 *
 * If s/d < θ (Barnes-Hut opening angle):
 *   treat cell as single mass at center of mass
 * else:
 *   recurse into children
 *
 * Complexity: O(N log N)
 */
void mdv_fl_bh_repulsion(const MDV_BHNode *tree, int node_idx,
                          MDV_ForceLayout *layout);

/* ================================================================
 *  API: Layout Metrics & Control
 * ================================================================ */

/** Compute comprehensive layout metrics */
MDV_LayoutMetrics mdv_fl_metrics(const MDV_ForceLayout *layout);

/** Reset velocities and forces (for restart) */
void mdv_fl_reset(MDV_ForceLayout *layout);

/** Apply annealing schedule (gradually reduce temperature) */
void mdv_fl_anneal(MDV_ForceLayout *layout, float from_temp, float to_temp);

/** Translate entire layout by (dx, dy) */
void mdv_fl_translate(MDV_ForceLayout *layout, float dx, float dy);

/** Scale layout around center by factor */
void mdv_fl_scale(MDV_ForceLayout *layout, float factor);

/** Center layout at (0,0) */
void mdv_fl_center(MDV_ForceLayout *layout);

/** Compute bounding box */
void mdv_fl_bounds(const MDV_ForceLayout *layout,
                    float *min_x, float *min_y,
                    float *max_x, float *max_y);

/* ================================================================
 *  API: Community Detection (L5: Louvain) + Layout by Community
 * ================================================================ */

/**
 * Assign nodes to communities using Louvain modularity optimization.
 * Reference: Blondel et al., "Fast unfolding of communities..." (JSTAT 2008)
 */
int  mdv_fl_detect_communities(MDV_ForceLayout *layout, int *membership);

/**
 * Layout communities as meta-nodes, then layout within each.
 * Two-level force-directed layout.
 */
void mdv_fl_layout_communities(MDV_ForceLayout *layout);

/* ---- Utility Math ---- */

MDV_Vec2 mdv_vec2_add(MDV_Vec2 a, MDV_Vec2 b);
MDV_Vec2 mdv_vec2_sub(MDV_Vec2 a, MDV_Vec2 b);
MDV_Vec2 mdv_vec2_scale(MDV_Vec2 v, float s);
float    mdv_vec2_length(MDV_Vec2 v);
float    mdv_vec2_distance(MDV_Vec2 a, MDV_Vec2 b);
MDV_Vec2 mdv_vec2_normalize(MDV_Vec2 v);

#endif /* MINI_DV_FORCE_LAYOUT_H */
