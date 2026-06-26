#ifndef TREEMAP_LAYOUT_H
#define TREEMAP_LAYOUT_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Treemap Layout - Squarified Algorithm (L5/L7)
 *
 * Treemaps display hierarchical data as nested rectangles, where area
 * is proportional to a quantitative value. The squarified algorithm
 * (Bruls, Huizing, van Wijk, 2000) produces rectangles with aspect
 * ratios close to 1, making them easy to compare visually.
 *
 * Key concepts:
 *   - Hierarchical data tree with weights at leaf nodes
 *   - Recursive partition of rectangular area
 *   - Squarification: optimize aspect ratio at each split
 *   - Nested (cushion) treemaps for depth perception (L8)
 *
 * References:
 *   - Bruls, Huizing, van Wijk, "Squarified Treemaps",
 *     Proc. VisSym, 2000
 *   - Shneiderman, "Tree visualization with tree-maps",
 *     ACM ToG, 1992
 *   - van Wijk & van de Wetering, "Cushion Treemaps",
 *     Proc. InfoVis, 1999
 */

#define TREEMAP_MAX_CHILDREN 64
#define TREEMAP_MAX_DEPTH    16

/** A single node in the treemap hierarchy */
typedef struct treemap_node_s {
    char   label[128];
    double weight;          /* Quantitative value (must be > 0 for leaf) */
    int    is_leaf;         /* 1 if leaf node, 0 if internal */
    struct treemap_node_s *children[TREEMAP_MAX_CHILDREN];
    int    child_count;
    /* Layout output (computed by treemap algorithm) */
    double x, y;            /* Top-left corner */
    double w, h;            /* Width and height */
    int    depth;           /* Depth in hierarchy */
    double area;            /* Computed area */
} treemap_node_t;

/** A flat rectangle in the final layout (for rendering) */
typedef struct {
    char   label[128];
    double x, y, w, h;
    double weight;
    int    depth;
    int    *color;          /* Optional color hint */
} treemap_rect_t;

/** Treemap layout configuration */
typedef struct {
    double x, y;            /* Bounding box origin */
    double w, h;            /* Bounding box dimensions */
    int    max_depth;       /* Maximum nesting depth to render */
    double min_weight;      /* Minimum weight threshold for visibility */
    double min_side;        /* Minimum rectangle side length */
    double padding;         /* Gap between rectangles */
    int    squarify;        /* Use squarified algorithm (1) or slice-and-dice (0) */
} treemap_config_t;

/* API: Tree construction */
treemap_node_t* treemap_node_create(const char *label, double weight, int is_leaf);
void treemap_node_free(treemap_node_t *node);
int  treemap_add_child(treemap_node_t *parent, treemap_node_t *child);
int  treemap_leaf_count(const treemap_node_t *root);
double treemap_total_weight(const treemap_node_t *root);

/* API: Layout algorithms */

/**
 * Slice-and-dice layout (L5: original Shneiderman algorithm).
 * Alternates horizontal and vertical slicing at each depth level.
 * Simple but produces thin, elongated rectangles for skewed data.
 *
 * Complexity: O(n) where n = number of nodes.
 */
int treemap_slice_and_dice(treemap_node_t *root,
                            const treemap_config_t *config);

/**
 * Squarified layout (L5: Bruls et al. algorithm).
 * Optimizes rectangle aspect ratios by choosing split orientation
 * that minimizes the worst aspect ratio in each group.
 *
 * Algorithm:
 *   For each row being filled:
 *     If adding next item improves avg aspect ratio → add to current row
 *     Else → finalize current row, start new row
 *
 * Aspect ratio of a rectangle: max(w/h, h/w).
 * For a row of rectangles laid out along one side:
 *   worst_aspect = max_i( max(w_i/h_i, h_i/w_i) )
 *
 * Complexity: O(n log n) due to sorting by weight.
 */
int treemap_squarified(treemap_node_t *root,
                        const treemap_config_t *config);

/**
 * Strip treemap (L5: intermediate between slice-and-dice and squarified).
 * Processes items in order (no sorting), creating strips of roughly
 * equal height. Good for ordered data where sequence matters.
 */
int treemap_strip(treemap_node_t *root, const treemap_config_t *config);

/* API: Layout flattening */

/**
 * Flatten hierarchical layout into a list of rectangles for rendering.
 * Filters out nodes below min_weight threshold.
 *
 * @param root   Laid-out treemap root
 * @param rects  Output array of rectangles
 * @param max_rects Maximum output count
 * @return Number of rectangles generated
 */
int treemap_flatten(const treemap_node_t *root,
                     treemap_rect_t *rects, int max_rects,
                     const treemap_config_t *config);

/* API: Cushion treemap (L8) */

/**
 * Cushion treemap shading: add 3D shading based on depth to create
 * nested "cushion" effect. Each rectangle gets a brightness value
 * based on its position within the parent.
 *
 * Formula: shade = base + sum_{level}( gradient * position_in_parent )
 *
 * Reference: van Wijk & van de Wetering, 1999
 */
void treemap_cushion_shade(treemap_rect_t *rects, int count,
                            double light_angle_deg, double height_scale);

/* Utility */

/** Validate treemap tree structure (no cycles, positive weights for leaves) */
int treemap_validate(const treemap_node_t *root);

/** Print treemap structure as indented text */
void treemap_print(const treemap_node_t *root, int indent);

/** Compute layout quality metric: average aspect ratio (1.0 = perfect) */
double treemap_quality_metric(const treemap_node_t *root);

/** Compute area error: |sum(leaf_area) - bounding_box_area| / bounding_box_area */
double treemap_area_error(const treemap_node_t *root,
                           const treemap_config_t *config);

#endif /* TREEMAP_LAYOUT_H */
