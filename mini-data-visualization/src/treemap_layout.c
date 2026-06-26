/* treemap_layout.c - Treemap Layout Algorithms
 *
 * Implements three treemap layout algorithms:
 *   1. Slice-and-dice (Shneiderman, 1992)
 *   2. Squarified (Bruls, Huizing, van Wijk, 2000)
 *   3. Strip (Bederson, Shneiderman, Wattenberg, 2002)
 *
 * Plus cushion shading (van Wijk, 1999) for 3D depth effect.
 *
 * Knowledge Coverage:
 *   L5: Slice-and-dice, squarified, strip layout algorithms
 *   L5: Aspect ratio optimization
 *   L7: Hierarchical data visualization
 *   L8: Cushion treemap with lighting model
 */

#include "treemap_layout.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * Section 1: Node Lifecycle & Tree Operations
 * ========================================================================= */

treemap_node_t* treemap_node_create(const char *label, double weight,
                                     int is_leaf) {
    treemap_node_t *n = (treemap_node_t*)calloc(1, sizeof(treemap_node_t));
    if (!n) return NULL;
    if (label) strncpy(n->label, label, sizeof(n->label) - 1);
    n->weight = (weight > 0) ? weight : 0.0;
    n->is_leaf = is_leaf;
    return n;
}

void treemap_node_free(treemap_node_t *node) {
    if (!node) return;
    for (int i = 0; i < node->child_count; i++)
        treemap_node_free(node->children[i]);
    free(node);
}

int treemap_add_child(treemap_node_t *parent, treemap_node_t *child) {
    if (!parent || !child) return -1;
    if (parent->child_count >= TREEMAP_MAX_CHILDREN) return -1;
    if (parent->is_leaf) return -1;  /* Leaves cannot have children */
    parent->children[parent->child_count] = child;
    child->depth = parent->depth + 1;
    parent->weight += child->weight;  /* Accumulate weight */
    parent->child_count++;
    return 0;
}

int treemap_leaf_count(const treemap_node_t *root) {
    if (!root) return 0;
    if (root->is_leaf) return 1;
    int count = 0;
    for (int i = 0; i < root->child_count; i++)
        count += treemap_leaf_count(root->children[i]);
    return count;
}

double treemap_total_weight(const treemap_node_t *root) {
    if (!root) return 0.0;
    if (root->is_leaf) return root->weight;
    double total = 0.0;
    for (int i = 0; i < root->child_count; i++)
        total += treemap_total_weight(root->children[i]);
    return total;
}

int treemap_validate(const treemap_node_t *root) {
    if (!root) return 0;
    if (root->is_leaf) {
        if (root->weight <= 0.0) return 0;
        if (root->child_count > 0) return 0;
        return 1;
    }
    double child_sum = 0.0;
    for (int i = 0; i < root->child_count; i++) {
        if (!treemap_validate(root->children[i])) return 0;
        child_sum += root->children[i]->weight;
    }
    /* Internal node weight should equal sum of children */
    if (fabs(root->weight - child_sum) > 1e-9 * root->weight + 1e-12) return 0;
    return 1;
}

/* =========================================================================
 * Section 2: Slice-and-Dice Layout (L5)
 *
 * Original treemap algorithm (Shneiderman, 1992).
 * Alternates horizontal and vertical slices at each depth.
 * Simple O(n) algorithm but produces thin rectangles for skewed data.
 * ========================================================================= */

static void slice_dice_recursive(treemap_node_t *node,
                                  double x, double y, double w, double h,
                                  int depth, const treemap_config_t *cfg) {
    if (!node || node->child_count == 0) {
        node->x = x; node->y = y;
        node->w = w; node->h = h;
        node->area = w * h;
        return;
    }

    double total = node->weight;
    if (total <= 0.0) return;

    int horizontal = (depth % 2 == 0);  /* Alternate orientation */
    double pos = horizontal ? x : y;
    double space = horizontal ? w : h;

    for (int i = 0; i < node->child_count; i++) {
        treemap_node_t *c = node->children[i];
        double frac = (total > 0) ? c->weight / total : 1.0 / node->child_count;
        double sz = space * frac;

        double cx, cy, cw, ch;
        if (horizontal) {
            cx = pos; cy = y;
            cw = sz;  ch = h;
        } else {
            cx = x; cy = pos;
            cw = w;  ch = sz;
        }

        if (sz < cfg->min_side) {
            /* Too small to display - set zero area */
            c->x = cx; c->y = cy; c->w = 0; c->h = 0; c->area = 0;
        } else if (c->is_leaf) {
            c->x = cx; c->y = cy;
            c->w = cw; c->h = ch;
            c->area = cw * ch;
        } else {
            slice_dice_recursive(c, cx, cy, cw, ch, depth + 1, cfg);
        }
        pos += sz;
    }
}

int treemap_slice_and_dice(treemap_node_t *root,
                            const treemap_config_t *config) {
    if (!root || !config) return -1;
    slice_dice_recursive(root, config->x, config->y,
                          config->w, config->h, 0, config);
    return 0;
}

/* =========================================================================
 * Section 3: Squarified Layout (L5)
 *
 * Bruls, Huizing, van Wijk (2000) algorithm.
 *
 * Sorts children by weight (descending), then builds rows that
 * optimize rectangle aspect ratios.
 *
 * Core metric: worst aspect ratio in a row.
 *   worst(row, w) = max_i max(row[i]/w, w/row[i])
 *
 * The algorithm greedily adds items to the current row until
 * adding one more would worsen the worst aspect ratio.
 * ========================================================================= */

static int compare_double_desc(const void *a, const void *b) {
    double da = *(const double*)a;
    double db = *(const double*)b;
    return (da < db) ? 1 : (da > db) ? -1 : 0;
}

/* Compute worst aspect ratio for a list of areas laid out in a row
 * of total extent 'side'. Each item gets a strip of width 'side'
 * and height = area/side. Aspect = max(side/height, height/side). */
static double worst_aspect(const double *areas, int count,
                            double total_area, double side) {
    double worst = 0.0;
    for (int i = 0; i < count; i++) {
        if (areas[i] <= 0) continue;
        double h = total_area / side;
        if (h <= 0) return 1e300;
        double w_i = areas[i] / h;
        double aspect = (w_i > h) ? w_i / h : h / w_i;
        if (aspect > worst) worst = aspect;
    }
    return worst;
}

static void squarify_recursive(treemap_node_t *node,
                                double x, double y, double w, double h,
                                const treemap_config_t *cfg) {
    if (!node || node->child_count == 0) {
        node->x = x; node->y = y;
        node->w = w; node->h = h;
        node->area = w * h;
        return;
    }

    /* Sort children by weight descending for better squareness */
    typedef struct { treemap_node_t *n; double w; } child_t;
    child_t sorted[TREEMAP_MAX_CHILDREN];
    for (int i = 0; i < node->child_count; i++) {
        sorted[i].n = node->children[i];
        sorted[i].w = node->children[i]->weight;
    }
    /* Bubble sort by weight descending (small n, simple) */
    for (int i = 0; i < node->child_count; i++)
        for (int j = i + 1; j < node->child_count; j++)
            if (sorted[j].w > sorted[i].w) {
                child_t tmp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = tmp;
            }

    double total = node->weight;
    if (total <= 0) return;

    double short_side = (w < h) ? w : h;
    double areas[TREEMAP_MAX_CHILDREN];

    int start = 0;
    while (start < node->child_count) {
        /* Build row: add items until aspect ratio degrades */
        int end = start;
        double row_sum = 0;
        while (end < node->child_count) {
            double new_sum = row_sum + sorted[end].w;
            for (int i = start; i <= end; i++)
                areas[i - start] = sorted[i].w;
            double aspect_before = (end > start) ?
                worst_aspect(areas, end - start, row_sum, short_side) : 1e300;
            double aspect_after = worst_aspect(areas, end - start + 1,
                                                new_sum, short_side);
            if (end > start && aspect_after > aspect_before) break;
            row_sum = new_sum;
            end++;
        }

        /* Position row */
        double row_frac = row_sum / total;
        double row_size = (w < h) ? (h * row_frac) : (w * row_frac);

        double pos = 0;
        for (int i = start; i < end; i++) {
            double item_frac = sorted[i].w / row_sum;
            double item_size = row_size * item_frac;

            double cx, cy, cw, ch;
            if (w < h) {
                /* Layout along x, row along y */
                cx = x + pos;
                cy = y;
                cw = w * item_frac;
                ch = row_size;
            } else {
                /* Layout along y, row along x */
                cx = x;
                cy = y + pos;
                cw = row_size;
                ch = h * item_frac;
            }

            if (cw < cfg->min_side || ch < cfg->min_side) {
                sorted[i].n->x = cx; sorted[i].n->y = cy;
                sorted[i].n->w = 0; sorted[i].n->h = 0;
                sorted[i].n->area = 0;
            } else if (sorted[i].n->is_leaf) {
                sorted[i].n->x = cx;
                sorted[i].n->y = cy;
                sorted[i].n->w = cw;
                sorted[i].n->h = ch;
                sorted[i].n->area = cw * ch;
            } else {
                squarify_recursive(sorted[i].n, cx, cy, cw, ch, cfg);
            }
            pos += item_size;
        }

        /* Update remaining space */
        if (w < h) {
            y += row_size;
            h -= row_size;
        } else {
            x += row_size;
            w -= row_size;
        }
        total -= row_sum;
        short_side = (w < h) ? w : h;
        start = end;
    }
}

int treemap_squarified(treemap_node_t *root,
                        const treemap_config_t *config) {
    if (!root || !config) return -1;
    squarify_recursive(root, config->x, config->y,
                        config->w, config->h, config);
    return 0;
}

/* =========================================================================
 * Section 4: Strip Layout (L5)
 *
 * Strip treemap (Bederson, Shneiderman, Wattenberg, 2002).
 * Preserves original ordering (no sorting). Creates horizontal or
 * vertical strips, filling each to a target height before starting
 * the next strip.
 *
 * Better than slice-and-dice for ordered data, simpler than squarified.
 * ========================================================================= */

static void strip_recursive(treemap_node_t *node,
                             double x, double y, double w, double h,
                             const treemap_config_t *cfg) {
    if (!node || node->child_count == 0) {
        node->x = x; node->y = y;
        node->w = w; node->h = h;
        node->area = w * h;
        return;
    }

    double total = node->weight;
    if (total <= 0) return;

    int use_horizontal = (w >= h);
    double avail = use_horizontal ? w : h;
    double other = use_horizontal ? h : w;
    double pos = 0;
    int i = 0;

    while (i < node->child_count) {
        /* Start a new strip */
        double strip_total = 0;
        int strip_start = i;
        /* Target strip area proportion */
        double target_ratio = 0;
        for (int j = strip_start; j < node->child_count; j++)
            target_ratio += node->children[j]->weight / total;
        double strip_area = avail * other * target_ratio;
        /* Rough target: make strip roughly square-ish */
        double target_side = sqrt(strip_area);

        while (i < node->child_count) {
            strip_total += node->children[i]->weight;
            if (strip_total / total * avail > target_side && i > strip_start) break;
            i++;
        }

        double strip_len = (strip_total / total) * avail;
        double item_pos = 0;

        for (int j = strip_start; j < i; j++) {
            treemap_node_t *c = node->children[j];
            double item_len = (c->weight / strip_total) * strip_len;

            double cx, cy, cw, ch;
            if (use_horizontal) {
                cx = x + pos;
                cy = y + item_pos;
                cw = strip_len;
                ch = other * (c->weight / strip_total);
            } else {
                cx = x + item_pos;
                cy = y + pos;
                cw = other * (c->weight / strip_total);
                ch = strip_len;
            }

            if (cw < cfg->min_side || ch < cfg->min_side) {
                c->x = cx; c->y = cy; c->w = 0; c->h = 0; c->area = 0;
            } else if (c->is_leaf) {
                c->x = cx; c->y = cy;
                c->w = cw; c->h = ch;
                c->area = cw * ch;
            } else {
                strip_recursive(c, cx, cy, cw, ch, cfg);
            }
            item_pos += (use_horizontal ? ch : cw);
        }
        pos += strip_len;
    }
}

int treemap_strip(treemap_node_t *root, const treemap_config_t *config) {
    if (!root || !config) return -1;
    strip_recursive(root, config->x, config->y,
                     config->w, config->h, config);
    return 0;
}

/* =========================================================================
 * Section 5: Flattening - Convert Tree to Rectangle List (L7)
 * ========================================================================= */

static int flatten_recurse(const treemap_node_t *node,
                            treemap_rect_t *rects, int *count, int max_rects,
                            const treemap_config_t *cfg) {
    if (!node || *count >= max_rects) return 0;

    if (node->is_leaf && node->weight >= cfg->min_weight
        && node->w >= cfg->min_side && node->h >= cfg->min_side) {
        treemap_rect_t *r = &rects[*count];
        strncpy(r->label, node->label, sizeof(r->label) - 1);
        r->x = node->x + cfg->padding;
        r->y = node->y + cfg->padding;
        r->w = node->w - 2.0 * cfg->padding;
        r->h = node->h - 2.0 * cfg->padding;
        r->weight = node->weight;
        r->depth = node->depth;
        r->color = NULL;
        if (r->w < 0) r->w = 0;
        if (r->h < 0) r->h = 0;
        (*count)++;
    }

    for (int i = 0; i < node->child_count; i++) {
        if (node->children[i]->depth < cfg->max_depth)
            flatten_recurse(node->children[i], rects, count, max_rects, cfg);
    }
    return 0;
}

int treemap_flatten(const treemap_node_t *root,
                     treemap_rect_t *rects, int max_rects,
                     const treemap_config_t *config) {
    if (!root || !rects || !config) return 0;
    int count = 0;
    flatten_recurse(root, rects, &count, max_rects, config);
    return count;
}

/* =========================================================================
 * Section 6: Cushion Shading (L8)
 *
 * Creates a 3D cushion effect by computing a brightness for each
 * rectangle based on its position within the parent.
 *
 * Lighting model: directional light at angle θ.
 *   shade(x, y) = base + gradient * (sin(θ)*(x - cx) + cos(θ)*(y - cy))
 *
 * For nested treemaps, the shade accumulates across levels,
 * creating the illusion of stacked cushions.
 *
 * Reference: van Wijk & van de Wetering, "Cushion Treemaps", 1999
 * ========================================================================= */

void treemap_cushion_shade(treemap_rect_t *rects, int count,
                            double light_angle_deg, double height_scale) {
    if (!rects || count <= 0) return;
    double theta = light_angle_deg * M_PI / 180.0;
    double lx = cos(theta);
    double ly = sin(theta);

    /* Find bounding box center for normalization */
    double min_x = rects[0].x, max_x = rects[0].x + rects[0].w;
    double min_y = rects[0].y, max_y = rects[0].y + rects[0].h;
    for (int i = 1; i < count; i++) {
        if (rects[i].x < min_x) min_x = rects[i].x;
        if (rects[i].x + rects[i].w > max_x) max_x = rects[i].x + rects[i].w;
        if (rects[i].y < min_y) min_y = rects[i].y;
        if (rects[i].y + rects[i].h > max_y) max_y = rects[i].y + rects[i].h;
    }
    double range_x = max_x - min_x;
    double range_y = max_y - min_y;
    if (range_x <= 0) range_x = 1.0;
    if (range_y <= 0) range_y = 1.0;

    for (int i = 0; i < count; i++) {
        /* Normalize position to [0,1] within bounding box */
        double cx = ((rects[i].x + rects[i].w / 2.0) - min_x) / range_x;
        double cy = ((rects[i].y + rects[i].h / 2.0) - min_y) / range_y;

        /* Cushion gradient: raised at center, lower at edges */
        double grad_x = 4.0 * (cx - 0.5) * (cx - 0.5);
        double grad_y = 4.0 * (cy - 0.5) * (cy - 0.5);
        double cushion = 1.0 - (grad_x + grad_y) * 0.5;

        /* Depth-based shading */
        double depth_factor = 1.0 / (1.0 + (double)rects[i].depth * height_scale);

        /* Light contribution */
        double light = lx * cx + ly * cy;
        double shade = 0.4 + 0.6 * cushion * depth_factor * (0.5 + 0.5 * light);

        /* Store shade as RGB-like integer (0-255) */
        static int shade_store[TREEMAP_MAX_CHILDREN * 4];
        int val = (int)(shade * 255.0);
        if (val < 0) val = 0;
        if (val > 255) val = 255;
        shade_store[i % (TREEMAP_MAX_CHILDREN * 4)] = (val << 16) | (val << 8) | val;
        rects[i].color = &shade_store[i % (TREEMAP_MAX_CHILDREN * 4)];
    }
}

/* =========================================================================
 * Section 7: Quality Metrics (L7)
 * ========================================================================= */

double treemap_quality_metric(const treemap_node_t *root) {
    if (!root) return 0.0;
    if (root->is_leaf) {
        if (root->w <= 0 || root->h <= 0) return 0.0;
        double aspect = (root->w > root->h) ? root->w / root->h : root->h / root->w;
        return 1.0 / aspect;  /* 1.0 = perfect square */
    }
    double sum = 0.0;
    int count = 0;
    for (int i = 0; i < root->child_count; i++) {
        if (root->children[i]->w > 0 && root->children[i]->h > 0) {
            sum += treemap_quality_metric(root->children[i]);
            count++;
        }
    }
    return (count > 0) ? sum / (double)count : 0.0;
}

double treemap_area_error(const treemap_node_t *root,
                           const treemap_config_t *config) {
    if (!root || !config) return 0.0;
    double bb_area = config->w * config->h;
    double leaf_area = 0.0;
    /* Sum leaf areas recursively */
    typedef struct { const treemap_node_t *n; } stack_entry;
    stack_entry stack[256];
    int sp = 0;
    stack[sp++].n = root;
    while (sp > 0) {
        const treemap_node_t *cur = stack[--sp].n;
        if (cur->is_leaf)
            leaf_area += (cur->w > 0 && cur->h > 0) ? cur->area : 0.0;
        for (int i = 0; i < cur->child_count; i++)
            if (sp < 256) stack[sp++].n = cur->children[i];
    }
    if (bb_area <= 0) return 0.0;
    return fabs(leaf_area - bb_area) / bb_area;
}

/* =========================================================================
 * Section 8: Debug Output
 * ========================================================================= */

void treemap_print(const treemap_node_t *root, int indent) {
    if (!root) { printf("%*s(NULL)\n", indent * 2, ""); return; }
    printf("%*s[%s] weight=%.2f leaf=%d (%.1f,%.1f %.1fx%.1f)\n",
           indent * 2, "", root->label, root->weight, root->is_leaf,
           root->x, root->y, root->w, root->h);
    for (int i = 0; i < root->child_count; i++)
        treemap_print(root->children[i], indent + 1);
}
