#ifndef MINI_CG_MESH_PROCESSING_H
#define MINI_CG_MESH_PROCESSING_H

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/* ================================================================
 *  Mesh Processing: Half-Edge Data Structure & Geometry Operations
 *
 *  L1: Core definitions - half-edge topology, mesh types
 *  L2: Core concepts - manifold meshes, Euler characteristic
 *  L3: Engineering structures - half-edge adjacency traversal
 *  L4: Theorems - Euler-Poincare formula, Gauss-Bonnet theorem
 *  L5: Algorithms - Catmull-Clark subdivision, Loop subdivision,
 *      Laplacian smoothing, QEM simplification
 *  L6: Canonical problems - mesh repair, normal computation
 *  L7: Applications - CAD geometry processing, 3D scanning cleanup
 *  L8: Advanced - discrete differential geometry, geodesic distance
 *
 *  References:
 *  - Botsch et al., "Polygon Mesh Processing" (2010)
 *  - Hoppe, "Progressive Meshes" SIGGRAPH 1996
 *  - Catmull & Clark, "Recursively generated B-spline surfaces" (1978)
 * ================================================================ */

#define MINI_CG_MESH_MAX_VERTS   65536
#define MINI_CG_MESH_MAX_FACES   131072
#define MINI_CG_MESH_MAX_EDGES   262144
#define MINI_CG_MESH_MAX_HALFEDGES 524288

/* ---- L1: Core Geometry Types ---- */

typedef struct {
    float x, y, z;
} MCG_Vec3;

typedef struct {
    float u, v;
} MCG_Vec2;

typedef struct {
    float x, y, z;
} MCG_Normal;

/* ---- L1: Half-Edge Topology ---- */

typedef struct MCG_HalfEdge {
    int          id;
    int          vertex;        /* index of vertex this half-edge originates from */
    int          face;          /* face this half-edge belongs to (-1 if boundary) */
    int          next;          /* next half-edge in face (counter-clockwise) */
    int          prev;          /* previous half-edge in face */
    int          twin;          /* opposite half-edge */
    int          edge;          /* parent edge index */
    bool         boundary;      /* is this a boundary half-edge? */
} MCG_HalfEdge;

typedef struct {
    int          id;
    int          halfedge;      /* one of the two half-edges */
} MCG_Edge;

typedef struct {
    int          id;
    int          halfedge;      /* one half-edge of this face */
    int          valence;       /* number of vertices/edges */
    MCG_Vec3     centroid;
    MCG_Normal   normal;
    float        area;
} MCG_Face;

typedef struct {
    int          id;
    MCG_Vec3     position;
    MCG_Normal   normal;        /* vertex normal */
    int          halfedge;      /* outgoing half-edge */
    int          valence;       /* number of incident edges */
    bool         boundary;
} MCG_Vertex;

/* ---- L1: Mesh Container ---- */

typedef struct {
    MCG_Vertex   *vertices;
    MCG_Face     *faces;
    MCG_Edge     *edges;
    MCG_HalfEdge *halfedges;
    int           num_vertices;
    int           num_faces;
    int           num_edges;
    int           num_halfedges;
    int           cap_vertices;
    int           cap_faces;
    int           cap_edges;
    int           cap_halfedges;
    bool          closed;       /* true if manifold without boundary */
    int           genus;        /* topological genus */
} MCG_Mesh;

/* ---- L1: Subdivision Surface Types ---- */

typedef enum {
    MCG_SUBDIV_CATMULL_CLARK = 0,
    MCG_SUBDIV_LOOP          = 1,
    MCG_SUBDIV_SQRT3         = 2,
    MCG_SUBDIV_BUTTERFLY     = 3
} MCG_SubdivisionScheme;

typedef struct {
    MCG_SubdivisionScheme scheme;
    int                    iterations;
    bool                   smooth_normals;
    bool                   preserve_boundary;
} MCG_SubdivOptions;

/* ---- L1: Mesh Simplification Types ---- */

typedef struct {
    MCG_Vec3  v_from;
    MCG_Vec3  v_to;
    int       v_from_idx;
    int       v_to_idx;
    float     cost;           /* Quadric Error Metric cost */
    bool      valid;
} MCG_EdgeCollapse;

typedef struct {
    float m[4][4];            /* 4x4 quadric matrix */
} MCG_Quadric;

/* ---- L2: Mesh Statistics ---- */

typedef struct {
    float   min[3], max[3];   /* bounding box */
    float   surface_area;
    float   volume;
    float   avg_edge_length;
    float   min_edge_length;
    float   max_edge_length;
    int     num_boundary_edges;
    int     num_nonmanifold_verts;
    int     euler_characteristic;
} MCG_MeshStats;

/* ================================================================
 *  API: Mesh Creation & Destruction
 * ================================================================ */

/**
 * Create an empty mesh with specified capacity.
 * The Euler-Poincare formula: V - E + F = 2 - 2g - b
 * where V=vertices, E=edges, F=faces, g=genus, b=boundary components.
 */
MCG_Mesh* mcg_mesh_create(int max_verts, int max_faces);
void      mcg_mesh_destroy(MCG_Mesh *mesh);
void      mcg_mesh_clear(MCG_Mesh *mesh);

/**
 * Build a mesh from raw triangle soup.
 * Automatically deduplicates vertices within epsilon tolerance.
 */
int  mcg_mesh_from_triangles(MCG_Mesh *mesh,
                              const float *verts, int num_verts,
                              const int *indices, int num_tris);

/**
 * Generate primitive meshes.
 * UV sphere uses latitude/longitude parameterization.
 * Icosahedron uses golden ratio subdivision of regular icosahedron.
 * Torus: x=(R+r*cos(v))*cos(u), y=(R+r*cos(v))*sin(u), z=r*sin(v).
 */
int  mcg_mesh_create_sphere(MCG_Mesh *mesh, float radius, int segments);
int  mcg_mesh_create_box(MCG_Mesh *mesh, float width, float height, float depth);
int  mcg_mesh_create_cylinder(MCG_Mesh *mesh, float radius, float height, int segments);
int  mcg_mesh_create_torus(MCG_Mesh *mesh, float major_r, float minor_r, int seg_u, int seg_v);
int  mcg_mesh_create_plane(MCG_Mesh *mesh, float width, float height, int seg_x, int seg_y);
int  mcg_mesh_create_icosahedron(MCG_Mesh *mesh, float radius);

/* ================================================================
 *  API: Half-Edge Construction & Query
 * ================================================================ */

/**
 * Build half-edge connectivity from indexed face list.
 * Runs in O(E log E) using edge hashing for twin matching.
 * Returns 0 on success, -1 if mesh is non-manifold.
 */
int  mcg_mesh_build_halfedge(MCG_Mesh *mesh);

/** Traversal queries (all O(valence) or O(1)) */
int  mcg_he_next(const MCG_Mesh *mesh, int he_idx);
int  mcg_he_prev(const MCG_Mesh *mesh, int he_idx);
int  mcg_he_twin(const MCG_Mesh *mesh, int he_idx);
int  mcg_he_face(const MCG_Mesh *mesh, int he_idx);
int  mcg_he_vertex(const MCG_Mesh *mesh, int he_idx);

/** Face traversal: collect all vertices of face f in CCW order */
int  mcg_face_vertices(const MCG_Mesh *mesh, int face_idx, int *verts_out, int max_verts);

/** Vertex one-ring: collect all neighboring vertices */
int  mcg_vertex_onering(const MCG_Mesh *mesh, int vert_idx, int *neighbors_out, int max_nb);

/** Face one-ring: collect faces incident to a vertex */
int  mcg_vertex_faces(const MCG_Mesh *mesh, int vert_idx, int *faces_out, int max_faces);

/* ================================================================
 *  API: Differential Geometry (L4: Gauss-Bonnet, L8: Discrete Diff Geo)
 * ================================================================ */

/**
 * Compute vertex normals using area-weighted face normal averaging.
 * For each vertex v: n_v = normalize(sum(area(f) * n_f for f in faces(v)))
 * Reference: Max, "Weights for Computing Vertex Normals" (1999)
 */
void mcg_mesh_compute_vertex_normals(MCG_Mesh *mesh);

/**
 * Compute face normals using cross product.
 * For triangle (v0,v1,v2): n = normalize((v1-v0) × (v2-v0))
 */
void mcg_mesh_compute_face_normals(MCG_Mesh *mesh);

/**
 * Compute Gaussian curvature at each vertex using angle deficit.
 * K(v) = (2π - sum(θ_i)) / A_v  where θ_i are incident face angles
 * and A_v is the Voronoi area around the vertex.
 * Relates to Gauss-Bonnet: ∫∫ K dA = 2π * χ(M).
 */
int  mcg_mesh_compute_gaussian_curvature(const MCG_Mesh *mesh, float *curvature_out);

/**
 * Compute mean curvature using cotangent Laplacian.
 * H(v_i) = 0.5 * || Δ(v_i) || where Δ is the Laplace-Beltrami operator.
 * Δ(v_i) = 1/(2A_i) * sum_j (cot α_ij + cot β_ij) * (v_j - v_i)
 * Reference: Meyer et al., "Discrete Differential-Geometry Operators" (2003)
 */
int  mcg_mesh_compute_mean_curvature(const MCG_Mesh *mesh, float *curvature_out);

/**
 * Compute principal curvatures k1, k2 from Gaussian K and mean H:
 * k1 = H + sqrt(H² - K),  k2 = H - sqrt(H² - K)
 */
int  mcg_mesh_compute_principal_curvatures(const MCG_Mesh *mesh,
                                            float *k1_out, float *k2_out);

/* ================================================================
 *  API: Subdivision Surfaces (L5)
 * ================================================================ */

/**
 * Apply Catmull-Clark subdivision (quad-dominant).
 *
 * Rules:
 * - Face point: centroid of face vertices
 * - Edge point: average of edge endpoints + adjacent face points
 * - Vertex point: (n-2)/n * old_vertex + 1/n * avg_face_points + 1/n * avg_edge_midpoints
 *
 * Reference: Catmull & Clark, "Recursively generated B-spline surfaces" (1978)
 * Complexity: O(V + E + F) per iteration
 */
int  mcg_mesh_subdivide_catmull_clark(MCG_Mesh *mesh, int iterations);

/**
 * Apply Loop subdivision (triangle meshes).
 *
 * Rules:
 * - Edge vertex: 3/8*(v0+v1) + 1/8*(v2+v3)  for interior edges
 * - Vertex update: (1 - n*β)*v + β*sum(neighbors)
 *   where β = 1/n * (5/8 - (3/8 + 1/4*cos(2π/n))^2)
 *
 * Reference: Loop, "Smooth Subdivision Surfaces Based on Triangles" (1987)
 * Complexity: O(V + E) per iteration
 */
int  mcg_mesh_subdivide_loop(MCG_Mesh *mesh, int iterations);

/**
 * Apply sqrt(3) subdivision (triangle meshes, slower growth).
 * Reference: Kobbelt, "sqrt(3)-Subdivision" SIGGRAPH 2000
 */
int  mcg_mesh_subdivide_sqrt3(MCG_Mesh *mesh, int iterations);

/** Generic subdivision dispatcher */
int  mcg_mesh_subdivide(MCG_Mesh *mesh, const MCG_SubdivOptions *opts);

/* ================================================================
 *  API: Mesh Simplification (L5: QEM)
 * ================================================================ */

/**
 * Compute Quadric Error Metric for each vertex.
 * For each face plane p: [a,b,c,d] with ax+by+cz+d=0, a^2+b^2+c^2=1
 * Quadric Q = K_p = [a^2, ab, ac, ad; ab, b^2, bc, bd; ac, bc, c^2, cd; ad, bd, cd, d^2]
 * Error at vertex v: v^T Q v
 *
 * Reference: Garland & Heckbert, "Surface Simplification Using QEM" SIGGRAPH 1997
 */
void mcg_mesh_compute_quadrics(MCG_Mesh *mesh, MCG_Quadric *quadrics);

/**
 * Iteratively collapse edges with lowest QEM cost.
 * Each collapse merges v_from into v_to, updating affected quadrics.
 * Stops when target face count is reached.
 * Complexity: O(V log V) using priority queue
 */
int  mcg_mesh_simplify_qem(MCG_Mesh *mesh, int target_faces);

/* ================================================================
 *  API: Mesh Smoothing & Repair (L6)
 * ================================================================ */

/**
 * Laplacian smoothing: v_i' = v_i + λ * (avg(neighbors) - v_i)
 * Repeated iterations with damped λ for stability.
 * Reference: Taubin, "A signal processing approach to fair surface design" SIGGRAPH 1995
 */
void mcg_mesh_laplacian_smooth(MCG_Mesh *mesh, float lambda, int iterations);

/**
 * Taubin smoothing (λ/μ scheme): prevents shrinkage
 * Alternating positive λ and negative μ passes.
 */
void mcg_mesh_taubin_smooth(MCG_Mesh *mesh, float lambda, float mu, int iterations);

/**
 * Detect and optionally remove:
 * - Zero-area faces (area < epsilon)
 * - Duplicate vertices (distance < epsilon)
 * - Non-manifold edges (valence > 2)
 * - Flipped normals (consistent orientation)
 */
int  mcg_mesh_validate(const MCG_Mesh *mesh);
int  mcg_mesh_repair(MCG_Mesh *mesh, float epsilon);

/** Remove degenerate faces (area below threshold) */
int  mcg_mesh_remove_degenerate_faces(MCG_Mesh *mesh, float min_area);

/** Orient all faces consistently (outward normals by volume sign) */
int  mcg_mesh_orient_consistent(MCG_Mesh *mesh);

/* ================================================================
 *  API: Mesh Analysis & Statistics (L4)
 * ================================================================ */

/**
 * Compute comprehensive mesh statistics.
 * Surface area: sum of face areas
 * Volume: 1/6 * sum(v0 · (v1 × v2)) for closed meshes
 * Euler characteristic: χ = V - E + F
 * Genus: g = (2 - χ - b) / 2  for orientable surfaces
 */
MCG_MeshStats mcg_mesh_compute_stats(const MCG_Mesh *mesh);

/** Check if mesh is closed (manifold, no boundary) */
bool mcg_mesh_is_closed(const MCG_Mesh *mesh);

/** Check if mesh is manifold (each edge incident to ≤2 faces) */
bool mcg_mesh_is_manifold(const MCG_Mesh *mesh);

/**
 * Compute geodesic distance from source vertex using
 * Fast Marching Method on triangulated surface.
 * Reference: Kimmel & Sethian, "Computing Geodesic Paths on Manifolds" (1998)
 * Complexity: O(V log V)
 */
int  mcg_mesh_geodesic_distance(const MCG_Mesh *mesh, int source_vertex,
                                 float *distances_out);

/* ================================================================
 *  API: Mesh IO & Utilities
 * ================================================================ */

/** Write mesh to Wavefront OBJ format */
int  mcg_mesh_write_obj(const MCG_Mesh *mesh, const char *filename);

/** Read mesh from Wavefront OBJ format */
int  mcg_mesh_read_obj(MCG_Mesh *mesh, const char *filename);

/** Write mesh to Stanford PLY format (ASCII) */
int  mcg_mesh_write_ply(const MCG_Mesh *mesh, const char *filename);

/** Vertex-to-vertex adjacency for graph algorithms */
int  mcg_mesh_build_adjacency(const MCG_Mesh *mesh, int **adj_offsets,
                               int **adj_data);

/** Compute bounding box */
void mcg_mesh_bounding_box(const MCG_Mesh *mesh, MCG_Vec3 *bb_min, MCG_Vec3 *bb_max);

/**
 * Compute mesh volume using divergence theorem:
 * V = 1/3 * sum_{faces} (centroid · normal) * area
 */
float mcg_mesh_volume(const MCG_Mesh *mesh);

/**
 * Center mesh at origin, scale to fit in unit cube [-1,1]^3
 */
void mcg_mesh_normalize(MCG_Mesh *mesh);

/**
 * Apply a 4x4 transformation matrix to all vertices.
 * Matrix in column-major order: m[col][row]
 */
void mcg_mesh_transform(MCG_Mesh *mesh, const float m[4][4]);

/** Deep copy a mesh */
MCG_Mesh* mcg_mesh_clone(const MCG_Mesh *src);

/** Compute Hausdorff distance between two meshes (approximate, sampling-based) */
float mcg_mesh_hausdorff_distance(const MCG_Mesh *a, const MCG_Mesh *b, int samples);

/* ---- Vector Math Utilities ---- */

MCG_Vec3 mcg_vec3_add(MCG_Vec3 a, MCG_Vec3 b);
MCG_Vec3 mcg_vec3_sub(MCG_Vec3 a, MCG_Vec3 b);
MCG_Vec3 mcg_vec3_scale(MCG_Vec3 v, float s);
MCG_Vec3 mcg_vec3_cross(MCG_Vec3 a, MCG_Vec3 b);
float    mcg_vec3_dot(MCG_Vec3 a, MCG_Vec3 b);
float    mcg_vec3_length(MCG_Vec3 v);
MCG_Vec3 mcg_vec3_normalize(MCG_Vec3 v);
float    mcg_vec3_distance(MCG_Vec3 a, MCG_Vec3 b);
MCG_Vec3 mcg_vec3_lerp(MCG_Vec3 a, MCG_Vec3 b, float t);

#endif /* MINI_CG_MESH_PROCESSING_H */
