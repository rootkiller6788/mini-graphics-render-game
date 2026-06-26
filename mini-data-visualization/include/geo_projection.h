#ifndef MINI_DV_GEO_PROJECTION_H
#define MINI_DV_GEO_PROJECTION_H

#include <stdbool.h>

/* ================================================================
 *  Geographic Projections for Data Visualization
 *
 *  L1: Core types — GeoPoint, projection parameters
 *  L2: Core concepts — Map projections (cylindrical, conic, azimuthal)
 *  L3: Engineering structures — Projection pipeline (geo→2D)
 *  L4: Standards — EPSG codes, WGS84, Web Mercator (EPSG:3857)
 *  L5: Algorithms — Mercator, Equirectangular, Mollweide, Albers, UTM
 *  L6: Canonical problems — Choropleth maps, geo heatmaps
 *  L7: Applications — GIS, data journalism maps
 *  L8: Advanced — D3-geo projection system, adaptive projections
 *
 *  References:
 *  - Snyder, "Map Projections — A Working Manual" (USGS 1987)
 *  - EPSG Geodetic Parameter Dataset
 * ================================================================ */

#define MDV_GEO_PI  3.14159265358979323846
#define MDV_GEO_DEG2RAD (MDV_GEO_PI / 180.0)
#define MDV_GEO_RAD2DEG (180.0 / MDV_GEO_PI)

typedef enum {
    MDV_PROJ_EQUIRECTANGULAR = 0, /* Plate Carree */
    MDV_PROJ_MERCATOR        = 1, /* Web Mercator */
    MDV_PROJ_MOLLWEIDE       = 2,
    MDV_PROJ_ALBERS          = 3, /* Albers Equal-Area Conic */
    MDV_PROJ_ORTHOGRAPHIC    = 4,
    MDV_PROJ_AZIMUTHAL_EQUAL_AREA = 5,
    MDV_PROJ_UTM             = 6
} MDV_ProjectionType;

typedef struct {
    float lon, lat;   /* degrees */
} MDV_GeoPoint;

typedef struct {
    float x, y;       /* projected coordinates */
} MDV_ProjPoint;

typedef struct {
    MDV_ProjectionType type;
    float center_lon, center_lat;    /* degrees */
    float scale;                     /* map scale */
    float width, height;             /* output dimensions */
    /* Albers parameters */
    float standard_parallel_1;
    float standard_parallel_2;
    /* Orthographic */
    float tilt;                      /* degrees */
    /* UTM */
    int   utm_zone;                  /* 1-60, negative for southern */
} MDV_ProjectionParams;

/* ---- API ---- */

MDV_ProjectionParams mdv_proj_default(MDV_ProjectionType type);

/**
 * Forward projection: geographic (lon,lat) → projected (x,y).
 *
 * Mercator (Web Mercator EPSG:3857):
 *   x = R * (lon - center_lon) * π/180
 *   y = R * ln(tan(π/4 + lat*π/360))
 *   where R = 6378137 (WGS84 semi-major axis)
 *
 * Equirectangular:
 *   x = (lon - center_lon) * cos(center_lat)
 *   y = lat - center_lat
 *
 * Mollweide (equal-area pseudocylindrical):
 *   Uses Newton-Raphson to solve: 2θ + sin(2θ) = π*sin(lat)
 *   Then: x = (2√2/π) * (lon - center_lon) * cos(θ)
 *         y = √2 * sin(θ)
 *
 * Albers Equal-Area Conic:
 *   n = (sin(φ1) + sin(φ2)) / 2
 *   C = cos²(φ1) + 2*n*sin(φ1)
 *   ρ0 = sqrt(C - 2*n*sin(φ0)) / n
 *   ρ = sqrt(C - 2*n*sin(φ)) / n
 *   θ = n * (λ - λ0)
 *   x = ρ * sin(θ), y = ρ0 - ρ * cos(θ)
 *
 * Reference: Snyder (USGS 1987)
 */
MDV_ProjPoint mdv_proj_forward(MDV_GeoPoint geo,
                                const MDV_ProjectionParams *params);

/**
 * Inverse projection: projected (x,y) → geographic (lon,lat).
 */
MDV_GeoPoint mdv_proj_inverse(MDV_ProjPoint proj,
                               const MDV_ProjectionParams *params);

/** Batch project an array of points */
void mdv_proj_forward_batch(const MDV_GeoPoint *geo, MDV_ProjPoint *proj,
                              int count, const MDV_ProjectionParams *params);

/** Compute great-circle distance (Haversine formula) */
float mdv_geo_distance(MDV_GeoPoint a, MDV_GeoPoint b);

/** Generate graticule lines (parallels and meridians) */
int  mdv_geo_graticule(float *lines_x, float *lines_y,
                        float lon_min, float lon_max,
                        float lat_min, float lat_max,
                        float lon_step, float lat_step,
                        const MDV_ProjectionParams *params,
                        int max_points);

/** Compute bounding box of projected region */
void mdv_proj_bounds(const MDV_GeoPoint *points, int count,
                      const MDV_ProjectionParams *params,
                      float *min_x, float *min_y,
                      float *max_x, float *max_y);

/** Fit projection to viewport */
void mdv_proj_fit(MDV_ProjectionParams *params,
                   float view_width, float view_height,
                   const MDV_GeoPoint *points, int count);

/** UTM zone from longitude */
int  mdv_geo_utm_zone(float lon);

#endif /* MINI_DV_GEO_PROJECTION_H */
