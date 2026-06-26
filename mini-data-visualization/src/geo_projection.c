/* ================================================================
 *  geo_projection.c — Geographic Projections Implementation
 *
 *  Implements Mercator, Equirectangular, Mollweide, Albers,
 *  and Orthographic projections with forward/inverse transforms.
 *
 *  References:
 *  - Snyder, "Map Projections — A Working Manual" (USGS 1987)
 *  - WGS 84 / Web Mercator (EPSG:3857)
 * ================================================================ */

#include "geo_projection.h"
#include <math.h>
#include <string.h>

#define MDV_WGS84_A 6378137.0f
#define MDV_WGS84_E 0.0818191908426f

/* ---- Default Parameters ---- */

MDV_ProjectionParams mdv_proj_default(MDV_ProjectionType type) {
    MDV_ProjectionParams p;
    memset(&p, 0, sizeof(p));
    p.type = type;
    p.center_lon = 0.0f;
    p.center_lat = 0.0f;
    p.scale = 1.0f;
    p.width = 960.0f;
    p.height = 500.0f;
    p.standard_parallel_1 = 29.5f;
    p.standard_parallel_2 = 45.5f;
    return p;
}

/* ---- Forward Projections ---- */

MDV_ProjPoint mdv_proj_forward(MDV_GeoPoint geo,
                                const MDV_ProjectionParams *params) {
    MDV_ProjPoint out = {{0,0}};
    if (!params) return out;

    float lon = geo.lon * MDV_GEO_DEG2RAD;
    float lat = geo.lat * MDV_GEO_DEG2RAD;
    float lon0 = params->center_lon * MDV_GEO_DEG2RAD;
    float lat0 = params->center_lat * MDV_GEO_DEG2RAD;
    float R = MDV_WGS84_A * params->scale;

    switch (params->type) {
        case MDV_PROJ_EQUIRECTANGULAR: {
            out.x = R * (lon - lon0) * cosf(lat0);
            out.y = R * (lat - lat0);
            break;
        }
        case MDV_PROJ_MERCATOR: {
            /* Web Mercator */
            out.x = R * (lon - lon0);
            /* Clamp latitude to ~85.05° to avoid infinity */
            float lat_clamped = (lat > 1.4844f) ? 1.4844f :
                                (lat < -1.4844f) ? -1.4844f : lat;
            out.y = R * logf(tanf(MDV_GEO_PI / 4.0f + lat_clamped / 2.0f));
            break;
        }
        case MDV_PROJ_MOLLWEIDE: {
            /* Newton-Raphson for θ: 2θ + sin(2θ) = π * sin(φ) */
            float target = MDV_GEO_PI * sinf(lat);
            float theta = lat;
            for (int i = 0; i < 10; i++) {
                float delta = -(2.0f * theta + sinf(2.0f * theta) - target)
                              / (2.0f + 2.0f * cosf(2.0f * theta));
                theta += delta;
                if (fabsf(delta) < 1e-8f) break;
            }
            float sqrt2 = 1.4142135623730951f;
            out.x = R * (2.0f * sqrt2 / MDV_GEO_PI) * (lon - lon0) * cosf(theta);
            out.y = R * sqrt2 * sinf(theta);
            break;
        }
        case MDV_PROJ_ALBERS: {
            float phi1 = params->standard_parallel_1 * MDV_GEO_DEG2RAD;
            float phi2 = params->standard_parallel_2 * MDV_GEO_DEG2RAD;
            float n = (sinf(phi1) + sinf(phi2)) * 0.5f;
            float C = cosf(phi1) * cosf(phi1) + 2.0f * n * sinf(phi1);
            float rho0 = (n != 0.0f) ? sqrtf(C - 2.0f * n * sinf(lat0)) / n : 0.0f;
            float rho = (n != 0.0f) ? sqrtf(C - 2.0f * n * sinf(lat)) / n : 0.0f;
            float theta = n * (lon - lon0);
            out.x = R * rho * sinf(theta);
            out.y = R * (rho0 - rho * cosf(theta));
            break;
        }
        case MDV_PROJ_ORTHOGRAPHIC: {
            float cos_c = sinf(lat0) * sinf(lat) +
                          cosf(lat0) * cosf(lat) * cosf(lon - lon0);
            if (cos_c < 0.0f) {
                /* Point is behind the globe */
                out.x = out.y = 0.0f;
            } else {
                out.x = R * cosf(lat) * sinf(lon - lon0);
                out.y = R * (cosf(lat0) * sinf(lat) -
                             sinf(lat0) * cosf(lat) * cosf(lon - lon0));
            }
            break;
        }
        case MDV_PROJ_AZIMUTHAL_EQUAL_AREA: {
            float cos_c = sinf(lat0) * sinf(lat) +
                          cosf(lat0) * cosf(lat) * cosf(lon - lon0);
            float kp = sqrtf(2.0f / (1.0f + cos_c));
            out.x = R * kp * cosf(lat) * sinf(lon - lon0);
            out.y = R * kp * (cosf(lat0) * sinf(lat) -
                              sinf(lat0) * cosf(lat) * cosf(lon - lon0));
            break;
        }
        default:
            break;
    }

    return out;
}

/* ---- Inverse Projection ---- */

MDV_GeoPoint mdv_proj_inverse(MDV_ProjPoint proj,
                               const MDV_ProjectionParams *params) {
    MDV_GeoPoint out = {{0,0}};
    if (!params) return out;

    float lon0 = params->center_lon * MDV_GEO_DEG2RAD;
    float lat0 = params->center_lat * MDV_GEO_DEG2RAD;
    float R = MDV_WGS84_A * params->scale;

    switch (params->type) {
        case MDV_PROJ_EQUIRECTANGULAR: {
            out.lon = (proj.x / (R * cosf(lat0)) + lon0) * MDV_GEO_RAD2DEG;
            out.lat = (proj.y / R + lat0) * MDV_GEO_RAD2DEG;
            break;
        }
        case MDV_PROJ_MERCATOR: {
            out.lon = (proj.x / R + lon0) * MDV_GEO_RAD2DEG;
            out.lat = (2.0f * atanf(expf(proj.y / R)) - MDV_GEO_PI / 2.0f) * MDV_GEO_RAD2DEG;
            break;
        }
        default:
            break;
    }

    return out;
}

/* ---- Batch ---- */

void mdv_proj_forward_batch(const MDV_GeoPoint *geo, MDV_ProjPoint *proj,
                              int count, const MDV_ProjectionParams *params) {
    for (int i = 0; i < count; i++) {
        proj[i] = mdv_proj_forward(geo[i], params);
    }
}

/* ---- Haversine Distance ---- */

float mdv_geo_distance(MDV_GeoPoint a, MDV_GeoPoint b) {
    float dlat = (b.lat - a.lat) * MDV_GEO_DEG2RAD;
    float dlon = (b.lon - a.lon) * MDV_GEO_DEG2RAD;
    float lat1 = a.lat * MDV_GEO_DEG2RAD;
    float lat2 = b.lat * MDV_GEO_DEG2RAD;

    float sin_dlat = sinf(dlat / 2.0f);
    float sin_dlon = sinf(dlon / 2.0f);
    float a_val = sin_dlat * sin_dlat + cosf(lat1) * cosf(lat2) * sin_dlon * sin_dlon;
    float c = 2.0f * atan2f(sqrtf(a_val), sqrtf(1.0f - a_val));

    return MDV_WGS84_A * c; /* meters */
}

/* ---- Graticule ---- */

int mdv_geo_graticule(float *lines_x, float *lines_y,
                       float lon_min, float lon_max,
                       float lat_min, float lat_max,
                       float lon_step, float lat_step,
                       const MDV_ProjectionParams *params,
                       int max_points) {
    if (!lines_x || !lines_y || !params) return 0;
    int count = 0;

    /* Draw parallels (constant latitude) */
    for (float lat = lat_min; lat <= lat_max && count < max_points; lat += lat_step) {
        for (float lon = lon_min; lon <= lon_max && count < max_points - 1; lon += 1.0f) {
            MDV_ProjPoint p = mdv_proj_forward((MDV_GeoPoint){{lon, lat}}, params);
            lines_x[count] = p.x;
            lines_y[count] = p.y;
            count++;
        }
        if (count < max_points) {
            lines_x[count] = NAN;
            lines_y[count] = NAN;
            count++;
        }
    }

    /* Draw meridians (constant longitude) */
    for (float lon = lon_min; lon <= lon_max && count < max_points; lon += lon_step) {
        for (float lat = lat_min; lat <= lat_max && count < max_points - 1; lat += 1.0f) {
            MDV_ProjPoint p = mdv_proj_forward((MDV_GeoPoint){{lon, lat}}, params);
            lines_x[count] = p.x;
            lines_y[count] = p.y;
            count++;
        }
        if (count < max_points) {
            lines_x[count] = NAN;
            lines_y[count] = NAN;
            count++;
        }
    }

    return count;
}

/* ---- Bounds ---- */

void mdv_proj_bounds(const MDV_GeoPoint *points, int count,
                      const MDV_ProjectionParams *params,
                      float *min_x, float *min_y,
                      float *max_x, float *max_y) {
    float mx = 1e9f, my = 1e9f, Mx = -1e9f, My = -1e9f;
    for (int i = 0; i < count; i++) {
        MDV_ProjPoint p = mdv_proj_forward(points[i], params);
        if (p.x < mx) mx = p.x;
        if (p.y < my) my = p.y;
        if (p.x > Mx) Mx = p.x;
        if (p.y > My) My = p.y;
    }
    if (min_x) *min_x = mx;
    if (min_y) *min_y = my;
    if (max_x) *max_x = Mx;
    if (max_y) *max_y = My;
}

/* ---- Fit ---- */

void mdv_proj_fit(MDV_ProjectionParams *params,
                   float view_width, float view_height,
                   const MDV_GeoPoint *points, int count) {
    if (!params || count < 1) return;
    float minx, miny, maxx, maxy;
    mdv_proj_bounds(points, count, params, &minx, &miny, &maxx, &maxy);

    float data_w = maxx - minx, data_h = maxy - miny;
    if (data_w < 1.0f) data_w = 1.0f;
    if (data_h < 1.0f) data_h = 1.0f;

    float scale_w = view_width / data_w;
    float scale_h = view_height / data_h;
    float scale = (scale_w < scale_h) ? scale_w : scale_h;
    params->scale *= scale * 0.9f;
}

/* ---- UTM Zone ---- */

int mdv_geo_utm_zone(float lon) {
    return (int)((lon + 180.0f) / 6.0f) + 1;
}
