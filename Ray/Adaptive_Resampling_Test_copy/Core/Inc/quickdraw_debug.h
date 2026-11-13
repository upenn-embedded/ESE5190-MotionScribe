#ifndef QUICKDRAW_DEBUG_H
#define QUICKDRAW_DEBUG_H
#include "resample.h"
#define QD_POINT_COUNT 118u
#define QD_STROKE_COUNT 4u
/* Fixed-width fields and point buffers allow little-endian GDB binary dumps.
 * Only entries [0,output_count) of output buffers are valid. */
typedef struct {
    uint32_t done;           /* Published LAST: 0 while running, 1 when complete. */
    uint32_t state;          /* 0 not run, 1 running, 2 success, 3 failure. */
    uint32_t status;         /* rs_status */
    uint32_t input_count, output_count, stroke_count;
    double epsilon, max_deviation;
    rs_point input_points[QD_POINT_COUNT];
    uint32_t input_offsets[QD_STROKE_COUNT+1u];
    rs_point output_points[QD_POINT_COUNT];
    uint32_t original_indices[QD_POINT_COUNT];
    uint32_t output_offsets[QD_STROKE_COUNT+1u];
} quickdraw_debug_report;
extern volatile quickdraw_debug_report g_quickdraw_debug;
void quickdraw_debug_run(rs_workspace *workspace);
#endif
