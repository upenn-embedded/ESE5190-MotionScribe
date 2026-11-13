/* HAL-independent, bounded C99 geometric trajectory simplification. */
#ifndef INC_RESAMPLE_H_
#define INC_RESAMPLE_H_
#include <stddef.h>
#include <stdint.h>
#define RS_MAX_POINTS 2048u
#define RS_MAX_STROKES 64u
typedef struct { int32_t x, y; } rs_point;
typedef enum { RS_OK=0, RS_INVALID, RS_CAPACITY } rs_status;
typedef struct { size_t first, last; } rs_range;
typedef struct {
    unsigned char keep[RS_MAX_POINTS];
    rs_range stack[RS_MAX_POINTS];
} rs_workspace;
typedef struct {
    size_t input_count, output_count;
    double reduction_percent, max_deviation;
} rs_metrics;
/* offsets has strokes+1 entries: starts at 0, strictly increases, ends at n.
 * Empty jobs/strokes are rejected. Singletons are valid. epsilon is finite >=0.
 * Output contains original indices, with separate output stroke offsets.
 * All buffers must be distinct/nonoverlapping and sized as declared. Workspace
 * is caller-owned (use static storage on MCU); not shared concurrently.
 * On error output arrays/metrics are unchanged; workspace may be modified.
 * Equality to epsilon is accepted; ties split at the earliest point.
 */
rs_status rs_simplify(const rs_point *points, size_t n,
    const size_t *offsets, size_t strokes, double epsilon,
    size_t *indices, size_t index_capacity,
    size_t *out_offsets, size_t offset_capacity,
    rs_workspace *work, rs_metrics *metrics);
#endif
