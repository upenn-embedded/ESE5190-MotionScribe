#include "quickdraw_debug.h"
#include "quickdraw_fixture.h"
#include <string.h>
volatile quickdraw_debug_report g_quickdraw_debug;
static size_t indices[QD_POINT_COUNT], offsets[QD_STROKE_COUNT+1u];
void quickdraw_debug_run(rs_workspace *workspace)
{
    size_t i;
    rs_metrics metrics;
    rs_status status;
    g_quickdraw_debug.done=0;
    g_quickdraw_debug.state=1;
    g_quickdraw_debug.status=RS_INVALID;
    g_quickdraw_debug.input_count=QD_POINT_COUNT;
    g_quickdraw_debug.output_count=0;
    g_quickdraw_debug.stroke_count=QD_STROKE_COUNT;
    g_quickdraw_debug.epsilon=2.0;
    g_quickdraw_debug.max_deviation=0.0;
    for (i=0;i<QD_POINT_COUNT;i++) {
        g_quickdraw_debug.input_points[i]=quickdraw_points[i];
        g_quickdraw_debug.output_points[i]=(rs_point){0,0};
        g_quickdraw_debug.original_indices[i]=0;
    }
    for (i=0;i<=QD_STROKE_COUNT;i++) {
        g_quickdraw_debug.input_offsets[i]=(uint32_t)quickdraw_offsets[i];
        g_quickdraw_debug.output_offsets[i]=0;
    }
    status=rs_simplify(quickdraw_points,QD_POINT_COUNT,quickdraw_offsets,QD_STROKE_COUNT,
        2.0,indices,QD_POINT_COUNT,offsets,QD_STROKE_COUNT+1u,workspace,&metrics);
    if (status==RS_OK) {
        for (i=0;i<metrics.output_count;i++) {
            g_quickdraw_debug.output_points[i]=quickdraw_points[indices[i]];
            g_quickdraw_debug.original_indices[i]=(uint32_t)indices[i];
        }
        for (i=0;i<=QD_STROKE_COUNT;i++) g_quickdraw_debug.output_offsets[i]=(uint32_t)offsets[i];
        g_quickdraw_debug.output_count=(uint32_t)metrics.output_count;
        g_quickdraw_debug.max_deviation=metrics.max_deviation;
    }
    g_quickdraw_debug.status=(uint32_t)status;
    g_quickdraw_debug.state=status==RS_OK?2u:3u;
    g_quickdraw_debug.done=1;
}
