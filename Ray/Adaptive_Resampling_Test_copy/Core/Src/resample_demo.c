#include "resample_demo.h"
#include "quickdraw_debug.h"
#include <string.h>
volatile rs_demo_report g_resample_demo;
static rs_workspace workspace;
static const rs_point line[]={{0,0},{10,0},{20,0},{30,0},{40,0}};
static const rs_point elbow[]={{0,0},{10,0},{20,0},{20,10},{20,20}};
static const rs_point curve[]={{0,0},{5,9},{10,16},{15,21},{20,24},{25,25},{30,24},{35,21},{40,16},{45,9},{50,0}};
static const rs_point multi[]={{0,0},{10,0},{20,0},{100,100},{110,100},{120,100},{7,7}};
void resample_demo_run(void)
{
    const rs_point *points[]={elbow,line,curve,multi};
    const size_t counts[]={5,5,11,7}, strokes[]={1,1,1,3};
    const size_t boundaries[4][4]={{0,5,0,0},{0,5,0,0},{0,11,0,0},{0,3,6,7}};
    static rs_demo_report report; /* Keep the MCU call stack small. */
    size_t i;
    memset(&report,0,sizeof report);
    for (i=0;i<RS_DEMO_CASES;i++) {
        report.status[i]=rs_simplify(points[i],counts[i],boundaries[i],strokes[i],1.0,
            report.indices[i],16,report.offsets[i],4,&workspace,&report.metrics[i]);
        if (report.status[i]==RS_OK && report.metrics[i].max_deviation<=1.000000001 &&
            report.metrics[i].output_count==(i==0?3u:i==1?2u:i==2?7u:5u)) report.passed++;
        else report.failed++;
    }
    quickdraw_debug_run(&workspace);
    report.done=1;
    g_resample_demo=report;
}
