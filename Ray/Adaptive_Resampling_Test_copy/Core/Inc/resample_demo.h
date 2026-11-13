#ifndef RESAMPLE_DEMO_H
#define RESAMPLE_DEMO_H
#include "resample.h"
#define RS_DEMO_CASES 4u
typedef struct {
    uint32_t done, passed, failed;
    rs_status status[RS_DEMO_CASES];
    rs_metrics metrics[RS_DEMO_CASES];
    size_t indices[RS_DEMO_CASES][16];
    size_t offsets[RS_DEMO_CASES][4];
} rs_demo_report;
extern volatile rs_demo_report g_resample_demo;
void resample_demo_run(void);
#endif
