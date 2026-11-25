#ifndef MOTIONSCRIBE_PREIK_CAPTURE_H
#define MOTIONSCRIBE_PREIK_CAPTURE_H

#include "motion.h"
#include "i2c_protocol.h"

#ifdef MOTIONSCRIBE_PREIK_CAPTURE
#define PREIK_CAPACITY 2048
#define PREIK_MAGIC 0x314b4950u

enum PreikState { PREIK_EMPTY, PREIK_ACTIVE, PREIK_READY, PREIK_FAILED };
enum PreikSource { PREIK_HANDWRITING = 1, PREIK_PRESET = 2 };

typedef struct {
    int32_t x, y;
    uint8_t stroke, reserved[3];
} PreikRawPoint;

typedef struct {
    Tip tip;
    uint8_t stroke, phase, stop, reserved;
} PreikPoint;

/* Fixed little-endian SWD ABI v1. READY is published last and retained until
 * the next accepted task. The ARM processor can keep servicing requests. */
typedef struct {
    uint32_t magic, version, generation, state, error;
    uint32_t source, preset_id, strokes, raw_count, point_count;
    Tip start;
    float origin_x, origin_y, xx, xy, yx, yy, paper_z, lift_mm;
    PreikRawPoint raw[RX_POINTS];
    PreikPoint points[PREIK_CAPACITY];
} PreikCapture;

extern volatile PreikCapture g_preik_capture;
MotionStatus preik_capture_point(Tip tip, uint8_t stroke, Phase phase, bool stop);
#endif

#endif
