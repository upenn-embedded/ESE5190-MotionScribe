/* MotionScribe 9 fixed-preset drawing packets. Coordinates: 752 x 130 canvas pixels.
   Samples per preset: exactly 1000 INTERPOLATED trajectory points (not raw touchscreen samples).
   Each consecutive stroke_id denotes a separate pen stroke; lift pen on changes.
   This file does not perform coordinate calibration, inverse kinematics, or PWM control.
*/
#ifndef MOTIONSCRIBE_9_PRESETS_H
#define MOTIONSCRIBE_9_PRESETS_H

#include <stddef.h>
#include <stdint.h>

#define MS_PRESET_CANVAS_WIDTH 752u
#define MS_PRESET_CANVAS_HEIGHT 130u
#define MS_PRESET_POINTS 1000u
#define MS_PRESET_COUNT 9u

typedef struct {
    float x;
    float y;
    uint32_t stroke_id;
} MotionScribePoint;

typedef struct {
    const char *id;
    const char *content;
    const MotionScribePoint *points;
    size_t count;
    uint32_t stroke_count;
} MotionScribePreset;

extern const MotionScribePreset ms_presets[MS_PRESET_COUNT];

#endif
