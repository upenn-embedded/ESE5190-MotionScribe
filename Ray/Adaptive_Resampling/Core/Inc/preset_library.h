#ifndef MOTIONSCRIBE_PRESET_LIBRARY_H
#define MOTIONSCRIBE_PRESET_LIBRARY_H
#include "motion.h"

typedef enum { PRESET_HAPPY=1, PRESET_ANGRY=2, PRESET_THINKING=3, PRESET_NANO=4,
    PRESET_HARDWARE=5, PRESET_ROBOT=7, PRESET_UPENN=8, PRESET_YALE=9, PRESET_MIT=10 } PresetId;
typedef struct { uint16_t x,y; } PresetXY; /* unsigned pixels in units of 1/64 px */
typedef struct { float origin_x, origin_y, mm_per_pixel; } PresetPlane;
typedef struct {
    const PresetXY *points;
    const uint16_t *offset;  /* count+1, in source stroke order */
    uint16_t count, total;
} PresetData;

extern const PresetPlane preset_plane;
bool preset_get(uint8_t id,const PresetData **out);
static inline Tip preset_tip(const Model *m,const PresetPlane *plane,PresetXY p)
{
    const float unit=plane->mm_per_pixel/64.0f;
    return (Tip){plane->origin_x+unit*p.x,plane->origin_y-unit*p.y,m->paper_z};
}
MotionStatus plan_preset_stroke(const Model *m,const PresetPlane *plane,const PresetXY *points,
    size_t n,Tip start,const float seed[AXES],Trajectory *path,StageTimes *times);
#endif
