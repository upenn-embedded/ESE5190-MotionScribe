#include "motion.h"
const StrokeRecord flash_stroke[] = {
#include "stroke_sample.inc"
};
const size_t flash_count = sizeof flash_stroke / sizeof flash_stroke[0];
_Static_assert(sizeof flash_stroke / sizeof flash_stroke[0] <= RAW_LIMIT, "input capacity");
