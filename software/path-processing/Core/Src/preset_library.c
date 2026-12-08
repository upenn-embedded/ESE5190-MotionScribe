#include "preset_library.h"
/* One shared reference paper plane for every preset; pixel aspect ratio is 1:1. */
const PresetPlane preset_plane={125.0f,18.0f,0.07f};
#include "preset_data.inc"
bool preset_get(uint8_t id,const PresetData **out)
{
    if (!out) return false;
    *out=NULL;
    if (id >= sizeof library / sizeof library[0] || !library[id].points) return false;
    *out=&library[id];
    return true;
}
