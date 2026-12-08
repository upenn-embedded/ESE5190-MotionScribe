#ifndef MOTIONSCRIBE_I2C_PROTOCOL_H
#define MOTIONSCRIBE_I2C_PROTOCOL_H
#include "motion_board.h"
#define WIRE_BYTES 64
#define RX_POINTS 384
#define TRACE_POINTS 768
enum WireCommand { PING=1, GET_VERSION, GET_STATUS, START_HANDWRITING, WRITE_CHUNK,
 COMMIT_HANDWRITING, SELECT_FLASH, GET_RESULT_INFO, READ_ORIGINAL, READ_PREIK, ACK_RESULT, CANCEL };
void wire_request(const uint8_t *in,size_t n,uint8_t out[WIRE_BYTES],uint32_t ms);
void wire_tick(uint32_t ms);
bool wire_observe(Tip point,uint8_t stroke,uint8_t flags);
#endif
