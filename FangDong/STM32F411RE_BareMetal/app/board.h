#ifndef MOTIONSCRIBE_BOARD_IO_H
#define MOTIONSCRIBE_BOARD_IO_H

#include <stdbool.h>
#include <stdint.h>

enum { BOARD_CORE_HZ = 84000000U, BOARD_APB1_HZ = 42000000U };

void board_init(void);
uint32_t board_millis(void);
bool board_button_pressed(void);
void board_set_led(bool on);

#endif
