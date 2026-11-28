#ifndef FANGDONG_WRITING_I2C_BENCH_H
#define FANGDONG_WRITING_I2C_BENCH_H

#include <stdbool.h>
#include <stdint.h>

enum { WRITING_AXES = 3 };

void writing_i2c_init(void);
void writing_i2c_service(void);
bool writing_bench_claim(void);
uint16_t (*writing_bench_buffer(unsigned *capacity))[WRITING_AXES];
void writing_bench_publish(unsigned count);
uint32_t writing_bench_millis(void);

#endif
