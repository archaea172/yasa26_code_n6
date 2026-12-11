#ifndef VL53_AI_H
#define VL53_AI_H

#include "stai_network.h"

stai_return_code vl53_ai_init(void);
stai_return_code vl53_ai_run_frame(const int8_t input[STAI_NETWORK_IN_1_SIZE],
                                   int8_t output1[STAI_NETWORK_OUT_1_SIZE],
                                   int8_t output2[STAI_NETWORK_OUT_2_SIZE]);

#endif
