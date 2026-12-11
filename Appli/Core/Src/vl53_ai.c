#include "vl53_ai.h"
#include "npu_init.h"
#include "stai_ext.h"
#include <string.h>

static STAI_NETWORK_CONTEXT_DECLARE(network_context, STAI_NETWORK_CONTEXT_SIZE)
static stai_ptr inputs[STAI_NETWORK_IN_NUM];
static stai_ptr outputs[STAI_NETWORK_OUT_NUM];

stai_return_code vl53_ai_init(void)
{
  stai_size input_count, output_count;
  aiPreInitialize();
  stai_return_code status = stai_runtime_init();
  if (status != STAI_SUCCESS) return status;
  status = stai_network_init(network_context);
  if (status != STAI_SUCCESS) return status;
  status = stai_network_get_inputs(network_context, inputs, &input_count);
  if (status != STAI_SUCCESS) return status;
  status = stai_network_get_outputs(network_context, outputs, &output_count);
  if (status != STAI_SUCCESS) return status;
  if (input_count != 1 || output_count != 2 || !inputs[0] || !outputs[0] || !outputs[1])
    return STAI_ERROR_STAI_INIT_FAILED;
  return STAI_SUCCESS;
}

stai_return_code vl53_ai_run_frame(const int8_t input[STAI_NETWORK_IN_1_SIZE],
                                   int8_t output1[STAI_NETWORK_OUT_1_SIZE],
                                   int8_t output2[STAI_NETWORK_OUT_2_SIZE])
{
  memcpy(inputs[0], input, STAI_NETWORK_IN_1_SIZE_BYTES);
  stai_cache_mcu_clean_range((uintptr_t)inputs[0], STAI_NETWORK_IN_1_SIZE_BYTES);
  stai_return_code status = stai_network_run(network_context, STAI_MODE_SYNC);
  if (status == STAI_SUCCESS) {
    memcpy(output1, outputs[0], STAI_NETWORK_OUT_1_SIZE_BYTES);
    memcpy(output2, outputs[1], STAI_NETWORK_OUT_2_SIZE_BYTES);
  }
  return status;
}
