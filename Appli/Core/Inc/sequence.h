#ifndef __SEQUENCE_H
#define __SEQUENCE_H

#include "arm_math.h"
#include "arm_math_types.h"

typedef enum
{
    SEQ_WAIT,
    SEQ_CLOSE,
    SEQ_FIRST_GOAL,
    SEQ_FIRST_ROTATE,
    SEQ_FIRST_RELEASE_POINT,
    SEQ_FIRST_OPEN,
    SEQ_OUT_BALL1,
    SEQ_OUT_BALL2,
    SEQ_PRE_VL53_ROTATE,
    SEQ_VL53,
    SEQ_BACK_SECTION,
    SEQ_BACK_BALL2,
    SEQ_BACK_BALL1,
    SEQ_FINAL_GOAL,
    SEQ_FINAL_ROTATE,
    SEQ_FINAL_OPEN
} sequence_state_t;

#define SEQ_TRANSITION_DELAY_MS 2000U
#define SEQ_CLOSE_HOLD_MS 1000U

float32_t yellow_goal_point[2] = {0.25, 0.75};
static const float32_t first_release_point[2] = {0.2f, 0.75f};
float32_t ball_point1[2]            = {0.25f, 0.70f};
float32_t ball_point2[2]            = {0.74f, 0.70f};
float32_t ball_point_1st_section[2] = {0.80f, 0.70f};
float32_t ball_point_2nd_section[2] = {1.1, 0.70};

#endif
