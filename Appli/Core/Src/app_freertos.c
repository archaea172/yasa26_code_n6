/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : FreeRTOS applicative file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_freertos.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "vl53_ai.h"
#include "arm_math.h"
#include "arm_math_types.h"
#include "cmsis_os2.h"
#include "main.h"
#include "portmacrocommon.h"
#include "projdefs.h"
#include "stream_buffer.h"
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "tof_app.h"
#include "dynamixel.h"
#include "robot_drive.h"
#include "mcl_n6.h"
#include "pursuit.h"
#include "sequence.h"
#include "queue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint16_t length;
  char data[126];
} debug_message_t;

typedef struct {
  float vel_parallel;
  float omega;
} robot_vel_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
enum PURSUIT_MODE
{
  GOALTOGO,
  VL53,
  ROTATE_IN_PLACE,
  STOP
};

enum GRIPPER_MODE
{
  OPEN,
  CLOSE,
  SEQUENCE_OPEN,
  SEQUENCE_CLOSE,
};
#define SEQ_MOTION_DONE (1U << 0)
#define SEQ_GRIPPER_SENT (1U << 1)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart8;

volatile uint32_t mcl_reset_requested = 0U;
/* Protected by ld19_scan_mutex. Skip the revolution straddling a reset. */
static unsigned ld19_scans_until_mcl_ready;
/* Access while holding the item from odomQueueHandle. */
static TickType_t odom_reset_tick;
static bool odom_reset_pending;

StreamBufferHandle_t ld19_stream;
volatile uint32_t ld19_rx_errors;
extern volatile uint32_t ld19_uart_errors;

uint8_t ld19_dma_rx[LD19_DMA_SIZE] __NON_CACHEABLE __attribute__((aligned(32)));

static ld19_scan_t ld19_scans[3];
static ld19_scan_t *ld19_latest_scan = &ld19_scans[2];
static osMutexId_t ld19_scan_mutex;

static vl53l5cx_msg_t vl53l5cx_latest_zone;
static bool vl53l5cx_frame_received;
static osMutexId_t vl53l5cx_zone_mutex;

static QueueHandle_t odom_velocity_queue;
static QueueSetHandle_t dynamixel_queue_set;
static const Pose2D_t zero_odom = {0};

/* Keep the individual symbols for CubeMonitor. Tasks use pursuit_mutex. */
static osMutexId_t pursuit_mutex;
volatile uint8_t pursuit_mode = STOP;
volatile float32_t ref_x = 0.25;
volatile float32_t ref_y = 0.25;
volatile float32_t ref_theta = 0.0f; /* Absolute map heading [rad], CCW positive. */

volatile Pose2D_t pose_monitor = {0}; /* Raw LiDAR pose. */
volatile Pose2D_t robot_pose_monitor = {0};
static volatile TickType_t last_pose_tick;

static volatile struct {
  stai_return_code status;
  uint32_t frame;
  float left_target_rad_s;
  float right_target_rad_s;
  int8_t output1[STAI_NETWORK_OUT_1_SIZE];
  int8_t output2[STAI_NETWORK_OUT_2_SIZE];
} vl53_ai_monitor;

volatile sequence_state_t seq_state = SEQ_WAIT;
/* USER CODE END Variables */
/* Definitions for debugTask */
osThreadId_t debugTaskHandle;
const osThreadAttr_t debugTask_attributes = {
  .name = "debugTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for LD19Task */
osThreadId_t LD19TaskHandle;
const osThreadAttr_t LD19Task_attributes = {
  .name = "LD19Task",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 512 * 4
};
/* Definitions for mclTask */
osThreadId_t mclTaskHandle;
const osThreadAttr_t mclTask_attributes = {
  .name = "mclTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for vl53l5Task */
osThreadId_t vl53l5TaskHandle;
const osThreadAttr_t vl53l5Task_attributes = {
  .name = "vl53l5Task",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 4096 * 4
};
/* Definitions for dynamixelTask */
osThreadId_t dynamixelTaskHandle;
const osThreadAttr_t dynamixelTask_attributes = {
  .name = "dynamixelTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 128 * 4
};
/* Definitions for odomTask */
osThreadId_t odomTaskHandle;
const osThreadAttr_t odomTask_attributes = {
  .name = "odomTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 128 * 4
};
/* Definitions for pathFollowTask */
osThreadId_t pathFollowTaskHandle;
const osThreadAttr_t pathFollowTask_attributes = {
  .name = "pathFollowTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 1024 * 4
};
/* Definitions for sequenceTask */
osThreadId_t sequenceTaskHandle;
const osThreadAttr_t sequenceTask_attributes = {
  .name = "sequenceTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 128 * 4
};
/* Definitions for debugQueue */
osMessageQueueId_t debugQueueHandle;
const osMessageQueueAttr_t debugQueue_attributes = {
  .name = "debugQueue"
};
/* Definitions for robotVelQueue */
osMessageQueueId_t robotVelQueueHandle;
const osMessageQueueAttr_t robotVelQueue_attributes = {
  .name = "robotVelQueue"
};
/* Definitions for odomQueue */
osMessageQueueId_t odomQueueHandle;
const osMessageQueueAttr_t odomQueue_attributes = {
  .name = "odomQueue"
};
/* Definitions for poseQueue */
osMessageQueueId_t poseQueueHandle;
const osMessageQueueAttr_t poseQueue_attributes = {
  .name = "poseQueue"
};
/* Definitions for gripperQueue */
osMessageQueueId_t gripperQueueHandle;
const osMessageQueueAttr_t gripperQueue_attributes = {
  .name = "gripperQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void publish_robot_pose(Pose2D_t lidar_pose);
static HAL_StatusTypeDef ld19_start_rx(void);
static void vl53_encode_input(const vl53l5cx_msg_t *zone, int8_t *input);
static float vl53_wheel_target_rad_s(int8_t quantized_speed);
static uint16_t vl53_gripper_mode(int8_t quantized_output);
static void sequence_motion(sequence_state_t state, enum PURSUIT_MODE mode, const float32_t *point);
static void sequence_gripper(sequence_state_t state, uint16_t command);

/* USER CODE END FunctionPrototypes */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  pursuit_mutex = osMutexNew(NULL);
  if (pursuit_mutex == NULL)
    Error_Handler();
  ld19_scan_mutex = osMutexNew(NULL);
  if (ld19_scan_mutex == NULL)
    Error_Handler();
  vl53l5cx_zone_mutex = osMutexNew(NULL);
  if (vl53l5cx_zone_mutex == NULL)
    Error_Handler();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */
  /* creation of debugQueue */
  debugQueueHandle = osMessageQueueNew (16, sizeof(debug_message_t), &debugQueue_attributes);
  /* creation of robotVelQueue */
  robotVelQueueHandle = osMessageQueueNew (1, sizeof(robot_vel_t), &robotVelQueue_attributes);
  /* creation of odomQueue */
  odomQueueHandle = osMessageQueueNew (1, sizeof(Pose2D_t), &odomQueue_attributes);
  /* creation of poseQueue */
  poseQueueHandle = osMessageQueueNew (1, sizeof(Pose2D_t), &poseQueue_attributes);
  /* creation of gripperQueue */
  gripperQueueHandle = osMessageQueueNew (1, sizeof(uint16_t), &gripperQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* Taking the single entry gives a task exclusive access to the interval delta. */
  if (osMessageQueuePut(odomQueueHandle, &zero_odom, 0U, 0U) != osOK)
    Error_Handler();
  odom_velocity_queue = xQueueCreate(1, sizeof(robot_vel_t));
  if (odom_velocity_queue == NULL)
    Error_Handler();

  /* Queue-set members must be empty when added. Register before tasks can post commands. */
  dynamixel_queue_set = xQueueCreateSet(1 + 1);
  if (dynamixel_queue_set == NULL || robotVelQueueHandle == NULL || gripperQueueHandle == NULL ||
      xQueueAddToSet(robotVelQueueHandle, dynamixel_queue_set) != pdPASS ||
      xQueueAddToSet(gripperQueueHandle, dynamixel_queue_set) != pdPASS)
    Error_Handler();
  /* USER CODE END RTOS_QUEUES */
  /* creation of debugTask */
  debugTaskHandle = osThreadNew(StartDebugTask, NULL, &debugTask_attributes);

  /* creation of LD19Task */
  LD19TaskHandle = osThreadNew(StartLD19Task, NULL, &LD19Task_attributes);

  /* creation of mclTask */
  mclTaskHandle = osThreadNew(StartMclTask, NULL, &mclTask_attributes);

  /* creation of vl53l5Task */
  vl53l5TaskHandle = osThreadNew(StartVl53l5Task, NULL, &vl53l5Task_attributes);

  /* creation of dynamixelTask */
  dynamixelTaskHandle = osThreadNew(StartDynamixelTask, NULL, &dynamixelTask_attributes);

  /* creation of odomTask */
  odomTaskHandle = osThreadNew(startOdomTask, NULL, &odomTask_attributes);

  /* creation of pathFollowTask */
  pathFollowTaskHandle = osThreadNew(pathFollowTask, NULL, &pathFollowTask_attributes);

  /* creation of sequenceTask */
  sequenceTaskHandle = osThreadNew(StartSequenceTask, NULL, &sequenceTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}
/* USER CODE BEGIN Header_StartDebugTask */
/**
* @brief Function implementing the debugTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDebugTask */
void StartDebugTask(void *argument)
{
  /* USER CODE BEGIN debugTask */
  /* Infinite loop */
  debug_message_t request;
  const uint32_t txFlags = DEBUG_TX_DONE | DEBUG_TX_ERROR;
  for(;;)
  {
    if (osOK != osMessageQueueGet(debugQueueHandle, &request, NULL, osWaitForever))
      continue;

    osThreadFlagsClear(txFlags);

    if (HAL_OK != HAL_UART_Transmit_DMA(&huart1, (uint8_t *)request.data, request.length))
      continue;

    uint32_t result = osThreadFlagsWait(txFlags, osFlagsWaitAny, 100U);
    if (result != DEBUG_TX_DONE)
    {
      /* エラーまたはタイムアウト。バッファを再利用する前に送信を止める */
      if (HAL_UART_AbortTransmit(&huart1) != HAL_OK)
      {
        osThreadSuspend(osThreadGetId());
      }
    }
  }
  /* USER CODE END debugTask */
}

/* USER CODE BEGIN Header_StartLD19Task */
/**
* @brief Function implementing the LD19Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLD19Task */
void StartLD19Task(void *argument)
{
  /* USER CODE BEGIN LD19Task */
  ld19_parser_t parser = {0};
  ld19_scan_t *current = &ld19_scans[0];
  ld19_scan_t *next = &ld19_scans[1];
  uint8_t receive_data[LD19_DMA_HALF];
  uint32_t handled_errors = 0;
  TickType_t last_data = xTaskGetTickCount();
  HAL_StatusTypeDef rx_status = HAL_ERROR;
  ld19_stream = xStreamBufferCreate(2048, 1);
  if (ld19_stream == NULL)
    Error_Handler();

  for(;;)
  {
    /* Only UART/DMA errors stop reception. A full stream can resync by CRC. */
    uint32_t errors = ld19_uart_errors;
    if (rx_status != HAL_OK || errors != handled_errors)
    {
      handled_errors = errors;
      parser.length = 0;
      rx_status = ld19_start_rx();
      if (rx_status != HAL_OK)
      {
        osDelay(pdMS_TO_TICKS(20));
        continue;
      }
    }

    /* DMAがエラーで停止した場合も、タイムアウトで再始動処理に戻る。 */
    size_t received = xStreamBufferReceive(
      ld19_stream,
      receive_data,
      sizeof receive_data,
      pdMS_TO_TICKS(2)
    );
    if (received == 0)
      continue;
    TickType_t now = xTaskGetTickCount();
    if (now - last_data > pdMS_TO_TICKS(40))
    {
      parser = (ld19_parser_t){0};
      current->count = 0;
      next->count = 0;
    }
    last_data = now;

    for (size_t i = 0; i < received; ++i)
    {
      if (ld19_byte_parse(&parser, receive_data[i], current, next) == SCAN_OK)
      {
        /* Nominally ~450 points/revolution. Skip heavily damaged scans. */
        if (current->count < 240U)
        {
          ld19_scan_t *discard = current;
          current = next;
          next = discard;
          continue;
        }
        if (osMutexAcquire(ld19_scan_mutex, osWaitForever) != osOK)
          Error_Handler();
        ld19_scan_t *spare = ld19_latest_scan;
        ld19_latest_scan = current;
        if (ld19_scans_until_mcl_ready > 0U)
          --ld19_scans_until_mcl_ready;
        osMutexRelease(ld19_scan_mutex);
        current = next;
        next = spare;
      }
    }
  }
  /* USER CODE END LD19Task */
}

/* USER CODE BEGIN Header_StartMclTask */
/**
* @brief Function implementing the mclTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMclTask */
void StartMclTask(void *argument)
{
  /* USER CODE BEGIN mclTask */
  TickType_t lastWakeTime = xTaskGetTickCount();
  
  static ld19_scan_t scan;
  static particles_t particles;
  Pose2D_t pose;
  if (mcl_init(&particles, &pose) != HAL_OK)
    Error_Handler();
  /* Infinite loop */
  for(;;)
  {
    if (mcl_reset_requested == 1U)
    {
      mcl_reset_requested = 0U;
      if (osMutexAcquire(ld19_scan_mutex, osWaitForever) != osOK)
        Error_Handler();
      ld19_scans_until_mcl_ready = 2U;
      osMutexRelease(ld19_scan_mutex);

      Pose2D_t discarded;
      if (osMessageQueueGet(odomQueueHandle, &discarded, NULL, osWaitForever) != osOK)
        Error_Handler();
      odom_reset_tick = xTaskGetTickCount();
      odom_reset_pending = true;
      if (osMessageQueuePut(odomQueueHandle, &zero_odom, 0U, 0U) != osOK ||
          mcl_init(&particles, &pose) != HAL_OK)
        Error_Handler();
      publish_robot_pose(pose);
    }
    else if (ld19_copy_latest_scan(&scan))
    {
      uint32_t start = HAL_GetTick();
      Pose2D_t odom;
      if (osMessageQueueGet(odomQueueHandle, &odom, NULL, osWaitForever) != osOK ||
          osMessageQueuePut(odomQueueHandle, &zero_odom, 0U, 0U) != osOK)
        Error_Handler();

      static float32_t ranges[LD19_MAX_POINTS];
      static float32_t angles[LD19_MAX_POINTS];
      uint32_t rear_count = 0U;
      for (size_t i = 0; i < scan.count; ++i)
      {
        /* Mounted upside down: LD19 angles increase counterclockwise in the
           robot frame from the left (+Y) axis. [0, 180) covers the rear. */
        const float angle_deg = scan.points[i].angle_deg;
        if (angle_deg >= 180.0f)
          continue;

        ranges[rear_count] = scan.points[i].distance_mm * 0.001f;
        angles[rear_count] = (90.0f + angle_deg) * (PI / 180.0f);
        ++rear_count;
      }

      pose = mcl_process(ranges, angles, rear_count, &particles, odom);
      publish_robot_pose(pose);

      uint32_t end = HAL_GetTick();

      printf("process time: %ld\r\n", end - start);
    }
    xTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(100));
  }
  /* USER CODE END mclTask */
}

/* USER CODE BEGIN Header_StartVl53l5Task */
/**
* @brief Function implementing the vl53l5Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVl53l5Task */
void StartVl53l5Task(void *argument)
{
  /* USER CODE BEGIN vl53l5Task */
  uint8_t ToF_status = TOF_App_Init();
  if (ToF_status != VL53L5CX_STATUS_OK)
  {
    printf("ToF init failed: status=%u\r\n", (unsigned)ToF_status);
    osThreadSuspend(osThreadGetId());
  }
  /* Infinite loop */
  for(;;)
  {
    if (0U == ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)))
      continue;

    uint8_t new_frame = 0U;
    ToF_status = TOF_App_Process(&new_frame);
    if (ToF_status != VL53L5CX_STATUS_OK)
      continue;

    if (new_frame != 0U)
    {
      const VL53L5CX_ResultsData *results = TOF_App_GetResults();
      vl53l5cx_msg_t frame;
      frame.sample_tick = xTaskGetTickCount();
      for (uint32_t zone = 0U; zone < VL53L5CX_RESOLUTION_8X8; ++zone)
      {
        uint32_t target = zone * VL53L5CX_NB_TARGET_PER_ZONE;
        uint8_t target_status = results->target_status[target];
        frame.distance_mm[zone] = results->distance_mm[target];
        frame.valid[zone] = (results->nb_target_detected[zone] > 0U) &&
                            ((target_status == 5U) || (target_status == 9U)) &&
                            (frame.distance_mm[zone] >= 0);
      }

      if (osMutexAcquire(vl53l5cx_zone_mutex, osWaitForever) != osOK)
        Error_Handler();

      frame.sequence = vl53l5cx_latest_zone.sequence + 1U;
      vl53l5cx_latest_zone = frame;
      vl53l5cx_frame_received = true;

      osMutexRelease(vl53l5cx_zone_mutex);
    }
  }
  /* USER CODE END vl53l5Task */
}

/* USER CODE BEGIN Header_StartDynamixelTask */
/**
* @brief Function implementing the dynamixelTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDynamixelTask */
void StartDynamixelTask(void *argument)
{
  /* USER CODE BEGIN dynamixelTask */
  drive_init();

  robot_vel_t request;
  uint16_t gripper_open;
  /* Infinite loop */
  for(;;)
  {
    QueueSetMemberHandle_t ready = xQueueSelectFromSet(dynamixel_queue_set, portMAX_DELAY);

    if (ready == robotVelQueueHandle)
    {
      if (xQueueReceive(robotVelQueueHandle, &request, 0) == pdPASS)
      {
        drive_send(request.vel_parallel, request.omega);
        xQueueOverwrite(odom_velocity_queue, &request);
      }
    }
    else if (ready == gripperQueueHandle)
    {
      if (xQueueReceive(gripperQueueHandle, &gripper_open, 0) == pdPASS)
      {
        if (OPEN == gripper_open || SEQUENCE_OPEN == gripper_open)
        {
          gripper_send(-10, GRIPPER_OPEN_SPEED_DEG_S);
        }
        else if (CLOSE == gripper_open || SEQUENCE_CLOSE == gripper_open)
        {
          gripper_send(90, GRIPPER_CLOSE_SPEED_DEG_S);
        }
        if (gripper_open == SEQUENCE_OPEN || gripper_open == SEQUENCE_CLOSE)
          osThreadFlagsSet(sequenceTaskHandle, SEQ_GRIPPER_SENT);
      }
    }
  }
  /* USER CODE END dynamixelTask */
}

/* USER CODE BEGIN Header_startOdomTask */
/**
* @brief Function implementing the odomTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startOdomTask */
void startOdomTask(void *argument)
{
  /* USER CODE BEGIN odomTask */
  robot_vel_t vel;
  Pose2D_t pose;
  if (xQueuePeek(odom_velocity_queue, &vel, portMAX_DELAY) != pdPASS ||
      xQueuePeek((QueueHandle_t)poseQueueHandle, &pose, portMAX_DELAY) != pdPASS)
    Error_Handler();

  TickType_t previous_tick = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    xQueuePeek(odom_velocity_queue, &vel, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    Pose2D_t delta;
    if (osMessageQueueGet(odomQueueHandle, &delta, NULL, osWaitForever) != osOK)
      Error_Handler();
    TickType_t now = xTaskGetTickCount();
    TickType_t elapsed = now - previous_tick;
    if (odom_reset_pending)
    {
      TickType_t since_reset = now - odom_reset_tick;
      if (since_reset < elapsed)
        elapsed = since_reset;
      odom_reset_pending = false;
    }
    float32_t dt = (float32_t)elapsed / configTICK_RATE_HZ;
    previous_tick = now;

    float32_t distance = vel.vel_parallel * dt;
    float32_t turn = vel.omega * dt;
    const float32_t half_turn = 0.5f * turn;
    const float32_t mid_heading = delta.theta + half_turn;
    const float32_t cos_mid = arm_cos_f32(mid_heading);
    const float32_t sin_mid = arm_sin_f32(mid_heading);
    /* Rotating the mounting offset adds a chord in the mid-heading frame. */
    const float32_t chord_factor = 2.0f * arm_sin_f32(half_turn);
    const float32_t dx = distance - chord_factor * LIDAR_Y_M;
    const float32_t dy = chord_factor * LIDAR_X_M;
    delta.x += cos_mid * dx - sin_mid * dy;
    delta.y += sin_mid * dx + cos_mid * dy;
    delta.theta += turn;
    if (osMessageQueuePut(odomQueueHandle, &delta, 0U, 0U) != osOK)
      Error_Handler();
  }
  /* USER CODE END odomTask */
}

/* USER CODE BEGIN Header_pathFollowTask */
/**
* @brief Function implementing the pathFollowTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_pathFollowTask */
void pathFollowTask(void *argument)
{
  /* USER CODE BEGIN pathFollowTask */
  Pose2D_t robot_pose;
  static vl53l5cx_msg_t vl53_zone;
  robot_vel_t vl53_request = {0};
  /* Allow two sample periods at the configured 10 Hz ranging rate. */
  const TickType_t vl53_timeout = pdMS_TO_TICKS(200);
  bool tracking_close = false;
  TickType_t close_start = 0, last_close = 0;
  const stai_return_code ai_init = vl53_ai_init();
  vl53_ai_monitor.status = ai_init;
  TickType_t lastWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    robot_vel_t request_vel = {0};
    bool motion_done = false;

    if (osMutexAcquire(pursuit_mutex, osWaitForever) != osOK)
      Error_Handler();
    const uint8_t mode = pursuit_mode;
    const float32_t target_x = ref_x;
    const float32_t target_y = ref_y;
    const float32_t target_theta = ref_theta;
    if (osMutexRelease(pursuit_mutex) != osOK)
      Error_Handler();

    if (GOALTOGO == mode || ROTATE_IN_PLACE == mode)
    {
      /* Stop if the 10 Hz pose stream stalls for three periods. */
      const TickType_t pose_tick = last_pose_tick;
      if (xQueuePeek(poseQueueHandle, &robot_pose, 0) == pdPASS &&
          xTaskGetTickCount() - pose_tick < pdMS_TO_TICKS(300))
      {
        if (ROTATE_IN_PLACE == mode)
        {
          /* Zero linear speed at the wheel midpoint, even as the LiDAR moves. */
          motion_done = calc_rotate(robot_pose.theta, target_theta, &request_vel.omega);
        }
        else
        {
          motion_done = calc_pose_to_goal(
            robot_pose.x, robot_pose.y, robot_pose.theta,
            target_x, target_y,
            &request_vel.vel_parallel, &request_vel.omega
          );
        }
      }
    }
    else if (VL53 == mode)
    {
      if (ai_init == STAI_SUCCESS && vl53l5cx_copy_latest_zone(&vl53_zone) &&
          vl53_zone.sequence != vl53_ai_monitor.frame)
      {
        int8_t input[STAI_NETWORK_IN_1_SIZE];
        int8_t output1[STAI_NETWORK_OUT_1_SIZE];
        int8_t output2[STAI_NETWORK_OUT_2_SIZE];
        vl53_encode_input(&vl53_zone, input);
        stai_return_code status = vl53_ai_run_frame(input, output1, output2);
        if (status == STAI_SUCCESS)
        {
          for (size_t i = 0; i < sizeof output1; ++i)
            vl53_ai_monitor.output1[i] = output1[i];
          vl53_ai_monitor.output2[0] = output2[0];
          const float left = vl53_wheel_target_rad_s(output1[0]);
          const float right = vl53_wheel_target_rad_s(output1[1]);
          vl53_ai_monitor.left_target_rad_s = left;
          vl53_ai_monitor.right_target_rad_s = right;
          vl53_request.vel_parallel = DRIVE_WHEEL_RADIUS_M * (right + left) * 0.5f;
          vl53_request.omega = DRIVE_WHEEL_RADIUS_M * (right - left) / DRIVE_TRACK_WIDTH_M;
          if (xTaskGetTickCount() - vl53_zone.sample_tick < vl53_timeout)
          {
            uint16_t gripper_mode = vl53_gripper_mode(output2[0]);
            /* Count fresh CLOSE predictions, never repeated polls of one frame. */
            if (osMessageQueuePut(gripperQueueHandle, &gripper_mode, 0U, 0U) == osOK &&
                gripper_mode == CLOSE)
            {
              const TickType_t tick = vl53_zone.sample_tick;
              if (!tracking_close || tick - last_close >= vl53_timeout)
                close_start = tick;
              tracking_close = true;
              last_close = tick;
              motion_done = tick - close_start >= pdMS_TO_TICKS(SEQ_CLOSE_HOLD_MS);
            }
            else
              tracking_close = false;
          }
        }
        else
        {
          tracking_close = false;
          vl53_request = (robot_vel_t){0};
        }
        vl53_ai_monitor.status = status;
        vl53_ai_monitor.frame = vl53_zone.sequence;
      }
      if (motion_done || xTaskGetTickCount() - vl53_zone.sample_tick >= vl53_timeout)
      {
        tracking_close = false;
        vl53_request = (robot_vel_t){0};
      }
      request_vel = vl53_request;
    }

    if (osOK != osMessageQueuePut(robotVelQueueHandle, &request_vel, 0U, osWaitForever))
      continue;
    if (motion_done)
    {
      /* Stop producing VL53 commands before handing control back to the route. */
      if (osMutexAcquire(pursuit_mutex, osWaitForever) != osOK)
        Error_Handler();
      pursuit_mode = STOP;
      if (osMutexRelease(pursuit_mutex) != osOK)
        Error_Handler();
      osThreadFlagsSet(sequenceTaskHandle, SEQ_MOTION_DONE);
    }
    
    xTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(50));
  }
  /* USER CODE END pathFollowTask */
}

/* USER CODE BEGIN Header_StartSequenceTask */
/**
* @brief Function implementing the sequenceTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSequenceTask */
void StartSequenceTask(void *argument)
{
  /* USER CODE BEGIN sequenceTask */
  sequence_gripper(SEQ_WAIT, SEQUENCE_OPEN);

  /* PC13 is active high. Require a stable release before accepting a press. */
  GPIO_PinState expected = GPIO_PIN_RESET;
  TickType_t since = xTaskGetTickCount();
  for (;;)
  {
    const TickType_t now = xTaskGetTickCount();
    if (HAL_GPIO_ReadPin(user_button_GPIO_Port, user_button_Pin) != expected)
      since = now;
    else if (now - since >= pdMS_TO_TICKS(30))
    {
      if (expected == GPIO_PIN_SET)
        break;
      expected = GPIO_PIN_SET;
      since = now;
    }
    osDelay(pdMS_TO_TICKS(5));
  }

  osDelay(pdMS_TO_TICKS(SEQ_TRANSITION_DELAY_MS));
  sequence_gripper(SEQ_CLOSE, SEQUENCE_CLOSE);
  sequence_motion(SEQ_FIRST_GOAL, GOALTOGO, yellow_goal_point);
  sequence_motion(SEQ_FIRST_ROTATE, ROTATE_IN_PLACE, NULL);
  sequence_motion(SEQ_FIRST_RELEASE_POINT, GOALTOGO, first_release_point);
  sequence_gripper(SEQ_FIRST_OPEN, SEQUENCE_OPEN);

  for (;;)
  {
    sequence_motion(SEQ_OUT_BALL1, GOALTOGO, ball_point1);
    sequence_motion(SEQ_OUT_BALL2, GOALTOGO, ball_point2);
    sequence_motion(SEQ_PRE_VL53_ROTATE, ROTATE_IN_PLACE, NULL);
    sequence_motion(SEQ_VL53, VL53, NULL);

    /* The last VL53 command was CLOSE. Keep it until the final release. */
    sequence_motion(SEQ_BACK_SECTION, GOALTOGO, ball_point_1st_section);
    sequence_motion(SEQ_BACK_BALL2, GOALTOGO, ball_point2);
    sequence_motion(SEQ_BACK_BALL1, GOALTOGO, ball_point1);
    sequence_motion(SEQ_FINAL_GOAL, GOALTOGO, yellow_goal_point);
    sequence_motion(SEQ_FINAL_ROTATE, ROTATE_IN_PLACE, NULL);
    sequence_gripper(SEQ_FINAL_OPEN, SEQUENCE_OPEN);
  }
  /* USER CODE END sequenceTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void sequence_motion(sequence_state_t state, enum PURSUIT_MODE mode, const float32_t *point)
{
  if (osMutexAcquire(pursuit_mutex, osWaitForever) != osOK)
    Error_Handler();
  seq_state = state;
  if (mode == GOALTOGO)
  {
    ref_x = point[0];
    ref_y = point[1];
  }
  else if (mode == ROTATE_IN_PLACE)
    ref_theta = (state == SEQ_PRE_VL53_ROTATE) ? (-10.0f * PI / 180.0f) : PI;
  pursuit_mode = mode;
  if (osMutexRelease(pursuit_mutex) != osOK)
    Error_Handler();

  if (osThreadFlagsWait(SEQ_MOTION_DONE, osFlagsWaitAny, osWaitForever) & osFlagsError)
    Error_Handler();
  /* pathFollowTask has already set STOP and released pursuit_mutex. */
  osDelay(pdMS_TO_TICKS(SEQ_TRANSITION_DELAY_MS));
}

static void sequence_gripper(sequence_state_t state, uint16_t command)
{
  seq_state = state;
  if (osMessageQueuePut(gripperQueueHandle, &command, 0U, osWaitForever) != osOK)
    Error_Handler();
  if (osThreadFlagsWait(SEQ_GRIPPER_SENT, osFlagsWaitAny, osWaitForever) & osFlagsError)
    Error_Handler();
  osDelay(pdMS_TO_TICKS(SEQ_TRANSITION_DELAY_MS));
}

static void publish_robot_pose(Pose2D_t lidar_pose)
{
  Pose2D_t robot_pose = {.theta = lidar_pose.theta};
  lidar_to_robot_center(lidar_pose.x, lidar_pose.y, lidar_pose.theta,
                        &robot_pose.x, &robot_pose.y);
  xQueueOverwrite((QueueHandle_t)poseQueueHandle, &robot_pose);
  last_pose_tick = xTaskGetTickCount();
  pose_monitor = lidar_pose;
  robot_pose_monitor = robot_pose;
}

static float vl53_wheel_target_rad_s(int8_t quantized_speed)
{
  _Static_assert(STAI_NETWORK_OUT_1_SIZE == 2 && STAI_NETWORK_OUT_1_SCALE_OFFSET_NUM == 1,
                 "Expected two wheel speeds with shared quantization");
  static const float scale[] = STAI_NETWORK_OUT_1_SCALES;
  static const int zero_point[] = STAI_NETWORK_OUT_1_OFFSETS;
  const float speed_scale_rad_s = 10.0f;
  return (quantized_speed - zero_point[0]) * scale[0] * speed_scale_rad_s;
}

static uint16_t vl53_gripper_mode(int8_t quantized_output)
{
  _Static_assert(STAI_NETWORK_OUT_2_SIZE == 1 && STAI_NETWORK_OUT_2_SCALE_OFFSET_NUM == 1,
                 "Expected a scalar gripper logit");
  static const float scale[] = STAI_NETWORK_OUT_2_SCALES;
  static const int zero_point[] = STAI_NETWORK_OUT_2_OFFSETS;
  const float logit = (quantized_output - zero_point[0]) * scale[0];
  return logit > 0.0f ? CLOSE : OPEN;
}

static int8_t vl53_quantize(float value)
{
  static const float scale[] = STAI_NETWORK_IN_1_SCALES;
  static const int zero_point[] = STAI_NETWORK_IN_1_OFFSETS;
  long q = lrintf(value / scale[0]) + zero_point[0];
  if (q > INT8_MAX) return INT8_MAX;
  if (q < INT8_MIN) return INT8_MIN;
  return (int8_t)q;
}

static void vl53_encode_input(const vl53l5cx_msg_t *zone, int8_t *input)
{
  _Static_assert(STAI_NETWORK_IN_1_SIZE == 2 * VL53L5CX_RESOLUTION_8X8,
                 "Expected two 8x8 input planes");
  const int8_t invalid = vl53_quantize(0.0f);
  const int8_t valid = vl53_quantize(1.0f);
  for (size_t i = 0; i < VL53L5CX_RESOLUTION_8X8; ++i)
  {
    /* Sensor row order, distance in metres followed by the binary validity plane. */
    input[i] = zone->valid[i] ? vl53_quantize(zone->distance_mm[i] * 0.001f) : invalid;
    input[VL53L5CX_RESOLUTION_8X8 + i] = zone->valid[i] ? valid : invalid;
  }
}

bool ld19_copy_latest_scan(ld19_scan_t *scan)
{
  if (scan == NULL || ld19_scan_mutex == NULL ||
      osMutexAcquire(ld19_scan_mutex, osWaitForever) != osOK)
    return false;

  size_t count = ld19_scans_until_mcl_ready == 0U ? ld19_latest_scan->count : 0U;
  if (count != 0)
  {
    memcpy(scan->points, ld19_latest_scan->points, count * sizeof scan->points[0]);
    scan->count = count;
    /* MCL must wait for a new revolution before consuming another scan. */
    ld19_scans_until_mcl_ready = 1U;
  }
  osMutexRelease(ld19_scan_mutex);
  return count != 0;
}

static HAL_StatusTypeDef ld19_start_rx(void)
{
  /* The LD19 may already be transmitting. Arm DMA before enabling UART8. */
  __HAL_UART_DISABLE(&huart8);
  if (HAL_UART_AbortReceive(&huart8) != HAL_OK)
    return HAL_ERROR;

  xStreamBufferReset(ld19_stream);
  HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&huart8, ld19_dma_rx, sizeof ld19_dma_rx);
  if (status == HAL_OK)
    __HAL_UART_ENABLE(&huart8);
  return status;
}

bool vl53l5cx_copy_latest_zone(vl53l5cx_msg_t *zone)
{
  if (zone == NULL || vl53l5cx_zone_mutex == NULL ||
      osMutexAcquire(vl53l5cx_zone_mutex, osWaitForever) != osOK)
    return false;

  bool received = vl53l5cx_frame_received;
  if (received)
    *zone = vl53l5cx_latest_zone;
  osMutexRelease(vl53l5cx_zone_mutex);
  return received;
}

int _write(int file, char *ptr, int len)
{
  if (file != STDOUT_FILENO && file != STDERR_FILENO)
  {
    errno = EBADF;
    return -1;
  }
  if (len == 0)
  {
    return 0;
  }
  if (len < 0 || ptr == NULL)
  {
    errno = EINVAL;
    return -1;
  }
  if (debugQueueHandle == NULL || __get_IPSR() != 0U)
  {
    errno = EAGAIN;
    return -1;
  }

  debug_message_t message = {0};
  int written = 0;
  while (written < len)
  {
    size_t count = (size_t)(len - written);
    if (count > sizeof(message.data))
    {
      count = sizeof(message.data);
    }
    memcpy(message.data, ptr + written, count);
    message.length = (uint16_t)count;
    if (osMessageQueuePut(debugQueueHandle, &message, 0U, 0U) != osOK)
    {
      if (written == 0)
      {
        errno = EAGAIN;
        return -1;
      }
      break;
    }
    written += (int)count;
  }
  return written;
}

/* USER CODE END Application */

