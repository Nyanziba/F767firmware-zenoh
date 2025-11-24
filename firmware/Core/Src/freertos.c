/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "i2c.h"
#include "imu_lsm6dsv16x.h"
#include "lwip.h"
#include "lwip/udp.h"
#include "lwip/netif.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define MQTTSN_GATEWAY_IP0   192
#define MQTTSN_GATEWAY_IP1   168
#define MQTTSN_GATEWAY_IP2   21
#define MQTTSN_GATEWAY_IP3   1
#define MQTTSN_GATEWAY_PORT  1884
#define MQTTSN_CLIENT_ID     "f767node"
#define MQTTSN_SHORT_TOPIC   "TZ"
#define MQTTSN_KEEPALIVE_S   30
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern struct netif gnetif; /* Provided by lwip.c */
static struct udp_pcb *mqttsn_pcb = NULL;
/* USER CODE END Variables */
osThreadId UartThreadHandle;
osThreadId EtherThreadHandle;
osThreadId IMUTaskHandle;
osTimerId IMUTImerHandle;
osTimerId UARTTIMERHandle;
osTimerId EtherTimerHandle;
osMutexId IMUStatsHandle;
osStaticMutexDef_t IMUStatsControlBlock;
osMutexId ETHStatusHandle;
osMutexId UARTStatusHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static int mqttsn_make_connect(uint8_t *buf, size_t buf_len, const char *client_id, uint16_t duration_s);
static int mqttsn_make_publish_short(uint8_t *buf, size_t buf_len, const char topic[2], const uint8_t *payload, uint16_t payload_len);
static err_t mqttsn_send(const uint8_t *buf, uint16_t len);
static void mqttsn_wait_for_link_up(void);
/* USER CODE END FunctionPrototypes */

void initUartThread(void const * argument);
void initEtherThread(void const * argument);
void initIMUTask(void const * argument);
void IMUCallback(void const * argument);
void UARTCALLBACK(void const * argument);
void EtherCallback(void const * argument);

extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize )
{
  *ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
  *ppxTimerTaskStackBuffer = &xTimerStack[0];
  *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
  /* place for user code */
}
/* USER CODE END GET_TIMER_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* definition and creation of IMUStats */
  osMutexStaticDef(IMUStats, &IMUStatsControlBlock);
  IMUStatsHandle = osMutexCreate(osMutex(IMUStats));

  /* definition and creation of ETHStatus */
  osMutexDef(ETHStatus);
  ETHStatusHandle = osMutexCreate(osMutex(ETHStatus));

  /* definition and creation of UARTStatus */
  osMutexDef(UARTStatus);
  UARTStatusHandle = osMutexCreate(osMutex(UARTStatus));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* definition and creation of IMUTImer */
  osTimerDef(IMUTImer, IMUCallback);
  IMUTImerHandle = osTimerCreate(osTimer(IMUTImer), osTimerPeriodic, NULL);

  /* definition and creation of UARTTIMER */
  osTimerDef(UARTTIMER, UARTCALLBACK);
  UARTTIMERHandle = osTimerCreate(osTimer(UARTTIMER), osTimerPeriodic, NULL);

  /* definition and creation of EtherTimer */
  osTimerDef(EtherTimer, EtherCallback);
  EtherTimerHandle = osTimerCreate(osTimer(EtherTimer), osTimerPeriodic, NULL);

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of UartThread */
  osThreadDef(UartThread, initUartThread, osPriorityIdle, 0, 512);
  UartThreadHandle = osThreadCreate(osThread(UartThread), NULL);

  /* definition and creation of EtherThread */
  osThreadDef(EtherThread, initEtherThread, osPriorityIdle, 0, 512);
  EtherThreadHandle = osThreadCreate(osThread(EtherThread), NULL);

  /* definition and creation of IMUTask */
  osThreadDef(IMUTask, initIMUTask, osPriorityIdle, 0, 512);
  IMUTaskHandle = osThreadCreate(osThread(IMUTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_initUartThread */
/**
  * @brief  Function implementing the UartThread thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_initUartThread */
__weak void initUartThread(void const * argument)
{
  /* USER CODE BEGIN initUartThread */
  /* Infinite loop */
  for(;;)
  {
    printf("UART Thread Alive\r\n");
  // printf("Hello World!\n");
  osDelay(1000);
  }
  /* USER CODE END initUartThread */
}

/* USER CODE BEGIN Header_initEtherThread */
/**
* @brief Function implementing the EtherThread thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_initEtherThread */
__weak void initEtherThread(void const * argument)
{
  /* USER CODE BEGIN initEtherThread */
  MX_LWIP_Init();
  mqttsn_wait_for_link_up();

  ip4_addr_t gw_addr;
  IP4_ADDR(&gw_addr, MQTTSN_GATEWAY_IP0, MQTTSN_GATEWAY_IP1, MQTTSN_GATEWAY_IP2, MQTTSN_GATEWAY_IP3);

  mqttsn_pcb = udp_new();
  if (mqttsn_pcb == NULL) {
    printf("MQTT-SN: udp_new failed\r\n");
    osDelay(1000);
    osThreadTerminate(NULL);
  }

  if (udp_connect(mqttsn_pcb, (const ip_addr_t *)&gw_addr, MQTTSN_GATEWAY_PORT) != ERR_OK) {
    printf("MQTT-SN: udp_connect failed\r\n");
    osThreadTerminate(NULL);
  }

  uint8_t connect_buf[64];
  int connect_len = mqttsn_make_connect(connect_buf, sizeof(connect_buf), MQTTSN_CLIENT_ID, MQTTSN_KEEPALIVE_S);
  if (connect_len > 0) {
    mqttsn_send(connect_buf, (uint16_t)connect_len);
  } else {
    printf("MQTT-SN: connect packet build failed\r\n");
  }

  /* Infinite loop */
  for(;;)
  {
    char payload[64];
    int msg_len = snprintf(payload, sizeof(payload), "uptime_ms=%lu", (unsigned long)(xTaskGetTickCount() * 1000 / configTICK_RATE_HZ));
    if (msg_len > 0) {
      uint8_t pub_buf[96];
      int pub_len = mqttsn_make_publish_short(pub_buf, sizeof(pub_buf), MQTTSN_SHORT_TOPIC, (uint8_t *)payload, (uint16_t)msg_len);
      if (pub_len > 0) {
        mqttsn_send(pub_buf, (uint16_t)pub_len);
      } else {
        printf("MQTT-SN: publish build failed\r\n");
      }
    }
    osDelay(1000);
  }
  /* USER CODE END initEtherThread */
}

/* USER CODE BEGIN Header_initIMUTask */
/**
* @brief Function implementing the IMUTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_initIMUTask */
__weak void initIMUTask(void const * argument)
{
  /* USER CODE BEGIN initIMUTask */
  lsm6dsv16x_t imu = {0};
  printf("Initializing IMU...\r\n");
  if (!lsm6dsv16x_init(&imu, &hi2c2)) {
    printf("LSM6DSV16X not found on I2C2\r\n");
    /* Give the user a chance to see the message */
    osDelay(1000);
  } else {
    printf("LSM6DSV16X ready addr=0x%02X WHO_AM_I=0x%02X\r\n", imu.i2c_addr, imu.who_am_i);
  }

  osDelay(50);

  /* Infinite loop */
  for(;;)
  {
    if (!imu.initialized) {
      printf("IMU not initialized\r\n");
      osDelay(1000);
      continue;
    }

    lsm6dsv16x_sample_t sample = {0};
    if (lsm6dsv16x_read_sample(&imu, &sample)) {
      printf("ACC[mg] X:%7.2f Y:%7.2f Z:%7.2f | GYR[dps] X:%7.2f Y:%7.2f Z:%7.2f\r\n",
             sample.ax_mg, sample.ay_mg, sample.az_mg,
             sample.gx_dps, sample.gy_dps, sample.gz_dps);
    } else {
      printf("IMU read failed\r\n");
    }
    osDelay(100);
  }
  /* USER CODE END initIMUTask */
}

/* IMUCallback function */
__weak void IMUCallback(void const * argument)
{
  /* USER CODE BEGIN IMUCallback */

  /* USER CODE END IMUCallback */
}

/* UARTCALLBACK function */
__weak void UARTCALLBACK(void const * argument)
{
  /* USER CODE BEGIN UARTCALLBACK */

  /* USER CODE END UARTCALLBACK */
}

/* EtherCallback function */
__weak void EtherCallback(void const * argument)
{
  /* USER CODE BEGIN EtherCallback */

  /* USER CODE END EtherCallback */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static void mqttsn_wait_for_link_up(void)
{
  const uint32_t timeout_ms = 10000;
  uint32_t start = HAL_GetTick();
  while ((!netif_is_up(&gnetif) || !netif_is_link_up(&gnetif)) && (HAL_GetTick() - start < timeout_ms)) {
    osDelay(10);
  }
  if (!netif_is_up(&gnetif) || !netif_is_link_up(&gnetif)) {
    printf("MQTT-SN: link down (timeout)\r\n");
  }
}

static int mqttsn_make_connect(uint8_t *buf, size_t buf_len, const char *client_id, uint16_t duration_s)
{
  size_t id_len = strlen(client_id);
  if (id_len > 23 || buf_len < (6 + id_len)) { /* MQTT-SN max client id 23 chars */
    return -1;
  }

  buf[0] = (uint8_t)(6 + id_len); /* Length */
  buf[1] = 0x04;                  /* MsgType = CONNECT */
  buf[2] = 0x02;                  /* Flags: CleanSession */
  buf[3] = 0x01;                  /* Protocol ID */
  buf[4] = (uint8_t)((duration_s >> 8) & 0xFF);
  buf[5] = (uint8_t)(duration_s & 0xFF);
  memcpy(&buf[6], client_id, id_len);
  return (int)(6 + id_len);
}

static int mqttsn_make_publish_short(uint8_t *buf, size_t buf_len, const char topic[2], const uint8_t *payload, uint16_t payload_len)
{
  if (payload_len + 5 > buf_len) {
    return -1;
  }
  buf[0] = (uint8_t)(5 + payload_len); /* Length */
  buf[1] = 0x0C;                       /* MsgType = PUBLISH */
  buf[2] = 0x62;                       /* Flags: QoS -1 (0b11), short topic (0b10) */
  buf[3] = (uint8_t)topic[0];
  buf[4] = (uint8_t)topic[1];
  memcpy(&buf[5], payload, payload_len);
  return (int)(5 + payload_len);
}

static err_t mqttsn_send(const uint8_t *buf, uint16_t len)
{
  if (mqttsn_pcb == NULL) {
    return ERR_CONN;
  }
  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
  if (p == NULL) {
    return ERR_MEM;
  }
  memcpy(p->payload, buf, len);
  err_t err = udp_send(mqttsn_pcb, p);
  pbuf_free(p);
  return err;
}

/* USER CODE END Application */
