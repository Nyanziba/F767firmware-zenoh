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
#include <errno.h>
#include "i2c.h"
#include "imu_lsm6dsv16x.h"
#include "lwip.h"
#include "lwip/netif.h"
#include "lwip/sockets.h"
#include "lwip/ip_addr.h"
#include "zenoh-pico.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define TCP_TEST_PORT           7447
#define TCP_TEST_REMOTE_IP      "192.168.21.100"
#define ENABLE_TCP_TEST         0   /* Set to 1 to run the raw TCP hello test */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
extern struct netif gnetif;
osThreadId UartThreadHandle;
osThreadId EtherThreadHandle;
osThreadId TcpTestThreadHandle;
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
static void lwip_init_once(void);
static void wait_for_link_up(void);
void tcp_test_task(void const * argument);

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

  /* definition and creation of TcpTestThread */
  /* TCP connect + DNS parsing needs more stack than the default. */
  osThreadDef(TcpTestThread, tcp_test_task, osPriorityIdle, 0, 6144);
  TcpTestThreadHandle = osThreadCreate(osThread(TcpTestThread), NULL);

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
  /* init code for LWIP */
  lwip_init_once();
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
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END initEtherThread */
}

/* USER CODE BEGIN Header_tcp_test_task */
/**
* @brief Function implementing a simple TCP client in place of Zenoh.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_tcp_test_task */
void tcp_test_task(void const * argument)
{
  /* USER CODE BEGIN tcp_test_task */
  lwip_init_once();
  wait_for_link_up();

#if ENABLE_TCP_TEST
  printf("tcp test: creating socket\r\n");
  int s = socket(AF_INET, SOCK_STREAM, 0);
  if (s < 0) {
    printf("tcp test: socket() failed (%d)\r\n", errno);
    vTaskDelete(NULL);
  }

  struct sockaddr_in addr = {0};
  addr.sin_family = AF_INET;
  addr.sin_port = PP_HTONS(TCP_TEST_PORT);              /* host side port */
  addr.sin_addr.s_addr = ipaddr_addr(TCP_TEST_REMOTE_IP);

  int ret = connect(s, (struct sockaddr *)&addr, sizeof(addr));
  printf("tcp test: connect ret = %d\r\n", ret);
  if (ret == 0) {
    const char msg[] = "HELLO FROM STM32\r\n";
    int sent = send(s, msg, sizeof(msg) - 1, 0);
    printf("tcp test: sent %d bytes\r\n", sent);
  }

  closesocket(s);
#endif /* ENABLE_TCP_TEST */

  /* Maintain a persistent zenoh session with reconnect on failure. */
  for (;;) {
    z_owned_config_t config;
    if (z_config_default(&config) < 0) {
      printf("zenoh: z_config_default failed\r\n");
      osDelay(1000);
      continue;
    }

    if (zp_config_insert(z_config_loan_mut(&config), Z_CONFIG_MODE_KEY, "client") < 0) {
      printf("zenoh: config insert mode failed\r\n");
      z_drop(z_config_move(&config));
      osDelay(1000);
      continue;
    }

    if (zp_config_insert(z_config_loan_mut(&config), Z_CONFIG_CONNECT_KEY, "tcp/192.168.21.100:7447") < 0) {
      printf("zenoh: config insert locator failed\r\n");
      z_drop(z_config_move(&config));
      osDelay(1000);
      continue;
    }

    z_owned_session_t session;
    int8_t zres = z_open(&session, z_config_move(&config), NULL);
    printf("zenoh: z_open = %d\r\n", zres);
    if (zres < 0) {
      osDelay(2000);
      continue;
    }

    z_result_t read_res = zp_start_read_task(z_loan_mut(session), NULL);
    z_result_t lease_res = zp_start_lease_task(z_loan_mut(session), NULL);
    if (read_res < 0 || lease_res < 0) {
      printf("zenoh: start tasks failed (read=%d lease=%d)\r\n", (int)read_res, (int)lease_res);
      z_drop(z_move(session));
      osDelay(2000);
      continue;
    }

    printf("zenoh: session established and running\r\n");
    /* Declare a publisher once per session. */
    z_view_keyexpr_t key;
    z_view_keyexpr_from_str(&key, "demo/f767/hello");
    z_owned_publisher_t pub = {0};
    if (z_declare_publisher(z_loan_mut(session), &pub, z_loan(key), NULL) < 0) {
      printf("zenoh: declare publisher failed\r\n");
      z_drop(z_move(session));
      osDelay(2000);
      continue;
    }

    /* Periodically publish a heartbeat. */
    while (netif_is_up(&gnetif) && netif_is_link_up(&gnetif)) {
      z_owned_bytes_t payload;
      z_bytes_from_static_str(&payload, "hello from stm32");
      z_result_t put_res = z_publisher_put(z_loan(pub), z_bytes_move(&payload), NULL);
      printf("zenoh: put => %d\r\n", (int)put_res);
      if (put_res < 0) {
        break;
      }
      osDelay(1000);
    }

    z_drop(z_move(pub));
    printf("zenoh: link down, dropping session\r\n");
    z_drop(z_move(session));
    osDelay(1000);
  }
  /* USER CODE END tcp_test_task */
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
      // printf("ACC[mg] X:%7.2f Y:%7.2f Z:%7.2f | GYR[dps] X:%7.2f Y:%7.2f Z:%7.2f\r\n",
      //        sample.ax_mg, sample.ay_mg, sample.az_mg,
      //        sample.gx_dps, sample.gy_dps, sample.gz_dps);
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
static void lwip_init_once(void)
{
  printf("Initializing LWIP...\r\n");
  static uint8_t lwip_started = 0;
  uint8_t need_init = 0;

  taskENTER_CRITICAL();
  if (!lwip_started) {
    lwip_started = 1;
    need_init = 1;
  }
  taskEXIT_CRITICAL();

  if (need_init) {
    printf("Starting LWIP stack...\r\n");
    MX_LWIP_Init();
  }
}

static void wait_for_link_up(void)
{
  printf("Waiting for network link to be up...\r\n");
  uint32_t last_log = HAL_GetTick();
  while (1) {
    if (netif_is_up(&gnetif) && netif_is_link_up(&gnetif)) {
      printf("Link is up\r\n");
      return;
    }
    /* Print a keep-alive log every second to show we are waiting. */
    if ((HAL_GetTick() - last_log) >= 1000U) {
      last_log = HAL_GetTick();
      printf("Link down, waiting...\r\n");
    }
    osDelay(50);
  }
}

/* USER CODE END Application */
