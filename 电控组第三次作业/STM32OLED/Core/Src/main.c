 /* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* STM32 从按键和 USART1 接收控制指令，在主循环中更新流水灯并刷新 OLED。
 * GPIO 中断记录按键边沿，串口中断搬运字节或记录发送状态。
 * LightState 保存当前控制状态，LED 输出、OLED 显示和串口反馈都取自这份状态。
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "OLED.h"  /* OLED 显示接口，底层使用软件 I²C。 */
#include <stdio.h>  /* snprintf() 用于生成 OLED 文本和串口反馈。 */
#include <string.h>  /* strlen() 用于计算 OLED 文本的有效长度。 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 流水灯当前的控制状态，由主循环中的函数更新。 */
typedef struct
{
  uint8_t run;  /* 1 表示运行，0 表示暂停并保留当前灯。 */
  uint8_t dir;  /* 0 表示正向，1 表示反向。 */
  uint16_t step_ms;  /* 相邻两次切灯之间的间隔，单位为毫秒。 */
  uint8_t led_idx;  /* 内部索引 0～2，分别对应 LED1～LED3。 */
} LightState;

/* 串口命令的 6 字节布局，字段顺序和线上字节顺序一致。 */
typedef struct
{
  uint8_t header;  /* 固定帧头 0xAA。 */
  uint8_t run;  /* 目标运行状态，取 0 或 1。 */
  uint8_t dir;  /* 目标流水方向，取 0 或 1。 */
  uint8_t step_l;  /* 切灯间隔的低 8 位，先接收。 */
  uint8_t step_h;  /* 切灯间隔的高 8 位，后接收。 */
  uint8_t checksum;  /* 前五个字节之和的低 8 位。 */
} CommandPacket;

/* 主循环逐字节组帧时使用的暂存区。 */
typedef struct
{
  uint8_t bytes[sizeof(CommandPacket)];
  uint8_t length;  /* 当前已收集的字节数，0 表示正在等帧头。 */
} PacketParser;

/* 每个按键独立保存一份消抖状态。 */
typedef struct
{
  volatile uint8_t edge;  /* EXTI 回调置位，主循环读取并清除。 */
  uint8_t waiting_press;  /* 已记录边沿，正在等待确认按下。 */
  uint8_t waiting_release;  /* 已执行一次按键操作，正在等待稳定松开。 */
  uint32_t changed_at;  /* 当前消抖阶段的起始时刻。 */
} KeyState;

/* 串口反馈队列中的状态快照，保留事件发生时的值。 */
typedef struct
{
  uint8_t run;
  uint8_t dir;
  uint16_t step_ms;
  uint8_t led_idx;
} ReportState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUFFER_SIZE 512U  /* 接收环形缓冲区的字节数，留一个槽区分空和满。 */
#define REPORT_QUEUE_SIZE 128U  /* 反馈环形队列的槽数，同样留一个空槽。 */
#define KEY_DEBOUNCE_MS 20U  /* 按下和松开阶段使用的消抖时间。 */
#define OLED_ALL_LINES 0x0FU  /* 低四位分别对应 OLED 的第 1～4 行。 */
/* 编译时检查命令结构体大小，避免收包长度与协议不一致。 */
_Static_assert(sizeof(CommandPacket) == 6U, "Command packet must be 6 bytes");
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static LightState g_light = {1U, 0U, 300U, 0U};  /* 上电默认正向运行，每 300 ms 切灯，从 LED1 开始。 */
static uint32_t g_last_step_tick;  /* 最近一次切灯或重新开始计时的毫秒时刻。 */
static uint8_t g_oled_dirty = OLED_ALL_LINES;  /* 上电后四行都需要绘制。 */

static uint8_t g_rx_byte;  /* USART1 单字节接收的目标地址。 */
static volatile uint8_t g_rx_buffer[RX_BUFFER_SIZE];  /* 串口中断写入，主循环取出解析。 */
static volatile uint16_t g_rx_head;  /* 下一个写入位置，由接收回调推进。 */
static volatile uint16_t g_rx_tail;  /* 下一个读取位置，由主循环推进。 */
static volatile uint8_t g_rx_overflow;  /* 接收溢出或串口错误后，请求主循环重新同步。 */
static PacketParser g_parser;

static KeyState g_key1;  /* KEY1（PB0）切换方向。 */
static KeyState g_key2;  /* KEY2（PB1）切换暂停和运行。 */

static uint8_t g_tx_buffer[64];  /* 发送期间由 HAL 使用，等发送完成后才可复用。 */
static volatile uint8_t g_tx_busy;  /* 主循环启动发送时置位，发送完成回调清零。 */
/* 反馈队列由主循环入队和出队，串口回调只更新发送忙标志。 */
static ReportState g_reports[REPORT_QUEUE_SIZE];
static uint8_t g_report_head;  /* 下一个入队位置。 */
static uint8_t g_report_tail;  /* 最早一条待发送反馈的位置。 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* 主函数和各处理函数使用的内部函数声明。 */
static void Light_WriteOutput(void);
static void Light_Advance(uint32_t now);
static void Light_ApplyPacket(const CommandPacket *packet, uint32_t now);
static void Key_Process(KeyState *key, uint16_t pin, uint32_t now);
static void Serial_Process(uint32_t now);
static void Serial_QueueReport(void);
static void Serial_TryReport(void);
static void OLED_RefreshOneLine(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 将 led_idx 对应的灯点亮。三颗 LED 都接在 GPIOA，低电平有效。 */
static void Light_WriteOutput(void)
{
  const uint16_t pins[3] = {LED1_Pin, LDE2_Pin, LED3_Pin};  /* LDE2_Pin 是工程中 LED2 的引脚宏。 */
  /* 先全部输出高电平熄灭，再将当前一颗灯的引脚拉低。 */
  HAL_GPIO_WritePin(GPIOA, LED1_Pin | LDE2_Pin | LED3_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, pins[g_light.led_idx], GPIO_PIN_RESET);
}

/* 主循环每轮调用一次，只在运行且到达切换间隔时推进一格。 */
static void Light_Advance(uint32_t now)
{
  /* 用无符号时间差判断间隔，HAL 的毫秒计数回绕时也能继续计时。 */
  if (!g_light.run || (uint32_t)(now - g_last_step_tick) < g_light.step_ms)
  {
    return;
  }

  g_last_step_tick = now;  /* 从这次切换开始计算下一步的间隔。 */
  /* 对 3 取余将索引限制在 0～2。正向加 1，反向加 2 等价于后退一格。 */
  g_light.led_idx = (uint8_t)((g_light.led_idx + (g_light.dir ? 2U : 1U)) % 3U);
  Light_WriteOutput();
  /* LED 编号变了，标记 OLED 第 4 行等待重绘。 */
  g_oled_dirty |= 0x08U; 
}

/* 将一次按键操作或一条有效串口命令对应的状态存入反馈队列。 */
static void Serial_QueueReport(void)
{
  uint8_t next = (uint8_t)((g_report_head + 1U) % REPORT_QUEUE_SIZE);
  /* 再推进就碰到读位置表示队列已满，丢弃本次新增反馈。 */
  if (next == g_report_tail)
  {
    return;
  }

  g_reports[g_report_head] = (ReportState){
    g_light.run, g_light.dir, g_light.step_ms, g_light.led_idx
  };
  g_report_head = next;
}

/* 应用已通过校验的串口命令，更新运行状态、方向和切灯间隔。 */
static void Light_ApplyPacket(const CommandPacket *packet, uint32_t now)
{
  uint8_t new_run = packet->run;
  uint8_t new_dir = packet->dir;
  /* 将先收到的低字节和后收到的高字节合成毫秒数。 */
  uint16_t new_step = (uint16_t)packet->step_l | ((uint16_t)packet->step_h << 8);

  /* 先比较新旧值，只标记发生变化的 STATE、DIR 和 STEP 行。 */
  if (g_light.run != new_run)
  {
    g_oled_dirty |= 0x01U;
  }
  if (g_light.dir != new_dir)
  {
    g_oled_dirty |= 0x02U;
  }
  if (g_light.step_ms != new_step)
  {
    g_oled_dirty |= 0x04U;
  }

  g_light.run = new_run;
  g_light.dir = new_dir;
  g_light.step_ms = new_step;
  g_last_step_tick = now;  /* 应用命令后，重新计算到下一次切灯的间隔。 */
  Serial_QueueReport();
}

/* 在主循环中处理指定按键。通过比较时刻消抖，等待期间主循环照常运行。 */
static void Key_Process(KeyState *key, uint16_t pin, uint32_t now)
{
  /* 已处理一次按下。先确认按键松开，再允许下一次按下。 */
  if (key->waiting_release)
  {
    if (HAL_GPIO_ReadPin(GPIOB, pin) == GPIO_PIN_SET)
    {
      /* 第一次采到松开的高电平时开始计时，0 保留为尚未开始的标记。 */
      if (key->changed_at == 0U)
      {
        key->changed_at = now ? now : 1U;
      }
      else if ((uint32_t)(now - key->changed_at) >= KEY_DEBOUNCE_MS)
      {
        key->waiting_release = 0U;
        key->edge = 0U;  /* 清掉等待松开期间由抖动产生的下降沿标志。 */
        key->changed_at = 0U;
      }
    }
    else
    {
      key->changed_at = 0U;  /* 又读到低电平，下次读到高电平时重新计时。 */
    }
    return;
  }

  /* 消费中断记录的下降沿，从主循环看到事件的时刻开始消抖。 */
  if (!key->waiting_press && key->edge)
  {
    key->edge = 0U;
    key->waiting_press = 1U;
    key->changed_at = now;
  }

  /* 到达消抖时间后采样一次。上拉输入仍为低电平时才确认按下。 */
  if (key->waiting_press && (uint32_t)(now - key->changed_at) >= KEY_DEBOUNCE_MS)
  {
    key->waiting_press = 0U;
    if (HAL_GPIO_ReadPin(GPIOB, pin) == GPIO_PIN_RESET)
    {
      key->waiting_release = 1U;
      key->changed_at = 0U;
      if (pin == KEY1_Pin)
      {
        g_light.dir ^= 1U;  /* 异或 1 切换方向，下一次切灯时使用新方向。 */
        g_oled_dirty |= 0x02U;  /* 标记第 2 行 DIR 待刷新。 */
      }
      else
      {
        g_light.run ^= 1U;  /* 切换运行或暂停，当前点亮的 LED 保持原位。 */
        g_last_step_tick = now;  /* 恢复运行时，从本次按键确认时刻重新计时。 */
        g_oled_dirty |= 0x01U;  /* 标记第 1 行 STATE 待刷新。 */
      }
      Serial_QueueReport();  /* 保存本次按键操作后的状态，供串口反馈。 */
    }
  }
}

/* 从字节流中寻找帧头，收满一帧后校验并应用命令。 */
static void Serial_ParseByte(uint8_t byte, uint32_t now)
{
  /* 仅在等待新帧时要求当前字节是 0xAA，帧内容也可能含 0xAA。 */
  if (g_parser.length == 0U)
  {
    if (byte != 0xAAU)
    {
      return;
    }
  }

  /* 保存字节并推进收包长度，累计 6 字节再解析。 */
  g_parser.bytes[g_parser.length++] = byte;
  if (g_parser.length == sizeof(g_parser.bytes))
  {
    const uint8_t *p = g_parser.bytes;
    CommandPacket packet = {p[0], p[1], p[2], p[3], p[4], p[5]};
    /* 转成 uint8_t 只保留前五个字节之和的低 8 位。 */
    uint8_t checksum = (uint8_t)(packet.header + packet.run + packet.dir
                                 + packet.step_l + packet.step_h);
    uint16_t step = (uint16_t)packet.step_l | ((uint16_t)packet.step_h << 8);

    /* 同时检查帧头、校验和、两个开关字段和 100～2000 ms 的间隔范围。 */
    if (packet.header == 0xAAU && packet.checksum == checksum
        && packet.run <= 1U && packet.dir <= 1U
        && step >= 100U && step <= 2000U)
    {
      Light_ApplyPacket(&packet, now);
      g_parser.length = 0U;
    }
    else
    {
      /* 校验失败时从第二个字节起寻找下一个可能的帧头。
       * 找到就把后缀移到缓冲区开头继续收包，否则回到等待帧头的状态。
       */
      uint8_t start = 1U;
      while (start < sizeof(g_parser.bytes) && p[start] != 0xAAU)
      {
        ++start;
      }
      g_parser.length = (uint8_t)(sizeof(g_parser.bytes) - start);
      for (uint8_t i = 0U; i < g_parser.length; ++i)
      {
        g_parser.bytes[i] = p[start + i];
      }
    }
  }
}

/* 在主循环中从接收环形缓冲区取出数据，再交给组帧函数。 */
static void Serial_Process(uint32_t now)
{
  if (g_rx_overflow)
  {
    /* 字节流可能已不完整。短暂屏蔽中断，将读位置追到当前写位置并清标志。 */
    __disable_irq();
    g_rx_tail = g_rx_head;
    g_rx_overflow = 0U;
    __enable_irq();
    g_parser.length = 0U;  /* 丢弃已收集的半帧，从下一批数据重新找帧头。 */
  }

  /* 读位置和写位置不同就还有待解析的字节。 */
  while (g_rx_tail != g_rx_head)
  {
    uint8_t byte = g_rx_buffer[g_rx_tail];
    g_rx_tail = (uint16_t)((g_rx_tail + 1U) % RX_BUFFER_SIZE);
    Serial_ParseByte(byte, now);
  }
}

/* USART1 空闲且队列非空时，尝试用发送中断发出最早的一条反馈。 */
static void Serial_TryReport(void)
{
  if (g_tx_busy || g_report_tail == g_report_head)
  {
    return;
  }

  /* 将快照格式化为一行英文文本，LED 索引加 1 转成灯号。 */
  const ReportState *report = &g_reports[g_report_tail];
  int count = snprintf((char *)g_tx_buffer, sizeof(g_tx_buffer),
                       "STATE=%s,DIR=%s,STEP=%u,LED=%u\r\n",
                       report->run ? "RUN" : "PAUSE",
                       report->dir ? "REV" : "FWD",
                       (unsigned)report->step_ms,
                       (unsigned)report->led_idx + 1U);
  /* snprintf 返回所需字符数，确认文本完整写入后才发送。 */
  if (count > 0 && count < (int)sizeof(g_tx_buffer))
  {
    g_tx_busy = 1U;  /* 置忙后，后续循环会等发送完成回调再复用缓冲区。 */
    if (HAL_UART_Transmit_IT(&huart1, g_tx_buffer, (uint16_t)count) != HAL_OK)
    {
      g_tx_busy = 0U;  /* 启动失败时保留队首，后续循环可重试。 */
    }
    else
    {
      g_report_tail = (uint8_t)((g_report_tail + 1U) % REPORT_QUEUE_SIZE);  /* 启动成功，状态快照可以出队。 */
    }
  }
}

/* 读取 g_light 生成显示内容，每轮最多刷新一行。 */
static void OLED_RefreshOneLine(void)
{
  if (g_oled_dirty == 0U)
  {
    return;
  }

  /* 从低位开始找到第一个待刷新行，line 为 0～3，再清除对应标志。 */
  uint8_t line = 0U;
  while ((g_oled_dirty & (1U << line)) == 0U)
  {
    ++line;
  }
  g_oled_dirty &= (uint8_t)~(1U << line);

  char text[17];  /* 16 个显示字符，加 1 个字符串结束符。 */
  switch (line)
  {
    case 0U:
      (void)snprintf(text, sizeof(text), "STATE: %s", g_light.run ? "RUN" : "PAUSE");
      break;
    case 1U:
      (void)snprintf(text, sizeof(text), "DIR: %s", g_light.dir ? "REV" : "FWD");
      break;
    case 2U:
      (void)snprintf(text, sizeof(text), "STEP: %ums", (unsigned)g_light.step_ms);
      break;
    default:
      /* 使用与 LED 输出相同的软件索引，再加 1 转成灯号。 */
      (void)snprintf(text, sizeof(text), "LED: %u", (unsigned)g_light.led_idx + 1U);
      break;
  }

  /* 用空格填满整行，覆盖上次显示可能留下的字符。 */
  uint8_t used = (uint8_t)strlen(text);
  for (uint8_t i = used; i < 16U; ++i)
  {
    text[i] = ' ';
  }
  text[16] = '\0';
  OLED_ShowString((uint8_t)(line + 1U), 1U, text);  /* 驱动行号从 1 开始，从第 1 列写入。 */
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* 上电后初始化 MCU 和外设，然后进入应用主循环。 */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();  /* 初始化 HAL 和 SysTick 毫秒节拍。 */

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();  /* 配置系统时钟以及 AHB、APB 总线分频。 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();  /* 配置 LED 输出和按键下降沿中断。 */
  MX_USART1_UART_Init();  /* 初始化 USART1。 */
  /* USER CODE BEGIN 2 */
  OLED_Init();  /* 初始化 OLED 及其软件 I²C 引脚。 */
  Light_WriteOutput();  /* 根据默认索引先点亮 LED1。 */
  g_last_step_tick = HAL_GetTick();  /* 从首次点亮开始计算切灯间隔。 */
  /* 挂上第一次单字节接收，之后由接收完成回调重新挂接。 */
  if (HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();  /* 每轮采集一次当前毫秒数，供按键消抖和切灯计时使用。 */
    Serial_Process(now);  /* 先解析串口命令，再处理本轮按键。 */
    Key_Process(&g_key1, KEY1_Pin, now);  /* 确认按下后切换流水方向。 */
    Key_Process(&g_key2, KEY2_Pin, now);  /* 确认按下后切换暂停和运行。 */
    Light_Advance(now);  /* 按当前设置判断是否需要切换 LED。 */
    Serial_TryReport();  /* 空闲时启动一条串口反馈的发送。 */
    OLED_RefreshOneLine();  /* 按待刷新标志更新一行 OLED。 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  /* 启用外部高速时钟 HSE，保留内部高速时钟 HSI。 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  /* HSE 不预分频，送入 PLL 后乘以 9。按工程的 8 MHz 配置得到 72 MHz。 */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  /* 选择 PLL 作为系统时钟。AHB 和 APB2 不分频，APB1 分频为 2。 */
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  /* 应用总线时钟配置，并设置 Flash 访问等待周期为 2。 */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* HAL 处理 EXTI 后调用。只记录对应按键的下降沿，主循环负责消抖和执行操作。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == KEY1_Pin)
  {
    g_key1.edge = 1U;
  }
  else if (GPIO_Pin == KEY2_Pin)
  {
    g_key2.edge = 1U;
  }
}

/* USART1 收满本次请求的 1 字节后调用，将字节交给主循环解析。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    /* 计算下一个写位置。若等于读位置，缓冲区已满。 */
    uint16_t next = (uint16_t)((g_rx_head + 1U) % RX_BUFFER_SIZE);
    if (next != g_rx_tail)
    {
      /* 先写入实际数据，再推进写位置，供主循环取走。 */
      g_rx_buffer[g_rx_head] = g_rx_byte;
      g_rx_head = next;
    }
    else
    {
      g_rx_overflow = 1U;  /* 丢弃当前字节，并通知主循环放弃不完整的数据流。 */
    }
    /* 本次接收已结束，重新请求接收下一个字节。 */
    (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);
  }
}

/* 一次完整发送结束后调用，通知主循环可以复用发送缓冲区。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    g_tx_busy = 0U;
  }
}

/* USART1 出错时标记数据流需要重新同步，并尝试重新开启单字节接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    g_rx_overflow = 1U;
    (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  /* 初始化或时钟配置失败后关闭中断，停在这里供调试定位。 */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* 启用完整断言时可在这里使用 file 和 line 定位 HAL 参数检查失败的位置。 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
