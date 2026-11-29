/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F103C8T6 application
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "usart.h"
#include "gpio.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Board mapping from the supplied pinout. Change LED levels if the board LEDs
 * are active-low. OLED I2C pins PB8/PB9 are initialized in the OLED driver. */
#define KEY1_PORT GPIOB
#define KEY1_PIN  GPIO_PIN_0
#define KEY2_PORT GPIOB
#define KEY2_PIN  GPIO_PIN_1
#define LED1_PORT GPIOA
#define LED1_PIN  GPIO_PIN_0
#define LED2_PORT GPIOA
#define LED2_PIN  GPIO_PIN_1
#define LED3_PORT GPIOA
#define LED3_PIN  GPIO_PIN_2
#define LED_ON_LEVEL  GPIO_PIN_SET
#define LED_OFF_LEVEL GPIO_PIN_RESET

#define DEBOUNCE_MS       20U
#define DOUBLE_CLICK_MS  300U
#define LONG_PRESS_MS   1000U
#define LED_PERIOD_MS    500U
#define LED3_PULSE_MS    500U

/* STM32F103C8 64-KiB part: reserve the final 1-KiB Flash page for Count. */
#define COUNT_FLASH_ADDR 0x0800FC00UL
#define COUNT_FLASH_MAGIC 0xC35AU

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  uint8_t stable_level;
  uint8_t last_raw_level;
  uint8_t pressed;
  uint32_t raw_change_tick;
  uint32_t pressed_tick;
} DebouncedKey;

static uint8_t count_value;
static uint8_t led1_on;
static uint8_t led2_enabled = 1U;
static uint8_t led2_on;
static uint8_t led3_on;
static uint32_t led2_tick;
static uint32_t led3_tick;
static uint8_t display_dirty = 1U;
static char screen_status[17] = "READY";
static uint32_t status_until;

static DebouncedKey key1 = {KEY1_PORT, KEY1_PIN, 1U, 1U, 0U, 0U, 0U};
static DebouncedKey key2 = {KEY2_PORT, KEY2_PIN, 1U, 1U, 0U, 0U, 0U};
static uint8_t key2_pending_single;
static uint8_t key2_second_press;
static uint8_t key2_long_fired;
static uint32_t key2_first_release_tick;

static volatile uint8_t uart_rx_byte;
static volatile uint8_t uart_frame[6];
static volatile uint8_t uart_frame_ready;
static uint8_t uart_rx_state;

/* OLED driver functions implemented in OLED.c. */
void OLED_Init(void);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);

void SystemClock_Config(void);
void Error_Handler(void);

static void Board_IO_Init(void);
static uint8_t Key_Update(DebouncedKey *key, uint32_t now);
static void Key1_Task(uint32_t now);
static void Key2_Task(uint32_t now);
static void Draw_Screen(void);
static void Draw_Line(uint8_t line, const char *text);
static void Set_Status(const char *text, uint32_t duration);
static void Flash_Load_Count(void);
static uint8_t Flash_Save_Count(uint8_t value);
static void UART_Process_Frame(const uint8_t frame[6]);

int main(void)
{
  uint32_t now;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  Board_IO_Init();
  OLED_Init();
  Flash_Load_Count();

  led2_tick = HAL_GetTick();
  if (HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U) != HAL_OK)
    Error_Handler();
  Draw_Screen();

  while (1)
  {
    now = HAL_GetTick();
    Key1_Task(now);
    Key2_Task(now);

    if ((uint32_t)(now - led2_tick) >= LED_PERIOD_MS)
    {
      led2_tick += LED_PERIOD_MS;
      if (led2_enabled)
      {
        led2_on = (uint8_t)!led2_on;
        HAL_GPIO_WritePin(LED2_PORT, LED2_PIN,
                          led2_on ? LED_ON_LEVEL : LED_OFF_LEVEL);
      }
    }

    if (led3_on && (uint32_t)(now - led3_tick) >= LED3_PULSE_MS)
    {
      led3_on = 0U;
      HAL_GPIO_WritePin(LED3_PORT, LED3_PIN, LED_OFF_LEVEL);
    }

    if (key2_pending_single &&
        (uint32_t)(now - key2_first_release_tick) > DOUBLE_CLICK_MS)
    {
      key2_pending_single = 0U;
      led1_on = (uint8_t)!led1_on;
      HAL_GPIO_WritePin(LED1_PORT, LED1_PIN,
                        led1_on ? LED_ON_LEVEL : LED_OFF_LEVEL);
      display_dirty = 1U;
    }

    if (status_until != 0U && (int32_t)(now - status_until) >= 0)
    {
      status_until = 0U;
      strcpy(screen_status, "READY");
      display_dirty = 1U;
    }

    if (uart_frame_ready)
    {
      uint8_t i;
      uint8_t local_frame[6];
      __disable_irq();
      uart_frame_ready = 0U;
      for (i = 0U; i < 6U; ++i) local_frame[i] = uart_frame[i];
      __enable_irq();
      UART_Process_Frame(local_frame);
    }

    if (display_dirty) Draw_Screen();
  }
}

static void Board_IO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  gpio.Pin = LED1_PIN | LED2_PIN | LED3_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);
  HAL_GPIO_WritePin(GPIOA, gpio.Pin, LED_OFF_LEVEL);

  gpio.Pin = KEY1_PIN | KEY2_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &gpio);
}

static uint8_t Key_Update(DebouncedKey *key, uint32_t now)
{
  uint8_t raw = (uint8_t)(HAL_GPIO_ReadPin(key->port, key->pin) == GPIO_PIN_SET);
  if (raw != key->last_raw_level)
  {
    key->last_raw_level = raw;
    key->raw_change_tick = now;
  }
  if (raw != key->stable_level &&
      (uint32_t)(now - key->raw_change_tick) >= DEBOUNCE_MS)
  {
    key->stable_level = raw;
    key->pressed = (uint8_t)(raw == 0U);
    if (key->pressed) key->pressed_tick = now;
    return 1U;
  }
  return 0U;
}

static void Key1_Task(uint32_t now)
{
  if (Key_Update(&key1, now) && key1.pressed)
  {
    /* The KEY1 sequence is 0..10, then the next press wraps to 0. */
    count_value = (count_value >= 10U) ? 0U : (uint8_t)(count_value + 1U);
    led3_on = 1U;
    led3_tick = now;
    HAL_GPIO_WritePin(LED3_PORT, LED3_PIN, LED_ON_LEVEL);
    display_dirty = 1U;
  }
}

static void Key2_Task(uint32_t now)
{
  uint8_t changed;

  /* Settle an expired first click before processing a later press. */
  if (key2_pending_single &&
      (uint32_t)(now - key2_first_release_tick) > DOUBLE_CLICK_MS)
  {
    key2_pending_single = 0U;
    led1_on = (uint8_t)!led1_on;
    HAL_GPIO_WritePin(LED1_PORT, LED1_PIN,
                      led1_on ? LED_ON_LEVEL : LED_OFF_LEVEL);
    display_dirty = 1U;
  }

  changed = Key_Update(&key2, now);
  if (changed && key2.pressed)
  {
    key2_long_fired = 0U;
    key2_second_press = 0U;
    if (key2_pending_single &&
        (uint32_t)(now - key2_first_release_tick) <= DOUBLE_CLICK_MS)
    {
      key2_pending_single = 0U;
      key2_second_press = 1U;
    }
    else
    {
      key2_pending_single = 0U;
    }
  }

  if (key2.pressed && !key2_long_fired &&
      (uint32_t)(now - key2.pressed_tick) >= LONG_PRESS_MS)
  {
    key2_long_fired = 1U;
    key2_pending_single = 0U;
    Set_Status(Flash_Save_Count(count_value) ? "SAVE OK" : "SAVE ERR", 2500U);
  }

  if (changed && !key2.pressed)
  {
    if (key2_long_fired)
    {
      /* Long press already generated its only event. */
    }
    else if (key2_second_press)
    {
      key2_second_press = 0U;
      led2_enabled = (uint8_t)!led2_enabled;
      if (!led2_enabled)
      {
        led2_on = 0U;
        HAL_GPIO_WritePin(LED2_PORT, LED2_PIN, LED_OFF_LEVEL);
      }
      else
      {
        led2_tick = now;
      }
      display_dirty = 1U;
    }
    else
    {
      key2_pending_single = 1U;
      key2_first_release_tick = now;
    }
  }
}

static void Set_Status(const char *text, uint32_t duration)
{
  strncpy(screen_status, text, sizeof(screen_status) - 1U);
  screen_status[sizeof(screen_status) - 1U] = '\0';
  status_until = HAL_GetTick() + duration;
  display_dirty = 1U;
}

static void Draw_Line(uint8_t line, const char *text)
{
  char padded[17];
  size_t length = strlen(text);
  if (length > 16U) length = 16U;
  memset(padded, ' ', 16U);
  memcpy(padded, text, length);
  padded[16] = '\0';
  OLED_ShowString(line, 1U, padded);
}

static void Draw_Screen(void)
{
  char text[17] = "Count: 00";
  text[7] = (char)('0' + (count_value / 10U));
  text[8] = (char)('0' + (count_value % 10U));
  Draw_Line(1U, text);
  Draw_Line(2U, led1_on ? "LED1: ON" : "LED1: OFF");
  Draw_Line(3U, !led2_enabled ? "LED2: OFF" :
            (led2_on ? "LED2: BLINK ON" : "LED2: BLINK OFF"));
  Draw_Line(4U, screen_status);
  display_dirty = 0U;
}

static void Flash_Load_Count(void)
{
  const volatile uint16_t *flash = (const volatile uint16_t *)COUNT_FLASH_ADDR;
  uint16_t magic = flash[0];
  uint16_t packed = flash[1];
  uint8_t value = (uint8_t)packed;
  uint8_t inverse = (uint8_t)(packed >> 8);

  if (magic == COUNT_FLASH_MAGIC && value <= 99U &&
      (uint8_t)(value ^ inverse) == 0xFFU)
    count_value = value;
  else
    count_value = 0U;
}

static uint8_t Flash_Save_Count(uint8_t value)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0U;
  uint16_t packed = (uint16_t)value | ((uint16_t)(uint8_t)~value << 8);
  HAL_StatusTypeDef result;

  if (value > 99U || HAL_FLASH_Unlock() != HAL_OK) return 0U;
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = COUNT_FLASH_ADDR;
  erase.NbPages = 1U;
  result = HAL_FLASHEx_Erase(&erase, &page_error);
  if (result == HAL_OK)
    result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, COUNT_FLASH_ADDR,
                               COUNT_FLASH_MAGIC);
  if (result == HAL_OK)
    result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, COUNT_FLASH_ADDR + 2U,
                               packed);
  (void)HAL_FLASH_Lock();
  return (uint8_t)(result == HAL_OK);
}

static void UART_Process_Frame(const uint8_t frame[6])
{
  uint8_t calculated;
  uint8_t execute = 0U;
  char reply[128];

  calculated = (uint8_t)(frame[2] ^ frame[3]);

  if (frame[0] == 0xAAU && frame[1] == 0x55U && frame[5] == 0x0DU &&
      calculated == frame[4])
  {
    if (frame[2] == 0x01U && frame[3] <= 0x63U)
    {
      count_value = frame[3];
      execute = 1U;
      display_dirty = 1U;
    }
    else if (frame[2] == 0x02U && frame[3] <= 0x01U)
    {
      led1_on = frame[3];
      HAL_GPIO_WritePin(LED1_PORT, LED1_PIN,
                        led1_on ? LED_ON_LEVEL : LED_OFF_LEVEL);
      execute = 1U;
      display_dirty = 1U;
    }
  }

  (void)snprintf(reply, sizeof(reply),
      "RX=%02X %02X %02X %02X %02X %02X CHK_CALC=%02X CHK_RX=%02X RESULT=%s\r\n",
      frame[0], frame[1], frame[2], frame[3], frame[4], frame[5],
      calculated, frame[4], execute ? "EXEC" : "DROP");
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)reply, (uint16_t)strlen(reply), 100U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint8_t byte = uart_rx_byte;
  if (huart->Instance == USART1)
  {
    switch (uart_rx_state)
    {
      case 0U:
        if (byte == 0xAAU) { uart_frame[0] = byte; uart_rx_state = 1U; }
        break;
      case 1U:
        if (byte == 0x55U) { uart_frame[1] = byte; uart_rx_state = 2U; }
        else { uart_rx_state = (byte == 0xAAU) ? 1U : 0U; if (byte == 0xAAU) uart_frame[0] = byte; }
        break;
      case 2U: uart_frame[2] = byte; uart_rx_state = 3U; break;
      case 3U: uart_frame[3] = byte; uart_rx_state = 4U; break;
      case 4U: uart_frame[4] = byte; uart_rx_state = 5U; break;
      default:
        uart_frame[5] = byte;
        if (byte == 0x0DU) uart_frame_ready = 1U;
        uart_rx_state = (byte == 0xAAU) ? 1U : 0U;
        if (byte == 0xAAU) uart_frame[0] = byte;
        break;
    }
    (void)HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    Error_Handler();
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}
