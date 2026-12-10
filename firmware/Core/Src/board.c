#include "board.h"
#include "config.h"
#include "main.h"

SPI_HandleTypeDef hspi1, hspi2;
I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;

static void gpio_af(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint8_t af)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = pins; g.Mode = mode; g.Pull = pull; g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

static void gpio_out(GPIO_TypeDef *port, uint32_t pin, GPIO_PinState initial)
{
  HAL_GPIO_WritePin(port, pin, initial);
  GPIO_InitTypeDef g = {0};
  g.Pin = pin; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(port, &g);
}

static void gpio_in(GPIO_TypeDef *port, uint32_t pin, uint32_t pull)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = pin; g.Mode = GPIO_MODE_INPUT; g.Pull = pull;
  HAL_GPIO_Init(port, &g);
}

static void spi_setup(SPI_HandleTypeDef *h, SPI_TypeDef *inst, uint32_t prescaler)
{
  h->Instance = inst;
  h->Init.Mode = SPI_MODE_MASTER;
  h->Init.Direction = SPI_DIRECTION_2LINES;
  h->Init.DataSize = SPI_DATASIZE_8BIT;
  h->Init.CLKPolarity = SPI_POLARITY_LOW;   /* mode 0 works for both BMI270 and nRF24 */
  h->Init.CLKPhase = SPI_PHASE_1EDGE;
  h->Init.NSS = SPI_NSS_SOFT;
  h->Init.BaudRatePrescaler = prescaler;
  h->Init.FirstBit = SPI_FIRSTBIT_MSB;
  h->Init.TIMode = SPI_TIMODE_DISABLE;
  h->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  h->Init.CRCPolynomial = 7;
  h->Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  h->Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(h) != HAL_OK) Error_Handler();
}

static void adc_setup(void)
{
  RCC_PeriphCLKInitTypeDef pclk = {0};
  pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC12;
  pclk.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) Error_Handler();
  __HAL_RCC_ADC12_CLK_ENABLE();

  gpio_af(GPIOB, GPIO_PIN_1, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  ADC_ChannelConfTypeDef ch = {0};
  ch.Channel = ADC_CHANNEL_12;           /* PB1 */
  ch.Rank = ADC_REGULAR_RANK_1;
  ch.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;  /* high-impedance divider: sample slowly */
  ch.SingleDiff = ADC_SINGLE_ENDED;
  ch.OffsetNumber = ADC_OFFSET_NONE;
  ch.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) Error_Handler();
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
}

#if !IMU_USE_SPI
static void i2c1_setup(void)
{
  RCC_PeriphCLKInitTypeDef pclk = {0};
  pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
  pclk.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) Error_Handler();
  __HAL_RCC_I2C1_CLK_ENABLE();
  gpio_af(GPIOA, GPIO_PIN_15, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF4_I2C1);
  gpio_af(GPIOB, GPIO_PIN_7, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF4_I2C1);
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10320309;            /* 16 MHz HSI kernel clock, ~400 kHz */
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
  HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
}
#endif

void board_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* DWT cycle counter for micros() */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  gpio_out(LED_PORT, LED_PIN, GPIO_PIN_RESET);
  gpio_out(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);

  /* nRF24 on SPI2: 144 MHz / 32 = 4.5 MHz (nRF max is 10 MHz; slower = more tolerant of wires) */
  __HAL_RCC_SPI2_CLK_ENABLE();
  gpio_out(NRF_CSN_PORT, NRF_CSN_PIN, GPIO_PIN_SET);
  gpio_out(NRF_CE_PORT, NRF_CE_PIN, GPIO_PIN_RESET);
  gpio_in(NRF_IRQ_PORT, NRF_IRQ_PIN, GPIO_PULLUP);
  gpio_af(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF5_SPI2);
  spi_setup(&hspi2, SPI2, SPI_BAUDRATEPRESCALER_32);

#if IMU_USE_SPI
  /* BMI270 on SPI1: 144 MHz / 16 = 9 MHz (BMI270 max is 10 MHz) */
  __HAL_RCC_SPI1_CLK_ENABLE();
  gpio_out(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
  gpio_af(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF5_SPI1);
  spi_setup(&hspi1, SPI1, SPI_BAUDRATEPRESCALER_16);
#else
  i2c1_setup();
#endif
  gpio_in(IMU_INT_PORT, IMU_INT_PIN, GPIO_NOPULL);
  gpio_in(KEY_PORT, KEY_PIN, GPIO_NOPULL);   /* the board has its own resistor on the KEY button */

  adc_setup();
}

/* Wrap-safe microsecond counter (main loop only; must be called at least every 29 s). */
uint32_t micros(void)
{
  static uint32_t last_cyc, us, frac;
  uint32_t c = DWT->CYCCNT;
  frac += c - last_cyc;
  last_cyc = c;
  us += frac / (SYSCLK_HZ / 1000000u);
  frac %= (SYSCLK_HZ / 1000000u);
  return us;
}

void led(int on) { HAL_GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void buzzer(int on) { HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
