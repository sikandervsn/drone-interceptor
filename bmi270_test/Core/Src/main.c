/*
 * BMI270 bring-up test for STM32G431CBU6 (WeAct core board).
 *
 * Wiring (I2C1):  BMI270 SCL->PA15, SDA->PB7, VCC->3V3, GND->GND  (address 0x68/0x69 auto-detected)
 *                 The old I2C2 wiring (SCL->PA9, SDA->PA8) is also still probed, so either works.
 * Output:         USB CDC virtual COM port, Arduino Serial Plotter format (any baud rate).
 *                 Opening the port at 1200 baud reboots the board into USB DFU for reflashing.
 * LED (PC6):      slow blink = sensor OK and streaming, fast blink = sensor error.
 *
 * Sequence: read CHIP_ID (expect 0x24), soft reset, upload 8 KB config blob,
 * check INTERNAL_STATUS == 0x01, enable accel+gyro, stream at 50 Hz.
 */
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "bmi270_config.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* BMI270 registers */
#define REG_CHIP_ID         0x00
#define REG_ERR_REG         0x02
#define REG_STATUS          0x03
#define REG_DATA_ACC_X      0x0C
#define REG_INTERNAL_STATUS 0x21
#define REG_ACC_CONF        0x40
#define REG_ACC_RANGE       0x41
#define REG_GYR_CONF        0x42
#define REG_GYR_RANGE       0x43
#define REG_INIT_CTRL       0x59
#define REG_INIT_ADDR_0     0x5B
#define REG_INIT_ADDR_1     0x5C
#define REG_INIT_DATA       0x5E
#define REG_PWR_CONF        0x7C
#define REG_PWR_CTRL        0x7D
#define REG_CMD             0x7E
#define BMI270_CHIP_ID      0x24

#define LED_PORT GPIOC
#define LED_PIN  GPIO_PIN_6

extern USBD_HandleTypeDef hUsbDeviceFS;
I2C_HandleTypeDef hi2c1, hi2c2;
static I2C_HandleTypeDef *g_bus = &hi2c1; /* bus the BMI270 was found on */
static uint8_t g_bus_num;                  /* 1 or 2 for the plotter line, 0 = not found */

static uint8_t g_chip_id, g_init_status, g_err;
static int g_sensor_ok;
volatile int g_enter_bootloader; /* set by USB CDC when the host opens the port at 1200 baud */

/* Jump to the STM32 system bootloader (USB DFU) so it can be reflashed without pressing BOOT0. */
static void jump_to_bootloader(void)
{
  extern PCD_HandleTypeDef hpcd_USB_FS;
  const uint32_t sysmem = 0x1FFF0000;
  HAL_Delay(50);
  HAL_PCD_Stop(&hpcd_USB_FS);
  HAL_PCD_DeInit(&hpcd_USB_FS);
  HAL_Delay(300); /* let the host see the disconnect */
  __disable_irq();
  SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;
  HAL_RCC_DeInit();
  for (int i = 0; i < 8; i++) { NVIC->ICER[i] = 0xFFFFFFFF; NVIC->ICPR[i] = 0xFFFFFFFF; }
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
  __set_MSP(*(volatile uint32_t *)sysmem);
  __enable_irq();
  void (*boot)(void) = (void (*)(void))(*(volatile uint32_t *)(sysmem + 4));
  boot();
  while (1) {}
}

static void GPIO_Init(void);
static void I2C_Bus_Init(void);
static void i2c_setup(I2C_HandleTypeDef *h, I2C_TypeDef *inst);

/* ---------- USB serial print ---------- */
static void usb_print(const char *fmt, ...)
{
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof buf - 1) n = sizeof buf - 1;
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
  uint32_t t0 = HAL_GetTick();
  while (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_BUSY) {
    if (HAL_GetTick() - t0 > 20) return; /* host port not open: drop the line */
  }
}

/* ---------- BMI270 I2C access ---------- */
static uint16_t g_addr; /* 7-bit address << 1, found by probing 0x68 / 0x69 */

static int bmi_read(uint8_t reg, uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Read(g_bus, g_addr, reg, I2C_MEMADD_SIZE_8BIT, data, len, 20) == HAL_OK ? 0 : -1;
}

static uint8_t bmi_read8(uint8_t reg) { uint8_t v = 0xFF; bmi_read(reg, &v, 1); return v; }

static int bmi_write(uint8_t reg, const uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Write(g_bus, g_addr, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 100) == HAL_OK ? 0 : -1;
}

static void bmi_write8(uint8_t reg, uint8_t v)
{
  bmi_write(reg, &v, 1);
  HAL_Delay(1); /* >450 us between writes while in low-power mode */
}

/* ---------- Bus diagnostics and recovery ---------- */
typedef struct { GPIO_TypeDef *scl_port; uint16_t scl; GPIO_TypeDef *sda_port; uint16_t sda; uint8_t af; } i2c_pins_t;
static const i2c_pins_t g_pins[2] = {
  { GPIOA, GPIO_PIN_15, GPIOB, GPIO_PIN_7, GPIO_AF4_I2C1 },  /* I2C1: SCL PA15, SDA PB7 */
  { GPIOA, GPIO_PIN_9,  GPIOA, GPIO_PIN_8, GPIO_AF4_I2C2 },  /* I2C2: SCL PA9,  SDA PA8 */
};
static uint8_t g_lines[2]; /* bit0 = SCL pulled high externally, bit1 = SDA pulled high externally */

static void pin_mode(GPIO_TypeDef *port, uint16_t pin, uint32_t mode, uint32_t pull, uint8_t af)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = pin; g.Mode = mode; g.Pull = pull; g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

static void short_delay(void) { for (volatile int i = 0; i < 400; i++) {} } /* ~5 us at 144 MHz */

/* With the MCU's own weak pull-DOWN on, a line only reads high if the breakout's pull-up resistor
 * is connected AND the breakout is powered. Then clock out a stuck slave (9 SCL pulses + STOP). */
static void bus_check_and_recover(int b, I2C_HandleTypeDef *h, I2C_TypeDef *inst)
{
  const i2c_pins_t *p = &g_pins[b];
  HAL_I2C_DeInit(h);

  pin_mode(p->scl_port, p->scl, GPIO_MODE_INPUT, GPIO_PULLDOWN, 0);
  pin_mode(p->sda_port, p->sda, GPIO_MODE_INPUT, GPIO_PULLDOWN, 0);
  HAL_Delay(2);
  g_lines[b] = (uint8_t)((HAL_GPIO_ReadPin(p->scl_port, p->scl) == GPIO_PIN_SET ? 1 : 0) |
                         (HAL_GPIO_ReadPin(p->sda_port, p->sda) == GPIO_PIN_SET ? 2 : 0));

  /* Bus recovery: release SDA, toggle SCL 9 times, then generate a STOP. */
  HAL_GPIO_WritePin(p->scl_port, p->scl, GPIO_PIN_SET);
  HAL_GPIO_WritePin(p->sda_port, p->sda, GPIO_PIN_SET);
  pin_mode(p->scl_port, p->scl, GPIO_MODE_OUTPUT_OD, GPIO_PULLUP, 0);
  pin_mode(p->sda_port, p->sda, GPIO_MODE_OUTPUT_OD, GPIO_PULLUP, 0);
  for (int i = 0; i < 9; i++) {
    HAL_GPIO_WritePin(p->scl_port, p->scl, GPIO_PIN_RESET); short_delay();
    HAL_GPIO_WritePin(p->scl_port, p->scl, GPIO_PIN_SET);   short_delay();
  }
  HAL_GPIO_WritePin(p->sda_port, p->sda, GPIO_PIN_RESET); short_delay();
  HAL_GPIO_WritePin(p->scl_port, p->scl, GPIO_PIN_SET);   short_delay();
  HAL_GPIO_WritePin(p->sda_port, p->sda, GPIO_PIN_SET);   short_delay();

  /* Back to I2C alternate function (internal pull-ups on as a weak fallback). */
  pin_mode(p->scl_port, p->scl, GPIO_MODE_AF_OD, GPIO_PULLUP, p->af);
  pin_mode(p->sda_port, p->sda, GPIO_MODE_AF_OD, GPIO_PULLUP, p->af);
  i2c_setup(h, inst);
}

/* Count every device answering on the bus (diagnostic) and pick the BMI270 address. */
static uint8_t g_bus_devices;
/* Look for the BMI270 at 0x68 / 0x69 on I2C1 (PA15/PB7) first, then I2C2 (PA9/PA8). */
static int bmi_probe(void)
{
  I2C_HandleTypeDef *buses[2] = { &hi2c1, &hi2c2 };
  I2C_TypeDef *inst[2] = { I2C1, I2C2 };
  g_bus_devices = 0; g_addr = 0; g_bus_num = 0;
  for (int b = 0; b < 2; b++) {
    bus_check_and_recover(b, buses[b], inst[b]);
    for (uint16_t a = 0x08; a < 0x78; a++)
      if (HAL_I2C_IsDeviceReady(buses[b], a << 1, 1, 2) == HAL_OK) g_bus_devices++;
    for (uint16_t a = 0x68; a <= 0x69; a++) {
      if (HAL_I2C_IsDeviceReady(buses[b], a << 1, 2, 5) == HAL_OK) {
        g_bus = buses[b]; g_addr = a << 1; g_bus_num = (uint8_t)(b + 1);
        return a;
      }
    }
  }
  return 0;
}

static int bmi270_init(void)
{
  g_chip_id = g_init_status = g_err = 0;

  if (!bmi_probe()) return -1;     /* nothing at 0x68 or 0x69 */
  g_chip_id = bmi_read8(REG_CHIP_ID);
  if (g_chip_id != BMI270_CHIP_ID) return -1;

  bmi_write8(REG_CMD, 0xB6);       /* soft reset */
  HAL_Delay(5);

  bmi_write8(REG_PWR_CONF, 0x00);  /* disable advanced power save for config upload */
  HAL_Delay(1);
  bmi_write8(REG_INIT_CTRL, 0x00); /* prepare config load */

  /* Upload config in 64-byte chunks, INIT_ADDR is in 16-bit words */
  const uint16_t chunk = 64;
  for (uint32_t off = 0; off < bmi270_config_file_size; off += chunk) {
    uint16_t words = (uint16_t)(off / 2);
    uint8_t addr[2] = { (uint8_t)(words & 0x0F), (uint8_t)(words >> 4) };
    bmi_write(REG_INIT_ADDR_0, addr, 2);
    bmi_write(REG_INIT_DATA, &bmi270_config_file[off], chunk);
  }

  bmi_write8(REG_INIT_CTRL, 0x01); /* config load complete */
  HAL_Delay(25);
  g_init_status = bmi_read8(REG_INTERNAL_STATUS);
  g_err = bmi_read8(REG_ERR_REG);
  if ((g_init_status & 0x0F) != 0x01) return -2;

  bmi_write8(REG_PWR_CTRL, 0x0E);  /* enable accel, gyro, temp */
  bmi_write8(REG_ACC_CONF, 0xA8);  /* 100 Hz ODR, normal filter, performance mode */
  bmi_write8(REG_ACC_RANGE, 0x02); /* +-8 g  -> 4096 LSB/g */
  bmi_write8(REG_GYR_CONF, 0xE9);  /* 200 Hz ODR, normal filter, performance mode */
  bmi_write8(REG_GYR_RANGE, 0x00); /* +-2000 dps -> 16.4 LSB/dps */
  bmi_write8(REG_PWR_CONF, 0x02);  /* fifo_self_wakeup on, adv power save off */
  HAL_Delay(50);
  return 0;
}

static int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  GPIO_Init();
  I2C_Bus_Init();
  MX_USB_Device_Init();
  HAL_Delay(1500); /* give the host time to enumerate the COM port */

  int rc = bmi270_init();
  g_sensor_ok = (rc == 0);

  uint32_t last_status = 0, last_sample = 0, last_led = 0, last_retry = HAL_GetTick();
  while (1) {
    uint32_t now = HAL_GetTick();

    if (now - last_led >= (g_sensor_ok ? 500u : 100u)) {
      last_led = now;
      HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }

    if (g_enter_bootloader) jump_to_bootloader();

    if (!g_sensor_ok && now - last_status >= 500) {
      last_status = now;
      /* plottable failure line: addr should be 104/105 (0x68/0x69), chip_id 36 (0x24), init_status 1.
       * pa15_pb7_lines / pa9_pa8_lines: 3 = both lines pulled up by a powered breakout, 0 = nothing there. */
      usb_print("bmi270_fail_bus:%u,i2c_addr:%u,chip_id:%u,init_status:%u,devices_on_bus:%u,"
                "pa15_pb7_lines:%u,pa9_pa8_lines:%u\r\n",
                g_bus_num, (unsigned)(g_addr >> 1), g_chip_id, g_init_status, g_bus_devices,
                g_lines[0], g_lines[1]);
    }

    if (!g_sensor_ok) {
      if (now - last_retry >= 3000) { /* keep retrying so wiring fixes are picked up live */
        last_retry = now;
        g_sensor_ok = (bmi270_init() == 0);
      }
      continue;
    }

    if (now - last_sample >= 20) { /* 50 Hz print */
      last_sample = now;
      uint8_t d[12];
      if (bmi_read(REG_DATA_ACC_X, d, 12) != 0) { /* sensor lost: go back to retry/diagnostic mode */
        g_sensor_ok = 0;
        last_retry = now;
        continue;
      }
      int16_t ax = le16(d), ay = le16(d + 2), az = le16(d + 4);
      int16_t gx = le16(d + 6), gy = le16(d + 8), gz = le16(d + 10);
      /* Arduino Serial Plotter format. accel in mg (4096 LSB/g), gyro in dps (16.4 LSB/dps) */
      usb_print("ax_mg:%ld,ay_mg:%ld,az_mg:%ld,gx_dps:%ld,gy_dps:%ld,gz_dps:%ld\r\n",
                (long)ax * 1000 / 4096, (long)ay * 1000 / 4096, (long)az * 1000 / 4096,
                (long)gx * 10 / 164, (long)gy * 10 / 164, (long)gz * 10 / 164);
    }
  }
}

/* 144 MHz from HSI16 (no crystal needed). USB runs from HSI48 + CRS (see usb_device.c). */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  osc.PLL.PLLM = RCC_PLLM_DIV4;   /* 4 MHz */
  osc.PLL.PLLN = 72;              /* 288 MHz VCO */
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = RCC_PLLQ_DIV2;
  osc.PLL.PLLR = RCC_PLLR_DIV2;   /* 144 MHz */
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  g.Pin = LED_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_PORT, &g);
}

static void i2c_setup(I2C_HandleTypeDef *h, I2C_TypeDef *inst)
{
  h->Instance = inst;
  h->Init.Timing = 0x10320309;  /* 16 MHz kernel clock (HSI), fast mode ~400 kHz */
  h->Init.OwnAddress1 = 0;
  h->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  h->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  h->Init.OwnAddress2 = 0;
  h->Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  h->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  h->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(h) != HAL_OK) Error_Handler();
  HAL_I2CEx_ConfigAnalogFilter(h, I2C_ANALOGFILTER_ENABLE);
}

/* I2C1: SCL PA15, SDA PB7.  I2C2: SCL PA9, SDA PA8.  Both AF4, both clocked from HSI16. */
static void I2C_Bus_Init(void)
{
  GPIO_InitTypeDef g = {0};
  RCC_PeriphCLKInitTypeDef pclk = {0};
  pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_I2C2;
  pclk.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  pclk.I2c2ClockSelection = RCC_I2C2CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) Error_Handler();

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();
  __HAL_RCC_I2C2_CLK_ENABLE();
  g.Mode = GPIO_MODE_AF_OD;
  g.Pull = GPIO_PULLUP;            /* weak backup; breakout normally has its own pull-ups */
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  g.Alternate = GPIO_AF4_I2C1;
  g.Pin = GPIO_PIN_15; HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_7;  HAL_GPIO_Init(GPIOB, &g);
  g.Alternate = GPIO_AF4_I2C2;
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9; HAL_GPIO_Init(GPIOA, &g);

  i2c_setup(&hi2c1, I2C1);
  i2c_setup(&hi2c2, I2C2);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
