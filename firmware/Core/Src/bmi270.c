/*
 * BMI270 driver: SPI1 (default) or I2C1, selected by IMU_USE_SPI in config.h.
 * Gyro 1600 Hz ODR +-2000 dps, accel 1600 Hz ODR +-16 g (high range so motor vibration never clips).
 */
#include "bmi270.h"
#include "bmi270_config.h"
#include "board.h"
#include "config.h"

#define REG_CHIP_ID         0x00
#define REG_ERR_REG         0x02
#define REG_DATA_ACC_X      0x0C
#define REG_INTERNAL_STATUS 0x21
#define REG_ACC_CONF        0x40
#define REG_ACC_RANGE       0x41
#define REG_GYR_CONF        0x42
#define REG_GYR_RANGE       0x43
#define REG_INIT_CTRL       0x59
#define REG_INIT_ADDR_0     0x5B
#define REG_INIT_DATA       0x5E
#define REG_PWR_CONF        0x7C
#define REG_PWR_CTRL        0x7D
#define REG_CMD             0x7E
#define CHIP_ID_BMI270      0x24

#define ACC_LSB_PER_G       2048.0f   /* +-16 g */
#define GYR_LSB_PER_DPS     16.384f   /* +-2000 dps */

static const char *g_err = "not started";

/* ---------------- bus layer ---------------- */
#if IMU_USE_SPI
static inline void cs(int level) { HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET); }

static int bus_read(uint8_t reg, uint8_t *data, uint16_t len)
{
  uint8_t tx = reg | 0x80, dummy;
  cs(0);
  int ok = HAL_SPI_Transmit(&hspi1, &tx, 1, 2) == HAL_OK &&
           HAL_SPI_Receive(&hspi1, &dummy, 1, 2) == HAL_OK &&   /* BMI270 SPI sends one dummy byte first */
           HAL_SPI_Receive(&hspi1, data, len, 5) == HAL_OK;
  cs(1);
  return ok ? 0 : -1;
}

static int bus_write(uint8_t reg, const uint8_t *data, uint16_t len)
{
  uint8_t tx = reg & 0x7F;
  cs(0);
  int ok = HAL_SPI_Transmit(&hspi1, &tx, 1, 2) == HAL_OK &&
           HAL_SPI_Transmit(&hspi1, (uint8_t *)data, len, 50) == HAL_OK;
  cs(1);
  return ok ? 0 : -1;
}

static int bus_probe(void)
{
  uint8_t id;
  bus_read(REG_CHIP_ID, &id, 1);   /* first access after power-up: the CS edge switches the chip to SPI */
  HAL_Delay(1);
  return 0;
}
#else
static uint16_t g_addr = 0x68 << 1;

static int bus_read(uint8_t reg, uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, g_addr, reg, I2C_MEMADD_SIZE_8BIT, data, len, 5) == HAL_OK ? 0 : -1;
}

static int bus_write(uint8_t reg, const uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Write(&hi2c1, g_addr, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 50) == HAL_OK ? 0 : -1;
}

static int bus_probe(void)
{
  for (uint16_t a = 0x68; a <= 0x69; a++)
    if (HAL_I2C_IsDeviceReady(&hi2c1, a << 1, 2, 5) == HAL_OK) { g_addr = a << 1; return 0; }
  return -1;
}
#endif

static uint8_t read8(uint8_t reg) { uint8_t v = 0xFF; bus_read(reg, &v, 1); return v; }
static void write8(uint8_t reg, uint8_t v) { bus_write(reg, &v, 1); HAL_Delay(1); }

/* ---------------- public ---------------- */
int bmi270_init(void)
{
  if (bus_probe() != 0) { g_err = "no device at 0x68/0x69"; return -1; }
  if (read8(REG_CHIP_ID) != CHIP_ID_BMI270) { g_err = "wrong CHIP_ID (expect 0x24)"; return -1; }

  write8(REG_CMD, 0xB6);              /* soft reset */
  HAL_Delay(5);
  bus_probe();                        /* reset puts the interface back in I2C mode: re-select SPI */

  write8(REG_PWR_CONF, 0x00);         /* advanced power save off for the config upload */
  write8(REG_INIT_CTRL, 0x00);
  const uint16_t chunk = 64;
  for (uint32_t off = 0; off < bmi270_config_file_size; off += chunk) {
    uint16_t words = (uint16_t)(off / 2);
    uint8_t addr[2] = { (uint8_t)(words & 0x0F), (uint8_t)(words >> 4) };
    bus_write(REG_INIT_ADDR_0, addr, 2);
    bus_write(REG_INIT_DATA, &bmi270_config_file[off], chunk);
  }
  write8(REG_INIT_CTRL, 0x01);
  HAL_Delay(25);
  if ((read8(REG_INTERNAL_STATUS) & 0x0F) != 0x01) { g_err = "config upload failed (INTERNAL_STATUS)"; return -2; }

  write8(REG_PWR_CTRL, 0x0E);         /* accel + gyro + temp on */
  write8(REG_ACC_CONF, 0xAC);         /* 1600 Hz, normal BW, performance mode */
  write8(REG_ACC_RANGE, 0x03);        /* +-16 g */
  write8(REG_GYR_CONF, 0xEC);         /* 1600 Hz, normal BW, noise+filter performance */
  write8(REG_GYR_RANGE, 0x00);        /* +-2000 dps */
  write8(REG_PWR_CONF, 0x02);
  HAL_Delay(50);
  g_err = "ok";
  return 0;
}

int bmi270_read(imu_raw_t *out)
{
  uint8_t d[12];
  if (bus_read(REG_DATA_ACC_X, d, 12) != 0) { g_err = "bus read failed"; return -1; }
  for (int i = 0; i < 3; i++) {
    int16_t a = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
    int16_t g = (int16_t)(d[6 + 2 * i] | (d[6 + 2 * i + 1] << 8));
    out->acc_g[i] = a / ACC_LSB_PER_G;
    out->gyro_dps[i] = g / GYR_LSB_PER_DPS;
  }
  return 0;
}

const char *bmi270_last_error(void) { return g_err; }
