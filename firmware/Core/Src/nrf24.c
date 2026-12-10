/*
 * Minimal nRF24L01+ driver (PRX side). Register-level, polled.
 * Must match the RF24 library settings used by groundstation.ino.
 */
#include "nrf24.h"
#include "board.h"
#include "protocol.h"
#include <string.h>

#define R_REGISTER   0x00
#define W_REGISTER   0x20
#define R_RX_PAYLOAD 0x61
#define FLUSH_TX     0xE1
#define FLUSH_RX     0xE2
#define R_RX_PL_WID  0x60
#define W_ACK_PAYLOAD 0xA8   /* | pipe */
#define NOP_CMD      0xFF

#define CONFIG       0x00
#define EN_AA        0x01
#define EN_RXADDR    0x02
#define SETUP_AW     0x03
#define SETUP_RETR   0x04
#define RF_CH        0x05
#define RF_SETUP     0x06
#define STATUS       0x07
#define RX_ADDR_P0   0x0A
#define RX_ADDR_P1   0x0B
#define FIFO_STATUS  0x17
#define DYNPD        0x1C
#define FEATURE      0x1D

#define PIPE         1

static inline void csn(int l) { HAL_GPIO_WritePin(NRF_CSN_PORT, NRF_CSN_PIN, l ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static inline void ce(int l)  { HAL_GPIO_WritePin(NRF_CE_PORT, NRF_CE_PIN, l ? GPIO_PIN_SET : GPIO_PIN_RESET); }

static uint8_t xfer(uint8_t b)
{
  uint8_t r = 0;
  HAL_SPI_TransmitReceive(&hspi2, &b, &r, 1, 2);
  return r;
}

static uint8_t cmd(uint8_t c)
{
  csn(0); uint8_t s = xfer(c); csn(1);
  return s;
}

static void wreg(uint8_t reg, uint8_t v)
{
  csn(0); xfer(W_REGISTER | reg); xfer(v); csn(1);
}

static uint8_t rreg(uint8_t reg)
{
  csn(0); xfer(R_REGISTER | reg); uint8_t v = xfer(NOP_CMD); csn(1);
  return v;
}

static void wbuf(uint8_t c, const uint8_t *d, uint8_t n)
{
  csn(0); xfer(c); for (uint8_t i = 0; i < n; i++) xfer(d[i]); csn(1);
}

int nrf24_init(void)
{
  ce(0);
  HAL_Delay(5);
  wreg(CONFIG, 0x0C);                  /* CRC on, 2-byte CRC, powered down */
  wreg(SETUP_RETR, 0x53);              /* only used when we transmit; harmless as PRX */
  if (rreg(SETUP_RETR) != 0x53) return -1;   /* chip not answering: check wiring/power */

  wreg(SETUP_AW, 0x03);                /* 5-byte addresses */
  wreg(RF_CH, RADIO_CHANNEL);
  wreg(RF_SETUP, 0x26);                /* 250 kbps (RF_DR_LOW), 0 dBm before the PA */
  wreg(EN_AA, 0x03);                   /* auto-ack on pipe 0 and 1 */
  wreg(EN_RXADDR, 1 << PIPE);
  wreg(FEATURE, 0x06);                 /* EN_DPL | EN_ACK_PAY */
  wreg(DYNPD, 0x03);
  wbuf(W_REGISTER | RX_ADDR_P1, (const uint8_t *)RADIO_ADDR, RADIO_ADDR_LEN);
  cmd(FLUSH_RX);
  cmd(FLUSH_TX);
  wreg(STATUS, 0x70);                  /* clear IRQ flags */
  wreg(CONFIG, 0x0F);                  /* PWR_UP | PRIM_RX | CRC16 */
  HAL_Delay(3);
  ce(1);                               /* start listening */
  return 0;
}

int nrf24_poll(uint8_t *buf, uint8_t max_len)
{
  if (rreg(FIFO_STATUS) & 0x01) return 0;   /* RX_EMPTY */
  csn(0); xfer(R_RX_PL_WID); uint8_t n = xfer(NOP_CMD); csn(1);
  if (n == 0 || n > 32) { cmd(FLUSH_RX); wreg(STATUS, 0x40); return 0; }
  csn(0);
  xfer(R_RX_PAYLOAD);
  for (uint8_t i = 0; i < n; i++) {
    uint8_t b = xfer(NOP_CMD);
    if (i < max_len) buf[i] = b;
  }
  csn(1);
  wreg(STATUS, 0x40);                  /* clear RX_DR */
  return n > max_len ? max_len : n;
}

void nrf24_queue_ack(const void *data, uint8_t len)
{
  if (rreg(FIFO_STATUS) & 0x20) return;     /* TX_FULL: keep the older ones, drop this */
  wbuf(W_ACK_PAYLOAD | PIPE, (const uint8_t *)data, len);
}
