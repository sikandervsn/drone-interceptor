#ifndef NRF24_H
#define NRF24_H
#include <stdint.h>

/* PRX with ack payloads, settings from protocol.h. Returns 0 if the chip answered. */
int nrf24_init(void);
/* Copies one received payload (if any) into buf, returns its length, 0 if nothing waiting. */
int nrf24_poll(uint8_t *buf, uint8_t max_len);
/* Queue a payload to be sent back inside the next auto-ack. Dropped if the TX FIFO is full. */
void nrf24_queue_ack(const void *data, uint8_t len);

#endif
