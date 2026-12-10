/*
 * Pin map for the WeAct STM32G431CBU6 core board. Matches docs/WIRING.md exactly.
 *
 *  Function            Pin    Peripheral / AF
 *  ------------------  -----  ----------------------------
 *  Motor 1 (rear  R)   PA0    TIM2_CH1  AF1
 *  Motor 2 (front R)   PA1    TIM2_CH2  AF1
 *  Motor 3 (rear  L)   PA2    TIM2_CH3  AF1
 *  Motor 4 (front L)   PA3    TIM2_CH4  AF1
 *  BMI270 SCL (default) PA15  I2C1_SCL  AF4
 *  BMI270 SDA (default) PB7   I2C1_SDA  AF4
 *  (SPI option) CS     PA4    GPIO out
 *  (SPI option) SCK    PA5    SPI1_SCK  AF5
 *  (SPI option) MISO   PA6    SPI1_MISO AF5
 *  (SPI option) MOSI   PA7    SPI1_MOSI AF5
 *  (SPI option) INT1   PB0    GPIO in (reserved, polled today)
 *  VBAT sense          PB1    ADC1_IN12
 *  nRF24 IRQ           PB10   GPIO in (reserved, polled today)
 *  nRF24 CE            PB11   GPIO out
 *  nRF24 CSN           PB12   GPIO out
 *  nRF24 SCK           PB13   SPI2_SCK  AF5
 *  nRF24 MISO          PB14   SPI2_MISO AF5
 *  nRF24 MOSI          PB15   SPI2_MOSI AF5
 *  Buzzer (optional)   PB6    GPIO out (via NPN transistor)
 *  LED (on board)      PC6
 *  USB                 PA11/PA12
 *  SWD                 PA13/PA14
 */
#ifndef BOARD_H
#define BOARD_H
#include "stm32g4xx_hal.h"

#define LED_PORT      GPIOC
#define LED_PIN       GPIO_PIN_6

#define IMU_CS_PORT   GPIOA
#define IMU_CS_PIN    GPIO_PIN_4
#define IMU_INT_PORT  GPIOB
#define IMU_INT_PIN   GPIO_PIN_0

#define NRF_CE_PORT   GPIOB
#define NRF_CE_PIN    GPIO_PIN_11
#define NRF_CSN_PORT  GPIOB
#define NRF_CSN_PIN   GPIO_PIN_12
#define NRF_IRQ_PORT  GPIOB
#define NRF_IRQ_PIN   GPIO_PIN_10

#define KEY_PORT      GPIOC          /* on-board user button, pressed = high */
#define KEY_PIN       GPIO_PIN_13

#define BUZZER_PORT   GPIOB
#define BUZZER_PIN    GPIO_PIN_6

extern SPI_HandleTypeDef hspi1, hspi2;
extern I2C_HandleTypeDef hi2c1;
extern ADC_HandleTypeDef hadc1;

void board_init(void);          /* clocks are set by SystemClock_Config(); this does GPIO, SPI, ADC */
uint32_t micros(void);          /* DWT cycle counter based */
void led(int on);
void buzzer(int on);

#endif
