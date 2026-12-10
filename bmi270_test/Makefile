# Build: make   (uses STM32CubeIDE's bundled arm-none-eabi-gcc and make)
TARGET  = bmi270_test
CUBE   ?= C:/Users/ASUS/STM32Cube/Repository/STM32Cube_FW_G4_V1.6.3
HAL     = $(CUBE)/Drivers/STM32G4xx_HAL_Driver
USBLIB  = $(CUBE)/Middlewares/ST/STM32_USB_Device_Library
PREFIX  = arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size
BUILD   = build

C_SRC = Core/Src/main.c Core/Src/stm32g4xx_it.c Core/Src/system_stm32g4xx.c Core/Src/bmi270_config.c \
  USB/usb_device.c USB/usbd_conf.c USB/usbd_desc.c USB/usbd_cdc_if.c \
  $(USBLIB)/Core/Src/usbd_core.c $(USBLIB)/Core/Src/usbd_ctlreq.c $(USBLIB)/Core/Src/usbd_ioreq.c \
  $(USBLIB)/Class/CDC/Src/usbd_cdc.c \
  $(addprefix $(HAL)/Src/stm32g4xx_, hal.c hal_rcc.c hal_rcc_ex.c hal_gpio.c hal_cortex.c hal_pwr.c \
    hal_pwr_ex.c hal_pcd.c hal_pcd_ex.c ll_usb.c hal_spi.c hal_spi_ex.c hal_i2c.c hal_i2c_ex.c hal_dma.c hal_flash.c hal_flash_ex.c hal_exti.c)
ASM_SRC = Core/Src/startup_stm32g431xx.s

INC = -ICore/Inc -IUSB -I$(HAL)/Inc -I$(CUBE)/Drivers/CMSIS/Device/ST/STM32G4xx/Include \
  -I$(CUBE)/Drivers/CMSIS/Include -I$(USBLIB)/Core/Inc -I$(USBLIB)/Class/CDC/Inc
MCU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(MCU) -DUSE_HAL_DRIVER -DSTM32G431xx $(INC) -Os -g -Wall -ffunction-sections -fdata-sections -std=gnu11
LDFLAGS = $(MCU) -TSTM32G431CBUX_FLASH.ld -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

OBJS = $(addprefix $(BUILD)/,$(notdir $(C_SRC:.c=.o)) $(notdir $(ASM_SRC:.s=.o)))
vpath %.c $(sort $(dir $(C_SRC)))
vpath %.s $(sort $(dir $(ASM_SRC)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin

$(BUILD):
	mkdir -p $(BUILD)
$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) -c $(CFLAGS) $< -o $@
$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) -c $(MCU) $< -o $@
$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@
$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@
clean:
	rm -rf $(BUILD)
.PHONY: all clean
