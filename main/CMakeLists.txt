# SPDX-FileCopyrightText: 2027 Nicolai Electronics
# SPDX-License-Identifier: MIT

idf_component_register(
	SRCS
		"main.c"
		"gfx.c"
		"ui.c"
		"capture.c"
		"siggen.c"
		"console.c"
		"settings.c"
		"storage.c"
		"decoder.c"
		"dec_uart.c"
		"dec_i2c.c"
		"dec_spi.c"
		"summary.c"
		"view.c"
		"widgets.c"
		"srzip.c"
		"status_led.c"
	PRIV_REQUIRES
		esp_lcd
		fatfs
		vfs
		nvs_flash
		esp_timer
		esp_mm
		esp_driver_gpio
		esp_driver_parlio
		esp_driver_uart
		esp_driver_spi
		esp_driver_ledc
		esp_driver_usb_serial_jtag
		esp_rom
		badge-bsp
	INCLUDE_DIRS
		"."
)

idf_build_set_property(COMPILE_OPTIONS "-Wno-error=unused-variable" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-Wno-error=unused-const-variable" APPEND)

# snprintf() truncation of display strings is intentional
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format-truncation)
