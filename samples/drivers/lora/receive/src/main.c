/*
 * Copyright (c) 2019 Manivannan Sadhasivam
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/lora.h>
#include <errno.h>
#include <zephyr/sys/util.h>
#include <zephyr/kernel.h>
/* LED control (optional) - use GPIO directly to avoid generating
 * compile-time device symbols from DT alias macros that can cause
 * linker undefined references on some setups. */
#ifdef CONFIG_LED
#include <zephyr/drivers/gpio.h>
#endif

#define DEFAULT_RADIO_NODE DT_ALIAS(lora0)

#define MAX_DATA_LEN 255

#define LOG_LEVEL CONFIG_LOG_DEFAULT_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(lora_receive);

/* Global LED state: keep blue LED on, flash red LED on packet */
#ifdef CONFIG_LED
static const struct device *g_led_blue_port;
static const struct device *g_led_red_port;
static uint32_t g_led_blue_pin = 5; /* from board DTS: gpio1, pin 5 */
static uint32_t g_led_red_pin = 19; /* from board DTS: gpio0, pin 19 */
static int g_led_blue_active_low = 1;
static int g_led_red_active_low = 1;
static struct k_timer g_red_timer;

static void red_timer_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	if (g_led_red_port && device_is_ready(g_led_red_port)) {
		/* turn red LED off (respect active-low) */
		gpio_pin_set(g_led_red_port, g_led_red_pin,
					 g_led_red_active_low ? 1 : 0);
	}
}
#endif

void lora_receive_cb(const struct device *dev, uint8_t *data, uint16_t size,
		     int16_t rssi, int8_t snr, void *user_data)
{
	static int cnt;

	ARG_UNUSED(dev);
	ARG_UNUSED(size);
	ARG_UNUSED(user_data);

	LOG_INF("LoRa RX RSSI: %d dBm, SNR: %d dB", rssi, snr);
	LOG_HEXDUMP_INF(data, size, "LoRa RX payload");

	/* Turn on red LED for 200 ms */
#ifdef CONFIG_LED
	if (g_led_red_port && device_is_ready(g_led_red_port)) {
		/* active-low: write 0 to turn on */
		gpio_pin_set(g_led_red_port, g_led_red_pin,
					 g_led_red_active_low ? 0 : 1);
		/* start/reset timer to turn it off after 200ms */
		k_timer_start(&g_red_timer, K_MSEC(200), K_NO_WAIT);
	}
#endif

	/* Stop receiving after 10 packets */
	if (++cnt == 10) {
		LOG_INF("Stopping packet receptions");
		lora_recv_async(dev, NULL, NULL);
	}
}

int main(void)
{
	const struct device *const lora_dev = DEVICE_DT_GET_OR_NULL(DEFAULT_RADIO_NODE);
#ifdef CONFIG_LED
	/* We'll obtain LED devices at runtime below using device_get_binding()
	 * guarded by DT_NODE_HAS_STATUS so we don't emit compile-time device
	 * symbols that can lead to linker undefined references. */
#endif
	struct lora_modem_config config;
	int ret, len;
	uint8_t data[MAX_DATA_LEN] = {0};
	int16_t rssi;
	int8_t snr;

	if (lora_dev == NULL || !device_is_ready(lora_dev)) {
		LOG_ERR("No LoRa radio device found or device not ready");
		return 0;
	}

	/* Initialize LEDs (board must provide led0/led1 aliases) */
#ifdef CONFIG_LED
	g_led_blue_port = NULL;
	g_led_red_port = NULL;

	/* Try binding GPIO ports by name. These names are the common
	 * labels for the SoC GPIO controllers and match the board DTS nodelabels
	 * (gpio0 -> "GPIO_0", gpio1 -> "GPIO_1"). Fall back to NULL if not
	 * found. */
	g_led_blue_port = device_get_binding("GPIO_1");
	if (g_led_blue_port == NULL) {
		g_led_blue_port = device_get_binding("GPIO_1");
	}
	g_led_red_port = device_get_binding("GPIO_0");

	/* Configure pins if ports are present */
	if (g_led_blue_port && device_is_ready(g_led_blue_port)) {
		gpio_pin_configure(g_led_blue_port, g_led_blue_pin, GPIO_OUTPUT_INACTIVE);
		/* active-low on this board: set low to turn on */
		gpio_pin_set(g_led_blue_port, g_led_blue_pin, g_led_blue_active_low ? 0 : 1);
	} else {
		LOG_WRN("Blue LED GPIO port not ready or not present");
	}

	if (g_led_red_port && device_is_ready(g_led_red_port)) {
		gpio_pin_configure(g_led_red_port, g_led_red_pin, GPIO_OUTPUT_INACTIVE);
	} else {
		LOG_WRN("Red LED GPIO port not ready or not present");
	}

	/* Initialize timer used to turn the red LED off after a short flash */
	k_timer_init(&g_red_timer, red_timer_expiry, NULL);
#endif

	config.frequency = 915000000;
	config.bandwidth = BW_125_KHZ;
	config.datarate = SF_7;
	config.preamble_len = 8;
	config.coding_rate = CR_4_5;
	config.iq_inverted = false;
	config.public_network = true;
	/* Lower TX power more to reduce PA/antenna issues during testing */
	config.tx_power = 8;
	config.tx = false;

	ret = lora_config(lora_dev, &config);
	if (ret < 0) {
		LOG_ERR("LoRa config failed");
		return 0;
	}

	/* Receive 4 packets synchronously */
	LOG_INF("Synchronous reception");
	for (int i = 0; i < 4; i++) {
		/* Block until data arrives */
		len = lora_recv(lora_dev, data, MAX_DATA_LEN, K_FOREVER,
				&rssi, &snr);
		if (len < 0) {
			LOG_ERR("LoRa receive failed");
			return 0;
		}

		LOG_INF("LoRa RX RSSI: %d dBm, SNR: %d dB", rssi, snr);
		LOG_HEXDUMP_INF(data, len, "LoRa RX payload");
	}

	/* Enable asynchronous reception */
	LOG_INF("Asynchronous reception");
	lora_recv_async(lora_dev, lora_receive_cb, NULL);
	k_sleep(K_FOREVER);
	return 0;
}
