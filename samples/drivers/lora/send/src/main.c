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
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/gpio.h>
#define DEFAULT_RADIO_NODE DT_ALIAS(lora0)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(DEFAULT_RADIO_NODE),
	     "No default LoRa radio specified in DT");
#define MAX_DATA_LEN 10
#include <zephyr/sys/printk.h>
char data[MAX_DATA_LEN] = {'h', 'e', 'l', 'l', 'o', 'w', 'o', 'r', 'l', 'd'};

int main(void)
{
	printk("1\n");
	printk("[%u] APP: boot\n", (uint32_t)k_uptime_get_32());
	const struct gpio_dt_spec dio1 = GPIO_DT_SPEC_GET(DEFAULT_RADIO_NODE, dio1_gpios);
	if (device_is_ready(dio1.port)) {
		int v = gpio_pin_get_dt(&dio1);
		printk("APP: initial DIO1 direct read: %d (port=%s pin=%d)\n", v, dio1.port->name, dio1.pin);
	} else {
		printk("APP: DIO1 GPIO port not ready\n");
	}
	const struct device *const lora_dev = DEVICE_DT_GET(DEFAULT_RADIO_NODE);
	struct lora_modem_config config;
	int ret;
	printk("2\n");
	if (!device_is_ready(lora_dev)) {
	printk("%s Device not ready\n", lora_dev->name);
		return 0;
	}
	printk("3\n");
	config.frequency = 915000000;
	config.bandwidth = BW_125_KHZ;
	config.datarate = SF_10;
	config.preamble_len = 8;
	config.coding_rate = CR_4_5;
	config.iq_inverted = false;
	config.public_network = true;
	config.tx_power = 22;
	config.tx = true;
	printk("4\n");
	ret = lora_config(lora_dev, &config);
	if (ret < 0) {
		printk("LoRa config failed\n");
		return 0;
	}
	printk("5\n");
	/* Use async send with a pollable signal so we can detect completion */
	struct k_poll_signal async_sig;
	k_poll_signal_init(&async_sig);

	while (1) {
	printk("[%u] starting async send\n", (uint32_t)k_uptime_get_32());

        if (device_is_ready(dio1.port)) {
			int v = gpio_pin_get_dt(&dio1);
			printk("[%u] APP: DIO1 before send: %d\n", (uint32_t)k_uptime_get_32(), v);
        }

		k_poll_signal_reset(&async_sig);
		ret = lora_send_async(lora_dev, data, MAX_DATA_LEN, &async_sig);
		if (ret < 0) {
			printk("lora_send_async failed: %d\n", ret);
			return 0;
		}

		/* wait for completion (5s timeout) */
		struct k_poll_event ev = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
														  K_POLL_MODE_NOTIFY_ONLY,
														  &async_sig);
		int rc = k_poll(&ev, 1, K_MSEC(5000));
		if (rc != 0) {
			printk("[%u] k_poll failed: %d\n", (uint32_t)k_uptime_get_32(), rc);
		} else {
			int signaled, result;
			k_poll_signal_check(&async_sig, &signaled, &result);
			if (signaled > 0 && result == 0) {
				printk("[%u] Async send completed OK\n", (uint32_t)k_uptime_get_32());
			} else {
				printk("[%u] Async send failed/completed with code %d (signaled=%d)\n", (uint32_t)k_uptime_get_32(), result, signaled);
			}
		}

		if (device_is_ready(dio1.port)) {
			int v = gpio_pin_get_dt(&dio1);
			printk("[%u] APP: DIO1 after send: %d\n", (uint32_t)k_uptime_get_32(), v);
		}

		/* Send data at 500ms interval */
		k_sleep(K_MSEC(500));
		}

	return 0;

}
