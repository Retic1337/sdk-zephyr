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
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(lora_send);
char data[MAX_DATA_LEN] = {'h', 'e', 'l', 'l', 'o', 'w', 'o', 'r', 'l', 'd'};

int main(void)
{
	LOG_ERR("1");
	const struct device *const lora_dev = DEVICE_DT_GET(DEFAULT_RADIO_NODE);
	struct lora_modem_config config;
	int ret;
	LOG_ERR("2");
	if (!device_is_ready(lora_dev)) {
		LOG_ERR("%s Device not ready", lora_dev->name);
		return 0;
	}
	LOG_ERR("3");
	config.frequency = 915000000;
	config.bandwidth = BW_125_KHZ;
	config.datarate = SF_10;
	config.preamble_len = 8;
	config.coding_rate = CR_4_5;
	config.iq_inverted = false;
	config.public_network = true;
	config.tx_power = 22;
	config.tx = true;
	LOG_ERR("4");
	ret = lora_config(lora_dev, &config);
	if (ret < 0) {
		LOG_ERR("LoRa config failed");
		return 0;
	}
	LOG_ERR("5");
	/* Use async send with a pollable signal so we can detect completion */
	struct k_poll_signal async_sig;
	k_poll_signal_init(&async_sig);

	while (1) {
		LOG_DBG("starting async send");

		k_poll_signal_reset(&async_sig);
		ret = lora_send_async(lora_dev, data, MAX_DATA_LEN, &async_sig);
		if (ret < 0) {
			LOG_ERR("lora_send_async failed: %d", ret);
			return 0;
		}

		/* wait for completion (5s timeout) */
		struct k_poll_event ev = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
														  K_POLL_MODE_NOTIFY_ONLY,
														  &async_sig);
		int rc = k_poll(&ev, 1, K_MSEC(5000));
		if (rc != 0) {
			LOG_ERR("k_poll failed: %d", rc);
		} else {
			int signaled, result;
			k_poll_signal_check(&async_sig, &signaled, &result);
			if (signaled > 0 && result == 0) {
				LOG_INF("Async send completed OK");
			} else {
				LOG_ERR("Async send failed/completed with code %d (signaled=%d)", result, signaled);
			}
		}

		/* Send data at 500ms interval */
		k_sleep(K_MSEC(500));
	}
	return 0;
}
