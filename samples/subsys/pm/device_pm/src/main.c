/*
 * Copyright (c) 2018 Intel Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/sys/printk.h>
#include "dummy_driver.h"
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/lora.h>
/* Application main Thread */

#define MY_GNSS_RESET DT_ALIAS(gnssreset)
static const struct gpio_dt_spec reset = GPIO_DT_SPEC_GET(MY_GNSS_RESET, gpios);
#define MY_LED0 DT_ALIAS(led0)
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(MY_LED0, gpios);
#define MY_LED1 DT_ALIAS(led1)
static const struct gpio_dt_spec led1 = GPIO_DT_SPEC_GET(MY_LED1, gpios);
int main(void)
{

	if (!gpio_is_ready_dt(&reset)) {
		return;
	}
	if (!gpio_is_ready_dt(&led0)) {
		return;
	}
	if (!gpio_is_ready_dt(&led1)) {
		return;
	}
	int ret;
	ret = gpio_pin_configure_dt(&reset, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		return 0;
	}
	ret = gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		return 0;
	}
	ret = gpio_pin_configure_dt(&led1, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		return 0;
	}
	const struct device *dev;
	struct dummy_driver_api *api;
	int val;

	printk("Device PM sample app start\n");
	dev = device_get_binding(DUMMY_DRIVER_NAME);
	api = (struct dummy_driver_api *)dev->api;
	ret = api->open(dev);
	val = 10;
	ret = api->write(dev, val);
	ret = api->read(dev, &val);
	ret = api->close(dev);
	printk("Device PM sample app complete\n");
	return 0;
}
