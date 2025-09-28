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
#include "lis3dh_raw.h"
#include <zephyr/sys/util.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>

/* Forward-declared globals used by handlers (defined in main) */
static const struct device *g_led_dev;
static int g_led_pin;
static int g_led_flags;
/* If true, invert the logical output value when writing the LED pin. This
 * is set at runtime if the hardware polarity doesn't match DT flags.
 */
static bool g_led_invert_override = false;
static const struct device *g_int_gpio;
static int g_int_pin;
static int g_int_flags;

/* work objects (initialized in main) */
static struct k_work g_int_work;
static struct k_work_delayable g_led_off_work;
/* Delayed work to re-arm the INT1 GPIO after a debounce interval */
static struct k_work_delayable g_int_rearm_work;
/* LoRa device and send work (triggered from motion ISR) */
static const struct device *g_lora_dev = NULL;
static struct k_work g_lora_send_work;
static atomic_t g_lora_send_busy = ATOMIC_INIT(0);

/* LED helper that respects active-low flag */
static void led_set(bool on)
{
	if (!device_is_ready(g_led_dev)) {
		return;
	}
	bool active_low = (g_led_flags & GPIO_ACTIVE_LOW) != 0;
	int val = on ? (active_low ? 0 : 1) : (active_low ? 1 : 0);
	if (g_led_invert_override) {
		val = !val;
	}
	gpio_pin_set(g_led_dev, g_led_pin, val);
	int read = gpio_pin_get(g_led_dev, g_led_pin);
	printk("APP: led_set on=%d (active_low=%d) wrote=%d read=%d flags=0x%x\n",
		   (int)on, (int)active_low, val, read, g_led_flags);
}

void int_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	/* Clear INT1_SRC via I2C (thread context) */
	uint8_t src = 0;
	int rc = lis3dh_raw_clear_int1_src(&src);
	if (rc == 0) {
		/* Print a timestamp (uptime ms) and the INT1_SRC value for correlation */
		uint32_t t = k_uptime_get_32();
		printk("INT_HANDLER: t=%u ms INT1_SRC=0x%02x\n", t, src);
		/* Also read the output registers (already read by clear) to log the
		 * XYZ values that caused the interrupt. This helps correlate samples.
		 */
		int16_t x = 0, y = 0, z = 0;
		int rxyz = lis3dh_raw_read_xyz(&x, &y, &z);
		if (rxyz == 0) {
			printk("INT_HANDLER: OUT_X=%d OUT_Y=%d OUT_Z=%d\n", x, y, z);
		} else {
			printk("INT_HANDLER: read_xyz failed: %d\n", rxyz);
		}
	} else {
		printk("INT_HANDLER: clear_int1_src failed: %d\n", rc);
	}

	/* Blink LED briefly */
	if (device_is_ready(g_led_dev)) {
		led_set(true);
		k_work_schedule(&g_led_off_work, K_MSEC(100));
	}

	/* Log INT1 GPIO pin state while handling interrupt */
	if (device_is_ready(g_int_gpio)) {
		int int_val = gpio_pin_get(g_int_gpio, g_int_pin);
		printk("INT_HANDLER: INT1 pin read=%d flags=0x%x\n", int_val, g_int_flags);
	}

	/* Schedule re-arming of the GPIO interrupt after debounce (500 ms)
	 * to avoid detecting the same motion repeatedly.
	 */
	if (device_is_ready(g_int_gpio)) {
		k_work_schedule(&g_int_rearm_work, K_MSEC(500));
	}

	/* Trigger LoRa send work (non-blocking). If a send is already in
	 * progress, drop this request.
	 */
	if (g_lora_dev && !atomic_cas(&g_lora_send_busy, 0, 1)) {
		/* someone else set busy already */
	} else if (g_lora_dev) {
		k_work_submit(&g_lora_send_work);
	}
}

/* Delayed work handler that re-enables the INT1 GPIO interrupt */
void int_rearm_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (device_is_ready(g_int_gpio)) {
		gpio_pin_interrupt_configure(g_int_gpio, g_int_pin, GPIO_INT_EDGE_TO_ACTIVE);
		printk("APP: INT1 GPIO re-armed after debounce\n");
	}
}

/* LoRa async send worker is defined after MAX_DATA_LEN and data so the macro
 * and buffer are available.
 */

void led_off_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (device_is_ready(g_led_dev)) {
		led_set(false);
	}
}

void lis3dh_gpio_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	/* disable further interrupts until processed */
	gpio_pin_interrupt_configure(g_int_gpio, g_int_pin, GPIO_INT_DISABLE);
	k_work_submit(&g_int_work);
}
#define DEFAULT_RADIO_NODE DT_ALIAS(lora0)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(DEFAULT_RADIO_NODE),
	     "No default LoRa radio specified in DT");
#define MAX_DATA_LEN 10
#include <zephyr/sys/printk.h>
char data[MAX_DATA_LEN] = {'h', 'e', 'l', 'l', 'o', 'w', 'o', 'r', 'l', 'd'};

/* LoRa async send worker: performs an async send and waits for completion */
void lora_send_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!g_lora_dev) {
		printk("LORA_WORK: no device\n");
		atomic_set(&g_lora_send_busy, 0);
		return;
	}

	struct k_poll_signal async_sig;
	k_poll_signal_init(&async_sig);

	int ret = lora_send_async(g_lora_dev, data, MAX_DATA_LEN, &async_sig);
	if (ret < 0) {
		printk("LORA_WORK: lora_send_async failed: %d\n", ret);
		atomic_set(&g_lora_send_busy, 0);
		return;
	}

	struct k_poll_event ev = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
													  K_POLL_MODE_NOTIFY_ONLY,
													  &async_sig);
	int rc = k_poll(&ev, 1, K_MSEC(5000));
	if (rc != 0) {
		printk("LORA_WORK: k_poll failed: %d\n", rc);
	} else {
		int signaled, result;
		k_poll_signal_check(&async_sig, &signaled, &result);
		if (signaled > 0 && result == 0) {
			printk("LORA_WORK: Async send completed OK\n");
		} else {
			printk("LORA_WORK: Async send failed/completed with code %d (signaled=%d)\n", result, signaled);
		}
	}
	atomic_set(&g_lora_send_busy, 0);
}

int main(void)
{
	/* initialize HW state for INT1 and LED handlers */
	static struct gpio_callback lis3dh_cb;
	static const struct device *led_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_ALIAS(led1), gpios));
	static int led_pin = DT_GPIO_PIN(DT_ALIAS(led1), gpios);
	static int led_flags = DT_GPIO_FLAGS(DT_ALIAS(led1), gpios);
	static const struct device *int_gpio = DEVICE_DT_GET(DT_GPIO_CTLR(DT_NODELABEL(lis3dh_accel), irq_gpios));
	static int int_pin = DT_GPIO_PIN(DT_NODELABEL(lis3dh_accel), irq_gpios);
	static int int_flags = DT_GPIO_FLAGS(DT_NODELABEL(lis3dh_accel), irq_gpios);

	/* forward declarations of handlers */
	extern void lis3dh_gpio_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
	extern void int_work_handler(struct k_work *work);
	extern void led_off_handler(struct k_work *work);

	/* initialize globals and works */
	g_led_dev = led_dev;
	g_led_pin = led_pin;
	g_led_flags = led_flags;
	g_int_gpio = int_gpio;
	g_int_pin = int_pin;
	g_int_flags = int_flags;

	k_work_init(&g_int_work, int_work_handler);
	k_work_init_delayable(&g_led_off_work, led_off_handler);

	/* rearm work for debounce */
	k_work_init_delayable(&g_int_rearm_work, int_rearm_handler);

	if (device_is_ready(led_dev)) {
		gpio_pin_configure(led_dev, led_pin, GPIO_OUTPUT | led_flags);
		/* Set LED to 'off' according to DT flags, then read back to verify
		 * actual polarity. If the read value doesn't match the expected off
		 * level, flip the GPIO_ACTIVE_LOW flag so subsequent operations use
		 * the corrected polarity.
		 */
		int expected_off = (led_flags & GPIO_ACTIVE_LOW) ? 1 : 0;
		gpio_pin_set(led_dev, led_pin, expected_off);
		int read_back = gpio_pin_get(led_dev, led_pin);
		printk("APP: led initial write expected=%d read=%d flags=0x%x\n",
			   expected_off, read_back, led_flags);
		if (read_back != expected_off) {
			/* Flip the active-low flag and update global copy */
			/* Prefer a runtime invert override rather than mutating DT flags so
			 * we don't hide the mismatch from other code. Set an override that
			 * inverts future writes to match actual hardware behavior.
			 */
			g_led_invert_override = true;
			printk("APP: LED polarity mismatch detected — using runtime invert override. flags=0x%x\n", led_flags);
		}
		/* If LED still behaves reversed in practice, force an invert override
		 * so logical 'on' matches the visible LED. This is a pragmatic fix for
		 * boards with unexpected wiring. Uncomment to force by default.
		 */
		/* Force override to fix reversed polarity observed on this board */
		g_led_invert_override = true;
	}

	if (!device_is_ready(int_gpio)) {
		printk("APP: int gpio not ready\n");
	} else {
		gpio_pin_configure(int_gpio, int_pin, GPIO_INPUT | int_flags);
		gpio_init_callback(&lis3dh_cb, lis3dh_gpio_callback, BIT(int_pin));
		gpio_add_callback(int_gpio, &lis3dh_cb);
		/* Do not enable IRQ yet; we'll enable it after the sensor is configured
		 * so we don't get a spurious callback while setting up device registers.
		 * The actual enable happens below after lis3dh is placed to sleep.
		 */
	}

	/* Configure LIS3DH INT1 (threshold/duration) then put to sleep.
	 * Increased sensitivity threshold and duration so short/low motions
	 * won't trigger as often during testing.
	 */
	int rc = lis3dh_raw_configure_int1(0x30, 0x01); /* threshold=0x30, duration=0x01 */
	if (rc == 0) {
		printk("APP: lis3dh INT1 configured OK\n");
	} else {
		printk("APP: lis3dh configure_int1 returned %d\n", rc);
	}

	/* Dump key LIS3DH registers to understand INT1 configuration */
	lis3dh_raw_dump_regs();

	rc = lis3dh_raw_init_and_sleep();
	if (rc == 0) {
		printk("APP: lis3dh placed to sleep OK\n");
	} else {
		printk("APP: lis3dh init/sleep returned %d\n", rc);
	}

	/* Log initial INT1 pin state and enable GPIO interrupt to catch pulses.
	 * Use EDGE_BOTH so we catch pulses regardless of polarity (active-high or
	 * active-low). The callback will re-disable the IRQ until handled.
	 */
	if (device_is_ready(g_int_gpio)) {
		int init_val = gpio_pin_get(g_int_gpio, g_int_pin);
		printk("APP: INT1 boot read=%d flags=0x%x\n", init_val, g_int_flags);
		/* Enable only on active edge to reduce noise; handler will
		 * re-arm (to active) after processing.
		 */
		gpio_pin_interrupt_configure(g_int_gpio, g_int_pin, GPIO_INT_EDGE_TO_ACTIVE);
		printk("APP: INT1 GPIO interrupt enabled (EDGE_TO_ACTIVE)\n");
	}

	/* Periodic XYZ thread removed — device is now interrupt-driven. */

	printk("1\n");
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
	printk("starting async send\n");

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
			printk("k_poll failed: %d\n", rc);
		} else {
			int signaled, result;
			k_poll_signal_check(&async_sig, &signaled, &result);
			if (signaled > 0 && result == 0) {
				printk("Async send completed OK\n");
			} else {
				printk("Async send failed/completed with code %d (signaled=%d)\n", result, signaled);
			}
		}

		/* Send data at 500ms interval */
		k_sleep(K_MSEC(500));
	}
	return 0;
}
