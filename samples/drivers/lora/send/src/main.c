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
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/state.h>
#if defined(CONFIG_BT)
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/addr.h>
#endif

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
/* When non-zero, INT1 handling is paused (GPIO IRQ disabled) */
static atomic_t g_int_paused = ATOMIC_INIT(0);

/* Blue LED (scan indicator) */
static const struct device *g_led_blue_dev;
static int g_led_blue_pin;
static int g_led_blue_flags;
static bool g_led_blue_invert_override = false;

/* work objects (initialized in main) */
static struct k_work g_int_work;
static struct k_work_delayable g_led_off_work;
static struct k_work_delayable g_blue_led_off_work;
/* Rapid-blink work for LoRa TX indicator (red LED) */
static struct k_work_delayable g_led_blink_work;
static atomic_t g_led_blinking = ATOMIC_INIT(0);
/* Watchdog to force-stop blinking if something goes wrong */
static struct k_work_delayable g_led_blink_watchdog;
/* Delayed work to re-arm the INT1 GPIO after a debounce interval */
static struct k_work_delayable g_int_rearm_work;
/* LoRa device and send work (triggered from motion ISR) */
static const struct device *g_lora_dev = NULL;
static struct k_work g_lora_send_work;
static atomic_t g_lora_send_busy = ATOMIC_INIT(0);

/* Power-control globals for GNSS and SX1262 enable/reset pins */
static const struct device *g_gnss_reset_dev = NULL;
static int g_gnss_reset_pin = -1;
static int g_gnss_reset_flags = 0;

static const struct device *g_sx_en_dev = NULL;
static int g_sx_en_pin = -1;
static int g_sx_en_flags = 0;

/* Message queue used to request LoRa sends from the interrupt handler.
 * Using a dedicated thread for TX avoids running potentially blocking
 * operations on the system workqueue (sysworkq), which has limited
 * stack and caused a usage fault in practice.
 */
/* LoRa send request structure: carries token, RSSI, MAC and Eddystone frame */
struct lora_send_req {
	uint32_t token;
	int8_t rssi;
	uint8_t addr[6];
	bool addr_valid;
	uint8_t eddystone_frame_type;
	uint8_t frame_len;
	uint8_t frame_data[16];
};

K_MSGQ_DEFINE(g_lora_msgq, sizeof(struct lora_send_req), 4, 4);

/* LoRa TX thread declared below via K_THREAD_DEFINE */
static void lora_tx_thread(void *p1, void *p2, void *p3);
K_THREAD_DEFINE(lora_thread_id, 1024, lora_tx_thread, NULL, NULL, NULL,
				7, 0, 0);

#if defined(CONFIG_BT)
/* Message queue for BLE scan requests (token is timestamp) */
K_MSGQ_DEFINE(g_ble_msgq, sizeof(uint32_t), 8, 4);

static void ble_scan_thread(void *p1, void *p2, void *p3);
K_THREAD_DEFINE(ble_thread_id, 1024, ble_scan_thread, NULL, NULL, NULL,
				6, 0, 0);
#endif

#if defined(CONFIG_BT)
/* BLE scan callback state */
static atomic_t g_ble_best_rssi = ATOMIC_INIT(-128);
/* Use the public typedef for the address type so the storage size and APIs
 * match the Bluetooth headers. Some Zephyr builds expose the typedef but not
 * a 'struct bt_addr_le_t' tag which caused 'storage size unknown' errors.
 */
static bt_addr_le_t g_ble_best_addr;
static bool g_ble_best_addr_valid = false;
static struct k_mutex g_ble_mutex;
/* Store Eddystone frame metadata for the best advertiser found during a scan */
static uint8_t g_ble_best_eddystone_frame_type = 0xFF;
static uint8_t g_ble_best_frame_data[16];
static size_t g_ble_best_frame_len = 0;
#else
/* Keep the RSSI atomic even when BT is disabled; other BLE state is omitted
 * and the LoRa payload will include a sentinel RSSI and zero MAC bytes.
 */
static atomic_t g_ble_best_rssi = ATOMIC_INIT(-128);
#endif

/* Helper: scan advertisement payload for Eddystone service data (UUID 0xFEAA)
 * If found, return true and fill frame_type/frame_data/frame_len with the
 * frame type and pointer/length to the frame payload (not including the
 * UUID/frame-type bytes). This does a simple AD-structure walk over the
 * provided net_buf_simple.
 */
static bool ad_is_eddystone(const struct net_buf_simple *ad,
						   uint8_t *frame_type,
						   const uint8_t **frame_data,
						   size_t *frame_len)
{
	if (!ad || ad->len == 0) {
		return false;
	}
	const uint8_t *buf = ad->data;
	size_t len = ad->len;
	size_t idx = 0;

	while (idx + 1 < len) {
		uint8_t elen = buf[idx];
		if (elen == 0) {
			break;
		}
		/* elen includes the AD type byte, so the total element size is elen+1 */
		if (idx + elen >= len) {
			/* malformed element, stop */
			break;
		}
		uint8_t atype = buf[idx + 1];
		const uint8_t *adata = &buf[idx + 2];
		uint8_t adlen = elen - 1;

		/* Service Data - 16-bit UUID (0x16) */
		if (atype == 0x16 && adlen >= 3) {
			/* check for Eddystone UUID 0xFEAA (little endian in AD payload: 0xAA 0xFE) */
			if (adata[0] == 0xAA && adata[1] == 0xFE) {
				if (frame_type) {
					*frame_type = adata[2];
				}
				if (frame_data) {
					*frame_data = &adata[3];
				}
				if (frame_len) {
					*frame_len = (size_t)(adlen - 3);
				}
				return true;
			}
		}

		idx += (size_t)elen + 1U;
	}
	return false;
}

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

	/* Do not light the main LED on raw motion. The red LED is only used
	 * to indicate a nearby BLE device or to show LoRa transmission activity.
	 */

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

#if !defined(CONFIG_BT)
	/* Enqueue a LoRa send request when Bluetooth is not used. When BT is
	 * enabled we defer the decision to the BLE scan thread which will only
	 * enqueue a send if a close Eddystone device was observed.
	 */
	if (g_lora_dev) {
		struct lora_send_req req = {0};
		req.token = (uint32_t)k_uptime_get_32();
		req.rssi = -128;
		req.addr_valid = false;
		req.eddystone_frame_type = 0xFF;
		req.frame_len = 0;
		int qrc = k_msgq_put(&g_lora_msgq, &req, K_NO_WAIT);
		if (qrc != 0) {
			printk("APP: LoRa msgq full, dropping event\n");
		}
	}
#endif
#if defined(CONFIG_BT)
	/* Also request a BLE scan on motion (best-effort; drop if queue full) */
	if (1) {
		uint32_t bt_token = (uint32_t)k_uptime_get_32();
		int bq = k_msgq_put(&g_ble_msgq, &bt_token, K_NO_WAIT);
		if (bq != 0) {
			printk("APP: BLE msgq full, dropping scan request\n");
		}
	}
#endif
}

/* Delayed work handler that re-enables the INT1 GPIO interrupt */
void int_rearm_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (device_is_ready(g_int_gpio)) {
		gpio_pin_interrupt_configure(g_int_gpio, g_int_pin, GPIO_INT_EDGE_TO_ACTIVE);
		printk("APP: INT1 GPIO re-armed after debounce\n");
		atomic_set(&g_int_paused, 0);
	}
}

/* Pause INT1 detection: disable GPIO IRQ and mark paused. Cancel any
 * pending rearm work so the caller can schedule a new rearm when needed.
 */
static void pause_int_detection(void)
{
	if (!device_is_ready(g_int_gpio)) {
		return;
	}
	/* cancel any pending rearm so we can schedule a fresh one later */
	k_work_cancel_delayable(&g_int_rearm_work);
	gpio_pin_interrupt_configure(g_int_gpio, g_int_pin, GPIO_INT_DISABLE);
	atomic_set(&g_int_paused, 1);
	printk("APP: INT1 detection paused\n");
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

/* Rapid blink handler: toggles the red LED while g_led_blinking is set */
void led_blink_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!device_is_ready(g_led_dev)) {
		return;
	}
	static bool state = false;
	if ((int)atomic_get(&g_led_blinking) == 0) {
		/* ensure LED is off when stop blinking */
		led_set(false);
		return;
	}
	state = !state;
	led_set(state);
	/* reschedule for rapid blink (100 ms) */
	k_work_schedule(&g_led_blink_work, K_MSEC(100));
}

/* Watchdog handler: stop blinking if watchdog fires */
void led_blink_watchdog_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	atomic_set(&g_led_blinking, 0);
	k_work_cancel_delayable(&g_led_blink_work);
	if (device_is_ready(g_led_dev)) {
		led_set(false);
	}
	printk("APP: led blink watchdog expired; forced LED off\n");
}

/* Blue LED helper that respects active-low flag */
static void blue_led_set(bool on)
{
	if (!device_is_ready(g_led_blue_dev)) {
		return;
	}
	bool active_low = (g_led_blue_flags & GPIO_ACTIVE_LOW) != 0;
	int val = on ? (active_low ? 0 : 1) : (active_low ? 1 : 0);
	if (g_led_blue_invert_override) {
		val = !val;
	}
	gpio_pin_set(g_led_blue_dev, g_led_blue_pin, val);
	int read = gpio_pin_get(g_led_blue_dev, g_led_blue_pin);
	printk("APP: blue_led_set on=%d (active_low=%d) wrote=%d read=%d flags=0x%x\n",
		   (int)on, (int)active_low, val, read, g_led_blue_flags);
}

void blue_led_off_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (device_is_ready(g_led_blue_dev)) {
		blue_led_set(false);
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

/* Eddystone scan and decision parameters */
/* Increase scan window to 4000 ms to give more time to discover Eddystone
 * advertisers; adjust this value if you want shorter or longer scans.
 */
#define EDDYSTONE_SCAN_MS 4000
/* RSSI threshold (dBm) to treat an advertiser as "close"; adjust as needed */
#define EDDYSTONE_CLOSE_RSSI -55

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

	/* Build a minimal payload: [RSSI:int8 = -128][6 bytes zero addr] */
	uint8_t minimal_payload[7];
	minimal_payload[0] = (uint8_t)(int8_t)-128;
	for (int i = 1; i < 7; i++) {
		minimal_payload[i] = 0;
	}

	/* Start rapid blink to indicate TX in progress (legacy work path) */
	atomic_set(&g_led_blinking, 1);
	k_work_schedule(&g_led_blink_work, K_NO_WAIT);
	/* Kick watchdog to ensure blink stops in case of a hang */
	k_work_schedule(&g_led_blink_watchdog, K_SECONDS(5));

	int ret = lora_send_async(g_lora_dev, minimal_payload, sizeof(minimal_payload), &async_sig);
	if (ret < 0) {
		printk("LORA_WORK: lora_send_async failed: %d\n", ret);
		atomic_set(&g_lora_send_busy, 0);
	/* stop blinking and ensure LED off */
	atomic_set(&g_led_blinking, 0);
	k_work_cancel_delayable(&g_led_blink_work);
	k_work_cancel_delayable(&g_led_blink_watchdog);
		if (device_is_ready(g_led_dev)) {
			led_set(false);
		}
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
	/* Stop rapid blink and ensure LED off when work completes */
	atomic_set(&g_led_blinking, 0);
	k_work_cancel_delayable(&g_led_blink_work);
	k_work_cancel_delayable(&g_led_blink_watchdog);
	if (device_is_ready(g_led_dev)) {
		led_set(false);
	}
}

int main(void)
{
	/* initialize HW state for INT1 and LED handlers */
	static struct gpio_callback lis3dh_cb;
	static const struct device *led_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_ALIAS(led1), gpios));
	static int led_pin = DT_GPIO_PIN(DT_ALIAS(led1), gpios);
	static int led_flags = DT_GPIO_FLAGS(DT_ALIAS(led1), gpios);
	/* Blue LED (alias led0) used for BLE scan indicator */
	static const struct device *led_blue_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_ALIAS(led0), gpios));
	static int led_blue_pin = DT_GPIO_PIN(DT_ALIAS(led0), gpios);
	static int led_blue_flags = DT_GPIO_FLAGS(DT_ALIAS(led0), gpios);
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

	/* initialize blue LED globals */
	g_led_blue_dev = led_blue_dev;
	g_led_blue_pin = led_blue_pin;
	g_led_blue_flags = led_blue_flags;
	g_int_gpio = int_gpio;
	g_int_pin = int_pin;
	g_int_flags = int_flags;

	/* --- Power-control devices ---
	 * Find DT nodes for GNSS and LoRa radio and locate their control GPIOs
	 * (reset/enable pins) so the application can power them down when idle.
	 * We don't assume the pins exist; use device_is_ready checks before use.
	 */
	/* GNSS reset/control: defined as reset-gpios on the GNSS node (node label 'gnss') */
	g_gnss_reset_dev = NULL;
	g_gnss_reset_pin = -1;
	g_gnss_reset_flags = 0;
	if (DT_NODE_EXISTS(DT_NODELABEL(gnss)) && DT_NODE_HAS_PROP(DT_NODELABEL(gnss), reset_gpios)) {
		g_gnss_reset_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_NODELABEL(gnss), reset_gpios));
		g_gnss_reset_pin = DT_GPIO_PIN(DT_NODELABEL(gnss), reset_gpios);
		g_gnss_reset_flags = DT_GPIO_FLAGS(DT_NODELABEL(gnss), reset_gpios);
	}

	/* LoRa (sx1262) radio: antenna-enable, reset, busy and dio pins are available
	 * We'll use antenna-enable (antenna-enable-gpios) or reset to control power
	 */
	g_sx_en_dev = NULL;
	g_sx_en_pin = -1;
	g_sx_en_flags = 0;
	if (DT_NODE_HAS_PROP(DT_NODELABEL(lora0), antenna_enable_gpios) || DT_NODE_HAS_PROP(DT_NODELABEL(lora0), reset_gpios)) {
		if (DT_NODE_HAS_PROP(DT_NODELABEL(lora0), antenna_enable_gpios)) {
			g_sx_en_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_NODELABEL(lora0), antenna_enable_gpios));
			g_sx_en_pin = DT_GPIO_PIN(DT_NODELABEL(lora0), antenna_enable_gpios);
			g_sx_en_flags = DT_GPIO_FLAGS(DT_NODELABEL(lora0), antenna_enable_gpios);
		} else {
			g_sx_en_dev = DEVICE_DT_GET(DT_GPIO_CTLR(DT_NODELABEL(lora0), reset_gpios));
			g_sx_en_pin = DT_GPIO_PIN(DT_NODELABEL(lora0), reset_gpios);
			g_sx_en_flags = DT_GPIO_FLAGS(DT_NODELABEL(lora0), reset_gpios);
		}
	}

	/* Configure control GPIOs as outputs (if present) and drive them to the
	 * 'off' state used to power down the peripherals. We try to follow DT
	 * flags polarity where available.
	 */
	if (g_gnss_reset_dev && device_is_ready(g_gnss_reset_dev)) {
		gpio_pin_configure(g_gnss_reset_dev, g_gnss_reset_pin, GPIO_OUTPUT | g_gnss_reset_flags);
		bool active_low = (g_gnss_reset_flags & GPIO_ACTIVE_LOW) != 0;
		int val = active_low ? 0 : 1;
		gpio_pin_set(g_gnss_reset_dev, g_gnss_reset_pin, val);
		printk("APP: GNSS reset pin configured and driven to %d (active_low=%d)\n", val, active_low);
	}

	if (g_sx_en_dev && device_is_ready(g_sx_en_dev)) {
		gpio_pin_configure(g_sx_en_dev, g_sx_en_pin, GPIO_OUTPUT | g_sx_en_flags);
		int val = 0; /* default off */
		gpio_pin_set(g_sx_en_dev, g_sx_en_pin, val);
		bool active_low = (g_sx_en_flags & GPIO_ACTIVE_LOW) != 0;
		printk("APP: SX1262 control pin configured and driven to %d (active_low=%d)\n", val, active_low);
	}

#if defined(CONFIG_BT)
	k_mutex_init(&g_ble_mutex);
#endif

	k_work_init(&g_int_work, int_work_handler);
	k_work_init_delayable(&g_led_off_work, led_off_handler);
	k_work_init_delayable(&g_blue_led_off_work, blue_led_off_handler);
	/* init rapid blink work (used to indicate LoRa TX) */
	k_work_init_delayable(&g_led_blink_work, led_blink_handler);
	/* init blink watchdog to force-stop blinking after a timeout */
	k_work_init_delayable(&g_led_blink_watchdog, led_blink_watchdog_handler);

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

	/* Initialize blue LED GPIO if present */
	if (device_is_ready(led_blue_dev)) {
		gpio_pin_configure(led_blue_dev, led_blue_pin, GPIO_OUTPUT | led_blue_flags);
		int expected_off_b = (led_blue_flags & GPIO_ACTIVE_LOW) ? 1 : 0;
		gpio_pin_set(led_blue_dev, led_blue_pin, expected_off_b);
		int read_back_b = gpio_pin_get(led_blue_dev, led_blue_pin);
		printk("APP: blue led initial write expected=%d read=%d flags=0x%x\n",
			   expected_off_b, read_back_b, led_blue_flags);
		if (read_back_b != expected_off_b) {
			g_led_blue_invert_override = true;
			printk("APP: Blue LED polarity mismatch detected — using runtime invert override. flags=0x%x\n", led_blue_flags);
		}
		/* Force invert override to ensure logical 'on' lights the LED on boards
		 * with inverted wiring — pragmatic fix for this board.
		 */
		g_led_blue_invert_override = true;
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
	 * Increase sensitivity slightly by lowering the threshold so smaller
	 * motions will be detected. Duration remains 1 sample to avoid long
	 * sustained-motion requirements.
	 */
	/* Increase motion sensitivity slightly by decreasing the threshold */
	int rc = lis3dh_raw_configure_int1(0x38, 0x01); /* threshold=0x38, duration=0x01 */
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
	/* Configure LoRa once at boot and use the global g_lora_dev so
	 * motion interrupts can trigger sends via g_lora_send_work.
	 */
	g_lora_dev = DEVICE_DT_GET(DEFAULT_RADIO_NODE);
	if (!device_is_ready(g_lora_dev)) {
		printk("LORA: device %s not ready\n", g_lora_dev ? g_lora_dev->name : "(null)");
		g_lora_dev = NULL;
	} else {
		struct lora_modem_config config = {
			.frequency = 915000000,
			.bandwidth = BW_125_KHZ,
			.datarate = SF_10,
			.preamble_len = 8,
			.coding_rate = CR_4_5,
			.iq_inverted = false,
			.public_network = true,
			.tx_power = 22,
			.tx = true,
		};
		int ret = lora_config(g_lora_dev, &config);
		if (ret < 0) {
			printk("LORA: config failed: %d\n", ret);
			g_lora_dev = NULL;
		} else {
			printk("LORA: configured OK\n");
		}
	}

	/* initialize LoRa send work for compatibility (unused now) */
	k_work_init(&g_lora_send_work, lora_send_work_handler);

	/* Main loop: idle, motion interrupts will enqueue sends and the
	 * dedicated lora_tx_thread will perform transmissions.
	 */
	while (1) {
		/* Allow the system to idle and enter low-power states when possible. */
		k_sleep(K_SECONDS(1));
	}
}

/* Dedicated LoRa TX thread: waits for send requests on g_lora_msgq and
 * performs an asynchronous send with a k_poll wait for completion.
 */
static void lora_tx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	uint32_t token;

	while (1) {
		struct lora_send_req req;
		int rc = k_msgq_get(&g_lora_msgq, &req, K_FOREVER);
		if (rc != 0) {
			/* Shouldn't happen with K_FOREVER */
			continue;
		}
		if (!g_lora_dev) {
			printk("LORA_TX: no device, dropping\n");
			continue;
		}

		/* single-shot async send */
		struct k_poll_signal async_sig;
		k_poll_signal_init(&async_sig);

		/* Prepare payload: [rssi:int8][addr(6)] + existing data (trim if needed) */
		uint8_t payload[MAX_DATA_LEN + 8 + 16];
		size_t payload_len = 0;
		/* copy RSSI */
		payload[payload_len++] = (uint8_t)req.rssi;
		/* copy address or zeros */
		if (req.addr_valid) {
			for (int i = 0; i < 6 && payload_len < sizeof(payload); i++) {
				payload[payload_len++] = req.addr[i];
			}
		} else {
			for (int i = 0; i < 6 && payload_len < sizeof(payload); i++) {
				payload[payload_len++] = 0;
			}
		}
		/* optionally copy Eddystone frame bytes (if any) */
		for (int i = 0; i < req.frame_len && payload_len < sizeof(payload); i++) {
			payload[payload_len++] = req.frame_data[i];
		}
		/* append existing data (truncate if necessary) */
		/* Do not include the legacy application data ("helloworld"). Keep the
		 * transmitted payload limited to RSSI + addr + optional Eddystone frame.
		 */

		/* Power up SX1262 before transmission if we control an enable pin */
	if (g_sx_en_dev && device_is_ready(g_sx_en_dev)) {
			/* Drive enable high to power up radio */
			gpio_pin_set(g_sx_en_dev, g_sx_en_pin, 1);
			k_sleep(K_MSEC(10));
#if defined(CONFIG_PM_DEVICE)
			if (g_lora_dev) {
				pm_device_action_run(g_lora_dev, PM_DEVICE_ACTION_RESUME);
			}
#endif
		}

			/* Start rapid blink to indicate TX in progress */
			atomic_set(&g_led_blinking, 1);
			k_work_schedule(&g_led_blink_work, K_NO_WAIT);

			int ret = lora_send_async(g_lora_dev, payload, payload_len, &async_sig);
		if (ret < 0) {
			printk("LORA_TX: lora_send_async failed: %d\n", ret);
				/* stop blinking and ensure LED off */
				atomic_set(&g_led_blinking, 0);
				k_work_cancel_delayable(&g_led_blink_work);
				if (device_is_ready(g_led_dev)) {
					led_set(false);
				}
			continue;
		}

		struct k_poll_event ev = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
														  K_POLL_MODE_NOTIFY_ONLY,
														  &async_sig);
		int prc = k_poll(&ev, 1, K_MSEC(5000));
		if (prc != 0) {
			printk("LORA_TX: k_poll failed: %d\n", prc);
			if (device_is_ready(g_led_dev)) {
				led_set(false);
			}
			continue;
		}

		int signaled, result;
		k_poll_signal_check(&async_sig, &signaled, &result);
		if (signaled > 0 && result == 0) {
			printk("LORA_TX: send completed OK (token=%u)\n", req.token);
		} else {
			printk("LORA_TX: send failed/completed with code %d (signaled=%d) token=%u\n",
				   result, signaled, req.token);
		}
		/* Stop rapid blink and ensure LED off when TX completes */
		atomic_set(&g_led_blinking, 0);
		k_work_cancel_delayable(&g_led_blink_work);
		if (device_is_ready(g_led_dev)) {
			led_set(false);
		}
		/* Power down SX1262 after transmission if we control its enable pin */
#if defined(CONFIG_PM_DEVICE)
		if (g_sx_en_dev && device_is_ready(g_sx_en_dev)) {
			if (g_lora_dev) {
				pm_device_action_run(g_lora_dev, PM_DEVICE_ACTION_SUSPEND);
			}
			gpio_pin_set(g_sx_en_dev, g_sx_en_pin, 0);
		}
#endif
		/* Re-arm INT1 after 200 ms so motion detection resumes after TX */
		k_work_schedule(&g_int_rearm_work, K_MSEC(200));
	}
}

#if defined(CONFIG_BT)
static void ble_device_found(const bt_addr_le_t *addr, int8_t rssi,
							 uint8_t type, struct net_buf_simple *ad)
{
	/* Only consider Eddystone advertisements; ignore all others. */
	uint8_t frame_type = 0xFF;
	const uint8_t *frame_data = NULL;
	size_t frame_len = 0;
	bool is_eddystone = ad_is_eddystone(ad, &frame_type, &frame_data, &frame_len);

	if (!is_eddystone) {
		/* ignore non-Eddystone adverts */
		return;
	}

	/* Log each Eddystone detection (address, RSSI, frame type and length) */
	{
		char addr_str[BT_ADDR_LE_STR_LEN];
		bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
		printk("BLE: Eddystone seen addr=%s rssi=%d type=0x%02x len=%u\n",
			   addr_str, rssi, frame_type, (unsigned)frame_len);
	}

	/* It's an Eddystone advert — update best advertiser if RSSI is stronger */
	int8_t prev = (int8_t)atomic_get(&g_ble_best_rssi);
	if (rssi > prev) {
		atomic_set(&g_ble_best_rssi, (atomic_t)rssi);
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		bt_addr_le_copy(&g_ble_best_addr, addr);
		g_ble_best_addr_valid = true;
		g_ble_best_eddystone_frame_type = frame_type;
		g_ble_best_frame_len = MIN(frame_len, sizeof(g_ble_best_frame_data));
		memcpy(g_ble_best_frame_data, frame_data, g_ble_best_frame_len);
		k_mutex_unlock(&g_ble_mutex);
	}
}

static void ble_scan_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	uint32_t token;

	/* Enable BT once and retry on failure rather than calling bt_enable for
	 * every scan request. Repeated bt_enable calls can fail when the
	 * controller/SoftDevice is already in a transient state; enabling once
	 * here is more robust and cheaper than repeated enable attempts.
	 */
	int berr = bt_enable(NULL);
	while (berr != 0) {
		printk("BLE: bt_enable failed: %d; retrying in 10s\n", berr);
		k_sleep(K_SECONDS(10));
		berr = bt_enable(NULL);
	}
	printk("BLE: bt enabled\n");

	while (1) {
		int rc = k_msgq_get(&g_ble_msgq, &token, K_FOREVER);
		if (rc != 0) {
			continue;
		}

		/* reset best rssi */
		atomic_set(&g_ble_best_rssi, (atomic_t)-128);

		struct bt_le_scan_param scan_param = {
			.type = BT_LE_SCAN_TYPE_PASSIVE,
			.options = BT_LE_SCAN_OPT_NONE,
			.interval = 0x0040,
			.window = 0x0020,
		};

		/* Turn on blue LED to indicate an active BLE scan */
		if (device_is_ready(g_led_blue_dev)) {
			blue_led_set(true);
		}

	/* Pause INT1 detection while scanning to avoid concurrent motion
	 * events interfering with the scan/decision.
	 */
	pause_int_detection();
	int sret = bt_le_scan_start(&scan_param, ble_device_found);
		if (sret != 0) {
			printk("BLE: scan start failed: %d\n", sret);
			continue;
		}

		/* scan until a close device is found or until MAX_SCAN_MS elapses
		 * to avoid lengthy scans. Poll the best-RSSI and stop early if we
		 * observed an advertiser stronger than the threshold.
		 */
		const uint32_t MAX_SCAN_MS = 10000U; /* cap scan at 10 seconds */
		uint32_t scan_start = k_uptime_get_32();
		int8_t best = (int8_t)atomic_get(&g_ble_best_rssi);
		while (true) {
			if (best >= EDDYSTONE_CLOSE_RSSI) {
				/* close device found; stop scanning immediately */
				break;
			}
			uint32_t now = k_uptime_get_32();
			if ((now - scan_start) >= MAX_SCAN_MS) {
				/* hit the maximum scan duration */
				break;
			}
			/* sleep a short interval to let callbacks update best rssi */
			k_sleep(K_MSEC(100));
			best = (int8_t)atomic_get(&g_ble_best_rssi);
		}

	bt_le_scan_stop();
		if (best == -128) {
			printk("BLE: no Eddystone advertisers found during scan (token=%u)\n", token);
			/* No send will occur — ensure LED is turned off so it doesn't stay lit */
			if (device_is_ready(g_led_dev)) {
				led_set(false);
			}
		} else {
			char addr_str[BT_ADDR_LE_STR_LEN];
			k_mutex_lock(&g_ble_mutex, K_FOREVER);
			bt_addr_le_to_str(&g_ble_best_addr, addr_str, sizeof(addr_str));
			/* copy frame info locally to print without holding the mutex */
			uint8_t ftype = g_ble_best_eddystone_frame_type;
			uint8_t fbuf[16];
			size_t flen = g_ble_best_frame_len;
			if (flen > 0) {
				memcpy(fbuf, g_ble_best_frame_data, flen);
			}
			k_mutex_unlock(&g_ble_mutex);
				if (ftype != 0xFF && flen > 0) {
				printk("BLE: best RSSI=%d dBm addr=%s (token=%u) Eddystone frame=0x%02x len=%u data=",
					best, addr_str, token, ftype, (unsigned)flen);
				for (size_t i = 0; i < flen; i++) {
					printk("%02x", fbuf[i]);
				}
				printk("\n");

				/* If the best RSSI indicates the device is close enough, enqueue a LoRa send */
				if (g_lora_dev && best >= EDDYSTONE_CLOSE_RSSI) {
					/* Rapid blink to show a close device was found: schedule blue LED off after 100ms */
					if (device_is_ready(g_led_blue_dev)) {
						blue_led_set(true);
						k_work_schedule(&g_blue_led_off_work, K_MSEC(100));
					}
					struct lora_send_req req = {0};
					req.token = (uint32_t)k_uptime_get_32();
					req.rssi = best;
					k_mutex_lock(&g_ble_mutex, K_FOREVER);
					req.addr_valid = g_ble_best_addr_valid;
					if (req.addr_valid) {
						const uint8_t *b = g_ble_best_addr.a.val;
						memcpy(req.addr, b, 6);
					}
					req.eddystone_frame_type = ftype;
					req.frame_len = (uint8_t)MIN(flen, sizeof(req.frame_data));
					if (req.frame_len > 0) {
						memcpy(req.frame_data, fbuf, req.frame_len);
					}
					k_mutex_unlock(&g_ble_mutex);
					int qrc = k_msgq_put(&g_lora_msgq, &req, K_NO_WAIT);
					if (qrc != 0) {
						printk("BLE: LoRa msgq full, dropping send request\n");
					} else {
						/* Indicate a nearby device was found by lighting the red LED */
						if (device_is_ready(g_led_dev)) {
							led_set(true);
						}
					}
					/* LoRa send enqueued; re-arm INT1 after LoRa completes */
					/* lora_tx_thread will schedule rearm 200ms after TX completes */
					} else {
						printk("BLE: best RSSI %d below close threshold %d, not sending\n", best, EDDYSTONE_CLOSE_RSSI);
						/* No send will happen; turn LED off and re-arm INT1 after 200 ms */
						/* Turn off both blue scan indicator and main LED */
						if (device_is_ready(g_led_blue_dev)) {
							blue_led_set(false);
						}
						if (device_is_ready(g_led_dev)) {
							led_set(false);
						}
						k_work_schedule(&g_int_rearm_work, K_MSEC(200));
					}
			} else {
				printk("BLE: best RSSI=%d dBm addr=%s (token=%u)\n", best, addr_str, token);
				/* Best advertiser had no Eddystone frame payload — ensure LED is off */
				/* Best advertiser had no Eddystone frame payload — ensure LEDs are off */
				if (device_is_ready(g_led_blue_dev)) {
					blue_led_set(false);
				}
				if (device_is_ready(g_led_dev)) {
					led_set(false);
				}
		}
		}
	}
}
#endif
