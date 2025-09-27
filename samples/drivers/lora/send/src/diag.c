#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(lora_send);

#define LORA_NODE DT_ALIAS(lora0)

/* Helper to read and print antenna, busy and dio1 GPIO states from DT spec */
void diag_print_gpio_snapshot(const struct device *lora_dev, const char *tag)
{
    ARG_UNUSED(lora_dev);

#if DT_NODE_HAS_PROP(LORA_NODE, antenna_enable_gpios)
    const struct gpio_dt_spec ant = GPIO_DT_SPEC_GET(LORA_NODE, antenna_enable_gpios);
#else
    const struct gpio_dt_spec ant = {0};
#endif
#if DT_NODE_HAS_PROP(LORA_NODE, busy_gpios)
    const struct gpio_dt_spec busy = GPIO_DT_SPEC_GET(LORA_NODE, busy_gpios);
#else
    const struct gpio_dt_spec busy = {0};
#endif
#if DT_NODE_HAS_PROP(LORA_NODE, dio1_gpios)
    const struct gpio_dt_spec dio1 = GPIO_DT_SPEC_GET(LORA_NODE, dio1_gpios);
#else
    const struct gpio_dt_spec dio1 = {0};
#endif

    int val_ant = -2, val_busy = -2, val_dio1 = -2;

    if (ant.port) {
        gpio_pin_configure_dt(&ant, GPIO_INPUT);
        val_ant = gpio_pin_get_dt(&ant);
    }
    if (busy.port) {
        gpio_pin_configure_dt(&busy, GPIO_INPUT);
        val_busy = gpio_pin_get_dt(&busy);
    }
    if (dio1.port) {
        gpio_pin_configure_dt(&dio1, GPIO_INPUT);
        val_dio1 = gpio_pin_get_dt(&dio1);
    }

    LOG_INF("%s: ANT_EN=%d BUSY=%d DIO1=%d", tag, val_ant, val_busy, val_dio1);
}

/* Monitor thread: sample pins at 1ms intervals and log transitions with timestamps */
static struct k_thread diag_monitor_data;
static K_KERNEL_STACK_MEMBER(diag_monitor_stack, 1024);
static volatile bool diag_monitor_run = false;

static void diag_monitor_thread(void *p1, void *p2, void *p3)
{
    int duration_ms = (int)(uintptr_t)p1;
    int elapsed = 0;

    /* prepare specs */
#if DT_NODE_HAS_PROP(LORA_NODE, antenna_enable_gpios)
    const struct gpio_dt_spec ant = GPIO_DT_SPEC_GET(LORA_NODE, antenna_enable_gpios);
#else
    const struct gpio_dt_spec ant = {0};
#endif
#if DT_NODE_HAS_PROP(LORA_NODE, busy_gpios)
    const struct gpio_dt_spec busy = GPIO_DT_SPEC_GET(LORA_NODE, busy_gpios);
#else
    const struct gpio_dt_spec busy = {0};
#endif
#if DT_NODE_HAS_PROP(LORA_NODE, dio1_gpios)
    const struct gpio_dt_spec dio1 = GPIO_DT_SPEC_GET(LORA_NODE, dio1_gpios);
#else
    const struct gpio_dt_spec dio1 = {0};
#endif

    int last_ant = -2, last_busy = -2, last_dio1 = -2;

    if (ant.port) {
        gpio_pin_configure_dt(&ant, GPIO_INPUT);
        last_ant = gpio_pin_get_dt(&ant);
    }
    if (busy.port) {
        gpio_pin_configure_dt(&busy, GPIO_INPUT);
        last_busy = gpio_pin_get_dt(&busy);
    }
    if (dio1.port) {
        gpio_pin_configure_dt(&dio1, GPIO_INPUT);
        last_dio1 = gpio_pin_get_dt(&dio1);
    }

    LOG_DBG("diag_monitor: start for %d ms", duration_ms);
    diag_monitor_run = true;

    while (diag_monitor_run && (duration_ms <= 0 || elapsed < duration_ms)) {
        int v_ant = ant.port ? gpio_pin_get_dt(&ant) : -2;
        int v_busy = busy.port ? gpio_pin_get_dt(&busy) : -2;
        int v_dio1 = dio1.port ? gpio_pin_get_dt(&dio1) : -2;

        uint32_t now = k_uptime_get_32();

        if (v_ant != last_ant) {
            LOG_INF("MON %u ANT_EN -> %d", now, v_ant);
            last_ant = v_ant;
        }
        if (v_busy != last_busy) {
            LOG_INF("MON %u BUSY -> %d", now, v_busy);
            last_busy = v_busy;
        }
        if (v_dio1 != last_dio1) {
            LOG_INF("MON %u DIO1 -> %d", now, v_dio1);
            last_dio1 = v_dio1;
        }

        k_msleep(1);
        elapsed++;
    }

    diag_monitor_run = false;
    LOG_DBG("diag_monitor: exit after %d ms", elapsed);
    return;
}

void diag_start_monitor(int duration_ms)
{
    /* create a temporary thread to monitor */
    k_thread_create(&diag_monitor_data, diag_monitor_stack,
                    K_KERNEL_STACK_SIZEOF(diag_monitor_stack),
                    diag_monitor_thread, (void *)(uintptr_t)duration_ms, NULL, NULL,
                    K_PRIO_COOP(7), 0, K_NO_WAIT);
}

void diag_stop_monitor(void)
{
    diag_monitor_run = false;
}
