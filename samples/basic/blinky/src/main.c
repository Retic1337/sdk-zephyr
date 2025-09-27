#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/pm/device.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(main, CONFIG_LOG_DEFAULT_LEVEL);

/* Device definitions */
#define LED1_NODE DT_ALIAS(led1)  // Using Red LED (led1)
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(LED1_NODE, gpios);


/* UBX message definitions */
#define UBX_SYNC_1 0xB5
#define UBX_SYNC_2 0x62
#define UBX_CLASS_CFG 0x06
#define UBX_ID_PM2 0x3B

/* Power Management 2 Configuration */
#define PM2_VERSION 0x02        /* Message version 2 */
#define PM2_FLAGS_DUTY_CYCLING 0x00010000  /* Enable duty cycling */
#define PM2_UPDATE_PERIOD 5000  /* Update period in ms */
#define PM2_SEARCH_PERIOD 10000 /* Search period in ms */
#define PM2_GRID_OFFSET 0       /* Grid offset in ms */
#define PM2_ON_TIME 5000        /* On time in ms */
#define PM2_MIN_ACQ_TIME 0      /* Minimum acquisition time in ms */

/* UART and GPIO definitions */
#define UART_NODE DT_NODELABEL(uart0)
#define MAX_UBX_MSG_SIZE 128

/* Motion-detection removed from this application */

/* Reset pin control */
#define GNSS_NODE DT_CHILD(DT_NODELABEL(uart0), mia_m10q)
static const struct gpio_dt_spec reset_gpio = GPIO_DT_SPEC_GET(GNSS_NODE, reset_gpios);

/* LoRa device */
#define LORA_NODE DT_NODELABEL(lora0)
static const struct device *lora_dev = DEVICE_DT_GET(LORA_NODE);

static const struct device *uart_dev;
static uint8_t msg_buffer[MAX_UBX_MSG_SIZE];

#define BATTERY_ADC_DEV DEVICE_DT_GET(DT_NODELABEL(adc))
/* If your battery divider is connected to P0.31 the SAADC channel may be 0 on this board.
 * The scanner output showed the largest reading on ch=0, so use channel 0 by default.
 * If your board wiring differs, change this to the correct channel (0..7).
 */
#define BATTERY_ADC_CHANNEL_ID 7
/* Using SAADC internal reference (0.6V) and gain 1/6 is common on nRF parts.
 * With ADC_GAIN_1_6 the input voltage = raw/ADC_MAX * VREF / (1/6) = raw/ADC_MAX * VREF * 6
 *
 * NOTE: RTT scanner output on your device showed the largest reading on ch=7.
 * If your wiring or board revision differs, re-run the scanner (scan_adc_channels())
 * and update BATTERY_ADC_CHANNEL_ID accordingly.
 */
#define ADC_RESOLUTION 12
#define ADC_MAX_VALUE ((1 << ADC_RESOLUTION) - 1)
#define ADC_VREF_MV 600 /* internal SAADC reference in millivolts */
#define ADC_GAIN_DIV 6  /* ADC_GAIN_1_6 corresponds to division factor 6 in input->measured conversion */

/* Divider resistor values in ohms (Rtop = between battery and ADC mid, Rbot = between mid and GND)
 * Adjust if you change the voltage divider on the board.
 */
#define VBAT_R_TOP_OHMS     150000ULL
#define VBAT_R_BOT_OHMS     150000ULL

/* Measured divider calibration: if your DMM measured Vbat=3730 mV and divider midpoint=1710 mV,
 * the effective multiplier to recover Vbat from the ADC midpoint is 3730/1710.
 * Use integer numerator/denominator to avoid floats in the firmware.
 */
#define VBAT_DIVIDER_NUM    3730ULL
#define VBAT_DIVIDER_DEN    1710ULL

/* Conversion helpers: convert raw ADC sample -> input mV at ADC pin -> battery mV.
 * Uses 64-bit temporaries for safe integer math and rounds results.
 */
static int32_t adc_raw_to_input_mv(int32_t raw_sample)
{
    /* SAADC returns sign-extended 16-bit values; clamp negatives for single-ended use */
    if (raw_sample < 0) {
        raw_sample = 0;
    }

    /* Mask to configured resolution to be safe */
    raw_sample &= (int32_t)ADC_MAX_VALUE;

    /* input_mv = raw * REF_MV * GAIN_DIV / ADC_MAX_VALUE */
    int64_t tmp = (int64_t)raw_sample * (int64_t)ADC_VREF_MV * (int64_t)ADC_GAIN_DIV;
    tmp += (ADC_MAX_VALUE / 2); /* rounding */
    int32_t input_mv = (int32_t)(tmp / (int64_t)ADC_MAX_VALUE);
    return input_mv;
}

static int32_t adc_input_mv_to_vbat_mv(int32_t input_mv)
{
    /* Use calibrated divider factor: Vbat = input_mv * VBAT_DIVIDER_NUM / VBAT_DIVIDER_DEN */
    int64_t numer = (int64_t)input_mv * (int64_t)VBAT_DIVIDER_NUM;
    numer += (VBAT_DIVIDER_DEN / 2); /* rounding */
    int32_t vbat_mv = (int32_t)(numer / (int64_t)VBAT_DIVIDER_DEN);
    return vbat_mv;
}

static int32_t adc_raw_to_vbat_mv(int32_t raw_sample)
{
    int32_t in_mv = adc_raw_to_input_mv(raw_sample);
    return adc_input_mv_to_vbat_mv(in_mv);
}

/* Diagnostic: scan SAADC channels 0..7 and log readings. Useful to confirm which AIN pin
 * corresponds to the physical board pin (P0.31) and to spot channels that produce expected voltages.
 */
static int scan_adc_channels(void)
{
    const struct device *adc_dev = BATTERY_ADC_DEV;
    if (!device_is_ready(adc_dev)) {
        LOG_WRN("ADC device not ready (scan)");
        return -ENODEV;
    }

    int best_ch = -1;
    int32_t best_mv = -1;

    for (int ch = 0; ch <= 7; ch++) {
        struct adc_channel_cfg ch_cfg = {0};
        ch_cfg.gain = ADC_GAIN_1_6;
        ch_cfg.reference = ADC_REF_INTERNAL;
    ch_cfg.acquisition_time = ADC_ACQ_TIME_DEFAULT;
        ch_cfg.channel_id = ch;
        ch_cfg.differential = 0;

        int rc = adc_channel_setup(adc_dev, &ch_cfg);
        if (rc < 0) {
            LOG_WRN("scan: failed to setup ch %d: %d", ch, rc);
            continue;
        }

        int16_t sample_buffer[1];
        const struct adc_sequence seq = {
            .channels = BIT(ch),
            .buffer = sample_buffer,
            .buffer_size = sizeof(sample_buffer),
            .resolution = ADC_RESOLUTION,
        };

        rc = adc_read(adc_dev, &seq);
        if (rc < 0) {
            LOG_WRN("scan: adc_read ch %d failed: %d", ch, rc);
            continue;
        }

        int raw = sample_buffer[0];
        int32_t in_mv = adc_raw_to_input_mv((int32_t)raw);
        int32_t vbat_mv = adc_raw_to_vbat_mv((int32_t)raw);
        LOG_INF("SCAN ch=%d raw=%d input_mv=%d vbat_mv=%d", ch, raw, in_mv, vbat_mv);
        if (in_mv > best_mv) {
            best_mv = in_mv;
            best_ch = ch;
        }
        k_msleep(50);
    }

    if (best_ch >= 0) {
        LOG_INF("SCAN: best ch=%d input_mv=%d", best_ch, best_mv);
        return best_ch;
    }

    return -ENODATA;
}

static int read_battery_mv(int channel_id)
{
    const struct device *adc_dev = BATTERY_ADC_DEV;
    if (!device_is_ready(adc_dev)) {
        LOG_WRN("Battery ADC device not ready");
        return -ENODEV;
    }

    struct adc_channel_cfg ch_cfg = {0};
    /* Use internal reference and gain 1/6 for single-ended measurements on nRF SAADC */
    ch_cfg.gain = ADC_GAIN_1_6;
    ch_cfg.reference = ADC_REF_INTERNAL;
    ch_cfg.acquisition_time = ADC_ACQ_TIME_DEFAULT;
    ch_cfg.channel_id = channel_id;
    ch_cfg.differential = 0;

    int rc = adc_channel_setup(adc_dev, &ch_cfg);
    if (rc < 0) {
        LOG_ERR("Failed to setup ADC channel: %d", rc);
        return rc;
    }

    /* For high-impedance dividers, take several samples with a short delay and average them.
     * This reduces settling-related errors without requiring hardware changes.
     */
    const int SAMPLES = 8;
    const int SAMPLE_DELAY_MS = 50;
    int64_t sum = 0;
    int samples_taken = 0;
    int16_t sample_buffer[1];
    const struct adc_sequence sequence = {
        .channels = BIT(channel_id),
        .buffer = sample_buffer,
        .buffer_size = sizeof(sample_buffer),
        .resolution = ADC_RESOLUTION,
    };

    /* Allow the divider and SAADC front-end to settle */
    k_msleep(150);

    LOG_INF("Reading ADC channel %d: %d samples, delay %d ms", channel_id, SAMPLES, SAMPLE_DELAY_MS);
    for (int i = 0; i < SAMPLES; i++) {
        rc = adc_read(adc_dev, &sequence);
        if (rc < 0) {
            LOG_WRN("ADC read #%d failed: %d", i, rc);
            k_msleep(SAMPLE_DELAY_MS);
            continue;
        }
        int raw = sample_buffer[0];
        if (raw < 0) raw = 0;
        LOG_INF("ADC sample #%d raw=%d", i, raw);
        sum += (int64_t)raw;
        samples_taken++;
        k_msleep(SAMPLE_DELAY_MS);
    }

    if (samples_taken == 0) {
        LOG_ERR("No successful ADC samples");
        return -EIO;
    }

    int32_t avg_raw = (int32_t)(sum / samples_taken);
    LOG_INF("ADC avg_raw=%d samples=%d", avg_raw, samples_taken);
    int32_t vbat_mv = adc_raw_to_vbat_mv(avg_raw);
    LOG_INF("ADC computed vbat_mv=%d", vbat_mv);
    return (int)vbat_mv;
}

/* Function prototypes */

/* Function prototypes */
static int init_lora(void);
static int put_lora_to_sleep(void);
static void ubx_checksum(const uint8_t *data, size_t length, uint8_t *ck_a, uint8_t *ck_b);
static int send_ubx_message(const struct device *uart_dev, uint8_t cls, uint8_t id,
                          const uint8_t *payload, size_t payload_size);
static int configure_power_save_mode(const struct device *dev);

/**
 * @brief Initialize the LoRa device
 *
 * @return 0 on success, negative errno code on failure
 */
static int init_lora(void)
{
    struct lora_modem_config config;

    if (!device_is_ready(lora_dev)) {
        LOG_ERR("LoRa device not ready");
        return -ENODEV;
    }

    // The SX126x driver will automatically initialize with the device tree settings

    config.frequency = 915000000;  // 915 MHz
    config.bandwidth = BW_125_KHZ;
    config.datarate = SF_12;       // Spreading factor 12
    config.preamble_len = 8;
    config.coding_rate = CR_4_5;
    config.tx_power = 14;          // 14 dBm
    config.tx = true;              // Enable TX

    LOG_INF("Initializing LoRa device...");
    return lora_config(lora_dev, &config);
}

/**
 * @brief Put the LoRa device into sleep mode
 *
 * @return 0 on success, negative errno code on failure
 */
static int put_lora_to_sleep(void)
{
    if (!device_is_ready(lora_dev)) {
        LOG_ERR("LoRa device not ready");
        return -ENODEV;
    }

    LOG_INF("Putting LoRa device to sleep...");
    
    // Configure antenna switch GPIO to low power state
    const struct gpio_dt_spec rf_enable = GPIO_DT_SPEC_GET(DT_NODELABEL(lora0), antenna_enable_gpios);
    if (gpio_is_ready_dt(&rf_enable)) {
        gpio_pin_set_dt(&rf_enable, 0);  // Disable RF switch
    }

    // Power down configuration - minimum possible settings
    struct lora_modem_config config = {
        .frequency = 0,      // Zero frequency to minimize PLL activity
        .bandwidth = BW_125_KHZ,
        .datarate = SF_12,
        .preamble_len = 8,
        .coding_rate = CR_4_5,
        .tx_power = -127,    // Minimum possible power
        .tx = false          // Disable TX
    };

    int ret = lora_config(lora_dev, &config);
    if (ret < 0) {
        LOG_ERR("Failed to set minimum power: %d", ret);
        return ret;
    }

    k_sleep(K_MSEC(10));  // Wait for settings to take effect

    // Final standby command
    return lora_config(lora_dev, NULL);
}

/**
 * @brief Calculate Fletcher checksum for UBX message
 */
static void ubx_checksum(const uint8_t *data, size_t length, uint8_t *ck_a, uint8_t *ck_b)
{
    *ck_a = 0;
    *ck_b = 0;
    for (size_t i = 0; i < length; i++) {
        *ck_a += data[i];
        *ck_b += *ck_a;
    }
}

/**
 * @brief Send a UBX message over UART
 */
static int send_ubx_message(const struct device *uart_dev, uint8_t cls, uint8_t id,
                          const uint8_t *payload, size_t payload_size)
{
    if (!uart_dev) {
        LOG_ERR("UART device pointer is NULL");
        return -EINVAL;
    }

    uint8_t header[6];
    uint8_t ck_a, ck_b;

    /* Build the header: SYNC_1, SYNC_2, CLASS, ID, LENGTH (LSB, MSB) */
    header[0] = UBX_SYNC_1;
    header[1] = UBX_SYNC_2;
    header[2] = cls;
    header[3] = id;
    header[4] = payload_size & 0xFF;
    header[5] = (payload_size >> 8) & 0xFF;

    /* Check message size */
    if ((2 + payload_size) > MAX_UBX_MSG_SIZE) {
        LOG_ERR("Message too large");
        return -EINVAL;
    }

    /* Build message body */
    msg_buffer[0] = cls;
    msg_buffer[1] = id;
    memcpy(&msg_buffer[2], payload, payload_size);
    ubx_checksum(msg_buffer, 2 + payload_size, &ck_a, &ck_b);

    /* Send header */
    for (size_t i = 0; i < sizeof(header); i++) {
        uart_poll_out(uart_dev, header[i]);
    }

    /* Send payload */
    for (size_t i = 0; i < payload_size; i++) {
        uart_poll_out(uart_dev, payload[i]);
    }

    /* Send checksum */
    uart_poll_out(uart_dev, ck_a);
    uart_poll_out(uart_dev, ck_b);

    LOG_DBG("UBX message sent successfully");
    LOG_INF("UBX message sent: CLS=0x%02X, ID=0x%02X, Size=%d", cls, id, payload_size);

    return 0;
}



/* Motion-detection helpers removed from this application */



/**
 * @brief Configure power management settings for MIA-M10C
 */
static int configure_power_save_mode(const struct device *dev)
{
    uint8_t payload[44] = {0};  /* PM2 message payload size is 44 bytes */
    
    /* Payload Version */
    payload[0] = PM2_VERSION;
    
    /* Reserved byte */
    payload[1] = 0x00;
    
    /* Reserved word */
    payload[2] = 0x00;
    payload[3] = 0x00;
    
    /* Flags (Little endian) */
    uint32_t flags = PM2_FLAGS_DUTY_CYCLING;
    memcpy(&payload[4], &flags, 4);
    
    /* Update Period (Little endian) */
    uint32_t update_period = PM2_UPDATE_PERIOD;
    memcpy(&payload[8], &update_period, 4);
    
    /* Search Period (Little endian) */
    uint32_t search_period = PM2_SEARCH_PERIOD;
    memcpy(&payload[12], &search_period, 4);
    
    /* Grid Offset (Little endian) */
    uint32_t grid_offset = PM2_GRID_OFFSET;
    memcpy(&payload[16], &grid_offset, 4);
    
    /* On Time (Little endian) */
    uint32_t on_time = PM2_ON_TIME;
    memcpy(&payload[20], &on_time, 4);
    
    /* Minimum Acquisition Time (Little endian) */
    uint32_t min_acq_time = PM2_MIN_ACQ_TIME;
    memcpy(&payload[24], &min_acq_time, 4);
    
    /* Reserved bytes (20 bytes at the end) */
    /* Already zeroed by the initial memset */

    LOG_INF("Sending UBX-CFG-PM2 configuration");
    int ret = send_ubx_message(dev, UBX_CLASS_CFG, UBX_ID_PM2, payload, sizeof(payload));
    if (ret < 0) {
        LOG_ERR("Failed to send power management configuration");
        return ret;
    }
    
    LOG_INF("Power save mode configuration sent successfully");
    return 0;
}
int main(void)
{
    int ret;

    /* Initialize LED */
    if (!device_is_ready(led.port)) {
        LOG_ERR("LED device not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_ACTIVE);  // Configure and turn on LED
    if (ret < 0) {
        LOG_ERR("Failed to configure LED pin");
        return ret;
    }

    LOG_INF("LED1 turned on");

    /* Read battery voltage and print estimated charge over RTT/log backend */
    /* Diagnostic scan of channels to help confirm pin->channel mapping. Use detected best channel when available. */
    int detected_ch = scan_adc_channels();
    int use_ch = BATTERY_ADC_CHANNEL_ID;
    if (detected_ch >= 0) {
        use_ch = detected_ch;
        LOG_INF("Detected ADC best channel: %d", use_ch);
    } else {
        LOG_WRN("Using fallback battery ADC channel %d", BATTERY_ADC_CHANNEL_ID);
    }

    int vbat = read_battery_mv(use_ch);
    if (vbat > 0) {
        /* Estimate percentage: 3.0V = 0%, 4.2V = 100% */
        int pct = 0;
        if (vbat <= 3000) {
            pct = 0;
        } else if (vbat >= 4200) {
            pct = 100;
        } else {
            pct = (int)(((vbat - 3000) * 100) / (4200 - 3000));
        }
        LOG_INF("Battery: %d mV (%d%%)", vbat, pct);
    } else {
        LOG_WRN("Battery voltage not available");
    }

    /* No motion-detection work items to initialize */

    /* Initialize LoRa */
    ret = init_lora();
    if (ret < 0) {
        LOG_ERR("Failed to initialize LoRa device: %d", ret);
        return ret;
    }
    LOG_INF("LoRa device initialized successfully");

    /* Put LoRa to sleep immediately since we're not using it yet */
    ret = put_lora_to_sleep();
    if (ret < 0) {
        LOG_ERR("Failed to put LoRa device to sleep: %d", ret);
        return ret;
    }
    LOG_INF("LoRa device is now in sleep mode");

    /* Initialize GPIO for GNSS reset */
    if (!gpio_is_ready_dt(&reset_gpio)) {
        LOG_ERR("GNSS reset GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&reset_gpio, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        LOG_ERR("Failed to configure reset GPIO");
        return ret;
    }

    /* Initialize UART */
    uart_dev = DEVICE_DT_GET(UART_NODE);
    if (!device_is_ready(uart_dev)) {
        LOG_ERR("UART device not ready");
        return -ENODEV;
    }

    LOG_INF("UART device is ready");
    
    /* Reset the GNSS module */
    gpio_pin_set_dt(&reset_gpio, 1);
    k_sleep(K_MSEC(100));  /* Hold reset for 100ms */
    gpio_pin_set_dt(&reset_gpio, 0);
    k_sleep(K_MSEC(1000));  /* Wait longer for module to fully boot */

    /* Configure power save mode */
    ret = configure_power_save_mode(uart_dev);
    if (ret < 0) {
        LOG_ERR("Failed to configure power save mode");
        return ret;
    }

    /* Send hardware power-down command */
    uint8_t stop_payload[] = {
        0x00, 0x00,        // navBbrMask (clear=hardware reset)
        0x08, 0x00         // resetMode (Hardware reset to low-power mode)
    };

    ret = send_ubx_message(uart_dev, UBX_CLASS_CFG, 0x04, stop_payload, sizeof(stop_payload));
    if (ret < 0) {
        LOG_ERR("Failed to send power off command");
        return ret;
    }
    
    k_sleep(K_MSEC(100));  /* Wait for command to take effect */
    
    /* Force V_BACKUP low through reset pin to ensure complete shutdown */
    gpio_pin_set_dt(&reset_gpio, 1);
    k_sleep(K_MSEC(100));

    /* Disable UART to prevent any spurious communications */
    const struct device *const uart = DEVICE_DT_GET(UART_NODE);
    ret = pm_device_action_run(uart, PM_DEVICE_ACTION_SUSPEND);
    if (ret < 0) {
        LOG_WRN("Failed to disable UART: %d", ret);
    }
    
    /* Configure power save mode */
    ret = configure_power_save_mode(uart_dev);
    if (ret < 0) {
        LOG_ERR("Failed to configure power save mode: %d", ret);
        return ret;
    }
    
    LOG_INF("GNSS power save mode configured successfully");

    LOG_INF("All peripherals are initialized");

    /* Turn off LED1 */
    gpio_pin_set_dt(&led, 0);
    LOG_INF("LED1 turned off");
    return 0;
}
