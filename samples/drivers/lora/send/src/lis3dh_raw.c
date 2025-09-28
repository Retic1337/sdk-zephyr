/* Minimal LIS3DH raw I2C helper */
#include "lis3dh_raw.h"
#include <zephyr/device.h>
#if defined(CONFIG_I2C)
#include <zephyr/drivers/i2c.h>
#endif
#include <zephyr/sys/printk.h>
#include <zephyr/devicetree.h>

/* LIS3DH register addresses */
#define LIS3DH_WHO_AM_I 0x0F
#define LIS3DH_CTRL_REG1 0x20
/* Interrupt configuration registers (LIS3DH) */
#define LIS3DH_INT1_CFG  0x30 /* Interrupt 1 configuration */
#define LIS3DH_INT1_SRC  0x31 /* Interrupt 1 source (read to clear) */
#define LIS3DH_INT1_THS  0x32 /* Interrupt 1 threshold */
#define LIS3DH_INT1_DURATION 0x33 /* Interrupt 1 duration */

int lis3dh_raw_init_and_sleep(void)
{
#if defined(CONFIG_I2C)
    /* Use the I2C controller device (i2c1) and the sensor's DT reg address */
    const struct device *i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if (!device_is_ready(i2c)) {
        printk("lis3dh_raw: i2c controller not ready\n");
        return -ENODEV;
    }

    uint8_t who = 0;
    int rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_WHO_AM_I, &who);
    if (rc) {
        printk("lis3dh_raw: WHO_AM_I read failed: %d\n", rc);
        return rc;
    }
    printk("lis3dh_raw: WHO_AM_I=0x%02x\n", who);

    /* Leave device registers as configured by configure_int1.
     * We only probe WHO_AM_I here so the sensor remains able to
     * generate INT1 to wake the system while the MCU sleeps.
     */
    return 0;
#else
    printk("lis3dh_raw: CONFIG_I2C not enabled\n");
    return -ENOTSUP;
#endif
}

int lis3dh_raw_clear_int1_src(uint8_t *out_src)
{
#if defined(CONFIG_I2C)
    const struct device *i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if (!device_is_ready(i2c)) {
        printk("lis3dh_raw: i2c controller not ready\n");
        return -ENODEV;
    }
    /* Read INT1_SRC first (optional) */
    uint8_t src = 0;
    int rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_INT1_SRC, &src);
    if (rc) {
        printk("lis3dh_raw: INT1_SRC read failed: %d\n", rc);
        return rc;
    }
    /* According to LIS3DH behavior, reading the output registers (OUT_X/OUT_Y/OUT_Z)
     * will clear the interrupt source. Do a 6-byte burst read starting at 0x28
     * (OUT_X_L) with auto-increment. For I2C subaddress auto-increment the MSB
     * of the subaddress must be set (add 0x80).
     */
    uint8_t buf[6];
    const uint8_t out_start = 0x28 | 0x80; /* OUT_X_L with autoinc */
    rc = i2c_burst_read(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), out_start, buf, sizeof(buf));
    if (rc) {
        printk("lis3dh_raw: OUT XYZ burst read failed: %d\n", rc);
        return rc;
    }

    int16_t x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t z = (int16_t)((buf[5] << 8) | buf[4]);

    printk("lis3dh_raw: INT1_SRC=0x%02x; OUT_X=%d OUT_Y=%d OUT_Z=%d\n", src, x, y, z);
    if (out_src) {
        *out_src = src;
    }
    return 0;
#else
    printk("lis3dh_raw: CONFIG_I2C not enabled\n");
    return -ENOTSUP;
#endif
}

int lis3dh_raw_read_xyz(int16_t *x, int16_t *y, int16_t *z)
{
#if defined(CONFIG_I2C)
    const struct device *i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if (!device_is_ready(i2c)) {
        return -ENODEV;
    }
    uint8_t buf[6];
    const uint8_t out_start = 0x28 | 0x80;
    int rc = i2c_burst_read(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), out_start, buf, sizeof(buf));
    if (rc) {
        return rc;
    }
    if (x) *x = (int16_t)((buf[1] << 8) | buf[0]);
    if (y) *y = (int16_t)((buf[3] << 8) | buf[2]);
    if (z) *z = (int16_t)((buf[5] << 8) | buf[4]);
    return 0;
#else
    return -ENOTSUP;
#endif
}

void lis3dh_raw_dump_regs(void)
{
#if defined(CONFIG_I2C)
    const struct device *i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if (!device_is_ready(i2c)) {
        printk("lis3dh_raw: i2c not ready for dump\n");
        return;
    }
    uint8_t regs[] = {0x20, /* CTRL_REG1 */
                      0x21, /* CTRL_REG2 */
                      0x22, /* CTRL_REG3 */
                      0x23, /* CTRL_REG4 */
                      0x24, /* CTRL_REG5 */
                      0x30, /* INT1_CFG */
                      0x31, /* INT1_SRC */
                      0x32, /* INT1_THS */
                      0x33  /* INT1_DURATION */
                     };
    for (size_t i = 0; i < ARRAY_SIZE(regs); i++) {
        uint8_t v = 0;
        int rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), regs[i], &v);
        if (rc) {
            printk("lis3dh_raw: reg 0x%02x read failed: %d\n", regs[i], rc);
        } else {
            printk("lis3dh_raw: reg 0x%02x = 0x%02x\n", regs[i], v);
        }
    }
#else
    printk("lis3dh_raw: CONFIG_I2C not enabled\n");
#endif
}

/*
 * Configure INT1 to assert on any-motion based on threshold/duration.
 * threshold: 0..127 (LSB = ~16 mg for LIS3DH depending on FS)
 * duration: number of samples for which the condition must be met (0..127).
 * The function will: - set CTRL_REG1 to a low-power ODR (e.g. 10 Hz) while enabling the axes,
 * - program INT1_CFG to OR the X/Y/Z high events (any-motion),
 * - program INT1_THS and INT1_DURATION, and
 * - clear INT1_SRC by reading it.
 */
int lis3dh_raw_configure_int1(uint8_t threshold, uint8_t duration)
{
#if defined(CONFIG_I2C)
    const struct device *i2c = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if (!device_is_ready(i2c)) {
        printk("lis3dh_raw: i2c controller not ready\n");
        return -ENODEV;
    }

    int rc;
    /* Set device ODR and enable axes. We increase ODR to 100 Hz to reduce
     * interrupt latency compared to the previous 10 Hz setting. CTRL_REG1
     * bits[7:4] = ODR, bits[2:0] = XYZ enable.
     * ODR=0101 (100 Hz) -> 0x50; XYZ=0x07 -> 0x57
     */
    uint8_t ctrl1 = 0x57;
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_CTRL_REG1, ctrl1);
    if (rc) {
        printk("lis3dh_raw: CTRL_REG1 write failed (configure_int1): %d\n", rc);
        return rc;
    }

    /* INT1_CFG: enable XH, YH, ZH (any high event) -> 0x2A (example: XH|YH|ZH) */
    uint8_t int1_cfg = 0x2A; /* XH=1,YH=1,ZH=1 with capacitive bits cleared */
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_INT1_CFG, int1_cfg);
    if (rc) {
        printk("lis3dh_raw: INT1_CFG write failed: %d\n", rc);
        return rc;
    }

    /* INT1_THS: 7-bit threshold */
    uint8_t ths = threshold & 0x7F;
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_INT1_THS, ths);
    if (rc) {
        printk("lis3dh_raw: INT1_THS write failed: %d\n", rc);
        return rc;
    }

    /* INT1_DURATION: duration in number of samples */
    uint8_t dur = duration & 0x7F;
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_INT1_DURATION, dur);
    if (rc) {
        printk("lis3dh_raw: INT1_DURATION write failed: %d\n", rc);
        return rc;
    }

    /* Read INT1_SRC to clear any pending latched interrupt */
    uint8_t src = 0;
    rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), LIS3DH_INT1_SRC, &src);
    if (rc) {
        printk("lis3dh_raw: INT1_SRC read failed: %d\n", rc);
        return rc;
    }
    printk("lis3dh_raw: INT1_SRC=0x%02x (cleared)\n", src);

    /* Ensure INT1 is routed to the INT1 pin. We will disable the INT1 latch
     * so the INT1 pin generates a pulse on events (not latched). CTRL_REG3
     * bit I1_AOI1 (0x40) routes the AOI1 interrupt to INT1. CTRL_REG5 bit
     * LIR_INT1 (0x08) enables latch when set; here we clear it.
     */
    uint8_t reg3 = 0;
    rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), 0x22, &reg3);
    if (rc) {
        printk("lis3dh_raw: CTRL_REG3 read failed: %d\n", rc);
        return rc;
    }
    reg3 |= 0x40; /* I1_AOI1 -> route AOI1 to INT1 pin */
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), 0x22, reg3);
    if (rc) {
        printk("lis3dh_raw: CTRL_REG3 write failed: %d\n", rc);
        return rc;
    }

    uint8_t reg5 = 0;
    rc = i2c_reg_read_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), 0x24, &reg5);
    if (rc) {
        printk("lis3dh_raw: CTRL_REG5 read failed: %d\n", rc);
        return rc;
    }
    reg5 &= ~0x08; /* Clear LIR_INT1 -> INT1 will be a pulse (not latched) */
    rc = i2c_reg_write_byte(i2c, DT_REG_ADDR(DT_NODELABEL(lis3dh_accel)), 0x24, reg5);
    if (rc) {
        printk("lis3dh_raw: CTRL_REG5 write failed: %d\n", rc);
        return rc;
    }

    printk("lis3dh_raw: CTRL_REG3=0x%02x CTRL_REG5=0x%02x\n", reg3, reg5);

    return 0;
#else
    printk("lis3dh_raw: CONFIG_I2C not enabled\n");
    return -ENOTSUP;
#endif
}
