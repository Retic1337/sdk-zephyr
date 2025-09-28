/* Minimal raw I2C helper for LIS3DH (probe and sleep)
 * Uses Zephyr I2C APIs directly. Keeps simple and small.
 */
#ifndef LIS3DH_RAW_H
#define LIS3DH_RAW_H

#include <zephyr/types.h>

int lis3dh_raw_init_and_sleep(void);
int lis3dh_raw_configure_int1(uint8_t threshold, uint8_t duration);
/* Clear INT1 source and optionally return the INT1_SRC byte via out_src
 * If out_src is NULL the function will just clear registers and return 0 on
 * success. On error a negative errno is returned; on success 0 is returned
 */
int lis3dh_raw_clear_int1_src(uint8_t *out_src);
int lis3dh_raw_read_xyz(int16_t *x, int16_t *y, int16_t *z);
void lis3dh_raw_dump_regs(void);

#endif /* LIS3DH_RAW_H */
