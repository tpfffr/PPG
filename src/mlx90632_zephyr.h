#ifndef MLX90632_ZEPHYR_H_
#define MLX90632_ZEPHYR_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/sys/util_macro.h>

#ifndef BIT
#define BIT(x) (1U << (x))
#endif
#ifndef GENMASK
#define GENMASK(h, l) \
	((((1U << (h)) - 1U) | (1U << (h))) & ~((1U << (l)) - 1U))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))
#endif

#include "mlx90632.h"

struct mlx90632_zephyr_sample {
	int32_t ambient_mC;
	int32_t object_mC;
};

int mlx90632_zephyr_init(void);
bool mlx90632_zephyr_is_ready(void);
bool mlx90632_zephyr_extended_supported(void);
int mlx90632_zephyr_read_i2c_address(uint16_t *address_reg_value);
int mlx90632_zephyr_set_extended_mode(bool enable);
int mlx90632_zephyr_set_refresh_rate(mlx90632_meas_t rate);
int mlx90632_zephyr_set_emissivity(double emissivity);
int mlx90632_zephyr_read_sample(struct mlx90632_zephyr_sample *sample);

#endif /* MLX90632_ZEPHYR_H_ */
