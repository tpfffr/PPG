#include "mlx90632_zephyr.h"

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

struct mlx90632_calibration_data {
	int32_t p_r;
	int32_t p_g;
	int32_t p_t;
	int32_t p_o;
	int32_t ea;
	int32_t eb;
	int32_t fa;
	int32_t fb;
	int32_t ga;
	int16_t gb;
	int16_t ka;
	int16_t ha;
	int16_t hb;
};

static const struct i2c_dt_spec mlx90632_i2c = I2C_DT_SPEC_GET(DT_NODELABEL(mlx90632));
static struct mlx90632_calibration_data mlx90632_cal;
static bool mlx90632_ready;
static bool mlx90632_extended_supported_flag;
static bool mlx90632_extended_mode_flag;

static int mlx90632_reg_read_u16(uint16_t reg, uint16_t *value)
{
	uint8_t addr_buf[2] = {
		(uint8_t)(reg >> 8),
		(uint8_t)(reg & 0xFF),
	};
	uint8_t data_buf[2];
	int err;

	if (value == NULL) {
		return -EINVAL;
	}

	err = i2c_write_read_dt(&mlx90632_i2c, addr_buf, sizeof(addr_buf),
				data_buf, sizeof(data_buf));
	if (err) {
		return err;
	}

	*value = sys_get_be16(data_buf);
	return 0;
}

static int mlx90632_reg_write_u16(uint16_t reg, uint16_t value)
{
	uint8_t tx_buf[4] = {
		(uint8_t)(reg >> 8),
		(uint8_t)(reg & 0xFF),
		(uint8_t)(value >> 8),
		(uint8_t)(value & 0xFF),
	};

	return i2c_write_dt(&mlx90632_i2c, tx_buf, sizeof(tx_buf));
}

static int mlx90632_reg_read_s16(uint16_t reg, int16_t *value)
{
	uint16_t raw;
	int err;

	if (value == NULL) {
		return -EINVAL;
	}

	err = mlx90632_reg_read_u16(reg, &raw);
	if (err) {
		return err;
	}

	*value = (int16_t)raw;
	return 0;
}

static int mlx90632_reg_read_s32(uint16_t reg, int32_t *value)
{
	uint16_t low;
	uint16_t high;
	int err;

	if (value == NULL) {
		return -EINVAL;
	}

	err = mlx90632_reg_read_u16(reg, &low);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_u16(reg + 1U, &high);
	if (err) {
		return err;
	}

	*value = (int32_t)(((uint32_t)high << 16) | low);
	return 0;
}

static int mlx90632_load_calibration(void)
{
	int err;

	err = mlx90632_reg_read_s32(MLX90632_EE_P_R, &mlx90632_cal.p_r);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_P_G, &mlx90632_cal.p_g);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_P_T, &mlx90632_cal.p_t);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_P_O, &mlx90632_cal.p_o);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_Ea, &mlx90632_cal.ea);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_Eb, &mlx90632_cal.eb);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_Fa, &mlx90632_cal.fa);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_Fb, &mlx90632_cal.fb);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s32(MLX90632_EE_Ga, &mlx90632_cal.ga);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s16(MLX90632_EE_Gb, &mlx90632_cal.gb);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s16(MLX90632_EE_Ka, &mlx90632_cal.ka);
	if (err) {
		return err;
	}

	err = mlx90632_reg_read_s16(MLX90632_EE_Ha, &mlx90632_cal.ha);
	if (err) {
		return err;
	}

	return mlx90632_reg_read_s16(MLX90632_EE_Hb, &mlx90632_cal.hb);
}

int32_t mlx90632_i2c_read(int16_t register_address, uint16_t *value)
{
	return mlx90632_reg_read_u16((uint16_t)register_address, value);
}

int32_t mlx90632_i2c_write(int16_t register_address, uint16_t value)
{
	return mlx90632_reg_write_u16((uint16_t)register_address, value);
}

void usleep(int min_range, int max_range)
{
	int sleep_us = MAX(min_range, max_range);

	if (sleep_us > 0) {
		k_usleep(sleep_us);
	}
}

void msleep(int msecs)
{
	if (msecs > 0) {
		k_msleep(msecs);
	}
}

int mlx90632_zephyr_init(void)
{
	int err;

	if (!device_is_ready(mlx90632_i2c.bus)) {
		return -ENODEV;
	}

	err = mlx90632_init();
	if (err < 0 && err != ERANGE) {
		return err;
	}

	mlx90632_extended_supported_flag = (err == ERANGE);
	mlx90632_extended_mode_flag = false;

	err = mlx90632_set_meas_type(MLX90632_MTYP_MEDICAL);
	if (err) {
		return err;
	}

	err = mlx90632_load_calibration();
	if (err) {
		return err;
	}

	mlx90632_set_emissivity(1.0);
	mlx90632_ready = true;
	return 0;
}

bool mlx90632_zephyr_is_ready(void)
{
	return mlx90632_ready;
}

bool mlx90632_zephyr_extended_supported(void)
{
	return mlx90632_extended_supported_flag;
}

int mlx90632_zephyr_read_i2c_address(uint16_t *address_reg_value)
{
	if (address_reg_value == NULL) {
		return -EINVAL;
	}

	if (!device_is_ready(mlx90632_i2c.bus)) {
		return -ENODEV;
	}

	return mlx90632_reg_read_u16(MLX90632_REG_I2C_ADDR, address_reg_value);
}

int mlx90632_zephyr_set_extended_mode(bool enable)
{
	uint8_t meas_type;
	int err;

	if (!mlx90632_ready) {
		return -EACCES;
	}

	if (enable && !mlx90632_extended_supported_flag) {
		return -ENOTSUP;
	}

	meas_type = enable ? MLX90632_MTYP_EXTENDED : MLX90632_MTYP_MEDICAL;
	err = mlx90632_set_meas_type(meas_type);
	if (err) {
		return err;
	}

	mlx90632_extended_mode_flag = enable;
	return 0;
}

int mlx90632_zephyr_set_refresh_rate(mlx90632_meas_t rate)
{
	if (!mlx90632_ready) {
		return -EACCES;
	}

	return mlx90632_set_refresh_rate(rate);
}

int mlx90632_zephyr_set_emissivity(double emissivity)
{
	if (!mlx90632_ready) {
		return -EACCES;
	}

	if (!isfinite(emissivity) || emissivity <= 0.0) {
		return -EINVAL;
	}

	mlx90632_set_emissivity(emissivity);
	return 0;
}

int mlx90632_zephyr_read_sample(struct mlx90632_zephyr_sample *sample)
{
	int err;

	if (sample == NULL) {
		return -EINVAL;
	}

	if (!mlx90632_ready) {
		return -EACCES;
	}

	if (mlx90632_extended_mode_flag) {
		int16_t ambient_new_raw;
		int16_t ambient_old_raw;
		int16_t object_new_raw;
		double ambient_pre;
		double object_pre;
		double ambient_c;
		double object_c;

		err = mlx90632_read_temp_raw_extended(&ambient_new_raw, &ambient_old_raw,
						      &object_new_raw);
		if (err) {
			return err;
		}

		ambient_c = mlx90632_calc_temp_ambient_extended(
			ambient_new_raw, ambient_old_raw,
			mlx90632_cal.p_t, mlx90632_cal.p_r, mlx90632_cal.p_g,
			mlx90632_cal.p_o, mlx90632_cal.gb);
		ambient_pre = mlx90632_preprocess_temp_ambient_extended(
			ambient_new_raw, ambient_old_raw, mlx90632_cal.gb);
		object_pre = mlx90632_preprocess_temp_object_extended(
			object_new_raw, ambient_new_raw, ambient_old_raw, mlx90632_cal.ka);
		object_c = mlx90632_calc_temp_object_extended(
			(int32_t)object_pre, (int32_t)ambient_pre, ambient_c,
			mlx90632_cal.ea, mlx90632_cal.eb, mlx90632_cal.ga,
			mlx90632_cal.fa, mlx90632_cal.fb, mlx90632_cal.ha, mlx90632_cal.hb);

		sample->ambient_mC = (int32_t)lround(ambient_c * 1000.0);
		sample->object_mC = (int32_t)lround(object_c * 1000.0);
		return 0;
	}

	{
		int16_t ambient_new_raw;
		int16_t ambient_old_raw;
		int16_t object_new_raw;
		int16_t object_old_raw;
		double ambient_pre;
		double object_pre;
		double ambient_c;
		double object_c;

		err = mlx90632_read_temp_raw(&ambient_new_raw, &ambient_old_raw,
					     &object_new_raw, &object_old_raw);
		if (err) {
			return err;
		}

		ambient_c = mlx90632_calc_temp_ambient(
			ambient_new_raw, ambient_old_raw,
			mlx90632_cal.p_t, mlx90632_cal.p_r, mlx90632_cal.p_g,
			mlx90632_cal.p_o, mlx90632_cal.gb);
		ambient_pre = mlx90632_preprocess_temp_ambient(
			ambient_new_raw, ambient_old_raw, mlx90632_cal.gb);
		object_pre = mlx90632_preprocess_temp_object(
			object_new_raw, object_old_raw, ambient_new_raw, ambient_old_raw,
			mlx90632_cal.ka);
		object_c = mlx90632_calc_temp_object(
			(int32_t)object_pre, (int32_t)ambient_pre,
			mlx90632_cal.ea, mlx90632_cal.eb, mlx90632_cal.ga,
			mlx90632_cal.fa, mlx90632_cal.fb, mlx90632_cal.ha, mlx90632_cal.hb);

		sample->ambient_mC = (int32_t)lround(ambient_c * 1000.0);
		sample->object_mC = (int32_t)lround(object_c * 1000.0);
	}

	return 0;
}
