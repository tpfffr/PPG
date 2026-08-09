
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#include "ble.h"
#include "mlx90632_zephyr.h"

struct __packed sensor_packet {
	uint32_t timestamp_ms;
	int32_t object_mC;
	int32_t ambient_mC;
};

static atomic_t session_active = ATOMIC_INIT(1);

K_SEM_DEFINE(ble_ready_sem, 0, 1);

int measurement_session_start(void)
{
	atomic_set(&session_active, 1);
	return 0;
}

int measurement_session_stop(bool explicit_stop)
{
	ARG_UNUSED(explicit_stop);
	atomic_set(&session_active, 0);
	return 0;
}

int main(void)
{
	struct mlx90632_zephyr_sample sample;
	struct sensor_packet packet;
	uint16_t addr_reg = 0;
	int err;

    printk("MLX90632 BLE temperature stream\n");

    err = mlx90632_zephyr_read_i2c_address(&addr_reg);
    printk("mlx90632_zephyr_read_i2c_address: err=%d raw=0x%04X\n",
            err, addr_reg);

	if (err) {
		while (1) {
			k_sleep(K_SECONDS(1));
		}
	}

	err = mlx90632_zephyr_init();
	printk("mlx90632_zephyr_init: err=%d extended_supported=%d\n",
	       err, mlx90632_zephyr_extended_supported());

	if (err) {
		while (1) {
			k_sleep(K_SECONDS(1));
		}
	}

	err = ble_init();
	printk("ble_init: err=%d\n", err);

	while (1) {
		if (!atomic_get(&session_active)) {
			k_sleep(K_MSEC(100));
			continue;
		}

		err = mlx90632_zephyr_read_sample(&sample);
		if (err) {
			printk("mlx90632_zephyr_read_sample: err=%d\n", err);
		} else {
			packet.timestamp_ms = (uint32_t)k_uptime_get();
			packet.object_mC = sample.object_mC;
			packet.ambient_mC = sample.ambient_mC;

			if (ble_is_ready()) {
				int ble_err = ble_send_sensor_data(&packet, sizeof(packet));
				if (ble_err) {
					printk("ble_send_sensor_data: err=%d\n", ble_err);
				}
			}

			printk("t=%lu ambient=%ld mC object=%ld mC\n",
			       (unsigned long)packet.timestamp_ms,
			       (long)sample.ambient_mC,
			       (long)sample.object_mC);
		}

		k_sleep(K_MSEC(200));
	}

	return 0;
}
