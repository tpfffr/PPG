#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/sys/poweroff.h>
#include <hal/nrf_gpio.h>
#include <zephyr/pm/device.h>
#include <hal/nrf_power.h>
#include <nrfx.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/time_units.h>
#include <zephyr/sys/util.h>
#include <limits.h>

#include "max32664c.h"
#include "max32664c_api.h"
#include "ble.h"
#include "event_log.h"
#include "mlx90632_zephyr.h"


/* --- Hardware Pin Definitions --- */
#define MAX32664_RSTN_PIN  8  // Pin 1.13 (Reset)
#define MAX32664_MFIO_PIN  5   // Pin 0.3  (Multi-Function IO)
#define PACKET_LEN 20
#define SENSOR_RING_CAPACITY 2000
#define MAX_FETCH_PER_PASS 10
#define MAX_NOTIFY_BATCHES_PER_PASS 1
#define BACKLOG_NOTIFY_BOOST_THRESHOLD 50
#define MAX_NOTIFY_BATCHES_PER_PASS_BOOSTED 2
#define DEBUG_STATS_INTERVAL_MS 1000
#define BLE_TX_THREAD_STACK_SIZE 2048
#define BLE_TX_THREAD_PRIORITY 5
#define MLX_THREAD_STACK_SIZE 2048
#define MLX_THREAD_PRIORITY   6
#define BATTERY_THREAD_STACK_SIZE 1024
#define BATTERY_THREAD_PRIORITY   7

struct __packed sensor_packet {
    uint32_t data[3];
};

/* Structure for BLE data transmission */
static void pack_sensor_packet(
    struct sensor_packet *packet,
    uint32_t counter,
    uint32_t green,
    uint32_t red,
    uint32_t ir,
    uint16_t object_temp,
    uint16_t ambient_temp,
    uint8_t battery)
{
    green        &= 0x7FFFFU;
    red          &= 0x7FFFFU;
    ir           &= 0x7FFFFU;
    object_temp  &= 0x0FFFU;
    ambient_temp &= 0x0FFFU;
    battery      &= 0x0FU;
    counter      &= 0x07FFU; /* 11 bits */

    packet->data[0] =
        green |
        ((red & 0x1FFFU) << 19);

    packet->data[1] =
        ((red >> 13) & 0x3FU) |
        (ir << 6) |
        ((uint32_t)(object_temp & 0x7FU) << 25);

    packet->data[2] =
        ((object_temp >> 7) & 0x1FU) |
        ((uint32_t)ambient_temp << 5) |
        ((uint32_t)battery << 17) |
        (counter << 21);
}

/* Structure for BLE data transmission */
// struct __packed sensor_packet {
//     uint32_t timestamp;
//     uint32_t ecg;   // GREEN LED Data
//     uint32_t resp;  // Battery Data
// };

struct sensor_ring_buffer {
    struct sensor_packet packets[SENSOR_RING_CAPACITY];
    size_t write_idx;
    size_t read_idx;
    size_t used;
    uint32_t overwritten_samples;
};


static atomic_t latest_object_encoded;
static atomic_t latest_ambient_encoded;
static atomic_t last_battery_encoded;
static struct sensor_ring_buffer sample_ring;
static struct sensor_packet notify_batch[PACKET_LEN];
static atomic_t session_active = ATOMIC_INIT(0);
static atomic_t explicit_stop_requested = ATOMIC_INIT(0);
static uint64_t session_start_ms;
static bool sensor_streaming;

K_MUTEX_DEFINE(session_lock);
static K_MUTEX_DEFINE(ring_lock);

static K_THREAD_STACK_DEFINE(ble_tx_thread_stack, BLE_TX_THREAD_STACK_SIZE);
static struct k_thread ble_tx_thread_data;
static K_THREAD_STACK_DEFINE(mlx_thread_stack, MLX_THREAD_STACK_SIZE);
static struct k_thread mlx_thread_data;
static K_THREAD_STACK_DEFINE(battery_thread_stack, BATTERY_THREAD_STACK_SIZE);
static struct k_thread battery_thread_data;

K_SEM_DEFINE(ble_ready_sem, 0, 1);

static int regulators_init(void)
{
    NRF_POWER->DCDCEN0 = 1;  /* REG0 -> DC/DC */
    NRF_POWER->DCDCEN  = 0;  /* REG1 -> LDO  */
    NRF_SPIM3->ENABLE = 0;
    *(volatile uint32_t *)0x4002F004 = 1;

    return 0;
}

SYS_INIT(regulators_init, PRE_KERNEL_1, 0);

const struct device *gpio0_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
const struct device *max32664_dev;
static const struct adc_dt_spec adc_channel = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));
const struct i2c_dt_spec max32664_i2c_spec = I2C_DT_SPEC_GET(DT_NODELABEL(max32664));

extern int max32664c_init(const struct device *dev);
extern int max32664c_pm_action(const struct device *dev, enum pm_device_action action);
extern int max32664c_disable_sensors(const struct device *dev);
extern int max32664c_afe_write_reg(const struct device *dev, uint8_t reg, uint8_t val);

uint32_t read_battery_mv(void);
void on_ble_connect(struct bt_conn *conn, uint8_t err);
void on_ble_disconnect(struct bt_conn *conn, uint8_t reason);
extern int max32664c_i2c_transmit(const struct device *dev, uint8_t *tx_buf, uint8_t tx_len,
                                  uint8_t *rx_buf, uint32_t rx_len, uint16_t delay_ms);
int measurement_session_start(void);
int measurement_session_stop(bool explicit_stop);


int16_t adc_buf;
struct adc_sequence sequence = {
    .buffer = &adc_buf,
    .buffer_size = sizeof(adc_buf),
};

static uint16_t encode_temperature(int32_t temperature_mC)
{
    temperature_mC = CLAMP(temperature_mC, 20000, 50000);

    return (uint16_t)((temperature_mC - 20000 + 5) / 10);
}

static uint8_t encode_battery(uint32_t battery_mV)
{
    battery_mV = CLAMP(battery_mV, 3000U, 4300U);

    /* Round to the nearest 100 mV. */
    return (uint8_t)((battery_mV - 3000U + 50U) / 100U);
}

static void mlx_thread(void *arg1, void *arg2, void *arg3)
{
    struct mlx90632_zephyr_sample sample;

    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (1) {
        if (atomic_get(&session_active)) {
            int err = mlx90632_zephyr_read_sample(&sample);

            if (!err) {
                atomic_set(&latest_object_encoded, encode_temperature(sample.object_mC));
                atomic_set(&latest_ambient_encoded, encode_temperature(sample.ambient_mC));
            }

        }

        k_msleep(250);
    }
}

static void battery_thread(void *arg1, void *arg2, void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (1) {
        if (atomic_get(&session_active)) {
            uint32_t battery_mv = read_battery_mv();

            if (battery_mv != 0U) {
                atomic_set(
                    &last_battery_encoded,
                    encode_battery(battery_mv)
                );
            }
        }

        k_msleep(60000);
    }
}


uint32_t read_battery_mv(void) {
    if (adc_read(adc_channel.dev, &sequence) < 0) return 0;

    int32_t val_uv = adc_buf;
    adc_raw_to_microvolts_dt(&adc_channel, &val_uv);
    return (uint32_t)((val_uv * 5 + 500) / 1000);
}

void on_ble_connect(struct bt_conn *conn, uint8_t err) {
    int start_err = 0;

    ARG_UNUSED(conn);
    event_log_add(EVENT_LOG_BLE_CONNECTED, err);
    event_log_dump();

    max32664c_reset_hub(max32664_dev);
    max32664c_reset_sample_counter_state();
    // sample_ring_clear();
    k_msleep(20);
    err = max32664c_set_mode_raw(max32664_dev);

    if (!err && !atomic_get(&session_active)) {
        start_err = measurement_session_start();
    }

    printk("Application BLE connected err=%u session_active=%ld\n",
           err, (long)atomic_get(&session_active));
    if (start_err) {
        printk("Auto-start session failed err=%d\n", start_err);
    }
}

void on_ble_disconnect(struct bt_conn *conn, uint8_t reason)
{
    event_log_add(EVENT_LOG_BLE_DISCONNECTED, reason);
    volatile uint8_t disconnect_reason = reason;

    int err = measurement_session_stop(true);

    if (err) {
        printk("Failed to stop session on BLE disconnect err=%d\n", err);
    }

    ARG_UNUSED(conn);
    printk("Application BLE disconnected reason=%u explicit_stop=%ld session_active=%ld\n",
           reason,
           (long)atomic_get(&explicit_stop_requested),
           (long)atomic_get(&session_active));
}

struct bt_conn_cb connection_callbacks = {
    .connected = on_ble_connect,
    .disconnected = on_ble_disconnect,
};

static void sample_ring_clear(void)
{
    k_mutex_lock(&ring_lock, K_FOREVER);
    sample_ring.write_idx = 0;
    sample_ring.read_idx = 0;
    sample_ring.used = 0;
    k_mutex_unlock(&ring_lock);
}

static void sample_ring_push(const struct sensor_packet *packet)
{
    k_mutex_lock(&ring_lock, K_FOREVER);
    if (sample_ring.used == SENSOR_RING_CAPACITY) {
        sample_ring.read_idx = (sample_ring.read_idx + 1U) % SENSOR_RING_CAPACITY;
        sample_ring.used--;
        sample_ring.overwritten_samples++;
    }

    sample_ring.packets[sample_ring.write_idx] = *packet;
    sample_ring.write_idx = (sample_ring.write_idx + 1U) % SENSOR_RING_CAPACITY;
    sample_ring.used++;
    k_mutex_unlock(&ring_lock);
}

static size_t sample_ring_peek_batch(struct sensor_packet *dest, size_t max_packets)
{
    size_t to_copy;

    k_mutex_lock(&ring_lock, K_FOREVER);
    to_copy = MIN(sample_ring.used, max_packets);

    for (size_t i = 0; i < to_copy; i++) {
        size_t idx = (sample_ring.read_idx + i) % SENSOR_RING_CAPACITY;
        dest[i] = sample_ring.packets[idx];
    }

    k_mutex_unlock(&ring_lock);
    return to_copy;
}

static void sample_ring_consume(size_t count)
{
    size_t consumed;

    k_mutex_lock(&ring_lock, K_FOREVER);
    consumed = MIN(count, sample_ring.used);
    sample_ring.read_idx = (sample_ring.read_idx + consumed) % SENSOR_RING_CAPACITY;
    sample_ring.used -= consumed;
    k_mutex_unlock(&ring_lock);
}

static size_t sample_ring_used(void)
{
    size_t used;

    k_mutex_lock(&ring_lock, K_FOREVER);
    used = sample_ring.used;
    k_mutex_unlock(&ring_lock);

    return used;
}

static void ble_tx_thread(void *arg1, void *arg2, void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (1) {
        size_t notify_budget = MAX_NOTIFY_BATCHES_PER_PASS;

        if (sample_ring_used() >= BACKLOG_NOTIFY_BOOST_THRESHOLD) {
            notify_budget = MAX_NOTIFY_BATCHES_PER_PASS_BOOSTED;
        }

        for (size_t i = 0; i < notify_budget; i++) {
            size_t batch_count = sample_ring_peek_batch(notify_batch, PACKET_LEN);
            int err;

            if (!ble_is_ready()) {
                break;
            }

            if (batch_count < PACKET_LEN) {
                break;
            }

            err = ble_send_sensor_data(notify_batch,
                                       batch_count * sizeof(notify_batch[0]));

            if (err) {
                printk("BLE send failed with err=%d\n", err);
                break;
            }

            sample_ring_consume(batch_count);
        }

        k_msleep(15);
    }
}

static int sensor_stream_start_locked(void)
{
    int err;
    struct sensor_value red_curr = { .val1 = 5 };
    struct sensor_value ir_curr = { .val1 = 5 };
    struct sensor_value green_curr = { .val1 = 5 };

    if (sensor_streaming) {
        return 0;
    }

    gpio_pin_configure(gpio0_dev, MAX32664_RSTN_PIN, GPIO_OUTPUT_HIGH);
    gpio_pin_configure(gpio0_dev, MAX32664_MFIO_PIN, GPIO_OUTPUT_HIGH);
    k_msleep(20);

    sensor_attr_set(max32664_dev, SENSOR_CHAN_RED, SENSOR_ATTR_CONFIGURATION, &red_curr);
    sensor_attr_set(max32664_dev, SENSOR_CHAN_IR, SENSOR_ATTR_CONFIGURATION, &ir_curr);
    sensor_attr_set(max32664_dev, SENSOR_CHAN_GREEN, SENSOR_ATTR_CONFIGURATION, &green_curr);
    sensor_attr_set(max32664_dev, SENSOR_CHAN_GREEN2, SENSOR_ATTR_CONFIGURATION, &green_curr);

    err = max32664c_set_mode_raw(max32664_dev);
    if (!err) {
        sensor_streaming = true;
        printk("Measurement session started\n");
    } else {
        printk("Failed to enter raw mode err=%d\n", err);
    }

    return err;
}

static int sensor_stream_stop_locked(void)
{
    int err = 0;
    struct sensor_value idle = { .val1 = MAX32664C_OP_MODE_IDLE };

    if (!sensor_streaming) {
        return 0;
    }

    err = sensor_attr_set(max32664_dev, SENSOR_CHAN_ALL,
                          SENSOR_ATTR_MAX32664C_OP_MODE, &idle);
    if (err) {
        printk("Failed to set sensor idle err=%d\n", err);
    }

    k_msleep(20);
    gpio_pin_set(gpio0_dev, MAX32664_RSTN_PIN, 1);
    gpio_pin_set(gpio0_dev, MAX32664_MFIO_PIN, 1);
    k_msleep(20);

    sensor_streaming = false;
    printk("Measurement session stopped\n");

    return err;
}

int measurement_session_start(void)
{
    int err;

    k_mutex_lock(&session_lock, K_FOREVER);

    atomic_set(&session_active, 0);
    atomic_set(&explicit_stop_requested, 0);
    sample_ring_clear();
    max32664c_reset_sample_counter_state();

    err = sensor_stream_start_locked();

    if (!err) {
        session_start_ms = k_uptime_get();
        atomic_set(&session_active, 1);
    }

    event_log_add(EVENT_LOG_SESSION_START, err);
    k_mutex_unlock(&session_lock);

    return err;
}

int measurement_session_stop(bool explicit_stop)
{
    int err;

    k_mutex_lock(&session_lock, K_FOREVER);
    atomic_set(&explicit_stop_requested, explicit_stop ? 1 : 0);
    atomic_set(&session_active, 0);

    err = sensor_stream_stop_locked();
    // sample_ring_clear();
    event_log_add(EVENT_LOG_SESSION_STOP, err);

    k_mutex_unlock(&session_lock);

    return err;
}




/* --- Main Application --- */
int main(void) {

    k_msleep(100);
    event_log_init();
    event_log_add(EVENT_LOG_BOOT, (int16_t)(event_log_boot_count() & 0x7FFFu));
    event_log_add(EVENT_LOG_MAIN_ENTER, 0);

    uint16_t addr_reg = 0;
    int err;

    printk("MLX90632 BLE temperature stream\n");

    err = mlx90632_zephyr_read_i2c_address(&addr_reg);
    printk("mlx90632_zephyr_read_i2c_address: err=%d raw=0x%04X\n",
            err, addr_reg);

    err = mlx90632_zephyr_init();
	printk("mlx90632_zephyr_init: err=%d extended_supported=%d\n",
	       err, mlx90632_zephyr_extended_supported());

    if (!err) {
        k_thread_create(&mlx_thread_data, mlx_thread_stack,
                        K_THREAD_STACK_SIZEOF(mlx_thread_stack),
                        mlx_thread, NULL, NULL, NULL,
                        MLX_THREAD_PRIORITY, 0, K_NO_WAIT);
    }

    if (adc_is_ready_dt(&adc_channel)) {
        adc_channel_setup_dt(&adc_channel);
        adc_sequence_init_dt(&adc_channel, &sequence);

        uint32_t battery_mv = read_battery_mv();

        if (battery_mv != 0U) {
            atomic_set(&last_battery_encoded,
                    encode_battery(battery_mv));
        }

        k_thread_create(&battery_thread_data, battery_thread_stack,
                        K_THREAD_STACK_SIZEOF(battery_thread_stack),
                        battery_thread, NULL, NULL, NULL,
                        BATTERY_THREAD_PRIORITY, 0, K_NO_WAIT);
    }

    gpio_pin_configure(gpio0_dev, MAX32664_RSTN_PIN, GPIO_OUTPUT_HIGH);
    gpio_pin_configure(gpio0_dev, MAX32664_MFIO_PIN, GPIO_OUTPUT_HIGH);

    max32664_dev = DEVICE_DT_GET(DT_NODELABEL(max32664));
    if (!device_is_ready(max32664_dev)) {
        printk("WARNING: MAX32664 driver not ready yet.\n");
    // } else {
    //     event_log_add(EVENT_LOG_SENSOR_READY, 1);
    }

    bt_conn_cb_register(&connection_callbacks);
    // event_log_add(EVENT_LOG_BLE_INIT_START, 0);
    ble_init();
    // event_log_add(EVENT_LOG_BLE_INIT_DONE, 0);
    printk("Advertising started. Waiting for connection...\n");
    // event_log_add(EVENT_LOG_ADV_STARTED, 0);

    k_msleep(100);
    k_thread_create(&ble_tx_thread_data, ble_tx_thread_stack,
                    K_THREAD_STACK_SIZEOF(ble_tx_thread_stack),
                    ble_tx_thread, NULL, NULL, NULL,
                    BLE_TX_THREAD_PRIORITY, 0, K_NO_WAIT);

    struct sensor_value green = { .val1 = 0 };
    // struct sensor_value green2 = { .val1 = 0 };
    struct sensor_value red = { .val1 = 0 };
    struct sensor_value ir = { .val1 = 0 };
    struct sensor_value counter = { .val1 = 0 };

    while (1) {

        for (size_t i = 0; i < MAX_FETCH_PER_PASS; i++) {
            struct sensor_packet packet;
            int err;
            // size_t ring_used_now;
            k_mutex_lock(&session_lock, K_FOREVER); // Protect the fetch operation
            if (!atomic_get(&session_active)) {
                k_mutex_unlock(&session_lock);
                break;
            }

            // err = mlx90632_zephyr_read_sample(&sample);
            // printk("mlx90632_zephyr_read_sample: err=%d ambient=%ld mC object=%ld mC\n",
            //        err, (long)sample.ambient_mC, (long)sample.object_mC);

            err = sensor_sample_fetch(max32664_dev);
            if (!err) {
                sensor_channel_get(max32664_dev, SENSOR_CHAN_GREEN, &green);
                // sensor_channel_get(max32664_dev, SENSOR_CHAN_GREEN2, &green2);
                sensor_channel_get(max32664_dev, SENSOR_CHAN_MAX32664C_SAMPLE_COUNTER, &counter);
                sensor_channel_get(max32664_dev, SENSOR_CHAN_RED, &red);
                sensor_channel_get(max32664_dev, SENSOR_CHAN_IR, &ir);
            }
            k_mutex_unlock(&session_lock);
            printk("Fetched sample: err=%d green=%ld counter=%ld\n",
                   err, (long)green.val1, (long)counter.val1);

            if (err)  {
                break;
            }

            uint32_t counter_value = (uint32_t)counter.val1;
            uint32_t green_value   = (uint32_t)green.val1;
            // uint32_t green_value  = (uint32_t)green2.val1;
            uint32_t red_value     = (uint32_t)red.val1;
            uint32_t ir_value      = (uint32_t)ir.val1;

            uint16_t object_encoded  = (uint16_t)atomic_get(&latest_object_encoded);
            uint16_t ambient_encoded = (uint16_t)atomic_get(&latest_ambient_encoded);
            uint8_t battery_encoded = (uint8_t)atomic_get(&last_battery_encoded);

            // packet.timestamp = (uint32_t)counter.val1;
            // packet.timestamp = read_battery_mv();
            // packet.timestamp = (uint32_t)(k_uptime_get() - session_start_ms);
            // packet.ecg = green.val1;
            // packet.resp = atomic_get(&latest_object_mC); //battery_mv;
            // packet.resp = read_battery_mv();

            pack_sensor_packet(
                &packet,
                counter_value,
                green_value,
                red_value,
                ir_value,
                object_encoded,
                ambient_encoded,
                battery_encoded
            );



            sample_ring_push(&packet);

        }
        k_msleep(20);
    }

    return 0;
}
