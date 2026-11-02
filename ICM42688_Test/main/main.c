/*
 * ICM42688_Test - ESP32 + ICM-42688-P (I2C)
 * ESP-IDF v6.x
 *
 * Wiring:
 *   ICM VIN/VCC -> ESP32 3V3
 *   ICM GND     -> ESP32 GND
 *   ICM SDA/SDI  -> GPIO21
 *   ICM SCL/SCLK -> GPIO22
 *
 * Detected I2C address from user's scanner: 0x69
 * WHO_AM_I register (0x75) must return 0x47.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_GPIO       GPIO_NUM_21
#define I2C_SCL_GPIO       GPIO_NUM_22
#define I2C_FREQ_HZ        100000
#define ICM42688_ADDR       0x69

/* ICM-42688-P Bank 0 registers */
#define REG_DEVICE_CONFIG  0x11
#define REG_TEMP_DATA1    0x1D
#define REG_ACCEL_DATA_X1 0x1F
#define REG_GYRO_DATA_X1 0x25
#define REG_PWR_MGMT0     0x4E
#define REG_GYRO_CONFIG0 0x4F
#define REG_ACCEL_CONFIG0 0x50
#define REG_WHO_AM_I      0x75
#define REG_BANK_SEL      0x76

#define WHO_AM_I_EXPECTED 0x47
#define DEVICE_RESET_BIT  0x01

static const char *TAG = "ICM42688";
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t imu_dev;

/* Write one register. */
static esp_err_t imu_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg, value };
    return i2c_master_transmit(imu_dev, tx, sizeof(tx), 100);
}

/* Read one or more registers. */
static esp_err_t imu_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(
        imu_dev, &reg, 1, data, len, 100);
}

/* Read one register. */
static esp_err_t imu_read_reg(uint8_t reg, uint8_t *value)
{
    return imu_read_regs(reg, value, 1);
}

static int16_t make_int16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | lsb);
}

static esp_err_t i2c_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ICM42688_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    err = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &imu_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Adding IMU to I2C bus failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

static esp_err_t imu_init(void)
{
    uint8_t who = 0x00;
    esp_err_t err;

    ESP_LOGI(TAG, "Checking ICM-42688-P at I2C address 0x%02X",
             ICM42688_ADDR);

    /* First verify the sensor responds. Do not write configuration yet. */
    err = imu_read_reg(REG_WHO_AM_I, &who);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "WHO_AM_I read failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (expected 0x%02X)",
             who, WHO_AM_I_EXPECTED);

    if (who != WHO_AM_I_EXPECTED) {
        ESP_LOGE(TAG, "Wrong device ID. Check address/module/chip.");
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* Select register bank 0. */
    err = imu_write_reg(REG_BANK_SEL, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not select bank 0: %s", esp_err_to_name(err));
        return err;
    }

    /* Soft reset. */
    err = imu_write_reg(REG_DEVICE_CONFIG, DEVICE_RESET_BIT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Soft reset command failed: %s", esp_err_to_name(err));
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(2));

    /* Verify the chip is still responding after reset. */
    err = imu_read_reg(REG_WHO_AM_I, &who);
    if (err != ESP_OK || who != WHO_AM_I_EXPECTED) {
        ESP_LOGE(TAG, "IMU did not respond correctly after reset (err=%s, ID=0x%02X)",
                 esp_err_to_name(err), who);
        return (err != ESP_OK) ? err : ESP_ERR_INVALID_RESPONSE;
    }

    /* Ensure bank 0 after reset. */
    err = imu_write_reg(REG_BANK_SEL, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Bank select after reset failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    /*
     * Enable accelerometer and gyroscope in Low-Noise mode.
     * PWR_MGMT0: gyro_mode=11 (bits 3:2), accel_mode=11 (bits 1:0) => 0x0F.
     */
    err = imu_write_reg(REG_PWR_MGMT0, 0x0F);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PWR_MGMT0 write failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Allow sensors to start. */
    vTaskDelay(pdMS_TO_TICKS(50));

    /*
     * Configure both sensors:
     * GYRO_CONFIG0 0x06: ±2000 dps, 1 kHz ODR
     * ACCEL_CONFIG0 0x06: ±16 g, 1 kHz ODR
     */
    err = imu_write_reg(REG_GYRO_CONFIG0, 0x06);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GYRO_CONFIG0 write failed: %s", esp_err_to_name(err));
        return err;
    }

    err = imu_write_reg(REG_ACCEL_CONFIG0, 0x06);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ACCEL_CONFIG0 write failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "ICM-42688-P initialized successfully.");
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "ICM-42688-P ESP32 test starting");

    esp_err_t err = i2c_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C initialization failed. Halting.");
        return;
    }

    err = imu_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IMU initialization failed (%s). No reboot loop; halted.",
                 esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "Streaming accelerometer, gyroscope, and temperature");
    ESP_LOGI(TAG, "Keep the board still for baseline readings.");

    while (1) {
        uint8_t data[14] = {0};

        /*
         * Read from TEMP_DATA1 (0x1D) through GYRO_DATA_Z0 (0x2A):
         * temperature (2 bytes), accel XYZ (6 bytes), gyro XYZ (6 bytes).
         */
        err = imu_read_regs(REG_TEMP_DATA1, data, sizeof(data));

        if (err == ESP_OK) {
            int16_t raw_temp = make_int16(data[0], data[1]);

            int16_t raw_ax = make_int16(data[2], data[3]);
            int16_t raw_ay = make_int16(data[4], data[5]);
            int16_t raw_az = make_int16(data[6], data[7]);

            int16_t raw_gx = make_int16(data[8],  data[9]);
            int16_t raw_gy = make_int16(data[10], data[11]);
            int16_t raw_gz = make_int16(data[12], data[13]);

            /* Datasheet sensitivities for selected ranges. */
            float temperature_c = ((float)raw_temp / 132.48f) + 25.0f;

            /* ±16 g: 2048 LSB/g; convert g to m/s². */
            const float accel_scale = 9.80665f / 2048.0f;
            float ax = raw_ax * accel_scale;
            float ay = raw_ay * accel_scale;
            float az = raw_az * accel_scale;

            /* ±2000 degrees/s: 16.4 LSB/(degrees/s). */
            const float gyro_scale = 1.0f / 16.4f;
            float gx = raw_gx * gyro_scale;
            float gy = raw_gy * gyro_scale;
            float gz = raw_gz * gyro_scale;

            ESP_LOGI(TAG, "Temperature: %.2f C", temperature_c);
            ESP_LOGI(TAG, "Accel (m/s^2): X=% .4f  Y=% .4f  Z=% .4f",
                     ax, ay, az);
            ESP_LOGI(TAG, "Gyro (deg/s):  X=% .4f  Y=% .4f  Z=% .4f",
                     gx, gy, gz);
            ESP_LOGI(TAG, "----------------------------------------");
        } else {
            ESP_LOGE(TAG, "Sensor data read failed: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
