
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

#define I2C_PORT       I2C_NUM_0
#define SDA_PIN        GPIO_NUM_21
#define SCL_PIN        GPIO_NUM_22
#define I2C_FREQ       100000

#define BNO_ADDR       0x28
#define BMP_ADDR       0x77

static const char *TAG = "BNO055_BMP280";

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t bno;
static i2c_master_dev_handle_t bmp;

// BMP280 calibration data
static uint16_t dig_T1, dig_P1;
static int16_t dig_T2, dig_T3;
static int16_t dig_P2, dig_P3, dig_P4;
static int16_t dig_P5, dig_P6, dig_P7;
static int16_t dig_P8, dig_P9;

static int32_t t_fine;

// ---------------- I2C ----------------

static esp_err_t read_regs(i2c_master_dev_handle_t dev,
                           uint8_t reg,
                           uint8_t *data,
                           size_t len)
{
    return i2c_master_transmit_receive(
        dev, &reg, 1, data, len, 100);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev,
                           uint8_t reg,
                           uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        dev, data, sizeof(data), 100);
}

static void i2c_init(void)
{
    i2c_master_bus_config_t config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&config, &bus));

    i2c_device_config_t bno_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BNO_ADDR,
        .scl_speed_hz = I2C_FREQ,
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus, &bno_config, &bno));

    i2c_device_config_t bmp_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMP_ADDR,
        .scl_speed_hz = I2C_FREQ,
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus, &bmp_config, &bmp));

    ESP_LOGI(TAG, "I2C initialized");
}

// ---------------- BNO055 ----------------

static bool bno_init(void)
{
    uint8_t id = 0;

    if (read_regs(bno, 0x00, &id, 1) != ESP_OK)
        return false;

    if (id != 0xA0)
    {
        ESP_LOGE(TAG, "BNO055 ID error: 0x%02X", id);
        return false;
    }

    ESP_LOGI(TAG, "BNO055 detected");

    // Configuration mode
    write_reg(bno, 0x3D, 0x00);
    vTaskDelay(pdMS_TO_TICKS(25));

    // Reset sensor
    write_reg(bno, 0x3F, 0x20);
    vTaskDelay(pdMS_TO_TICKS(700));

    // Verify chip ID after reset
    if (read_regs(bno, 0x00, &id, 1) != ESP_OK || id != 0xA0)
    {
        ESP_LOGE(TAG, "BNO055 reset verification failed");
        return false;
    }

    // Configuration mode
    write_reg(bno, 0x3D, 0x00);
    vTaskDelay(pdMS_TO_TICKS(25));

    // Normal power mode
    write_reg(bno, 0x3E, 0x00);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Units: Celsius, degrees, m/s^2
    write_reg(bno, 0x3B, 0x00);

    // NDOF fusion mode
    write_reg(bno, 0x3D, 0x0C);
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "BNO055 initialized in NDOF mode");

    return true;
}

static int16_t read_i16(i2c_master_dev_handle_t dev,
                         uint8_t reg)
{
    uint8_t data[2] = {0};

    if (read_regs(dev, reg, data, 2) != ESP_OK)
        return 0;

    return (int16_t)((uint16_t)data[0] |
                     ((uint16_t)data[1] << 8));
}

static void read_bno_data(void)
{
    int16_t ax = read_i16(bno, 0x08);
    int16_t ay = read_i16(bno, 0x0A);
    int16_t az = read_i16(bno, 0x0C);

    int16_t mx = read_i16(bno, 0x0E);
    int16_t my = read_i16(bno, 0x10);
    int16_t mz = read_i16(bno, 0x12);

    int16_t gx = read_i16(bno, 0x14);
    int16_t gy = read_i16(bno, 0x16);
    int16_t gz = read_i16(bno, 0x18);

    int16_t heading = read_i16(bno, 0x1A);
    int16_t roll     = read_i16(bno, 0x1C);
    int16_t pitch    = read_i16(bno, 0x1E);

    ESP_LOGI(TAG,
        "Accel (m/s2): X=%.2f Y=%.2f Z=%.2f",
        ax / 100.0f, ay / 100.0f, az / 100.0f);

    ESP_LOGI(TAG,
        "Gyro (dps): X=%.2f Y=%.2f Z=%.2f",
        gx / 16.0f, gy / 16.0f, gz / 16.0f);

    ESP_LOGI(TAG,
        "Mag (uT): X=%.2f Y=%.2f Z=%.2f",
        mx / 16.0f, my / 16.0f, mz / 16.0f);

    ESP_LOGI(TAG,
        "Orientation: Heading=%.2f Roll=%.2f Pitch=%.2f",
        heading / 16.0f, roll / 16.0f, pitch / 16.0f);
}

// ---------------- BMP280 ----------------

static bool bmp_init(void)
{
    uint8_t id = 0;

    if (read_regs(bmp, 0xD0, &id, 1) != ESP_OK)
        return false;

    if (id != 0x58)
    {
        ESP_LOGE(TAG, "BMP280 ID error: 0x%02X", id);
        return false;
    }

    ESP_LOGI(TAG, "BMP280 detected");

    uint8_t c[24];

    if (read_regs(bmp, 0x88, c, 24) != ESP_OK)
        return false;

    dig_T1 = (uint16_t)(c[1] << 8 | c[0]);
    dig_T2 = (int16_t)(c[3] << 8 | c[2]);
    dig_T3 = (int16_t)(c[5] << 8 | c[4]);

    dig_P1 = (uint16_t)(c[7] << 8 | c[6]);
    dig_P2 = (int16_t)(c[9] << 8 | c[8]);
    dig_P3 = (int16_t)(c[11] << 8 | c[10]);
    dig_P4 = (int16_t)(c[13] << 8 | c[12]);
    dig_P5 = (int16_t)(c[15] << 8 | c[14]);
    dig_P6 = (int16_t)(c[17] << 8 | c[16]);
    dig_P7 = (int16_t)(c[19] << 8 | c[18]);
    dig_P8 = (int16_t)(c[21] << 8 | c[20]);
    dig_P9 = (int16_t)(c[23] << 8 | c[22]);

    // Temperature x2, pressure x16, normal mode
    write_reg(bmp, 0xF4, 0x57);

    // Standby 500 ms, filter coefficient 16
    write_reg(bmp, 0xF5, 0x90);

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "BMP280 initialized");

    return true;
}

static bool read_bmp_data(float *temperature, float *pressure)
{
    uint8_t data[6];

    if (read_regs(bmp, 0xF7, data, 6) != ESP_OK)
        return false;

    int32_t adc_P = ((int32_t)data[0] << 12) |
                     ((int32_t)data[1] << 4) |
                     (data[2] >> 4);

    int32_t adc_T = ((int32_t)data[3] << 12) |
                     ((int32_t)data[4] << 4) |
                     (data[5] >> 4);

    // Correct Bosch temperature compensation
    int32_t var1 = ((((adc_T >> 3) -
              ((int32_t)dig_T1 << 1))) *
              (int32_t)dig_T2) >> 11;

    int32_t var2 = (((((adc_T >> 4) -
              (int32_t)dig_T1) *
              ((adc_T >> 4) -
              (int32_t)dig_T1)) >> 12) *
              (int32_t)dig_T3) >> 14;

    t_fine = var1 + var2;

    int32_t T = (t_fine * 5 + 128) >> 8;

    *temperature = T / 100.0f;

    // Correct 64-bit pressure compensation
    int64_t pvar1 = (int64_t)t_fine - 128000;
    int64_t pvar2 = pvar1 * pvar1 * dig_P6;

    pvar2 += (pvar1 * dig_P5) << 17;
    pvar2 += ((int64_t)dig_P4) << 35;

    pvar1 = ((pvar1 * pvar1 * dig_P3) >> 8) +
            ((pvar1 * dig_P2) << 12);

    pvar1 = (((((int64_t)1) << 47) + pvar1) *
             dig_P1) >> 33;

    if (pvar1 == 0)
        return false;

    int64_t p = 1048576 - adc_P;

    p = (((p << 31) - pvar2) * 3125) / pvar1;

    pvar1 = ((int64_t)dig_P9 * (p >> 13) *
             (p >> 13)) >> 25;

    pvar2 = ((int64_t)dig_P8 * p) >> 19;

    p = ((p + pvar1 + pvar2) >> 8) +
        (((int64_t)dig_P7) << 4);

    *pressure = p / 256.0f;

    return true;
}

// ---------------- MAIN ----------------

void app_main(void)
{
    ESP_LOGI(TAG, "BNO055 + BMP280 test starting");

    i2c_init();

    ESP_LOGI(TAG, "Scanning I2C bus...");

    for (uint8_t address = 1; address < 127; address++)
    {
        if (i2c_master_probe(bus, address, 50) == ESP_OK)
        {
            ESP_LOGI(TAG, "I2C device found: 0x%02X",
                     address);
        }
    }

    bool bno_ok = bno_init();
    bool bmp_ok = bmp_init();

    if (!bno_ok)
        ESP_LOGE(TAG, "BNO055 unavailable");

    if (!bmp_ok)
        ESP_LOGE(TAG, "BMP280 unavailable");

    ESP_LOGI(TAG, "Starting sensor readings...");

    while (1)
    {
        if (bno_ok)
            read_bno_data();

        if (bmp_ok)
        {
            float temperature = 0;
            float pressure = 0;

            if (read_bmp_data(&temperature, &pressure))
            {
                ESP_LOGI(TAG,
                    "BMP280: Temperature = %.2f C | Pressure = %.2f Pa | %.2f hPa",
                    temperature, pressure, pressure / 100.0f);
            }
            else
            {
                ESP_LOGE(TAG, "BMP280 read failed");
            }
        }

        ESP_LOGI(TAG, "--------------------------------");

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
