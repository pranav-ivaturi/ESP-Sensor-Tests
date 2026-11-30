#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

#define SDA_PIN 21
#define SCL_PIN 22
#define SENSOR_ADDRESS 0x5A
#define REG_AMBIENT 0x06
#define REG_OBJECT  0x07

static const char *TAG = "GY906";
static i2c_master_dev_handle_t sensor;

static esp_err_t read_temperature(uint8_t reg, float *temperature)
{
    uint8_t data[3];
    esp_err_t err = i2c_master_transmit_receive(
        sensor, &reg, 1, data, sizeof(data), 100
    );
    if (err != ESP_OK) {
        return err;
    }

    uint16_t raw = ((uint16_t)data[1] << 8) | data[0];
    *temperature = raw * 0.02f - 273.15f;
    return ESP_OK;
}

void app_main(void)
{
    i2c_master_bus_handle_t bus;

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SENSOR_ADDRESS,
        .scl_speed_hz = 100000,
    };

    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &sensor));

    if (i2c_master_probe(bus, SENSOR_ADDRESS, 100) != ESP_OK) {
        ESP_LOGE(TAG, "Sensor not found. Check power, wiring and address.");
        return;
    }

    ESP_LOGI(TAG, "GY906 detected");

    while (1) {
        float ambient, object;
        esp_err_t a = read_temperature(REG_AMBIENT, &ambient);
        esp_err_t o = read_temperature(REG_OBJECT, &object);

        if (a == ESP_OK && o == ESP_OK) {
            ESP_LOGI(TAG, "Ambient: %.2f C | Object: %.2f C", ambient, object);
        } else {
            ESP_LOGE(TAG, "Read failed: ambient=%s, object=%s",
                     esp_err_to_name(a), esp_err_to_name(o));
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
