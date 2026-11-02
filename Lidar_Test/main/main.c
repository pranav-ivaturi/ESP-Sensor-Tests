
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

#define I2C_PORT       I2C_NUM_0
#define I2C_SDA        GPIO_NUM_21
#define I2C_SCL        GPIO_NUM_22
#define I2C_FREQ       100000
#define VL53L0X_ADDR    0x29

static const char *TAG = "LIDAR_TEST";

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t lidar_handle;

static esp_err_t read_register(uint8_t reg, uint8_t *data)
{
    return i2c_master_transmit_receive(
        lidar_handle, &reg, 1, data, 1, 100
    );
}

static esp_err_t write_register(uint8_t reg, uint8_t data)
{
    uint8_t buffer[2] = {reg, data};

    return i2c_master_transmit(
        lidar_handle, buffer, sizeof(buffer), 100
    );
}

static void i2c_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(
        i2c_new_master_bus(&bus_config, &bus_handle)
    );

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_ADDR,
        .scl_speed_hz = I2C_FREQ,
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(
            bus_handle, &device_config, &lidar_handle
        )
    );

    ESP_LOGI(TAG, "I2C initialized");
}

static void scan_i2c(void)
{
    ESP_LOGI(TAG, "Scanning I2C bus...");

    for (uint8_t address = 1; address < 127; address++)
    {
        esp_err_t result = i2c_master_probe(
            bus_handle, address, 50
        );

        if (result == ESP_OK)
        {
            ESP_LOGI(TAG, "Device found at address: 0x%02X",
                     address);
        }
    }

    ESP_LOGI(TAG, "I2C scan complete");
}

void app_main(void)
{
    ESP_LOGI(TAG, "VL53L0X LiDAR Test Started");

    i2c_init();

    scan_i2c();

    uint8_t model_id = 0;

    esp_err_t result = read_register(0xC0, &model_id);

    if (result == ESP_OK)
    {
        ESP_LOGI(TAG, "Model ID register: 0x%02X", model_id);
    }
    else
    {
        ESP_LOGE(TAG, "VL53L0X not responding!");
        ESP_LOGE(TAG, "Check SDA, SCL, VCC and GND.");

        while (1)
        {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    ESP_LOGI(TAG, "Communication successful.");
    ESP_LOGI(TAG, "Sensor detected at address 0x29.");

    while (1)
    {
        uint8_t value = 0;

        result = read_register(0xC0, &value);

        if (result == ESP_OK)
        {
            ESP_LOGI(TAG, "Sensor communication OK | ID: 0x%02X",
                     value);
        }
        else
        {
            ESP_LOGE(TAG, "I2C communication error: %s",
                     esp_err_to_name(result));
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
