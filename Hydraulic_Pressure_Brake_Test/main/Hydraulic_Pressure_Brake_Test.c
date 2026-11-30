#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_err.h"

#define ADC_CHANNEL ADC_CHANNEL_6

#define SENSOR_MIN_V 0.5f
#define SENSOR_MAX_V 4.5f
#define MAX_PRESSURE_PA 1000000.0f

// 10k from output to GPIO34, 10k from GPIO34 to ground.
#define DIVIDER_RATIO 2.0f

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle;

    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t adc_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(
        adc_handle,
        ADC_CHANNEL,
        &adc_config
    ));

    adc_cali_handle_t calibration;
    adc_cali_line_fitting_config_t cal_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cal_config, &calibration));

    printf("\n");
    printf("========================================\n");
    printf("     HYDRAULIC PRESSURE SENSOR TEST\n");
    printf("========================================\n");

    while (1)
    {
        int raw, total = 0, millivolts;
        for (int i = 0; i < 20; ++i) {
            ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw));
            total += raw;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        raw = total / 20;
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(calibration, raw, &millivolts));
        float adc_voltage = millivolts / 1000.0f;

        // Convert ADC voltage back to sensor output voltage
        float sensor_voltage = adc_voltage * DIVIDER_RATIO;

        // Convert voltage to pressure
        float pressure_pa =
            ((sensor_voltage - SENSOR_MIN_V) /
            (SENSOR_MAX_V - SENSOR_MIN_V))
            * MAX_PRESSURE_PA-101325.0f; // Subtract atmospheric pressure

        if (pressure_pa > MAX_PRESSURE_PA)
            pressure_pa = MAX_PRESSURE_PA;

        printf(
            "RAW: %4d | Sensor: %.3f V | Estimated pressure: %.0f Pa\n",
            raw,
            sensor_voltage,
            pressure_pa
        );

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
