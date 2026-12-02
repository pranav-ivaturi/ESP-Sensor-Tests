
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define TAG "HYDRAULIC_PRESSURE"

// Hardware configuration
#define ADC_UNIT            ADC_UNIT_1
#define ADC_CHANNEL         ADC_CHANNEL_6       // GPIO34
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_BITWIDTH        ADC_BITWIDTH_12

// Voltage divider: 10k + 10k
#define DIVIDER_RATIO       2.0f

// Pressure sensor: 0.5V to 4.5V = 0 to 10 bar
#define SENSOR_MIN_VOLTAGE  0.5f
#define SENSOR_MAX_VOLTAGE  4.5f
#define MAX_PRESSURE_BAR    10.0f

// Sampling configuration
#define SAMPLE_COUNT        15
#define CALIBRATION_SAMPLES 40
#define SAMPLE_DELAY_MS     100

// Filtering
#define FILTER_ALPHA        0.20f

static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t adc_calibration_handle = NULL;

static float zero_voltage = 0.0f;
static float filtered_pressure = 0.0f;
static bool filter_initialized = false;


// Sort ADC readings to obtain the median
static void sort_values(int *values, int count)
{
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (values[j] < values[i]) {
                int temp = values[i];
                values[i] = values[j];
                values[j] = temp;
            }
        }
    }
}


// Read median ADC value
static esp_err_t read_adc_median(int *median_raw)
{
    int readings[SAMPLE_COUNT];

    for (int i = 0; i < SAMPLE_COUNT; i++) {
        esp_err_t err = adc_oneshot_read(
            adc_handle,
            ADC_CHANNEL,
            &readings[i]
        );

        if (err != ESP_OK) {
            return err;
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    sort_values(readings, SAMPLE_COUNT);

    *median_raw = readings[SAMPLE_COUNT / 2];

    return ESP_OK;
}


// Convert ADC raw value into actual sensor voltage
static esp_err_t read_sensor_voltage(
    int *raw_value,
    float *sensor_voltage
)
{
    int raw = 0;
    int millivolts = 0;

    esp_err_t err = read_adc_median(&raw);

    if (err != ESP_OK) {
        return err;
    }

    err = adc_cali_raw_to_voltage(
        adc_calibration_handle,
        raw,
        &millivolts
    );

    if (err != ESP_OK) {
        return err;
    }

    // ADC measures half the sensor output because of the divider
    *sensor_voltage = (millivolts / 1000.0f) * DIVIDER_RATIO;

    *raw_value = raw;

    return ESP_OK;
}


// Initialize ADC and calibration
static void initialize_adc(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&unit_config, &adc_handle)
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            ADC_CHANNEL,
            &channel_config
        )
    );

    adc_cali_line_fitting_config_t calibration_config = {
        .unit_id = ADC_UNIT,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH
    };

    ESP_ERROR_CHECK(
        adc_cali_create_scheme_line_fitting(
            &calibration_config,
            &adc_calibration_handle
        )
    );

    ESP_LOGI(TAG, "ADC initialized on GPIO34");
    ESP_LOGI(TAG, "ADC calibration initialized");
}


// Calibrate zero pressure once during startup
static void calibrate_zero(void)
{
    ESP_LOGW(TAG, "ZERO CALIBRATION STARTED");
    ESP_LOGW(TAG, "Ensure hydraulic pressure is ZERO");

    vTaskDelay(pdMS_TO_TICKS(1000));

    float voltage_sum = 0.0f;
    int valid_samples = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {

        int raw = 0;
        float voltage = 0.0f;

        if (read_sensor_voltage(&raw, &voltage) == ESP_OK) {

            if (voltage >= 0.3f && voltage <= 4.8f) {
                voltage_sum += voltage;
                valid_samples++;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }

    if (valid_samples < 30) {
        ESP_LOGE(
            TAG,
            "ZERO CALIBRATION FAILED: only %d valid samples",
            valid_samples
        );

        ESP_LOGE(TAG, "Check sensor wiring and ADC connection");
        return;
    }

    zero_voltage = voltage_sum / valid_samples;

    ESP_LOGI(
        TAG,
        "ZERO CALIBRATION COMPLETE: %.3f V",
        zero_voltage
    );
}


// Convert sensor voltage to pressure
static float calculate_pressure(float sensor_voltage)
{
    float pressure =
        ((sensor_voltage - zero_voltage) /
        (SENSOR_MAX_VOLTAGE - SENSOR_MIN_VOLTAGE))
        * MAX_PRESSURE_BAR;

    // Clamp negative pressure to zero
    if (pressure < 0.0f) {
        pressure = 0.0f;
    }

    if (pressure > MAX_PRESSURE_BAR) {
        pressure = MAX_PRESSURE_BAR;
    }

    return pressure;
}


// Main application
void app_main(void)
{
    ESP_LOGI(TAG, "Hydraulic Pressure Sensor Test");
    ESP_LOGI(TAG, "ESP-IDF 6.0.2");

    initialize_adc();

    calibrate_zero();

    if (zero_voltage < 0.3f || zero_voltage > 4.8f) {
        ESP_LOGE(TAG, "Invalid zero calibration. Stopping measurement.");
        return;
    }

    ESP_LOGI(TAG, "Starting continuous pressure measurement");

    while (1) {

        int raw = 0;
        float sensor_voltage = 0.0f;

        esp_err_t err = read_sensor_voltage(
            &raw,
            &sensor_voltage
        );

        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADC read failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        // Reject physically implausible sensor voltages.
        // Hold the previous reading instead of forcing pressure to zero.
        if (sensor_voltage < 0.3f || sensor_voltage > 4.8f) {
            ESP_LOGW(
                TAG,
                "Invalid sensor voltage: %.3f V; holding last pressure",
                sensor_voltage
            );

            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        float pressure = calculate_pressure(sensor_voltage);

        // Exponential moving average
        if (!filter_initialized) {
            filtered_pressure = pressure;
            filter_initialized = true;
        } else {
            filtered_pressure =
                FILTER_ALPHA * pressure +
                (1.0f - FILTER_ALPHA) * filtered_pressure;
        }

        ESP_LOGI(
            TAG,
            "RAW: %d | Sensor: %.3f V | Zero: %.3f V | "
            "Pressure: %.2f bar | Filtered: %.2f bar",
            raw,
            sensor_voltage,
            zero_voltage,
            pressure,
            filtered_pressure
        );

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
