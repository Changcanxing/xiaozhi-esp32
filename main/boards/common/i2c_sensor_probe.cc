#include "i2c_sensor_probe.h"

#include <hal/gpio_types.h>

// Pull SCL/SDA definitions from the target board config.
#include "../bread-compact-wifi-lcd/config.h"

#include <esp_err.h>
#include <esp_log.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstddef>
#include <cstdint>

static const char* kTag = "SENSOR_PROBE";

// I2C_NUM_1 is dedicated to the external sensor bus.
// Camera SCCB uses I2C_NUM_0 (GPIO19/46) and must not be touched.
// The bus handle is intentionally kept alive after the one-shot probe.
static i2c_master_bus_handle_t s_sensor_bus = nullptr;

static esp_err_t AddSensorDevice(uint8_t address, i2c_master_dev_handle_t* out_dev) {
    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = address;
    dev_cfg.scl_speed_hz = 100 * 1000;
    dev_cfg.scl_wait_us = 0;
    dev_cfg.flags.disable_ack_check = 0;
    return i2c_master_bus_add_device(s_sensor_bus, &dev_cfg, out_dev);
}

static void RemoveSensorDevice(i2c_master_dev_handle_t dev) {
    esp_err_t err = i2c_master_bus_rm_device(dev);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "i2c_master_bus_rm_device failed: %s", esp_err_to_name(err));
    }
}

static esp_err_t WriteReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(dev, buf, sizeof(buf), 100);
}

static esp_err_t ReadRegs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t* out, size_t len) {
    return i2c_master_transmit_receive(dev, &reg, 1, out, len, 100);
}

static esp_err_t ReadBh1750(float* lux) {
    i2c_master_dev_handle_t dev = nullptr;
    esp_err_t err = AddSensorDevice(0x23, &dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t cmd = 0x01;  // POWER_ON
    err = i2c_master_transmit(dev, &cmd, 1, 100);
    if (err == ESP_OK) {
        cmd = 0x10;  // CONTINUOUS_HIGH_RES_MODE
        err = i2c_master_transmit(dev, &cmd, 1, 100);
    }
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(200));
        uint8_t data[2] = {0, 0};
        err = i2c_master_receive(dev, data, sizeof(data), 100);
        if (err == ESP_OK) {
            uint16_t raw = (static_cast<uint16_t>(data[0]) << 8) | data[1];
            *lux = raw / 1.2f;
        }
    }

    RemoveSensorDevice(dev);
    return err;
}

static esp_err_t ReadVl53l0x(uint8_t* chip_id, uint16_t* dist_mm) {
    i2c_master_dev_handle_t dev = nullptr;
    esp_err_t err = AddSensorDevice(0x29, &dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t id = 0;
    err = ReadRegs(dev, 0xC0, &id, 1);  // IDENTIFICATION_MODEL_ID
    if (err == ESP_OK) {
        if (id != 0xEE) {
            ESP_LOGW(kTag, "VL53L0X(0x29) unexpected ID 0x%02X (expected 0xEE)", id);
            err = ESP_FAIL;
        } else {
            *chip_id = id;
        }
    }

    // First single-shot may need VHV calibration, so allow up to 2 s and one retry.
    bool ready = false;
    for (int attempt = 0; attempt < 2 && err == ESP_OK && !ready; ++attempt) {
        err = WriteReg(dev, 0x00, 0x01);  // SYSRANGE_START: single-shot
        if (err != ESP_OK) break;
        for (int i = 0; i < 200; ++i) {
            uint8_t status = 0;
            err = ReadRegs(dev, 0x13, &status, 1);  // RESULT_INTERRUPT_STATUS
            if (err != ESP_OK) break;
            if ((status & 0x07) != 0) {
                ready = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!ready && err == ESP_OK) {
            ESP_LOGW(kTag, "VL53L0X(0x29) ranging attempt %d timed out, retrying", attempt + 1);
            WriteReg(dev, 0x0B, 0x01);  // SYSTEM_INTERRUPT_CLEAR
        }
    }
    if (err == ESP_OK && !ready) {
        err = ESP_ERR_TIMEOUT;
    }
    if (err == ESP_OK) {
        uint8_t data[2] = {0, 0};
        err = ReadRegs(dev, 0x1E, data, sizeof(data));  // RESULT_RANGE_STATUS + 10
        if (err == ESP_OK) {
            *dist_mm = (static_cast<uint16_t>(data[0]) << 8) | data[1];
        }
    }

    // Clear the ranging interrupt (0x01 clears all three status bits).
    esp_err_t clear_err = WriteReg(dev, 0x0B, 0x01);  // SYSTEM_INTERRUPT_CLEAR
    if (clear_err != ESP_OK) {
        ESP_LOGW(kTag, "VL53L0X(0x29) interrupt clear failed: %s", esp_err_to_name(clear_err));
    }

    RemoveSensorDevice(dev);
    return err;
}

static void SensorProbeTask(void* arg) {
    (void)arg;
    // Wait for sensors to finish power-on before touching the bus.
    vTaskDelay(pdMS_TO_TICKS(1500));

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_1;
    bus_cfg.sda_io_num = SENSOR_I2C_SDA_PIN;
    bus_cfg.scl_io_num = SENSOR_I2C_SCL_PIN;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.intr_priority = 0;
    bus_cfg.trans_queue_depth = 0;
    bus_cfg.flags.enable_internal_pullup = 1;

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_sensor_bus);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "I2C_NUM_1 bus init failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(kTag, "Start probe on I2C_NUM_1 (SCL=GPIO3 SDA=GPIO20, 100kHz)");

    // BH1750 (GY-30), ADO tied to GND -> 7-bit address 0x23.
    err = i2c_master_probe(s_sensor_bus, 0x23, 100);
    if (err != ESP_OK) {
        ESP_LOGI(kTag, "BH1750(0x23) NOT FOUND (%s, check SCL=GPIO3 SDA=GPIO20 VCC=3V3 ADO=GND)",
                 esp_err_to_name(err));
    } else {
        float lux = 0.0f;
        err = ReadBh1750(&lux);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "BH1750(0x23) FOUND but read failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(kTag, "BH1750(0x23) FOUND: %.1f lux", lux);
        }
    }

    // VL53L0X, 7-bit address 0x29.
    err = i2c_master_probe(s_sensor_bus, 0x29, 100);
    if (err != ESP_OK) {
        ESP_LOGI(kTag, "VL53L0X(0x29) NOT FOUND (check SCL=GPIO3 SDA=GPIO20 VIN=3V3)");
    } else {
        uint8_t id = 0;
        uint16_t dist_mm = 0;
        err = ReadVl53l0x(&id, &dist_mm);
        if (err == ESP_OK) {
            ESP_LOGI(kTag, "VL53L0X(0x29) FOUND: id=0x%02X dist=%u mm",
                     id, static_cast<unsigned>(dist_mm));
        } else if (id == 0xEE) {
            // Wiring and chip identity confirmed; full ST ranging init is a separate driver task.
            ESP_LOGW(kTag, "VL53L0X(0x29) FOUND: id=0xEE (wiring OK; ranging needs full ST init)");
        } else {
            ESP_LOGE(kTag, "VL53L0X(0x29) FOUND but read failed: %s", esp_err_to_name(err));
        }
    }

    ESP_LOGI(kTag, "Probe done");
    // Bus handle is retained for the lifetime of the board (one-shot probe).
    vTaskDelete(NULL);
}

void StartI2cSensorProbe() {
    if (xTaskCreate(SensorProbeTask, "sensor_probe", 4096, nullptr, 1, nullptr) != pdPASS) {
        ESP_LOGE(kTag, "Failed to create sensor probe task");
    }
}
