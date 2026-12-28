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

#define VL53_CHECK(expr)                                                   \
    do {                                                                   \
        esp_err_t _err = (expr);                                           \
        if (_err != ESP_OK) {                                              \
            ESP_LOGW(kTag, "VL53L0X %s failed: %s", __func__,              \
                     esp_err_to_name(_err));                               \
            return _err;                                                   \
        }                                                                  \
    } while (0)

static esp_err_t WriteRegs(i2c_master_dev_handle_t dev, uint8_t reg, const uint8_t* data, size_t len) {
    uint8_t buf[16];
    if (len + 1 > sizeof(buf)) return ESP_ERR_INVALID_SIZE;
    buf[0] = reg;
    for (size_t i = 0; i < len; ++i) buf[i + 1] = data[i];
    return i2c_master_transmit(dev, buf, len + 1, 100);
}

static esp_err_t WriteReg16(i2c_master_dev_handle_t dev, uint8_t reg, uint16_t value) {
    uint8_t buf[3] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)};
    return i2c_master_transmit(dev, buf, sizeof(buf), 100);
}

static esp_err_t Vl53ReadReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t* value) {
    return ReadRegs(dev, reg, value, 1);
}

static esp_err_t Vl53WaitInterrupt(i2c_master_dev_handle_t dev, int timeout_ms) {
    for (int i = 0; i < timeout_ms / 10; ++i) {
        uint8_t status = 0;
        VL53_CHECK(Vl53ReadReg(dev, 0x13, &status));  // RESULT_INTERRUPT_STATUS
        if ((status & 0x07) != 0) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t Vl53PerformRefCalibration(i2c_master_dev_handle_t dev, uint8_t vhv_init_byte) {
    VL53_CHECK(WriteReg(dev, 0x00, 0x01 | vhv_init_byte));  // SYSRANGE_START
    VL53_CHECK(Vl53WaitInterrupt(dev, 1000));
    VL53_CHECK(WriteReg(dev, 0x0B, 0x01));  // SYSTEM_INTERRUPT_CLEAR
    VL53_CHECK(WriteReg(dev, 0x00, 0x00));
    return ESP_OK;
}

// Standard VL53L0X register initialization (Pololu / ST VL53L0X API equivalent).
static const uint8_t kVl53Tuning[][2] = {
    {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00},
    {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01},
    {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09},
    {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
    {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
    {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
    {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14},
    {0x49, 0xFF}, {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
    {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
    {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06}, {0x20, 0x1A},
    {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01},
    {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
    {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00},
    {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
    {0xFF, 0x01}, {0x0D, 0x01}, {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
    {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
};

static esp_err_t Vl53Init(i2c_master_dev_handle_t dev, uint8_t* stop_variable) {
    uint8_t tmp = 0;
    VL53_CHECK(Vl53ReadReg(dev, 0x89, &tmp));  // VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV
    VL53_CHECK(WriteReg(dev, 0x89, tmp | 0x01));

    VL53_CHECK(WriteReg(dev, 0x88, 0x00));
    VL53_CHECK(WriteReg(dev, 0x80, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x01));
    VL53_CHECK(WriteReg(dev, 0x00, 0x00));
    VL53_CHECK(Vl53ReadReg(dev, 0x91, stop_variable));
    VL53_CHECK(WriteReg(dev, 0x00, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x00));
    VL53_CHECK(WriteReg(dev, 0x80, 0x00));

    VL53_CHECK(Vl53ReadReg(dev, 0x60, &tmp));  // MSRC_CONFIG_CONTROL
    VL53_CHECK(WriteReg(dev, 0x60, tmp | 0x12));
    VL53_CHECK(WriteReg16(dev, 0x64, 0x0020));  // signal rate limit 0.25 MCPS (Q9.7)
    VL53_CHECK(WriteReg(dev, 0x01, 0xFF));      // SYSTEM_SEQUENCE_CONFIG

    // getSpadInfo()
    VL53_CHECK(WriteReg(dev, 0x80, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x01));
    VL53_CHECK(WriteReg(dev, 0x00, 0x00));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x06));
    VL53_CHECK(Vl53ReadReg(dev, 0x83, &tmp));
    VL53_CHECK(WriteReg(dev, 0x83, tmp | 0x04));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x07));
    VL53_CHECK(WriteReg(dev, 0x81, 0x01));
    VL53_CHECK(WriteReg(dev, 0x80, 0x01));
    VL53_CHECK(WriteReg(dev, 0x94, 0x6B));
    VL53_CHECK(WriteReg(dev, 0x83, 0x00));
    bool spad_ready = false;
    for (int i = 0; i < 100; ++i) {
        VL53_CHECK(Vl53ReadReg(dev, 0x83, &tmp));
        if (tmp != 0x00) { spad_ready = true; break; }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!spad_ready) {
        ESP_LOGW(kTag, "VL53L0X getSpadInfo timed out");
        return ESP_ERR_TIMEOUT;
    }
    VL53_CHECK(WriteReg(dev, 0x83, 0x01));
    uint8_t spad_tmp = 0;
    VL53_CHECK(Vl53ReadReg(dev, 0x92, &spad_tmp));
    uint8_t spad_count = spad_tmp & 0x7F;
    bool is_aperture = (spad_tmp >> 7) & 0x01;
    ESP_LOGI(kTag, "VL53L0X spad_count=%u aperture=%u",
             static_cast<unsigned>(spad_count), static_cast<unsigned>(is_aperture));
    VL53_CHECK(WriteReg(dev, 0x81, 0x00));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x06));
    VL53_CHECK(Vl53ReadReg(dev, 0x83, &tmp));
    VL53_CHECK(WriteReg(dev, 0x83, tmp & ~0x04));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x01));
    VL53_CHECK(WriteReg(dev, 0x00, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x00));
    VL53_CHECK(WriteReg(dev, 0x80, 0x00));

    // Set reference SPADs
    uint8_t ref_spad_map[6] = {0};
    VL53_CHECK(ReadRegs(dev, 0xB1, ref_spad_map, 6));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x01));
    VL53_CHECK(WriteReg(dev, 0x4D, 0x00));
    VL53_CHECK(WriteReg(dev, 0x4E, 0x2C));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x00));
    VL53_CHECK(WriteReg(dev, 0x4F, 0xB4));
    uint8_t first_spad = is_aperture ? 12 : 0;
    int spads_enabled = 0;
    for (int i = 0; i < 48; ++i) {
        if (i < first_spad || spads_enabled == spad_count) {
            ref_spad_map[i / 8] &= ~(1 << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x01) {
            spads_enabled++;
        }
    }
    VL53_CHECK(WriteRegs(dev, 0xB1, ref_spad_map, 6));

    for (size_t i = 0; i < sizeof(kVl53Tuning) / sizeof(kVl53Tuning[0]); ++i) {
        VL53_CHECK(WriteReg(dev, kVl53Tuning[i][0], kVl53Tuning[i][1]));
    }

    VL53_CHECK(WriteReg(dev, 0x0A, 0x04));  // SYSTEM_INTERRUPT_CONFIG_GPIO
    VL53_CHECK(Vl53ReadReg(dev, 0x84, &tmp));  // GPIO_HV_MUX_ACTIVE_HIGH
    VL53_CHECK(WriteReg(dev, 0x84, tmp & ~0x10));
    VL53_CHECK(WriteReg(dev, 0x0B, 0x01));  // SYSTEM_INTERRUPT_CLEAR

    VL53_CHECK(WriteReg(dev, 0x01, 0xE8));  // disable MSRC and TCC
    VL53_CHECK(WriteReg(dev, 0x01, 0x01));
    VL53_CHECK(Vl53PerformRefCalibration(dev, 0x40));  // VHV calibration
    VL53_CHECK(WriteReg(dev, 0x01, 0x02));
    VL53_CHECK(Vl53PerformRefCalibration(dev, 0x00));  // Phase calibration
    VL53_CHECK(WriteReg(dev, 0x01, 0xE8));
    return ESP_OK;
}

static esp_err_t Vl53Measure(i2c_master_dev_handle_t dev, uint8_t stop_variable, uint16_t* dist_mm) {
    // Restore stop_variable and start single-shot ranging.
    VL53_CHECK(WriteReg(dev, 0x80, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x01));
    VL53_CHECK(WriteReg(dev, 0x00, 0x00));
    VL53_CHECK(WriteReg(dev, 0x91, stop_variable));
    VL53_CHECK(WriteReg(dev, 0x00, 0x01));
    VL53_CHECK(WriteReg(dev, 0xFF, 0x00));
    VL53_CHECK(WriteReg(dev, 0x80, 0x00));
    VL53_CHECK(WriteReg(dev, 0x00, 0x01));  // SYSRANGE_START
    bool start_clear = false;
    for (int i = 0; i < 100; ++i) {
        uint8_t st = 0;
        VL53_CHECK(Vl53ReadReg(dev, 0x00, &st));
        if ((st & 0x01) == 0) { start_clear = true; break; }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!start_clear) return ESP_ERR_TIMEOUT;
    VL53_CHECK(Vl53WaitInterrupt(dev, 1000));
    uint8_t data[2] = {0, 0};
    VL53_CHECK(ReadRegs(dev, 0x1E, data, sizeof(data)));  // RESULT_RANGE_STATUS + 10
    WriteReg(dev, 0x0B, 0x01);  // SYSTEM_INTERRUPT_CLEAR
    *dist_mm = (static_cast<uint16_t>(data[0]) << 8) | data[1];
    return ESP_OK;
}

static esp_err_t ReadVl53l0x(uint8_t* chip_id, uint16_t* dist_mm) {
    i2c_master_dev_handle_t dev = nullptr;
    esp_err_t err = AddSensorDevice(0x29, &dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t id = 0;
    err = Vl53ReadReg(dev, 0xC0, &id);  // IDENTIFICATION_MODEL_ID
    if (err == ESP_OK) {
        if (id != 0xEE) {
            ESP_LOGW(kTag, "VL53L0X(0x29) unexpected ID 0x%02X (expected 0xEE)", id);
            err = ESP_FAIL;
        } else {
            *chip_id = id;
        }
    }
    if (err == ESP_OK) {
        uint8_t stop_variable = 0;
        err = Vl53Init(dev, &stop_variable);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "VL53L0X(0x29) init failed: %s", esp_err_to_name(err));
        } else {
            err = Vl53Measure(dev, stop_variable, dist_mm);
        }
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
