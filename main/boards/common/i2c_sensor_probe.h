#ifndef I2C_SENSOR_PROBE_H
#define I2C_SENSOR_PROBE_H

#include <cstdint>

// Resident I2C sensor service for bread-compact-wifi-lcd
// (BH1750 @ 0x23, VL53L0X @ 0x29 on I2C_NUM_1; camera SCCB on I2C_NUM_0 is untouched).
// Starts the one-time sensor initialization and the background proximity monitor.
void StartI2cSensorProbe();

// Thread-safe live readings; return false if the sensor is absent or the read fails.
bool SensorReadLightLux(float* lux);
bool SensorReadDistanceMm(uint16_t* dist_mm);

#endif // I2C_SENSOR_PROBE_H
