#ifndef I2C_SENSOR_PROBE_H
#define I2C_SENSOR_PROBE_H

// One-shot background probe for the external I2C sensors on
// bread-compact-wifi-lcd (BH1750 @ 0x23, VL53L0X @ 0x29).
// Uses I2C_NUM_1 so the camera SCCB bus on I2C_NUM_0 is untouched.
// Results are printed to the serial log with the "[SENSOR_PROBE]" prefix.
void StartI2cSensorProbe();

#endif // I2C_SENSOR_PROBE_H
