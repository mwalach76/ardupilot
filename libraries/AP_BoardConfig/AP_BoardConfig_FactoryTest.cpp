/*
  ASCEND FC factory test image (hwdef ASCENDFCRev2Test). Not for flight.

  Every 5 s, sends the raw results that say *why* a sensor is missing, so a
  bench script can tell a dead chip from a bad joint:
    - "ASCEND FACTORY TEST" banner (identifies this image)
    - LSM6DSO32 probe result (WHO_AM_I and SPI line test)
    - MS5611 PROM words and CRC
    - addresses that acknowledge on I2C1 (compass 0x30, GPS 0x42)
 */

#include "AP_BoardConfig.h"

#if defined(HAL_ASCEND_FACTORY_TEST)

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <GCS_MAVLink/GCS.h>
#if defined(HAL_BOREALIS_V2_DIAGNOSTIC) && HAL_BOREALIS_V2_DIAGNOSTIC
#include <AP_InertialSensor/AP_InertialSensor_LSM6DSO32.h>
#endif
#if defined(HAL_ASCEND_BARO_DIAGNOSTIC)
#include <AP_Baro/AP_Baro_MS5611.h>
#endif

extern const AP_HAL::HAL& hal;

static char i2c_scan_result[50];
static bool i2c_scanned;

// Probe each 7-bit address on I2C1 with a one-byte read. A missing chip NAKs
// its address at once; a stuck bus times out (4 ms) on every address.
static void factory_test_i2c_scan(void)
{
    int len = hal.util->snprintf(i2c_scan_result, sizeof(i2c_scan_result), "I2C1 ack:");
    uint8_t found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        auto dev = hal.i2c_mgr->get_device(0, addr, 100000, false, 4);
        if (!dev) {
            continue;
        }
        uint8_t b;
        bool ok = false;
        {
            WITH_SEMAPHORE(dev->get_semaphore());
            dev->set_retries(0);
            ok = dev->transfer(nullptr, 0, &b, 1);
        }
        if (ok) {
            found++;
            if (len < int(sizeof(i2c_scan_result)) - 4) {
                len += hal.util->snprintf(&i2c_scan_result[len], sizeof(i2c_scan_result) - len, " %02X", unsigned(addr));
            }
        }
    }
    if (found == 0) {
        hal.util->snprintf(&i2c_scan_result[len], sizeof(i2c_scan_result) - len, " none");
    }
    i2c_scanned = true;
}

void AP_BoardConfig::factory_test_report(void)
{
    static uint32_t last_ms;
    const uint32_t now = AP_HAL::millis();
    if (last_ms != 0 && now - last_ms < 5000) {
        return;
    }
    last_ms = now;
    if (!i2c_scanned) {
        factory_test_i2c_scan();
    }
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "ASCEND FACTORY TEST image - not for flight");
#if defined(HAL_BOREALIS_V2_DIAGNOSTIC) && HAL_BOREALIS_V2_DIAGNOSTIC
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", AP_InertialSensor_LSM6DSO32::diagnostic);
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", AP_InertialSensor_LSM6DSO32::diagnostic_extra);
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", AP_InertialSensor_LSM6DSO32::diagnostic_gpio);
#endif
#if defined(HAL_ASCEND_BARO_DIAGNOSTIC)
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", AP_Baro_MS56XX::diagnostic[0]);
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", AP_Baro_MS56XX::diagnostic[1]);
#endif
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", i2c_scan_result);
}

void AP_BoardConfig::factory_test_update(void)
{
    factory_test_report();
}

#endif  // HAL_ASCEND_FACTORY_TEST
