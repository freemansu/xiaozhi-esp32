#ifndef IMU_SYNC_QMA6100P_H_
#define IMU_SYNC_QMA6100P_H_

#include <stdint.h>
#include "i2c_device.h"

namespace imu_sync {

class Qma6100p : public I2cDevice {
public:
    explicit Qma6100p(i2c_master_bus_handle_t bus, uint8_t addr = 0x12);

    struct Sample { int16_t ax, ay, az; };

    // Reads 6 bytes (X/Y/Z, little-endian 14-bit signed). Returns true on success.
    bool ReadSample(Sample* out);

    // Verifies chip id register returns expected value (0x90 per QMA6100P datasheet).
    bool VerifyChipId();

    // Configure full-scale range; arg is one of 2,4,8,16 (g). Returns true on success.
    bool SetRange(uint8_t g);

    // Configure ODR (output data rate). Common: 100Hz code = 0x05. See datasheet.
    bool SetOdr(uint16_t hz);

    // Power-on: takes device out of standby into normal mode.
    bool PowerOn();

    // Bench-diagnostic: expose raw register read so the boot-time probe in
    // debug_app_main can dump chip state without needing to subclass.
    uint8_t ReadRegister(uint8_t reg) { return ReadReg(reg); }
};

}  // namespace imu_sync

#endif  // IMU_SYNC_QMA6100P_H_
