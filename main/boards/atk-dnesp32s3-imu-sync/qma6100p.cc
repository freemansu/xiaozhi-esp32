#include "qma6100p.h"

#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace imu_sync {

namespace {
// QMA6100P registers (per QST datasheet rev 1.x — verify against the actual
// part on your board if you see incorrect IDs/ranges).
constexpr uint8_t kRegChipId   = 0x00;   // expected 0x9x
constexpr uint8_t kRegAccData  = 0x01;   // 6 bytes: XL XH YL YH ZL ZH
constexpr uint8_t kRegRange    = 0x0F;   // FSR: 0x01=±2g, 0x02=±4g, 0x04=±8g, 0x08=±16g
constexpr uint8_t kRegBwOdr    = 0x10;   // ODR codes vary by part rev
constexpr uint8_t kRegPwrMode  = 0x11;   // MODE_BIT + MCLK selection
constexpr uint8_t kRegStepCfg  = 0x12;
constexpr uint8_t kRegOtpStat  = 0x33;
constexpr uint8_t kRegSoftRst  = 0x36;   // Write 0xB6 then 0x00 to reset
constexpr uint8_t kRegAna0     = 0x4A;
constexpr uint8_t kRegAna1     = 0x56;
constexpr uint8_t kRegAna2     = 0x5F;
constexpr uint8_t kExpChipIdHi = 0x90;
}  // namespace

Qma6100p::Qma6100p(i2c_master_bus_handle_t bus, uint8_t addr)
    : I2cDevice(bus, addr) {
    // Soft reset on construction to guarantee a known state.
    WriteReg(kRegSoftRst, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(1));
    WriteReg(kRegSoftRst, 0x00);
    for (int i = 0; i < 20; ++i) {
        uint8_t stat = ReadReg(kRegOtpStat);
        if ((stat & 0x05) == 0x05) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

bool Qma6100p::VerifyChipId() {
    return (ReadReg(kRegChipId) & 0xF0) == kExpChipIdHi;
}

bool Qma6100p::SetRange(uint8_t g) {
    uint8_t v;
    switch (g) {
        case 2:  v = 0x01; break;
        case 4:  v = 0x02; break;
        case 8:  v = 0x04; break;
        case 16: v = 0x08; break;
        default: return false;
    }
    WriteReg(kRegRange, v);
    return true;
}

bool Qma6100p::SetOdr(uint16_t hz) {
    uint8_t code;
    switch (hz) {
        case 100: code = 0x05; break;
        case 200: code = 0x06; break;
        case 500: code = 0x07; break;
        default:  return false;
    }
    WriteReg(kRegBwOdr, code);
    return true;
}

bool Qma6100p::PowerOn() {
    WriteReg(kRegPwrMode, 0x80);
    WriteReg(kRegPwrMode, 0x84);
    WriteReg(kRegAna0, 0x20);
    WriteReg(kRegAna1, 0x01);
    WriteReg(kRegAna2, 0x80);
    vTaskDelay(pdMS_TO_TICKS(1));
    WriteReg(kRegAna2, 0x00);
    WriteReg(kRegStepCfg, 0x00);
    vTaskDelay(pdMS_TO_TICKS(10));
    return true;
}

bool Qma6100p::ReadSample(Sample* out) {
    uint8_t buf[6] = {};
    // NOTE: I2cDevice::ReadRegs uses ESP_ERROR_CHECK internally; an I2C failure
    // aborts rather than returning. ReadSample therefore always returns true,
    // and any caller-side "false" branch is dead code.
    ReadRegs(kRegAccData, buf, sizeof(buf));

    // 14-bit signed values; low 2 bits of LSB are status/new-data; mask off then sign-extend.
    auto unpack = [](uint8_t lo, uint8_t hi) -> int16_t {
        uint16_t raw = (uint16_t)hi << 8 | (uint16_t)(lo & 0xFC);
        int16_t v = (int16_t)raw;       // already two's complement at bit15
        return (int16_t)(v >> 2);       // arithmetic shift restores sign
    };

    out->ax = unpack(buf[0], buf[1]);
    out->ay = unpack(buf[2], buf[3]);
    out->az = unpack(buf[4], buf[5]);
    return true;
}

}  // namespace imu_sync
