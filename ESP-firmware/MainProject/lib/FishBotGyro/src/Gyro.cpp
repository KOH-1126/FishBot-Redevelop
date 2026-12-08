#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>

#include "Gyro.hpp"
#include "ImuConfig.hpp"

namespace {
constexpr uint8_t imuAddresses[] = {0x68, 0x69};
constexpr uint8_t lsmAddresses[] = {0x6A, 0x6B};

constexpr uint8_t whoAmI = 0x75;
constexpr uint8_t mpu6050 = 0x68;
constexpr uint8_t mpu6500 = 0x70;
constexpr uint8_t powerManagement1 = 0x6B;
constexpr uint8_t sampleRateDivider = 0x19;
constexpr uint8_t config = 0x1A;
constexpr uint8_t gyroConfig = 0x1B;
constexpr uint8_t accelConfig2 = 0x1D; // MPU6500 only.
constexpr uint8_t interruptEnable = 0x38;
constexpr uint8_t interruptStatus = 0x3A;
constexpr uint8_t gyroXOutHigh = 0x43;
constexpr uint8_t dataReady = 0x01;

constexpr uint8_t divider100Hz = 9; // 1000 Hz / (1 + 9) with DLPF enabled.
constexpr uint8_t dlpfSetting = 3;
constexpr uint8_t gyroRange250Dps = 0; // FS_SEL=0 and MPU6500 FCHOICE_B=0.

constexpr uint8_t lsmWhoAmI = 0x0F;
constexpr uint8_t lsmDeviceId = 0x6A;
constexpr uint8_t lsmCtrl2Gyro = 0x11;
constexpr uint8_t lsmCtrl3Common = 0x12;
constexpr uint8_t lsmCtrl4Common = 0x13;
constexpr uint8_t lsmCtrl7Gyro = 0x16;
constexpr uint8_t lsmSoftwareReset = 0x01;
constexpr uint8_t lsmStatus = 0x1E;
constexpr uint8_t lsmGyroReady = 0x02;
constexpr uint8_t lsmGyroXOutLow = 0x22;
constexpr size_t gyroByteCount = 6;

struct GyroOutput {
    uint8_t statusRegister;
    uint8_t readyMask;
    uint8_t dataRegister;
    double radiansPerSecondPerCount;
    bool littleEndian;
};

constexpr GyroOutput mpuOutput{
    interruptStatus, dataReady, gyroXOutHigh, PI / (180.0 * 131.0), false
};
constexpr GyroOutput lsmOutput{
    lsmStatus, lsmGyroReady, lsmGyroXOutLow,
    ImuConfig::Lsm6ds3trc::degreesPerSecondPerCount * PI / 180.0, true
};

struct GyroDevice {
    uint8_t address;
    const GyroOutput *output;
};

GyroDevice imu{};
int64_t lastOutputSlot = -1;

bool readRegisters(uint8_t address, uint8_t reg, uint8_t *data, size_t size) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size) {
        return false;
    }
    for (size_t index = 0; index < size; ++index) {
        data[index] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

void scanBus() {
    unsigned devices = 0;
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0) {
            Serial.printf("# I2C ACK at 0x%02X\n", address);
            ++devices;
        }
    }
    Serial.printf("# I2C scan: %u device(s)\n", devices);
}

bool configureRegister(uint8_t address, uint8_t reg, uint8_t expected) {
    uint8_t actual = 0;
    if (!writeRegister(address, reg, expected) ||
        !readRegisters(address, reg, &actual, 1)) {
        Serial.printf("# I2C error configuring reg=0x%02X\n", reg);
        return false;
    }
    Serial.printf("# reg=0x%02X read=0x%02X expected=0x%02X\n", reg, actual, expected);
    return actual == expected;
}

bool configureMpu(uint8_t address, uint8_t id) {
    // Reset the sensor before configuring its data path. No offset registers are written.
    if (!writeRegister(address, powerManagement1, 0x80)) {
        Serial.println("# IMU reset failed");
        return false;
    }
    delay(100);
    return configureRegister(address, powerManagement1, 0x01) && // Wake and select PLL.
           configureRegister(address, config, dlpfSetting) &&
           configureRegister(address, gyroConfig, gyroRange250Dps) &&
           configureRegister(address, sampleRateDivider, divider100Hz) &&
           (id != mpu6500 || configureRegister(address, accelConfig2, dlpfSetting)) &&
           configureRegister(address, interruptEnable, dataReady);
}

GyroDevice detectMpu() {
    for (const uint8_t address : imuAddresses) {
        uint8_t id = 0;
        if (!readRegisters(address, whoAmI, &id, 1)) {
            Serial.printf("# addr=0x%02X WHO_AM_I read failed\n", address);
            continue;
        }
        const char *model = id == mpu6050 ? "MPU6050" : id == mpu6500 ? "MPU6500" : nullptr;
        Serial.printf("# addr=0x%02X WHO_AM_I[0x75]=0x%02X model=%s\n",
                      address, id, model ? model : "unsupported");
        if (model && configureMpu(address, id)) {
            Serial.printf("# gyro_range_dps=250 gyro_odr_hz=100 output_target_hz=%d gyro_lpf_hz=%d\n",
                          ImuConfig::outputRateHz, id == mpu6050 ? 42 : 41);
            return {address, &mpuOutput};
        }
    }
    return {};
}

bool resetLsm(uint8_t address) {
    if (!writeRegister(address, lsmCtrl3Common, lsmSoftwareReset)) {
        Serial.println("# IMU reset failed");
        return false;
    }
    const unsigned long resetStart = millis();
    do {
        delay(1);
        uint8_t resetState = 0;
        if (readRegisters(address, lsmCtrl3Common, &resetState, 1) &&
            (resetState & lsmSoftwareReset) == 0) {
            return true;
        }
    } while (millis() - resetStart < 100);
    Serial.println("# IMU reset timed out");
    return false;
}

bool configureLsm(uint8_t address) {
    using namespace ImuConfig::Lsm6ds3trc;
    if (!resetLsm(address) ||
        !configureRegister(address, lsmCtrl3Common, ctrl3Common) ||
        !configureRegister(address, lsmCtrl4Common, ctrl4Common) ||
        !configureRegister(address, lsmCtrl7Gyro, ctrl7Gyro) ||
        !configureRegister(address, lsmCtrl2Gyro, ctrl2Gyro)) {
        return false;
    }
    // AN5130: allow 70 ms plus three 104 Hz gyro periods for LPF2 to settle.
    delay(120);
    uint8_t startupSample[gyroByteCount];
    return readRegisters(address, lsmGyroXOutLow, startupSample, sizeof(startupSample));
}

GyroDevice detectLsm() {
    for (const uint8_t address : lsmAddresses) {
        uint8_t id = 0;
        if (!readRegisters(address, lsmWhoAmI, &id, 1)) {
            continue;
        }
        // FishBot V1.8 specifies LSM6DS3TR-C. Some other LSM6 parts share this ID.
        Serial.printf("# addr=0x%02X WHO_AM_I[0x0F]=0x%02X profile=%s\n",
                      address, id, id == lsmDeviceId ? "LSM6DS3TR-C" : "unsupported");
        if (id == lsmDeviceId && configureLsm(address)) {
            Serial.printf("# gyro_range_dps=250 gyro_odr_hz=104 output_target_hz=%d gyro_lpf_hz=33\n",
                          ImuConfig::outputRateHz);
            return {address, &lsmOutput};
        }
    }
    return {};
}

int16_t decodeGyro(const uint8_t *data, bool littleEndian) {
    const uint8_t high = data[littleEndian ? 1 : 0];
    const uint8_t low = data[littleEndian ? 0 : 1];
    return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

enum class ReadResult { empty, sample, error };

ReadResult readGyro(Gyro::Sample &sample) {
    // Schedule LSM6 reads at 100 Hz. Retry within the slot if no new sample is ready yet.
    const bool scheduledRead = imu.output == &lsmOutput;
    if (scheduledRead && esp_timer_get_time() / ImuConfig::outputPeriodUs == lastOutputSlot) {
        return ReadResult::empty;
    }

    uint8_t status = 0;
    const GyroOutput &output = *imu.output;
    if (!readRegisters(imu.address, output.statusRegister, &status, 1)) {
        return ReadResult::error;
    }
    if ((status & output.readyMask) == 0) {
        return ReadResult::empty;
    }

    const int64_t timeUs = esp_timer_get_time();
    uint8_t gyro[gyroByteCount];
    if (!readRegisters(imu.address, output.dataRegister, gyro, sizeof(gyro))) {
        return ReadResult::error;
    }
    if (scheduledRead) {
        lastOutputSlot = timeUs / ImuConfig::outputPeriodUs;
    }

    sample = {timeUs, {decodeGyro(gyro, output.littleEndian),
                       decodeGyro(gyro + 2, output.littleEndian),
                       decodeGyro(gyro + 4, output.littleEndian)},
              output.radiansPerSecondPerCount};
    return ReadResult::sample;
}
}

namespace Gyro {
void begin() {
    Serial.printf("# IMU I2C SDA=%d SCL=%d bus_hz=%lu\n",
                  ImuConfig::sdaPin, ImuConfig::sclPin,
                  static_cast<unsigned long>(ImuConfig::busFrequencyHz));
    while (!Wire.begin(ImuConfig::sdaPin, ImuConfig::sclPin, ImuConfig::busFrequencyHz)) {
        Serial.println("# I2C initialization failed");
        delay(1000);
    }
    Wire.setTimeOut(5);
    scanBus();
}

bool poll(Sample &sample) {
    if (imu.output == nullptr) {
        imu = detectMpu();
        if (imu.output == nullptr) {
            imu = detectLsm();
        }
        if (imu.output == nullptr) {
            delay(1000);
        } else {
            lastOutputSlot = -1;
        }
        return false;
    }
    const auto result = readGyro(sample);
    if (result == ReadResult::error) {
        Serial.println("# I2C sample read failed; detecting IMU again");
        imu = {};
        delay(1000);
    }
    return result == ReadResult::sample;
}
} // namespace Gyro
