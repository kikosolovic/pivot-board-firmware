#include "hal/imu.h"

#include <math.h>

#include "build_config.h"
#if PIVOT_SIM
#include "sim/sim_world.h"
#else
#if IMU_TYPE == IMU_TYPE_ICM20948
#include <Adafruit_ICM20948.h>
#endif
#include <Wire.h>

#include "util/log.h"
#endif

namespace {
constexpr float kGravity = 9.81F;
// Typical field (central Denmark), NED components in uT. Only the direction
// matters to the AHRS for roll/pitch.
constexpr float kMagNorth = 17.0F;
constexpr float kMagDown = 46.0F;
}  // namespace

bool StubImu::read(ImuReading* out) {
    out->accel[0] = 0.0F; out->accel[1] = 0.0F; out->accel[2] = kGravity;
    out->gyro[0] = 0.0F;  out->gyro[1] = 0.0F;  out->gyro[2] = 0.0F;
    out->mag[0] = kMagNorth; out->mag[1] = 0.0F; out->mag[2] = kMagDown;
    return true;
}

#if PIVOT_SIM
namespace {
// Platform model's IMU (src/sim): real tilt, gyro bias and noise.
class SimImu final : public IImu {
public:
    bool begin() override { return true; }
    bool read(ImuReading* out) override { sim::readImu(out); return true; }
    const char* name() const override { return "simulated"; }
};
}  // namespace

IImu& boardImu() {
    static SimImu imu;
    return imu;
}

#else
// Polled every control tick from the control (or bench) task, which also owns the
// load cells: the I2C bus has a single user, no locking needed.
//
// ICM-20948 conversion chain (guide: docs/hardware_bringup.md):
//   1. Adafruit library: accel m/s^2 (specific force: flat and still reads +9.81
//      on chip Z), gyro rad/s, mag uT in the AK09916's own axes.
//   2. AK09916 -> accel/gyro axes: x same, y and z inverted (ICM-20948 datasheet).
//   3. Mag calibration in the chip frame: SOFT * (m - HARD).
//   4. Chip -> body (NED: x forward, y right, z down) by IMU_BODY_FROM_CHIP.
//   5. AHRS conventions (same as StubImu / the simulator): accel = -specific force,
//      so level and still gives (0, 0, +9.81).
namespace {
constexpr const char* TAG = "imu";

void selectMux() {
    if (IMU_MUX_CHANNEL < 0) { return; }
    Wire.beginTransmission(TCA9548A_ADDR);
    constexpr int kCh = (IMU_MUX_CHANNEL >= 0) ? IMU_MUX_CHANNEL : 0;
    Wire.write(static_cast<uint8_t>(1U << kCh));
    (void)Wire.endTransmission();
}

// body[i] = sign * chip[|k| - 1]
void toBody(const float chip[3], float body[3]) {
    for (int i = 0; i < 3; ++i) {
        const int8_t k = IMU_BODY_FROM_CHIP[i];
        const int idx = ((k < 0) ? -k : k) - 1;
        body[i] = (k < 0) ? -chip[idx] : chip[idx];
    }
}

constexpr bool mountValid() {
    int seen = 0;
    for (int i = 0; i < 3; ++i) {
        const int a = (IMU_BODY_FROM_CHIP[i] < 0) ? -IMU_BODY_FROM_CHIP[i] : IMU_BODY_FROM_CHIP[i];
        if ((a < 1) || (a > 3)) { return false; }
        seen |= 1 << (a - 1);
    }
    return seen == 7;
}
static_assert(mountValid(), "IMU_BODY_FROM_CHIP must use each chip axis 1..3 exactly once");

// Synthetic field (IMU_USE_MAG 0): the reference field seen at the roll/pitch the
// accelerometer reports, yaw 0. Gives the AHRS a mag input that never disagrees
// with gravity, so a disturbed real field cannot pull roll/pitch.
void syntheticMag(const float g[3], float out[3]) {
    const float phi = atan2f(g[1], g[2]);
    const float theta = atan2f(-g[0], sqrtf((g[1] * g[1]) + (g[2] * g[2])));
    const float cp = cosf(phi), sp = sinf(phi), ct = cosf(theta), st = sinf(theta);
    const float x1 = ct * kMagNorth - st * kMagDown;
    const float z1 = st * kMagNorth + ct * kMagDown;
    out[0] = x1;
    out[1] = sp * z1;
    out[2] = cp * z1;
}

#if IMU_TYPE == IMU_TYPE_ICM20948
class Icm20948Imu final : public IImu {
public:
    bool begin() override {
        selectMux();
        if (!icm_.begin_I2C(IMU_I2C_ADDR, &Wire)) {
            LOGE(TAG, "ICM-20948 not found at 0x%02X (mux ch %d)", IMU_I2C_ADDR, IMU_MUX_CHANNEL);
            Wire.setClock(I2C_FREQ_HZ);
            return false;
        }
        icm_.setAccelRange(ICM20948_ACCEL_RANGE_4_G);
        icm_.setGyroRange(ICM20948_GYRO_RANGE_500_DPS);
        icm_.setGyroRateDivisor(IMU_GYRO_RATE_DIV);     // 1100 / (1 + 4) = 220 Hz
        icm_.setAccelRateDivisor(IMU_ACCEL_RATE_DIV);   // 1125 / (1 + 4) = 225 Hz
        // Anti-alias low-pass below half the 200 Hz loop rate.
        (void)icm_.enableAccelDLPF(true, ICM20X_ACCEL_FREQ_50_4_HZ);
        (void)icm_.enableGyrolDLPF(true, ICM20X_GYRO_FREQ_51_2_HZ);
        (void)icm_.setMagDataRate(AK09916_MAG_DATARATE_100_HZ);
        Wire.setClock(I2C_FREQ_HZ);   // the library may have re-begun the bus
        LOGI(TAG, "ICM-20948 up at 0x%02X, mount {%d,%d,%d}, magnetometer %s", IMU_I2C_ADDR,
             IMU_BODY_FROM_CHIP[0], IMU_BODY_FROM_CHIP[1], IMU_BODY_FROM_CHIP[2],
             IMU_USE_MAG ? "USED (calibrated)" : "not used (synthetic field)");
        ok_ = true;
        return true;
    }

    bool read(ImuReading* out) override {
        if (!ok_) { return false; }
        selectMux();
        sensors_event_t a, g, t, m;
        if (!icm_.getEvent(&a, &g, &t, &m)) { return false; }
        const float acc_chip[3] = {a.acceleration.x, a.acceleration.y, a.acceleration.z};
        const float gyr_chip[3] = {g.gyro.x, g.gyro.y, g.gyro.z};
        // The library does not report bus errors: an unplugged chip reads all zeros.
        // A real accelerometer always sees gravity, so treat < 2 m/s^2 as no data.
        const float g2 = (acc_chip[0] * acc_chip[0]) + (acc_chip[1] * acc_chip[1]) + (acc_chip[2] * acc_chip[2]);
        if (g2 < 4.0F) { return false; }
        // AK09916 axes -> accel/gyro axes.
        raw_mag_[0] = m.magnetic.x;
        raw_mag_[1] = -m.magnetic.y;
        raw_mag_[2] = -m.magnetic.z;
        have_mag_ = true;

        float f_body[3];
        toBody(acc_chip, f_body);
        for (int i = 0; i < 3; ++i) { out->accel[i] = -f_body[i]; }
        toBody(gyr_chip, out->gyro);
#if IMU_USE_MAG
        float d[3], cal[3];
        for (int i = 0; i < 3; ++i) { d[i] = raw_mag_[i] - MAG_HARD_IRON[i]; }
        for (int i = 0; i < 3; ++i) {
            cal[i] = (MAG_SOFT_IRON[i][0] * d[0]) + (MAG_SOFT_IRON[i][1] * d[1]) + (MAG_SOFT_IRON[i][2] * d[2]);
        }
        toBody(cal, out->mag);
#else
        syntheticMag(out->accel, out->mag);
#endif
        for (int i = 0; i < 3; ++i) {
            if (isnan(out->accel[i]) || isnan(out->gyro[i]) || isnan(out->mag[i])) { return false; }
        }
        return true;
    }

    const char* name() const override { return "ICM-20948"; }

    bool rawMag(float out[3]) const override {
        if (!have_mag_) { return false; }
        for (int i = 0; i < 3; ++i) { out[i] = raw_mag_[i]; }
        return true;
    }

private:
    Adafruit_ICM20948 icm_;
    bool ok_ = false;
    bool have_mag_ = false;
    float raw_mag_[3] = {0.0F, 0.0F, 0.0F};
};
#else
// ============================================================== MMA8451
// 3-axis accelerometer only (Adafruit breakout, KiCad U4). Register driver,
// datasheet MMA8451Q rev 10.3: +/-4 g, 14-bit, 400 Hz, high-resolution mode.
// Gyro reads 0, the mag input is the synthetic field: the AHRS then follows the
// accelerometer only (slowly). Roll/pitch = direction of gravity.
constexpr uint8_t REG_STATUS = 0x00U;
constexpr uint8_t REG_OUT_X_MSB = 0x01U;
constexpr uint8_t REG_WHO_AM_I = 0x0DU;
constexpr uint8_t REG_XYZ_DATA_CFG = 0x0EU;
constexpr uint8_t REG_CTRL1 = 0x2AU;
constexpr uint8_t REG_CTRL2 = 0x2BU;
constexpr uint8_t kWhoAmI = 0x1AU;
constexpr uint8_t kCtrl1Active = 0x01U;
constexpr uint8_t kCtrl1LowNoise = 0x04U;      // allowed up to +/-4 g
constexpr uint8_t kCtrl1Dr400Hz = 0x01U << 3;
constexpr uint8_t kCtrl2Reset = 0x40U;
constexpr uint8_t kCtrl2HighRes = 0x02U;
constexpr uint8_t kRange4g = 0x01U;
constexpr float kCountsPerG = 2048.0F;          // 14-bit at +/-4 g

bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) { return false; }
    if (Wire.requestFrom(IMU_I2C_ADDR, n) != n) { return false; }
    for (uint8_t i = 0U; i < n; ++i) { buf[i] = static_cast<uint8_t>(Wire.read()); }
    return true;
}

class Mma8451Imu final : public IImu {
public:
    bool begin() override {
        selectMux();
        uint8_t who = 0U;
        if (!readRegs(REG_WHO_AM_I, &who, 1U) || (who != kWhoAmI)) {
            LOGE(TAG, "MMA8451 not found at 0x%02X (mux ch %d), WHO_AM_I 0x%02X", IMU_I2C_ADDR, IMU_MUX_CHANNEL, who);
            return false;
        }
        (void)writeReg(REG_CTRL2, kCtrl2Reset);
        const uint32_t t0 = millis();
        uint8_t c2 = kCtrl2Reset;
        while (((c2 & kCtrl2Reset) != 0U) && ((millis() - t0) <= 50U)) {   // reset takes ~1 ms
            delay(1);
            if (!readRegs(REG_CTRL2, &c2, 1U)) { c2 = kCtrl2Reset; }   // NAKs while resetting
        }
        bool ok = writeReg(REG_CTRL1, 0x00U);   // standby while configuring
        ok = ok && writeReg(REG_XYZ_DATA_CFG, kRange4g);
        ok = ok && writeReg(REG_CTRL2, kCtrl2HighRes);
        ok = ok && writeReg(REG_CTRL1, static_cast<uint8_t>(kCtrl1Dr400Hz | kCtrl1LowNoise | kCtrl1Active));
        if (!ok) {
            LOGE(TAG, "MMA8451 configuration failed");
            return false;
        }
        LOGI(TAG, "MMA8451 up at 0x%02X (mux ch %d), mount {%d,%d,%d}, accelerometer only", IMU_I2C_ADDR,
             IMU_MUX_CHANNEL, IMU_BODY_FROM_CHIP[0], IMU_BODY_FROM_CHIP[1], IMU_BODY_FROM_CHIP[2]);
        ok_ = true;
        return true;
    }

    bool read(ImuReading* out) override {
        if (!ok_) { return false; }
        selectMux();
        uint8_t b[7];
        if (!readRegs(REG_STATUS, b, 7U)) { return false; }
        float f_chip[3];
        for (int i = 0; i < 3; ++i) {
            const int16_t v = static_cast<int16_t>((static_cast<uint16_t>(b[1 + (2 * i)]) << 8) | b[2 + (2 * i)]);
            f_chip[i] = (static_cast<float>(v / 4) / kCountsPerG) * kGravity;   // 14-bit left-justified
        }
        const float g2 = (f_chip[0] * f_chip[0]) + (f_chip[1] * f_chip[1]) + (f_chip[2] * f_chip[2]);
        if (g2 < 4.0F) { return false; }   // all zeros: not a real reading
        float f_body[3];
        toBody(f_chip, f_body);
        for (int i = 0; i < 3; ++i) {
            out->accel[i] = -f_body[i];
            out->gyro[i] = 0.0F;
        }
        syntheticMag(out->accel, out->mag);
        return true;
    }

    const char* name() const override { return "MMA8451"; }

private:
    bool ok_ = false;
};
#endif
}  // namespace

IImu& boardImu() {
#if IMU_TYPE == IMU_TYPE_ICM20948
    static Icm20948Imu imu;
#else
    static Mma8451Imu imu;
#endif
    return imu;
}
#endif
