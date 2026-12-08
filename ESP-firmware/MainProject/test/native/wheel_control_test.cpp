#include "FakeHardware.hpp"
#include "WheelControl.hpp"
#include "RobotConfig.hpp"
#include <cmath>
#include <limits>
#include <iostream>

namespace Fake {
Unit units[2];
int duty[2] = {}, attached = 0;
int64_t nowUs = (int64_t(UINT32_MAX) - 10) * 1000;
std::function<void()> tick;
void (*task)(void*) = nullptr;
}
namespace {
struct Done {};
void near(double actual, double expected, double eps = 1e-6) {
    assert(std::fabs(actual - expected) < eps);
}
void stopped() {
    const auto state = WheelControl::getStatus();
    assert(!state.enabled);
    assert(Fake::duty[0] == 0 && Fake::duty[1] == 0);
    near(state.target[0], 0);
    near(state.target[1], 0);
    near(state.reference[0], 0);
    near(state.reference[1], 0);
}
void targets(double left, double right) {
    const auto state = WheelControl::getStatus();
    assert(state.enabled);
    near(state.target[0], left);
    near(state.target[1], right);
    for (int i = 0; i < 2; ++i) assert(std::abs(Fake::duty[i]) <= Config::initialDutyLimit);
}
void testFused() {
    constexpr double dt = Config::controlPeriodMs * 1e-3;
    constexpr double wheelRate = 10 * double(Config::metersPerTick[1]) /
        (dt * Config::wheelSeparationM);
    constexpr double gyroRate = 0.8;
    const double fusedRate = (1 - Config::yawAlphaMin) * wheelRate + Config::yawAlphaMin * gyroRate;
    const auto start = Fake::nowUs;
    int cycle = 0;
    Fake::tick = [&] {
        const auto state = WheelControl::getStatus();
        switch (cycle++) {
        case 0:
            WheelControl::updateGyro(gyroRate, Fake::nowUs);
            break;
        case 1:
            assert(!state.odomUpdated); // The first wheel interval is waiting for gyro.
            WheelControl::updateGyro(gyroRate, Fake::nowUs);
            break;
        case 2:
            assert(state.odomUpdated && state.odomTimestampUs == uint64_t(start + 20000));
            near(state.odometry.bodyVelocity.angular, fusedRate);
            near(state.odometry.pose.yaw, fusedRate * dt);
            break; // No gyro sample brackets the next interval's end.
        case 3:
            near(state.odometry.bodyVelocity.angular, wheelRate);
            near(state.odometry.pose.yaw, (fusedRate + wheelRate) * dt);
            WheelControl::updateGyro(gyroRate, Fake::nowUs);
            break;
        case 4:
            near(state.odometry.bodyVelocity.angular, fusedRate);
            near(state.odometry.pose.yaw, (2 * fusedRate + wheelRate) * dt);
            throw Done{};
        }
        stopped();
        Fake::units[1].count += 10;
    };
    try { Fake::task(nullptr); } catch (const Done&) {}
    assert(cycle == 5);
}
}
int main() {
    using WheelControl::setBodyVelocity;
    using WheelControl::getStatus;
    using WheelControl::Fault;
    WheelControl::begin();
    WheelControl::begin(); // No duplicate driver/task initialization.
    assert(Fake::attached == 2 && Fake::task);
    stopped();
    if (Config::odomHeadingMode == Config::HeadingMode::Fused) {
        testFused();
        std::cout << "on-board yaw fusion integration: passed\n";
        return 0;
    }
    // Renew once near expiry; the car must then hold for another full 5 seconds.
    static_assert(Config::commandTimeoutMs == 5000, "Keyboard command hold must be 5 s");
    constexpr int leaseCycles = Config::commandTimeoutMs / Config::controlPeriodMs;
    constexpr int originalExpiry = 10 + leaseCycles;
    constexpr int renewCycle = originalExpiry - leaseCycles / 5;
    constexpr int expiryCycle = renewCycle + leaseCycles;
    constexpr double halfTrack = Config::wheelSeparationM / 2;
    constexpr double leftTravel = 10 * double(Config::metersPerTick[0]);
    constexpr double rightTravel = 10 * double(Config::metersPerTick[1]);
    constexpr double forwardTravel = (leftTravel + rightTravel) / 2;
    constexpr bool useImu = Config::odomHeadingMode == Config::HeadingMode::Imu;
    constexpr double encoderWeight = 1.0;
    constexpr double sampleDt = Config::controlPeriodMs * 0.001;
    constexpr double wheelYaw = (rightTravel - leftTravel) / Config::wheelSeparationM;
    constexpr double yawStep = useImu ? 0 : encoderWeight * wheelYaw;
    constexpr double gyroOnlyRate = useImu ? 2.0 : 0.0;
    constexpr double yawAfterGyro = useImu ? 0.02 : 2 * yawStep + gyroOnlyRate * sampleDt;
    constexpr double turnEncoderRate = (-2 * rightTravel - 3 * leftTravel) /
        (Config::wheelSeparationM * sampleDt);
    constexpr double turnRate = useImu ? 2.0 : encoderWeight * turnEncoderRate + gyroOnlyRate;
    int cycle = 0;
    uint64_t validOdomTime = 0;
    double previousX = 0;
    Fake::tick = [&] {
        switch (cycle++) {
        case 0:
            assert(setBodyVelocity(0.1, 0.5));
            break;
        case 1:
            assert(getStatus().odomUpdated == !useImu); // No IMU data at startup.
            assert(millis() < 20); // millis() crossed 32-bit wrap after receipt.
            targets(0.1 - halfTrack * 0.5, 0.1 + halfTrack * 0.5);
            near(getStatus().reference[0], 0.006); // 0.3 m/s^2 * 20 ms.
            assert(Fake::duty[0] > 0 && Fake::duty[1] > 0);
            assert(setBodyVelocity(0.2, 0));
            break;
        case 2:
            targets(0.2, 0.2);
            near(getStatus().reference[0], 0.012); // Repeated commands preserve ramp/PI.
            assert(setBodyVelocity(0, 0));
            break;
        case 3:
            stopped(); // Zero bypasses the ramp in one control period.
            assert(!setBodyVelocity(0.4, 1)); // Only RIGHT wheel exceeds limit.
            break;
        case 4:
            stopped();
            assert(!setBodyVelocity(std::numeric_limits<double>::quiet_NaN(), 0));
            break;
        case 5:
            stopped();
            assert(!setBodyVelocity(0, std::numeric_limits<double>::infinity()));
            break;
        case 6:
            stopped();
            assert(!setBodyVelocity(1e308, 1e308));
            assert(setBodyVelocity(-0.1, 0));
            break;
        case 7:
            targets(-0.1, -0.1);
            assert(Fake::duty[0] < 0 && Fake::duty[1] < 0);
            WheelControl::stop(); // Wi-Fi/Agent teardown calls this same API.
            break;
        case 8:
            stopped();
            assert(setBodyVelocity(0, 1));
            break;
        case 9:
            targets(-halfTrack, halfTrack);
            assert(Fake::duty[0] < 0 && Fake::duty[1] > 0);
            // Deliberately miss the control deadline, independent of the command timeout.
            Fake::nowUs += 980000;
            break;
        case 10:
            stopped();
            assert(getStatus().fault == Fault::ControlTiming);
            assert(setBodyVelocity(0.1, 0));
            break;
        case 11:
            targets(0.1, 0.1);
            // Remain silent. Ordinary control ticks do not renew the command lease.
            break;
        case renewCycle:
            targets(0.1, 0.1); // Still moving after 4 s with no repeated messages.
            assert(setBodyVelocity(0.1, 0)); // A new key renews the full lease.
            break;
        case originalExpiry:
        case expiryCycle - 1:
            targets(0.1, 0.1); // Old expiry passed; also check 4.98 s after renewal.
            assert(getStatus().fault == Fault::None);
            break;
        case expiryCycle:
            stopped();
            assert(getStatus().fault == Fault::CommandTimeout);
            assert(setBodyVelocity(0.1, 0)); // A fresh command can recover.
            break;
        case expiryCycle + 1:
            targets(0.1, 0.1);
            validOdomTime = getStatus().odomTimestampUs;
            Fake::units[0].count += 10;
            Fake::units[1].ok = false;
            break;
        case expiryCycle + 2:
            stopped();
            assert(getStatus().fault == Fault::Encoder);
            assert(!getStatus().odomUpdated);
            assert(getStatus().odomTimestampUs == validOdomTime);
            Fake::units[1].ok = true;
            Fake::units[1].count += 10;
            break;
        case expiryCycle + 3:
            stopped();
            assert(getStatus().odomUpdated);
            near(getStatus().odometry.pose.x, forwardTravel * std::cos(0.5 * yawStep));
            near(getStatus().odometry.pose.yaw, yawStep);
            near(getStatus().odometry.bodyVelocity.angular, yawStep / 0.04);
            // Hand-pushed motion counts with motors disabled.
            previousX = getStatus().odometry.pose.x;
            Fake::units[0].count += 10;
            Fake::units[1].count += 10;
            break;
        case expiryCycle + 4:
            stopped();
            near(getStatus().odometry.pose.x - previousX, forwardTravel * std::cos(1.5 * yawStep));
            near(getStatus().odometry.pose.yaw, 2 * yawStep);
            previousX = getStatus().odometry.pose.x;
            assert(setBodyVelocity(0.45, 0)); // Twist float64 exact boundary.
            break;
        case expiryCycle + 5:
            targets(0.45, 0.45);
            near(getStatus().odometry.pose.x, previousX); // Rotation with zero wheel ticks.
            near(getStatus().odometry.pose.yaw, yawAfterGyro);
            near(getStatus().odometry.bodyVelocity.angular, gyroOnlyRate);
            assert(!setBodyVelocity(0.4500000001, 0));
            // Both sensors report nonzero yaw rates with opposite signs.
            Fake::units[0].count += 30;
            Fake::units[1].count -= 20;
            break;
        case expiryCycle + 6:
            stopped();
            near(getStatus().odometry.bodyVelocity.angular, turnRate);
            near(getStatus().odometry.pose.yaw, useImu ? 0.02 : yawAfterGyro + turnRate * sampleDt);
            assert(setBodyVelocity(-0.45, 0));
            break;
        case expiryCycle + 7:
            targets(-0.45, -0.45);
            assert(setBodyVelocity(0.1, 0));
            break;
        case expiryCycle + 8:
            targets(0.1, 0.1);
            assert(!setBodyVelocity(1, 0)); // Invalid while moving must also stop.
            Fake::units[0].count += 30;
            Fake::units[1].count -= 20;
            break;
        case expiryCycle + 9:
            stopped();
            assert(getStatus().odomUpdated == !useImu); // Stale IMU data.
            if (!useImu) near(getStatus().odometry.bodyVelocity.angular, turnEncoderRate);
            throw Done{};
        default:
            targets(0.1, 0.1);
        }
        if (cycle > 1 && cycle <= expiryCycle + 5)
            WheelControl::updateGyro(cycle == expiryCycle + 5 ? 2 : 0, Fake::nowUs);
    };
    try { Fake::task(nullptr); } catch (const Done&) {}
    assert(cycle == expiryCycle + 10);
    std::cout << "wheel control integration: passed\n";
}
