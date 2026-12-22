#include "Helioduino.h"
#include <cassert>
#include <cmath>
#include <iostream>


// A manually advanced 32-bit Arduino clock makes boundary cases exact and repeatable.
static void testActivationAccounting()
{
    hostSetMillis(500);
    Helioduino controller;
    controller.init();
    auto actuator = controller.addPanelHeaterRelay(5);
    assert(actuator);
    actuator->setEnableMode(Helio_EnableMode_InOrder);
    HelioActivationHandle handle = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1, true);
    actuator->update();
    assert(handle.isActive());
    hostAdvanceMillis(100);
    actuator->update();
    assert(handle.getTimeActive() == 100);
    hostAdvanceMillis(50);
    actuator->update();
    assert(handle.getTimeActive() == 150);
    handle.unset();
    actuator->update();
    hostAdvanceMillis(300);
    actuator->update();
    assert(handle.getTimeActive() == 150);
    assert(!actuator->isEnabled());

    hostSetMillis(UINT32_MAX - 49);
    HelioActivationHandle timed = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100, true);
    actuator->update();
    hostAdvanceMillis(80); // rollover
    actuator->update();
    assert(timed.getTimeLeft() == 20);
    hostAdvanceMillis(20); // exact expiry
    actuator->update();
    assert(timed.isDone() && !timed.isActive());
    assert(timed.getTimeActive() == 100);
    assert(!actuator->isEnabled());

    // A timed dwell at the head of a serial queue holds the output off, then releases it.
    hostSetMillis(UINT32_MAX - 49);
    auto dwell = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Stop, 0.0f, 100, true);
    auto queued = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100, true);
    actuator->update();
    assert(dwell.isActive() && !actuator->isEnabled() && !queued.isActive());
    hostAdvanceMillis(80);
    actuator->update();
    assert(dwell.getTimeLeft() == 20 && queued.getTimeLeft() == 100 && !actuator->isEnabled());
    hostAdvanceMillis(20);
    actuator->update();
    assert(dwell.isDone() && dwell.getTimeActive() == 100 && !dwell.isActive());
    assert(queued.isActive() && queued.getTimeLeft() == 100 && actuator->isEnabled());

    // A timed stop can also override an already-energized output.
    actuator->setEnableMode(Helio_EnableMode_Lowest);
    hostAdvanceMillis(25);
    auto pause = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Stop, 0.0f, 50, true);
    actuator->update();
    assert(pause.isActive() && !queued.isActive() && !actuator->isEnabled());
    hostAdvanceMillis(50);
    actuator->update();
    assert(pause.isDone() && pause.getTimeActive() == 50);
    assert(queued.isActive() && queued.getTimeLeft() == 75 && actuator->isEnabled());
    hostAdvanceMillis(75);
    actuator->update();
    assert(queued.isDone() && queued.getTimeActive() == 100 && !actuator->isEnabled());

    // An inactive zero-duration request must not stall a nonzero request.
    auto zero = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Stop, 0.0f, 0, true);
    auto next = actuator->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 10, true);
    actuator->update();
    assert(zero.isDone() && !zero.isActive() && next.isActive() && actuator->isEnabled());
    hostAdvanceMillis(10);
    actuator->update();
    assert(next.isDone() && !actuator->isEnabled());
    hostUseRealMillis();
}

static void testMotorLifecycle()
{
    hostSetMillis(500);
    Helioduino controller;
    controller.init();
    auto relay = controller.addLinearActuatorRelay(6, 7, 100.0f);
    auto variable = controller.addAnalogLinearActuator(9, 10, 100.0f);
    assert(relay && variable);
    auto exercise = [&](auto motor, bool pwm) {
        motor->setEnableMode(Helio_EnableMode_Lowest);
        motor->setDistanceUnits(Helio_UnitsType_Distance_Meters);
        motor->setContinuousSpeed(HelioSingleMeasurement(60.0f, Helio_UnitsType_Speed_MetersPerMin));
        motor->getPositionSensorAttachment().setMeasurement(10.0f, Helio_UnitsType_Distance_Meters);
        motor->setCoastTimeMillis(0);
        auto position = [&]() { return motor->getPositionSensorAttachment().getMeasurementValue(); };
        auto checkPosition = [&](float expected) { assert(std::fabs(position() - expected) < 0.001f); };
        auto forward = motor->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1, true);
        motor->update();
        hostAdvanceMillis(300);
        motor->update();
        auto reverse = motor->HelioActuator::enableActuator(Helio_DirectionMode_Reverse, pwm ? 0.5f : 1.0f, (millis_t)-1, true);
        hostAdvanceMillis(100);
        motor->update();
        hostAdvanceMillis(100);
        reverse.unset();
        forward.unset();
        motor->update();
        assert(!motor->isEnabled() && motor->getDriveIntensity() == 0.0f);
        checkPosition(pwm ? 10.35f : 10.30f);
        hostAdvanceMillis(600);
        motor->update();
        checkPosition(pwm ? 10.35f : 10.30f);

        hostSetMillis(UINT32_MAX - 49);
        auto run = motor->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1, true);
        motor->update();
        hostAdvanceMillis(80);
        run.unset();
        motor->update();
        checkPosition(pwm ? 10.43f : 10.38f);
        hostSetMillis(0);
        run = motor->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1, true);
        motor->update();
        hostAdvanceMillis(20);
        auto stop = motor->HelioActuator::enableActuator(Helio_DirectionMode_Stop, 0.0f, (millis_t)-1, true);
        motor->update();
        assert(!motor->isEnabled() && !stop.isActive());
        checkPosition(pwm ? 10.45f : 10.40f);
        hostAdvanceMillis(600);
        motor->update();
        checkPosition(pwm ? 10.45f : 10.40f);
    };
    exercise(relay, false);
    exercise(variable, true);
    hostUseRealMillis();
}

static void testRelayMotorPinLifecycle()
{
    hostSetMillis(500);
    Helioduino controller;
    controller.init();
    // Exercise construction/destruction without controller ownership.
    struct TestMotor : public HelioRelayMotorActuator {
        TestMotor() : HelioRelayMotorActuator(Helio_ActuatorType_LinearActuator, 0,
                       HelioDigitalPin(11, OUTPUT, false), HelioDigitalPin(12, OUTPUT, false)) { }
        using HelioRelayMotorActuator::_enableActuator;
    };
    digitalWrite(11, HIGH);
    digitalWrite(12, HIGH);
    {
        TestMotor motor;
        assert(digitalRead(11) == LOW && digitalRead(12) == LOW);
        motor._enableActuator(-1.0f);
        assert(digitalRead(11) == LOW && digitalRead(12) == HIGH);
    }
    assert(digitalRead(11) == LOW && digitalRead(12) == LOW);
    hostUseRealMillis();
}

static void testMeasurementTimeout()
{
    struct BusySensor : public HelioBinarySensor {
        BusySensor() : HelioBinarySensor(Helio_SensorType_Undefined, 0, HelioDigitalPin(4, Helio_PinMode_Digital_Input, false)) { _isTakingMeasure = true; }
    } sensor;
    hostSetMillis(UINT32_MAX - 1);
    // yield() advances by 2 ms, deliberately missing the 3 ms deadline.
    sensor.yieldForMeasurement(3);
    assert(millis() == 2);
    hostUseRealMillis();
}

int main()
{
    testActivationAccounting();
    testMotorLifecycle();
    testRelayMotorPinLifecycle();
    testMeasurementTimeout();

    Helioduino controller;
    controller.init();

    auto panel = controller.addSolarTrackingPanel(Helio_PanelType_Horizontal);
    auto heater = controller.addPanelHeaterRelay(5);
    assert(panel && heater);
    assert(heater->getOutputPin().isValid());

    HelioCalibrationData calibration(heater->getId(), Helio_UnitsType_Raw_1);
    calibration.setFromTwoPoints(0.0f, 0.0f, 1.0f, 1.0f);
    heater->setUserCalibrationData(&calibration);
    assert(heater->getUserCalibrationData() != nullptr);
    controller.clearUserCalibrations();
    assert(heater->getUserCalibrationData() == nullptr);

    heater->setEnableMode(Helio_EnableMode_Highest);
    HelioActivationHandle handle = heater->enableActuator(0.5f, (millis_t)-1, true);
    heater->update();
    assert(heater->isEnabled());

    handle.unset();
    heater->update();
    assert(!heater->isEnabled());

    heater->setParentPanel(panel);
    assert(heater->getParentPanelAttachment().getKey() == panel->getKey());

    std::cout << "PASS Helioduino hardware" << std::endl;
    return 0;
}
