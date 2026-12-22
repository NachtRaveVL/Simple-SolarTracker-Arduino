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

// Normal runtime regression: a running load must retain its rail allocation.
static void testRailSchedulingAndRates()
{
    hostSetMillis(500);
    Helioduino controller;
    controller.init();
    auto a = controller.addPanelHeaterRelay(5);
    auto b = controller.addPanelHeaterRelay(6);
    auto simple = controller.addSimplePowerRail(Helio_RailType_DC12V, 1);
    auto regulated = controller.addRegulatedPowerRail(Helio_RailType_DC12V, 100.0f);
    assert(a && b && simple && regulated);
    a->setParentRail(simple);
    b->setParentRail(simple);
    a->setEnableMode(Helio_EnableMode_InOrder);
    b->setEnableMode(Helio_EnableMode_InOrder);
    auto first = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    auto second = b->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    for (int i = 0; i < 5; ++i) {
        a->update(); b->update();
        assert(a->isEnabled() && !b->isEnabled() && simple->getActiveCount() == 1);
        hostAdvanceMillis(20);
    }
    a->update(); b->update();
    assert(!a->isEnabled() && b->isEnabled() && simple->getActiveCount() == 1);
    second.unset(); b->update();
    assert(simple->getActiveCount() == 0);

    a->setContinuousPowerUsage(HelioSingleMeasurement(60.0f, Helio_UnitsType_Power_Wattage));
    b->setContinuousPowerUsage(HelioSingleMeasurement(60.0f, Helio_UnitsType_Power_Wattage));
    regulated->setPowerUnits(Helio_UnitsType_Power_Wattage);
    a->setParentRail(regulated);
    b->setParentRail(regulated);
    first = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    second = b->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    for (int i = 0; i < 5; ++i) {
        a->update(); b->update();
        assert(a->isEnabled() && !b->isEnabled());
        assert(regulated->getCapacity() > 0.5f && regulated->getCapacity() < 1.0f);
        hostAdvanceMillis(20);
    }
    a->update(); b->update();
    assert(!a->isEnabled() && b->isEnabled());
    second.unset(); b->update();

    HelioActuatorAttachment attachment(nullptr, 0);
    attachment.setObject(a);
    attachment.setRateMultiplier(0.5f);
    attachment.setupActivation(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1);
    assert(attachment.getTimeLeft() == (millis_t)-1);
    attachment.setupActivation(Helio_DirectionMode_Forward, 1.0f, 100);
    assert(attachment.getTimeLeft() == 50);
    attachment.enableActivation();
    a->update();
    assert(a->isEnabled());
    hostAdvanceMillis(50);
    a->update();
    assert(!a->isEnabled());

    attachment.setupActivation(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1);
    attachment.enableActivation(); a->update();
    assert(a->isEnabled());
    attachment.setObject(b);
    a->update();
    assert(!a->isEnabled());
    attachment.enableActivation(); b->update();
    assert(b->isEnabled());
    // A negligible residual from rate calculations is effectively zero,
    // including for an unlimited binary activation.
    attachment.setRateMultiplier(FLT_EPSILON * 0.5f);
    b->update();
    assert(!b->isEnabled() && attachment.getTimeLeft() == 0);
    attachment.setRateMultiplier(0.5f);
    attachment.enableActivation(); b->update();
    assert(b->isEnabled());
    attachment.setRateMultiplier(0.0f);
    b->update();
    assert(!b->isEnabled());

    auto running = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1);
    a->update();
    assert(a->isEnabled());
    running = HelioActivation(Helio_DirectionMode_Stop, 0.0f, 50, Helio_ActivationFlags_None);
    a->update();
    assert(!a->isEnabled());
    hostAdvanceMillis(50); a->update();
    assert(running.isDone());

    hostUseRealMillis();
}

// Suspending and editing a populated system must release its output allocations.
static void testControllerLifecycle()
{
    hostSetMillis(500);
    Helioduino controller;
    controller.init();
    controller.launch();
    auto a = controller.addPanelHeaterRelay(5);
    auto b = controller.addPanelHeaterRelay(6);
    auto rail = controller.addSimplePowerRail(Helio_RailType_DC12V, 1);
    assert(a && b && rail);
    a->setParentRail(rail);
    b->setParentRail(rail);
    a->setEnableMode(Helio_EnableMode_InOrder);
    b->setEnableMode(Helio_EnableMode_InOrder);

    auto active = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    auto queued = b->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    a->update();
    b->update();
    assert(a->isEnabled() && !b->isEnabled() && rail->getActiveCount() == 1);

    hostAdvanceMillis(30);
    controller.suspend();
    assert(!controller.inOperationalMode());
    assert(!a->isEnabled() && !b->isEnabled() && rail->getActiveCount() == 0);
    assert(active.isDone() && !active.isActive() && active.getTimeActive() == 30);
    assert(queued.isDone() && !queued.isActive() && queued.getTimeActive() == 0);
    hostAdvanceMillis(1000);
    controller.launch();
    a->update();
    b->update();
    assert(!a->isEnabled() && !b->isEnabled());

    // Unregister a running actuator while a second actuator is waiting for the rail.
    active = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, (millis_t)-1);
    queued = b->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 100);
    a->update();
    b->update();
    assert(a->isEnabled() && !b->isEnabled());
    hostAdvanceMillis(20);
    assert(controller.unregisterObject(a));
    assert(!controller.objectById(a->getId()));
    assert(!a->isEnabled() && !active.isActive());
    b->update();
    assert(b->isEnabled() && rail->getActiveCount() == 1);
    hostAdvanceMillis(100);
    b->update();
    assert(!b->isEnabled() && rail->getActiveCount() == 0);

    // The same configured actuator can be registered again without resuming
    // the cancelled request or retaining an old rail allocation.
    assert(controller.registerObject(a));
    a->update();
    assert(!a->isEnabled());
    auto restarted = a->HelioActuator::enableActuator(Helio_DirectionMode_Forward, 1.0f, 50);
    a->update();
    assert(a->isEnabled() && restarted.isActive());
    hostAdvanceMillis(50);
    a->update();
    assert(!a->isEnabled());
    // Replace the hardware in its original logical slot while retaining the
    // old object reference for inspection. An explicit rebind must select the
    // replacement, not just compare the two logical keys.
    HelioActuatorAttachment attachment;
    attachment.setObject(a);
    assert(controller.unregisterObject(a));
    auto replacement = controller.addPanelHeaterRelay(9);
    assert(replacement && replacement->getKey() == a->getKey());
    replacement->setEnableMode(Helio_EnableMode_InOrder);
    attachment.setObject(replacement);
    assert(attachment.getObject().get() == replacement.get());
    attachment.setupActivation(Helio_DirectionMode_Forward, 1.0f, 50);
    attachment.enableActivation();
    replacement->update();
    assert(replacement->isEnabled() && !a->isEnabled());
    hostAdvanceMillis(50);
    replacement->update();
    assert(!replacement->isEnabled());

    controller.suspend();
    hostUseRealMillis();
}

int main()
{
    testControllerLifecycle();
    testRailSchedulingAndRates();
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
