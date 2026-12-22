#include "Helioduino.h"
#include <cassert>
#include <iostream>


static int callbackValue = 0;
static void callbackFunction(int value) { callbackValue = value; }

static void testSlotComparison()
{
    struct First {
        int value = 0;
        void receive(int input) { value += input; }
        void other(int input) { value -= input; }
        void update(HelioActuatorAttachment *) { ++value; }
    } first, otherFirst;
    struct Second {
        int value = 0;
        void receive(int input) { value += input; }
        void update(HelioActuatorAttachment *) { ++value; }
    } second;
    MethodSlot<First, int> a(&first, &First::receive), same(&first, &First::receive);
    MethodSlot<First, int> differentObject(&otherFirst, &First::receive), differentMethod(&first, &First::other);
    MethodSlot<Second, int> b(&second, &Second::receive);
    FunctionSlot<int> fn(&callbackFunction);
    assert(a == &same && !(a == &differentObject) && !(a == &differentMethod));
    assert(!(a == &b) && !(b == &a) && !(a == &fn) && !(fn == &a) && !(a == nullptr));
    auto clone = a.clone();
    assert(a == clone);
    delete clone;
    Signal<int> signal;
    signal.attach(a);
    signal.attach(b);
    signal.attach(fn);
    signal.detach(b);
    signal.fire(3);
    assert(first.value == 3 && second.value == 0 && callbackValue == 3);
    signal.detach(same);
    signal.fire(4);
    assert(first.value == 3 && callbackValue == 4);
    signal.detach(fn);
    signal.fire(5);
    assert(callbackValue == 4);
    HelioActuatorAttachment attachment;
    attachment.setUpdateMethod(&First::update, &first);
    (*attachment.getUpdateSlot())(&attachment);
    attachment.setUpdateMethod(&Second::update, &second);
    (*attachment.getUpdateSlot())(&attachment);
    assert(first.value == 4 && second.value == 1);
}

int main()
{
    testSlotComparison();
    Helioduino controller;
    controller.init();

    SharedPtr<HelioObject> nullObject;
    assert(!controller.registerObject(nullObject));
    assert(!controller.unregisterObject(nullObject));

    auto first = controller.addSolarTrackingPanel(Helio_PanelType_Horizontal);
    auto second = controller.addSolarTrackingPanel(Helio_PanelType_Horizontal);
    assert(first && second);
    assert(first->getId().isPanelType());
    assert(first->getId().objTypeAs.panelType == Helio_PanelType_Horizontal);
    assert(first->getId().posIndex != second->getId().posIndex);
    assert(first->getKey() != second->getKey());
    assert(controller.objectById(first->getId()).get() == first.get());
    assert(controller.unregisterObject(second));
    assert(!controller.objectById(second->getId()));
    assert(controller.registerObject(second));
    assert(controller.objectById(second->getId()).get() == second.get());

    HelioSingleMeasurement celsius(20.0f, Helio_UnitsType_Temperature_Celsius, 100, 1);
    HelioSingleMeasurement fahrenheit = celsius.asUnits(Helio_UnitsType_Temperature_Fahrenheit);
    assert(fahrenheit.isSet());
    assert(isFPEqual(fahrenheit.value, 68.0f));

    auto endstop = controller.addEndstopIndicator(4, true);
    assert(endstop);

    HelioCalibrationData calibration(endstop->getId(), Helio_UnitsType_Raw_1);
    calibration.setFromTwoPoints(0.0f, 0.0f, 1.0f, 1.0f);
    endstop->setUserCalibrationData(&calibration);
    assert(controller.hasUserCalibrations());
    assert(endstop->getUserCalibrationData() != nullptr);
    endstop->setUserCalibrationData(nullptr);
    assert(!controller.hasUserCalibrations());
    assert(endstop->getUserCalibrationData() == nullptr);

    endstop->setUserCalibrationData(&calibration);
    assert(controller.hasUserCalibrations());
    assert(endstop->getUserCalibrationData() != nullptr);
    controller.clearUserCalibrations();
    assert(!controller.hasUserCalibrations());
    assert(endstop->getUserCalibrationData() == nullptr);
    assert(controller.getUserCalibrationData(endstop->getKey()) == nullptr);

    HelioData *saved = first->newSaveData();
    assert(saved && saved->isObjectData());
    HelioObject *restored = newObjectFromData(static_cast<HelioObjectData *>(saved));
    assert(restored);
    assert(restored->getId() == first->getId());
    delete restored;
    delete saved;

    std::cout << "PASS Helioduino infrastructure" << std::endl;
    return 0;
}
