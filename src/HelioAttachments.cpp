/*  Helioduino: Simple automation controller for solar tracking systems.
    Copyright (C) 2023 NachtRaveVL          <nachtravevl@gmail.com>
    Helioduino Attachment Points
*/

#include "Helioduino.h"
#include "HelioCoreLogic.h"

HelioDLinkObject::HelioDLinkObject()
    : _key(hkey_none), _obj(nullptr), _keyStr(nullptr)
{ ; }

HelioDLinkObject::HelioDLinkObject(const HelioDLinkObject &obj)
    : _key(obj._key), _obj(obj._obj), _keyStr(nullptr)
{
    if (obj._keyStr) {
        auto len = strnlen(obj._keyStr, HELIO_NAME_MAXSIZE);
        if (len) {
            _keyStr = (const char *)malloc(len + 1);
            strncpy((char *)_keyStr, obj._keyStr, len + 1);
        }
    }
}

HelioDLinkObject &HelioDLinkObject::operator=(const HelioDLinkObject &obj)
{
    if (this != &obj) {
        _key = obj._key;
        _obj = obj._obj;
        if (_keyStr) { free((void *)_keyStr); _keyStr = nullptr; }
        if (obj._keyStr) {
            auto len = strnlen(obj._keyStr, HELIO_NAME_MAXSIZE);
            if (len) {
                _keyStr = (const char *)malloc(len + 1);
                strncpy((char *)_keyStr, obj._keyStr, len + 1);
            }
        }
    }
    return *this;
}

HelioDLinkObject::~HelioDLinkObject()
{
    if (_keyStr) { free((void *)_keyStr); }
}

void HelioDLinkObject::unresolve()
{
    if (_obj && !_keyStr) {
        auto id = _obj->getId();
        auto len = id.keyString.length();
        if (len) {
            _keyStr = (const char *)malloc(len + 1);
            strncpy((char *)_keyStr, id.keyString.c_str(), len + 1);
        }
    }
    HELIO_HARD_ASSERT(!_obj || _key == _obj->getKey(), SFP(HStr_Err_OperationFailure));
    _obj = nullptr;
}

SharedPtr<HelioObjInterface> HelioDLinkObject::resolveObject()
{
    if (_obj || !isSet()) { return _obj; }
    if (Helioduino::_activeInstance) {
        auto &objects = Helioduino::_activeInstance->_objects;
        auto found = objects.find(_key);
        if (found != objects.end()) { _obj = static_pointer_cast<HelioObjInterface>(found->second); }
    }
    if (_obj && _keyStr) {
        free((void *)_keyStr); _keyStr = nullptr;
    }
    return _obj;
}


HelioAttachment::HelioAttachment(HelioObjInterface *parent, hposi_t subIndex)
    : HelioSubObject(parent), _obj(), _subIndex(subIndex)
{ ; }

HelioAttachment::HelioAttachment(const HelioAttachment &attachment)
    : HelioSubObject(attachment._parent), _obj(), _subIndex(attachment._subIndex)
{
    initObject(attachment._obj);
}

HelioAttachment &HelioAttachment::operator=(const HelioAttachment &attachment)
{
    if (this != &attachment) {
        if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) {
            _obj.get<HelioObject>()->removeLinkage((HelioObject *)_parent);
        }

        _parent = attachment._parent;
        _obj = attachment._obj;
        _subIndex = attachment._subIndex;
        if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) {
            _obj.get<HelioObject>()->addLinkage((HelioObject *)_parent);
        }
    }
    return *this;
}

HelioAttachment::~HelioAttachment()
{
    if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) {
        _obj.get<HelioObject>()->removeLinkage((HelioObject *)_parent);
    }
}

void HelioAttachment::attachObject()
{
    if (resolve() && _obj->isObject() && _parent && _parent->isObject()) { // purposeful resolve in front
        _obj.get<HelioObject>()->addLinkage((HelioObject *)_parent);
    }
}

void HelioAttachment::detachObject()
{
    if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) {
        _obj.get<HelioObject>()->removeLinkage((HelioObject *)_parent);
    }
    // note: used to set _obj to nullptr here, but found that it's best not to -> avoids additional operator= calls during typical detach scenarios
}

void HelioAttachment::updateIfNeeded(bool poll)
{
    (void)poll;
    // intended to be overridden by derived classes, but not an error if left not implemented
}

void HelioAttachment::setParent(HelioObjInterface *parent)
{
    if (_parent != parent) {
        if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) { _obj.get<HelioObject>()->removeLinkage((HelioObject *)_parent); }

        _parent = parent;

        if (isResolved() && _obj->isObject() && _parent && _parent->isObject()) { _obj.get<HelioObject>()->addLinkage((HelioObject *)_parent); }
    }
}

SharedPtr<HelioObjInterface> HelioAttachment::getSharedPtrFor(const HelioObjInterface *obj) const
{
    return obj->getKey() == getKey() ? _obj._obj : HelioSubObject::getSharedPtrFor(obj);
}


HelioActuatorAttachment::HelioActuatorAttachment(HelioObjInterface *parent, hposi_t subIndex)
    : HelioSignalAttachment<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS>(parent, subIndex, &HelioActuator::getActivationSignal),
       _actHandle(), _actSetup(), _updateSlot(nullptr), _rateMultiplier(1.0f), _calledLastUpdate(false)
{ ; }

HelioActuatorAttachment::HelioActuatorAttachment(const HelioActuatorAttachment &attachment)
    : HelioSignalAttachment<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS>(attachment),
      _actHandle(attachment._actHandle), _actSetup(attachment._actSetup),
      _updateSlot(attachment._updateSlot ? attachment._updateSlot->clone() : nullptr),
      _rateMultiplier(attachment._rateMultiplier), _calledLastUpdate(false)
{ ; }

HelioActuatorAttachment &HelioActuatorAttachment::operator=(const HelioActuatorAttachment &attachment)
{
    if (this != &attachment) {
        HelioSignalAttachment<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS>::operator=(attachment);
        _actHandle = attachment._actHandle;
        _actSetup = attachment._actSetup;
        if (_updateSlot) { delete _updateSlot; _updateSlot = nullptr; }
        _updateSlot = attachment._updateSlot ? attachment._updateSlot->clone() : nullptr;
        _rateMultiplier = attachment._rateMultiplier;
        _calledLastUpdate = false;
    }
    return *this;
}

HelioActuatorAttachment::~HelioActuatorAttachment()
{
    if (_updateSlot) { delete _updateSlot; _updateSlot = nullptr; }
}

void HelioActuatorAttachment::updateIfNeeded(bool poll)
{
    (void)poll;
    if (_actHandle.isValid()) {
        if (isActivated()) {
            _actHandle.elapseTo();
            if (_updateSlot) { (*_updateSlot)(this); }
            _calledLastUpdate = _actHandle.isDone();
        } else if (_actHandle.isDone() && !_calledLastUpdate) {
            if (_updateSlot) { (*_updateSlot)(this); }
            _calledLastUpdate = true;
        }
    }
}

void HelioActuatorAttachment::setupActivation(float value, millis_t duration, bool force)
{
    if (resolve()) {
        value = get()->calibrationInvTransform(value);

        if (get()->isMotorType()) {
            // Keep direction selection tolerant of floating-point noise around a stopped command.
            int direction = helioDirectionForOffset(value, FLT_EPSILON);
            setupActivation(HelioActivation(direction > 0 ? Helio_DirectionMode_Forward : direction < 0 ? Helio_DirectionMode_Reverse : Helio_DirectionMode_Stop,
                                            fabsf(value), duration, (force ? Helio_ActivationFlags_Forced : Helio_ActivationFlags_None)));
            return;
        }
    }

    setupActivation(HelioActivation(Helio_DirectionMode_Forward, value, duration, (force ? Helio_ActivationFlags_Forced : Helio_ActivationFlags_None)));
}

void HelioActuatorAttachment::enableActivation()
{
    if (!_actHandle.actuator && _actSetup.isValid() && resolve()) {
        if (_actHandle.isDone()) { applySetup(); } // repeats existing setup
        _calledLastUpdate = false;
        _actHandle = getObject();
    }
}

void HelioActuatorAttachment::setUpdateSlot(const Slot<HelioActuatorAttachment *> &updateSlot)
{
    if (!_updateSlot || !_updateSlot->operator==(&updateSlot)) {
        if (_updateSlot) { delete _updateSlot; _updateSlot = nullptr; }
        _updateSlot = updateSlot.clone();
    }
}

void HelioActuatorAttachment::applySetup()
{
    if (!_actSetup.isValid()) { return; }
    auto activation = _actSetup;
    if (isFPEqual(_rateMultiplier, 0.0f)) {
        activation.duration = 0;
        activation.intensity = 0.0f;
    } else if (!isFPEqual(_rateMultiplier, 1.0f)) {
        if (resolve() && get()->isAnyBinaryClass()) {
            if (!_actSetup.isUntimed()) {
                const double scaled = (double)_actSetup.duration * _rateMultiplier;
                const millis_t maxFinite = (millis_t)-2;
                activation.duration = scaled >= (double)maxFinite ? maxFinite : (millis_t)scaled;
            }
        } else {
            activation.intensity = constrain(_actSetup.intensity * _rateMultiplier, 0.0f, 1.0f);
        }
    }
    _actHandle = activation;
}

void HelioActuatorAttachment::attachObject()
{
    HelioSignalAttachment<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS>::attachObject();
    applySetup();
}

void HelioActuatorAttachment::detachObject()
{
    _actHandle.unset();
    HelioSignalAttachment<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS>::detachObject();
}


HelioSensorAttachment::HelioSensorAttachment(HelioObjInterface *parent, hposi_t subIndex, uint8_t measurementRow)
    : HelioSignalAttachment<const HelioMeasurement *, HELIO_SENSOR_SIGNAL_SLOTS>(parent, subIndex, &HelioSensor::getMeasurementSignal),
      _measurementRow(measurementRow), _convertParam(FLT_UNDEF), _needsMeasurement(true)
{
    setHandleMethod(&HelioSensorAttachment::handleMeasurement, this);
}

HelioSensorAttachment::HelioSensorAttachment(const HelioSensorAttachment &attachment)
    : HelioSensorAttachment(attachment._parent, attachment._subIndex, attachment._measurementRow)
{
    _measurement = attachment._measurement;
    _convertParam = attachment._convertParam;
    _needsMeasurement = attachment._needsMeasurement;
    MethodSlot<HelioSensorAttachment, const HelioMeasurement *> originalDefault(
        const_cast<HelioSensorAttachment *>(&attachment), &HelioSensorAttachment::handleMeasurement);
    if (attachment._handleSlot && !originalDefault.operator==(attachment._handleSlot)) {
        setHandleSlot(*attachment._handleSlot);
    }
    initObject(attachment._obj);
}

HelioSensorAttachment &HelioSensorAttachment::operator=(const HelioSensorAttachment &attachment)
{
    if (this != &attachment) {
        setObject(static_cast<const HelioObjInterface *>(nullptr));
        setParent(attachment._parent);
        setParentSubIndex(attachment._subIndex);
        _measurement = attachment._measurement;
        _measurementRow = attachment._measurementRow;
        _convertParam = attachment._convertParam;
        _needsMeasurement = attachment._needsMeasurement;
        MethodSlot<HelioSensorAttachment, const HelioMeasurement *> originalDefault(
            const_cast<HelioSensorAttachment *>(&attachment), &HelioSensorAttachment::handleMeasurement);
        if (attachment._handleSlot && !originalDefault.operator==(attachment._handleSlot)) {
            setHandleSlot(*attachment._handleSlot);
        } else {
            setHandleMethod(&HelioSensorAttachment::handleMeasurement, this);
        }
        initObject(attachment._obj);
    }
    return *this;
}

HelioSensorAttachment::~HelioSensorAttachment()
{ ; }

void HelioSensorAttachment::attachObject()
{
    HelioSignalAttachment<const HelioMeasurement *, HELIO_SENSOR_SIGNAL_SLOTS>::attachObject();

    if (_handleSlot) { (*_handleSlot)(get()->getMeasurement()); }
    else { handleMeasurement(get()->getMeasurement()); }
}

void HelioSensorAttachment::detachObject()
{
    HelioSignalAttachment<const HelioMeasurement *, HELIO_SENSOR_SIGNAL_SLOTS>::detachObject();

    setNeedsMeasurement();
}

void HelioSensorAttachment::updateIfNeeded(bool poll)
{
    if ((poll || _needsMeasurement) && resolve()) {
        if (_handleSlot) { (*_handleSlot)(get()->getMeasurement()); }
        else { handleMeasurement(get()->getMeasurement()); }

        get()->takeMeasurement((poll || _needsMeasurement)); // purposeful recheck
    }
}

void HelioSensorAttachment::setMeasurement(HelioSingleMeasurement measurement)
{
    auto outUnits = definedUnitsElse(getMeasurementUnits(), measurement.units);
    _measurement = measurement;
    _measurement.setMinFrame(1);

    convertUnits(&_measurement, outUnits, _convertParam);
    _needsMeasurement = false;
}

void HelioSensorAttachment::setMeasurementRow(uint8_t measurementRow)
{
    if (_measurementRow != measurementRow) {
        _measurementRow = measurementRow;

        setNeedsMeasurement();
    }
}

void HelioSensorAttachment::setMeasurementUnits(Helio_UnitsType units, float convertParam)
{
    if (_measurement.units != units || !isFPEqual(_convertParam, convertParam)) {
        _convertParam = convertParam;
        convertUnits(&_measurement, units, _convertParam);

        setNeedsMeasurement();
    }
}

void HelioSensorAttachment::handleMeasurement(const HelioMeasurement *measurement)
{
    if (measurement && measurement->frame) {
        auto sample = getAsSingleMeasurement(measurement, _measurementRow);
        if (sample.isSet()) { setMeasurement(sample); }
    }
}


HelioTriggerAttachment::HelioTriggerAttachment(HelioObjInterface *parent, hposi_t subIndex)
    : HelioSignalAttachment<Helio_TriggerState, HELIO_TRIGGER_SIGNAL_SLOTS>(parent, subIndex, &HelioTrigger::getTriggerSignal)
{ ; }

HelioTriggerAttachment::HelioTriggerAttachment(const HelioTriggerAttachment &attachment)
    : HelioSignalAttachment<Helio_TriggerState, HELIO_TRIGGER_SIGNAL_SLOTS>(attachment)
{ ; }

HelioTriggerAttachment::~HelioTriggerAttachment()
{ ; }

void HelioTriggerAttachment::updateIfNeeded(bool poll)
{
    if (poll && resolve()) { get()->update(); }
}


HelioDriverAttachment::HelioDriverAttachment(HelioObjInterface *parent, hposi_t subIndex)
    : HelioSignalAttachment<Helio_DrivingState, HELIO_DRIVER_SIGNAL_SLOTS>(parent, subIndex, &HelioDriver::getDrivingSignal)
{ ; }

HelioDriverAttachment::HelioDriverAttachment(const HelioDriverAttachment &attachment)
    : HelioSignalAttachment<Helio_DrivingState, HELIO_DRIVER_SIGNAL_SLOTS>(attachment)
{ ; }

HelioDriverAttachment::~HelioDriverAttachment()
{ ; }

void HelioDriverAttachment::updateIfNeeded(bool poll)
{
    if (poll && resolve()) { get()->update(); }
}
