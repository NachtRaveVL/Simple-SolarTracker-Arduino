/*  Helioduino: Simple automation controller for solar tracking systems.
    Copyright (C) 2023 NachtRaveVL          <nachtravevl@gmail.com>
    Helioduino Actuators
*/

#include "Helioduino.h"
#include "HelioCoreLogic.h"

HelioActuator *newActuatorObjectFromData(const HelioActuatorData *dataIn)
{
    if (dataIn && !isValidType(dataIn->id.object.idType)) return nullptr;
    HELIO_SOFT_ASSERT(dataIn && dataIn->isObjectData(), SFP(HStr_Err_InvalidParameter));

    if (dataIn && dataIn->isObjectData()) {
        switch (dataIn->id.object.classType) {
            case (hid_t)HelioActuator::Relay:
                return new HelioRelayActuator((const HelioActuatorData *)dataIn);
            case (hid_t)HelioActuator::RelayMotor:
                return new HelioRelayMotorActuator((const HelioMotorActuatorData *)dataIn);
            case (hid_t)HelioActuator::Variable:
                return new HelioVariableActuator((const HelioActuatorData *)dataIn);
            case (hid_t)HelioActuator::VariableMotor:
                return new HelioVariableMotorActuator((const HelioMotorActuatorData *)dataIn);
            default: break;
        }
    }

    return nullptr;
}


HelioActuator::HelioActuator(Helio_ActuatorType actuatorType, hposi_t actuatorIndex, int classTypeIn)
    : HelioObject(HelioIdentity(actuatorType, actuatorIndex)), classType(static_cast<decltype(Relay)>(classTypeIn)),
      _enabled(false), _needsUpdate(false), _enableMode(Helio_EnableMode_Undefined),
      _parentRail(this), _parentPanel(this), _calibrationData(nullptr)
{ ; }

HelioActuator::HelioActuator(const HelioActuatorData *dataIn)
    : HelioObject(dataIn), classType(static_cast<decltype(Relay)>(dataIn->id.object.classType)),
      _enabled(false), _needsUpdate(false), _enableMode(dataIn->enableMode),
      _contPowerUsage(&(dataIn->contPowerUsage)),
      _parentRail(this), _parentPanel(this), _calibrationData(nullptr)
{
    _parentRail.initObject(dataIn->railName);
    _parentPanel.initObject(dataIn->panelName);
}

void HelioActuator::cancelActivations()
{
    // Release requests while accounting for the time already spent on each.
    while (_handles.size()) {
        auto handleIter = _handles.end() - 1;
        auto handle = *handleIter;
        if (handle && handle->actuator.get() == this) {
            handle->unset();
            handle->activation.duration = 0;
        } else {
            _handles.erase(handleIter);
        }
    }

    _needsUpdate = false;
    if (_enabled) { _disableActuator(); }
}

void HelioActuator::update()
{
    HelioObject::update();

    _parentRail.resolve();
    _parentPanel.resolve();

    millis_t time = nzMillis();

    // Update running handles and elapse them as needed, determine forced status, and remove invalid/finished handles
    bool forced = false;
    if (_handles.size()) {
        for (auto handleIter = _handles.begin(); handleIter != _handles.end();) {
            if ((*handleIter)->isActive() && (_enabled || (*handleIter)->isTimedStop())) {
                (*handleIter)->elapseTo(time);
            }
            if ((*handleIter)->actuator.get() != this || !(*handleIter)->isValid() || (*handleIter)->isDone()) {
                if ((*handleIter)->actuator.get() == this) { (*handleIter)->actuator = nullptr; }
                handleIter = _handles.erase(handleIter);
                setNeedsUpdate();
                continue;
            }
            forced = forced || (*handleIter)->isForced();
            ++handleIter;
        }
    }

    // Enablement checking
    bool canEnable = _handles.size() && (forced || getCanEnable());

    if (!canEnable) { // No eligible activation, including a pending dwell.
        if (_enabled || _needsUpdate) { _disableActuator(); }
        for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
            (*handleIter)->checkTime = 0;
        }
    } else if (!_enabled || _needsUpdate) { // If can enable and isn't (maybe force enabled)
        float drivingIntensity = 0.0f;

        // Determine what driving intensity [-1,1] actuator should use
        switch (_enableMode) {
            case Helio_EnableMode_Highest:
            case Helio_EnableMode_DescOrder: {
                drivingIntensity = -__FLT_MAX__;
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        auto handleIntensity = (*handleIter)->getDriveIntensity();
                        if (handleIntensity > drivingIntensity) { drivingIntensity = handleIntensity; }
                    }
                }
            } break;

            case Helio_EnableMode_Lowest:
            case Helio_EnableMode_AscOrder: {
                drivingIntensity = __FLT_MAX__;
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        auto handleIntensity = (*handleIter)->getDriveIntensity();
                        if (handleIntensity < drivingIntensity) { drivingIntensity = handleIntensity; }
                    }
                }
            } break;

            case Helio_EnableMode_Average: {
                int handleCount = 0;
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        drivingIntensity += (*handleIter)->getDriveIntensity();
                        ++handleCount;
                    }
                }
                if (handleCount) { drivingIntensity /= handleCount; }
            } break;

            case Helio_EnableMode_Multiply: {
                drivingIntensity = (*_handles.begin())->getDriveIntensity();
                for (auto handleIter = _handles.begin() + 1; handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        drivingIntensity *= (*handleIter)->getDriveIntensity();
                    }
                }
            } break;

            case Helio_EnableMode_InOrder: {
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        drivingIntensity += (*handleIter)->getDriveIntensity();
                        break;
                    }
                }
            } break;

            case Helio_EnableMode_RevOrder: {
                for (auto handleIter = _handles.end(); handleIter != _handles.begin();) {
                    --handleIter;
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone()) {
                        drivingIntensity += (*handleIter)->getDriveIntensity();
                        break;
                    }
                }
            } break;

            default:
                break;
        }

        // Enable/disable activation handles as needed (serial modes only select 1 at a time)
        switch (_enableMode) {
            case Helio_EnableMode_InOrder:
            case Helio_EnableMode_DescOrder: {
                bool selected = false;
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if (!selected && (*handleIter)->isValid() && !(*handleIter)->isDone() && isFPEqual((*handleIter)->getDriveIntensity(), drivingIntensity)) {
                        selected = true; (*handleIter)->checkTime = time;
                    } else if ((*handleIter)->checkTime != 0) {
                        (*handleIter)->checkTime = 0;
                    }
                }
            } break;

            case Helio_EnableMode_RevOrder:
            case Helio_EnableMode_AscOrder: {
                bool selected = false;
                for (auto handleIter = _handles.end(); handleIter != _handles.begin();) {
                    --handleIter;
                    if (!selected && (*handleIter)->isValid() && !(*handleIter)->isDone() && isFPEqual((*handleIter)->getDriveIntensity(), drivingIntensity)) {
                        selected = true; (*handleIter)->checkTime = time;
                    } else if ((*handleIter)->checkTime != 0) {
                        (*handleIter)->checkTime = 0;
                    }
                }
            } break;

            default: {
                for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                    if ((*handleIter)->isValid() && !(*handleIter)->isDone() && (*handleIter)->checkTime == 0) {
                        (*handleIter)->checkTime = time;
                    }
                }
            } break;
        }

        _enableActuator(drivingIntensity);
        if (!_enabled) {
            // A selected finite zero-drive request must elapse while the output is off.
            // Do not run the clocks of queued, untimed or denied nonzero requests.
            const bool dwelling = isFPEqual(drivingIntensity, 0.0f);
            for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
                if (!dwelling || !(*handleIter)->isTimedStop()) { (*handleIter)->checkTime = 0; }
            }
        }
    }
    _needsUpdate = false;
}

bool HelioActuator::getCanEnable()
{
    if (getParentRail() && !getParentRail()->canActivate(this)) { return false; }
    if (getParentPanel() && !getParentPanel()->canActivate(this)) { return false; }
    return true;
}

void HelioActuator::setContinuousPowerUsage(HelioSingleMeasurement contPowerUsage)
{
    _contPowerUsage = contPowerUsage;
    _contPowerUsage.setMinFrame(1);
    bumpRevisionIfNeeded();
}

const HelioSingleMeasurement &HelioActuator::getContinuousPowerUsage()
{
    return _contPowerUsage;
}

HelioAttachment &HelioActuator::getParentRailAttachment()
{
    return _parentRail;
}

HelioAttachment &HelioActuator::getParentPanelAttachment()
{
    return _parentPanel;
}

void HelioActuator::setUserCalibrationData(HelioCalibrationData *userCalibrationData)
{
    if (_calibrationData && _calibrationData != userCalibrationData) { bumpRevisionIfNeeded(); }
    if (getController()) {
        if (userCalibrationData && getController()->setUserCalibrationData(userCalibrationData)) {
            _calibrationData = getController()->getUserCalibrationData(_id.key);
        } else if (!userCalibrationData && _calibrationData && getController()->dropUserCalibrationData(_calibrationData)) {
            _calibrationData = nullptr;
        }
    } else {
        _calibrationData = userCalibrationData;
    }
}

Pair<float,float> HelioActuator::getTravelRange() const
{
    if (isServoType()) {
        return make_pair<float,float>(calibrationTransform(0.025f), calibrationTransform(0.125f));
    } else if (isMotorType()) {
        return make_pair<float,float>(0.0f, FLT_UNDEF);
    } else {
        return make_pair<float,float>(calibrationTransform(0.0f), calibrationTransform(1.0f));
    }
}

Signal<HelioActuator *, HELIO_ACTUATOR_SIGNAL_SLOTS> &HelioActuator::getActivationSignal()
{
    return _activateSignal;
}

HelioData *HelioActuator::allocateData() const
{
    return _allocateDataForObjType((int8_t)_id.type, (int8_t)classType);
}

void HelioActuator::saveToData(HelioData *dataOut)
{
    HelioObject::saveToData(dataOut);

    dataOut->id.object.classType = (int8_t)classType;
    if (_contPowerUsage.isSet()) {
        _contPowerUsage.saveToData(&(((HelioActuatorData *)dataOut)->contPowerUsage));
    }
    if (_parentPanel.isSet()) {
        strncpy(((HelioActuatorData *)dataOut)->panelName, _parentPanel.getKeyString().c_str(), HELIO_NAME_MAXSIZE);
    }
    if (_parentRail.isSet()) {
        strncpy(((HelioActuatorData *)dataOut)->railName, _parentRail.getKeyString().c_str(), HELIO_NAME_MAXSIZE);
    }
    ((HelioActuatorData *)dataOut)->enableMode = _enableMode;
}

void HelioActuator::handleActivation()
{
    if (_enabled) {
        getLogger()->logActivation(this);
    } else {
        for (auto handleIter = _handles.begin(); handleIter != _handles.end(); ++handleIter) {
            if (!(*handleIter)->isTimedStop()) { (*handleIter)->checkTime = 0; }
        }

        getLogger()->logDeactivation(this);
    }

    #ifdef HELIO_USE_MULTITASKING
        scheduleSignalFireOnce<HelioActuator *>(getSharedPtr(), _activateSignal, this);
    #else
        _activateSignal.fire(this);
    #endif
}


HelioRelayActuator::HelioRelayActuator(Helio_ActuatorType actuatorType, hposi_t actuatorIndex, HelioDigitalPin outputPin, int classType)
    : HelioActuator(actuatorType, actuatorIndex, classType),
      _outputPin(outputPin)
{
    HELIO_HARD_ASSERT(_outputPin.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin.init();
    _outputPin.deactivate();
}

HelioRelayActuator::HelioRelayActuator(const HelioActuatorData *dataIn)
    : HelioActuator(dataIn), _outputPin(&dataIn->outputPin)
{
    HELIO_HARD_ASSERT(_outputPin.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin.init();
    _outputPin.deactivate();
}

HelioRelayActuator::~HelioRelayActuator()
{
    if (_enabled) {
        _enabled = false;
        _outputPin.deactivate();
    }
}

bool HelioRelayActuator::getCanEnable()
{
    return _outputPin.isValid() && HelioActuator::getCanEnable();
}

float HelioRelayActuator::getDriveIntensity() const
{
    return _enabled ? 1.0f : 0.0f;
}

bool HelioRelayActuator::isEnabled(float tolerance) const
{
    (void)tolerance;
    return _enabled;
}

void HelioRelayActuator::_enableActuator(float intensity)
{
    bool wasEnabled = _enabled;
    //intensity = roundf(intensity); // unnecessary frn

    if (_outputPin.isValid()) {
        if (intensity > FLT_EPSILON) {
            _enabled = true;
            _outputPin.activate();
        } else {
            _enabled = false;
            _outputPin.deactivate();
        }

        if (wasEnabled != _enabled) { handleActivation(); }
    }
}

void HelioRelayActuator::_disableActuator()
{
    bool wasEnabled = _enabled;

    if (_outputPin.isValid()) {
        _enabled = false;
        _outputPin.deactivate();

        if (wasEnabled) { handleActivation(); }
    }
}

void HelioRelayActuator::saveToData(HelioData *dataOut)
{
    HelioActuator::saveToData(dataOut);

    _outputPin.saveToData(&((HelioActuatorData *)dataOut)->outputPin);
}


HelioRelayMotorActuator::HelioRelayMotorActuator(Helio_ActuatorType actuatorType, hposi_t actuatorIndex, HelioDigitalPin outputPinA, HelioDigitalPin outputPinB, Pair<float,float> travelRange, int classType)
    : HelioRelayActuator(actuatorType, actuatorIndex, outputPinA, classType),
      HelioDistanceUnitsInterfaceStorage(defaultDistanceUnits()),
      _outputPin2(outputPinB), _intensity(0.0f), _contSpeed(), _coastTimeMillis(0),
      _position(this), _speed(this), _minimum(this), _maximum(this), _travelRange(travelRange),
      _travelPosStart(0.0f), _travelDistAccum(0.0f), _travelTimeStart(0), _travelTimeAccum(0)
{
    HELIO_HARD_ASSERT(_outputPin2.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin2.init();
    _outputPin2.deactivate();
    _position.setMeasurementUnits(getDistanceUnits());
    _speed.setMeasurementUnits(getSpeedUnits());

    _minimum.setHandleMethod(&HelioRelayMotorActuator::handleMinimumTrigger, this);
    _maximum.setHandleMethod(&HelioRelayMotorActuator::handleMaximumTrigger, this);
}

HelioRelayMotorActuator::HelioRelayMotorActuator(const HelioMotorActuatorData *dataIn)
    : HelioRelayActuator(dataIn),
      HelioDistanceUnitsInterfaceStorage(definedUnitsElse(dataIn->distanceUnits, defaultDistanceUnits())),
      _outputPin2(&dataIn->outputPin2), _intensity(0.0f),
      _contSpeed(&(dataIn->contSpeed)), _coastTimeMillis(dataIn->coastTimeMillis),
      _position(this), _speed(this), _minimum(this), _maximum(this),
      _travelRange(make_pair(dataIn->travelRange[0], dataIn->travelRange[1])),
      _travelPosStart(0.0f), _travelDistAccum(0.0f), _travelTimeStart(0), _travelTimeAccum(0)
{
    HELIO_HARD_ASSERT(_outputPin2.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin2.init();
    _outputPin2.deactivate();
    _position.setMeasurementUnits(getDistanceUnits());
    _position.initObject(dataIn->positionSensor);

    _speed.setMeasurementUnits(getSpeedUnits());
    _speed.initObject(dataIn->speedSensor);

    _minimum.setHandleMethod(&HelioRelayMotorActuator::handleMinimumTrigger, this);
    _maximum.setHandleMethod(&HelioRelayMotorActuator::handleMaximumTrigger, this);

    _minimum = newTriggerObjectFromSubData(&(dataIn->minTrigger));
    HELIO_SOFT_ASSERT(_minimum, SFP(HStr_Err_AllocationFailure));
    _maximum = newTriggerObjectFromSubData(&(dataIn->maxTrigger));
    HELIO_SOFT_ASSERT(_maximum, SFP(HStr_Err_AllocationFailure));
}

HelioRelayMotorActuator::~HelioRelayMotorActuator()
{
    // The inherited relay destructor owns only output A.
    if (_outputPin.isValid()) { _outputPin.deactivate(); }
    if (_outputPin2.isValid()) { _outputPin2.deactivate(); }
    _enabled = false;
}

void HelioRelayMotorActuator::update()
{
    _position.updateIfNeeded(true);
    _speed.updateIfNeeded(true);
    _minimum.updateIfNeeded(true);
    _maximum.updateIfNeeded(true);

    if (_enabled && ((_intensity < 0.0f && isMinTravel(true)) || (_intensity > 0.0f && isMaxTravel(true)))) {
        _disableActuator();
        setNeedsUpdate();
    }
    HelioActuator::update();

    if (_enabled) {
        millis_t time = millis();
        if (time - _travelTimeAccum >= HELIO_ACT_TRAVELCALC_UPDATEMS) {
            handleTravelTime(time);
            if ((_intensity < 0.0f && isMinTravel(false)) || (_intensity > 0.0f && isMaxTravel(false))) {
                _disableActuator();
                setNeedsUpdate();
            }
        }
    }
}

SharedPtr<HelioObjInterface> HelioRelayMotorActuator::getSharedPtrFor(const HelioObjInterface *obj) const
{
    return obj->getKey() == _minimum.getKey() ? _minimum.getSharedPtrFor(obj) :
           obj->getKey() == _maximum.getKey() ? _maximum.getSharedPtrFor(obj) :
           HelioObject::getSharedPtrFor(obj);
}

bool HelioRelayMotorActuator::getCanEnable()
{
    return _outputPin2.isValid() && HelioRelayActuator::getCanEnable();
}

float HelioRelayMotorActuator::getDriveIntensity() const
{
    return _intensity;
}

void HelioRelayMotorActuator::_enableActuator(float intensity)
{
    intensity = constrain(intensity, -1.0f, 1.0f);
    if (isFPEqual(intensity, 0.0f) ||
        (intensity < 0.0f && isMinTravel(true)) ||
        (intensity > 0.0f && isMaxTravel(true))) { _disableActuator(); return; }

    if (_outputPin.isValid() && _outputPin2.isValid()) {
        bool wasEnabled = _enabled;
        // Account movement using the previous direction before switching outputs.
        if (wasEnabled && (_intensity < 0.0f) != (intensity < 0.0f)) {
            handleTravelTime(millis());
        }
        _intensity = intensity;
        _enabled = true;
        if (_intensity > 0) {
            _outputPin2.deactivate();
            _outputPin.activate();
        } else {
            _outputPin.deactivate();
            _outputPin2.activate();
        }
        if (!wasEnabled) { handleActivation(); }
    }
}

void HelioRelayMotorActuator::_disableActuator()
{
    bool wasEnabled = _enabled;

    if (_outputPin.isValid() && _outputPin2.isValid()) {
        _enabled = false;
        _outputPin.deactivate();
        _outputPin2.deactivate();

        if (wasEnabled) { handleActivation(); }
        _intensity = 0.0f;
    }
}

void HelioRelayMotorActuator::handleActivation()
{
    millis_t time = millis();

    if (_enabled) {
        auto position = _position.getMeasurement(true);

        _travelDistAccum = 0;
        _travelTimeStart = _travelTimeAccum = time;
        _travelPosStart = position.value;
    } else {
        if (_travelTimeAccum != time) { handleTravelTime(time); }
        _travelTimeAccum = 0;

        // Sensorless motors otherwise appear to stop instantly in software even though the
        // real mechanism keeps moving. Apply the configured coast once when power is removed.
        if (!getPositionSensor() && _coastTimeMillis && helioDirectionForOffset(_intensity)) {
            const float coastDistance = getCoastDistance(getDistanceUnits());
            _travelDistAccum += _intensity > 0.0f ? coastDistance : -coastDistance;

            float estimatedPosition = _travelPosStart + _travelDistAccum;
            estimatedPosition = constrain(estimatedPosition, _travelRange.first, _travelRange.second);
            _travelDistAccum = estimatedPosition - _travelPosStart;
            _position.setMeasurement(estimatedPosition);
        }

        float duration = time - _travelTimeStart;

        getLogger()->logStatus(this, SFP(HStr_Log_MeasuredTravel));
        if (getParentPanel()) { getLogger()->logMessage(SFP(HStr_Log_Field_Solar_Panel), getParentPanel()->getId().getDisplayString()); }
        getLogger()->logMessage(SFP(HStr_Log_Field_Travel_Measured), measurementToString(_travelDistAccum, baseUnits(getSpeedUnits()), 1));
        getLogger()->logMessage(SFP(HStr_Log_Field_Time_Measured), roundToString(duration / 1000.0f, 1), String('s'));

        // Travel accounting is complete once power is removed and the one-shot coast
        // estimate has been applied. Leaving this set would keep accumulating motion
        // while the motor is stopped.
        _travelTimeStart = 0;
    }

    HelioActuator::handleActivation();
}

bool HelioRelayMotorActuator::canTravel(Helio_DirectionMode direction, float distance, Helio_UnitsType distanceUnits)
{
    if (getParentPanel() && _contSpeed.value > FLT_EPSILON) {
        convertUnits(&distance, &distanceUnits, getDistanceUnits());
        HelioSingleMeasurement position = getPositionSensorAttachment().getMeasurement();
        position.value += (direction != Helio_DirectionMode_Reverse ? distance : -distance);
        return position.value >= _travelRange.first - FLT_EPSILON && position.value <= _travelRange.second + FLT_EPSILON;
    }
    return false;
}

HelioActivationHandle HelioRelayMotorActuator::travel(Helio_DirectionMode direction, float distance, Helio_UnitsType distanceUnits)
{
    if (getParentPanel() && _contSpeed.value > FLT_EPSILON) {
        convertUnits(&distance, &distanceUnits, getDistanceUnits());
        const uint32_t totalTravelTime = (uint32_t)((fabsf(distance) / _contSpeed.value) * secondsToMillis(SECS_PER_MIN));
        return travel(direction, (millis_t)helioPoweredTravelTime(totalTravelTime, _coastTimeMillis));
    }
    return HelioActivationHandle();
}

bool HelioRelayMotorActuator::canTravel(Helio_DirectionMode direction, millis_t time)
{
    if (getParentPanel() && _contSpeed.value > FLT_EPSILON) {
        const uint32_t poweredTime = time > 0 ? (uint32_t)time : 0;
        const uint32_t predictedTime = poweredTime + (poweredTime ? _coastTimeMillis : 0);
        return canTravel(direction, _contSpeed.value * (predictedTime / (float)secondsToMillis(SECS_PER_MIN)), getDistanceUnits());
    }
    return false;
}

HelioActivationHandle HelioRelayMotorActuator::travel(Helio_DirectionMode direction, millis_t time)
{
    if (getParentPanel()) {
        getLogger()->logStatus(this, SFP(HStr_Log_CalculatedTravel));
        if (getParentPanel()) { getLogger()->logMessage(SFP(HStr_Log_Field_Solar_Panel), getParentPanel()->getId().getDisplayString()); }
        if (_contSpeed.value > FLT_EPSILON) {
            const uint32_t poweredTime = time > 0 ? (uint32_t)time : 0;
            const uint32_t predictedTime = poweredTime + (poweredTime ? _coastTimeMillis : 0);
            getLogger()->logMessage(SFP(HStr_Log_Field_Travel_Calculated), measurementToString(_contSpeed.value * (predictedTime / (float)secondsToMillis(SECS_PER_MIN)), baseUnits(getSpeedUnits()), 1));
        }
        getLogger()->logMessage(SFP(HStr_Log_Field_Time_Calculated), roundToString(time / 1000.0f, 1), String('s'));
        return enableActuator(direction, 1.0f, time);
    }
    return HelioActivationHandle();
}

void HelioRelayMotorActuator::setDistanceUnits(Helio_UnitsType distanceUnits)
{
    if (_distUnits != distanceUnits) {
        _distUnits = distanceUnits;

        convertUnits(&_contSpeed, getSpeedUnits());
        _position.setMeasurementUnits(getDistanceUnits());
        _speed.setMeasurementUnits(getSpeedUnits());
        bumpRevisionIfNeeded();
    }
}

void HelioRelayMotorActuator::setContinuousSpeed(HelioSingleMeasurement contSpeed)
{
    _contSpeed = contSpeed;
    _contSpeed.setMinFrame(1);

    convertUnits(&_contSpeed, getSpeedUnits());
    bumpRevisionIfNeeded();
}

const HelioSingleMeasurement &HelioRelayMotorActuator::getContinuousSpeed()
{
    return _contSpeed;
}

void HelioRelayMotorActuator::setCoastTimeMillis(uint32_t coastTimeMillis)
{
    if (_coastTimeMillis != coastTimeMillis) {
        _coastTimeMillis = coastTimeMillis;
        bumpRevisionIfNeeded();
    }
}

float HelioRelayMotorActuator::getCoastDistance(Helio_UnitsType distanceUnits) const
{
    float coastDistance = fabsf(_contSpeed.value) * (_coastTimeMillis / (float)secondsToMillis(SECS_PER_MIN));
    Helio_UnitsType coastUnits = getDistanceUnits();
    if (distanceUnits != Helio_UnitsType_Undefined) {
        convertUnits(&coastDistance, &coastUnits, distanceUnits);
    }
    return coastDistance;
}

Pair<float,float> HelioRelayMotorActuator::getTravelRange() const
{
    return _travelRange;
}

bool HelioRelayMotorActuator::isMinTravel(bool poll)
{
    if (_minimum.isTriggered(poll)) { return true; }
    auto position = _position.getMeasurement(poll);
    return position.isSet() && position.value <= _travelRange.first + FLT_EPSILON;
}

bool HelioRelayMotorActuator::isMaxTravel(bool poll)
{
    if (_maximum.isTriggered(poll)) { return true; }
    auto position = _position.getMeasurement(poll);
    return position.isSet() && position.value >= _travelRange.second - FLT_EPSILON;
}

HelioSensorAttachment &HelioRelayMotorActuator::getPositionSensorAttachment()
{
    return _position;
}

HelioSensorAttachment &HelioRelayMotorActuator::getSpeedSensorAttachment()
{
    return _speed;
}

HelioTriggerAttachment &HelioRelayMotorActuator::getMinimumTriggerAttachment()
{
    return _minimum;
}

HelioTriggerAttachment &HelioRelayMotorActuator::getMaximumTriggerAttachment()
{
    return _maximum;
}

void HelioRelayMotorActuator::saveToData(HelioData *dataOut)
{
    HelioRelayActuator::saveToData(dataOut);

    _outputPin2.saveToData(&((HelioMotorActuatorData *)dataOut)->outputPin2);
    ((HelioMotorActuatorData *)dataOut)->travelRange[0] = _travelRange.first;
    ((HelioMotorActuatorData *)dataOut)->travelRange[1] = _travelRange.second;
    ((HelioMotorActuatorData *)dataOut)->distanceUnits = _distUnits;
    ((HelioMotorActuatorData *)dataOut)->coastTimeMillis = _coastTimeMillis;
    if (_contSpeed.isSet()) {
        _contSpeed.saveToData(&(((HelioMotorActuatorData *)dataOut)->contSpeed));
    }
    if (_position.isSet()) {
        strncpy(((HelioMotorActuatorData *)dataOut)->positionSensor, _position.getKeyString().c_str(), HELIO_NAME_MAXSIZE);
    }
    if (_speed.isSet()) {
        strncpy(((HelioMotorActuatorData *)dataOut)->speedSensor, _speed.getKeyString().c_str(), HELIO_NAME_MAXSIZE);
    }
    if (_minimum.isSet()) {
        _minimum->saveToData(&(((HelioMotorActuatorData *)dataOut)->minTrigger));
    }
    if (_maximum.isSet()) {
        _maximum->saveToData(&(((HelioMotorActuatorData *)dataOut)->maxTrigger));
    }
}

void HelioRelayMotorActuator::handleTravelTime(millis_t time)
{
    if (getPositionSensor(true)) {
        auto position = _position.getMeasurement();
        auto travelDistTotal = (position.value - _travelPosStart);

        if (!getSpeedSensor()) {
            auto timeDelta = (time - _travelTimeAccum) / (float)secondsToMillis(SECS_PER_MIN);
            auto distDelta = travelDistTotal - _travelDistAccum;
            if (timeDelta > FLT_EPSILON) { _speed.setMeasurement(distDelta / timeDelta); }
        }

        _travelDistAccum = travelDistTotal;
    } else {
        auto speed = getSpeedSensor(true) ? _speed.getMeasurement() : _contSpeed;
        const float speedMagnitude = fabsf(speed.value);
        const float minSpeed = fabsf(_contSpeed.value) * HELIO_ACT_TRAVELCALC_MINSPEED;

        if (speedMagnitude >= minSpeed - FLT_EPSILON) {
            auto timeDelta = (time - _travelTimeAccum) / (float)secondsToMillis(SECS_PER_MIN);
            auto distDelta = speedMagnitude * timeDelta * (_intensity < 0.0f ? -1.0f : 1.0f);
            _travelDistAccum += distDelta;
            _position.setMeasurement(_travelPosStart + _travelDistAccum);
        }
    }

    _travelTimeAccum = time;
}

void HelioRelayMotorActuator::handleMinimumTrigger(Helio_TriggerState minimumTrigger)
{
    if (triggerStateToBool(minimumTrigger) && !getPositionSensor()) {
        getPositionSensorAttachment().setMeasurement(_travelRange.first, getDistanceUnits());
    }
}

void HelioRelayMotorActuator::handleMaximumTrigger(Helio_TriggerState maximumTrigger)
{
    if (triggerStateToBool(maximumTrigger) && !getPositionSensor()) {
        getPositionSensorAttachment().setMeasurement(_travelRange.second, getDistanceUnits());
    }
}


HelioVariableActuator::HelioVariableActuator(Helio_ActuatorType actuatorType, hposi_t actuatorIndex, HelioAnalogPin outputPin, int classType)
    : HelioActuator(actuatorType, actuatorIndex, classType),
      _outputPin(outputPin), _intensity(0.0f)
{
    HELIO_HARD_ASSERT(_outputPin.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin.init();
    _outputPin.analogWrite_raw(0);
}

HelioVariableActuator::HelioVariableActuator(const HelioActuatorData *dataIn)
    : HelioActuator(dataIn),
      _outputPin(&dataIn->outputPin), _intensity(0.0f)
{
    HELIO_HARD_ASSERT(_outputPin.isValid(), SFP(HStr_Err_InvalidPinOrType));
    _outputPin.init();
    _outputPin.analogWrite_raw(0);
}

HelioVariableActuator::~HelioVariableActuator()
{
    if (_enabled) {
        _enabled = false;
        _outputPin.analogWrite_raw(0);
    }
}

bool HelioVariableActuator::getCanEnable()
{
    return _outputPin.isValid() && HelioActuator::getCanEnable();
}

float HelioVariableActuator::getDriveIntensity() const
{
    return _intensity;
}

bool HelioVariableActuator::isEnabled(float tolerance) const
{
    return _enabled && _intensity >= tolerance - FLT_EPSILON;
}

void HelioVariableActuator::_enableActuator(float intensity)
{
    bool wasEnabled = _enabled;
    intensity = constrain(intensity, 0.0f, 1.0f);
    if (isFPEqual(intensity, 0.0f)) { _disableActuator(); return; }

    if (_outputPin.isValid()) {
        _enabled = true;
        _outputPin.analogWrite((_intensity = intensity));

        if (!wasEnabled) { handleActivation(); }
    }
}

void HelioVariableActuator::_disableActuator()
{
    bool wasEnabled = _enabled;

    if (_outputPin.isValid()) {
        _enabled = false;
        _intensity = 0.0f;
        _outputPin.analogWrite_raw(0);

        if (wasEnabled) { handleActivation(); }
    }
}

void HelioVariableActuator::saveToData(HelioData *dataOut)
{
    HelioActuator::saveToData(dataOut);

    _outputPin.saveToData(&((HelioActuatorData *)dataOut)->outputPin);
}


HelioActuatorData::HelioActuatorData()
    : HelioObjectData(), outputPin(), enableMode(Helio_EnableMode_Undefined), contPowerUsage(), railName{0}, panelName{0}
{
    _size = sizeof(*this);
}

void HelioActuatorData::toJSONObject(JsonObject &objectOut) const
{
    HelioObjectData::toJSONObject(objectOut);

    if (isValidPin(outputPin.pin)) {
        JsonObject outputPinObj = objectOut.createNestedObject(SFP(HStr_Key_OutputPin));
        outputPin.toJSONObject(outputPinObj);
    }
    if (enableMode != Helio_EnableMode_Undefined) { objectOut[SFP(HStr_Key_EnableMode)] = enableModeToString(enableMode); }
    if (contPowerUsage.value > FLT_EPSILON) {
        JsonObject contPowerUsageObj = objectOut.createNestedObject(SFP(HStr_Key_ContinuousPowerUsage));
        contPowerUsage.toJSONObject(contPowerUsageObj);
    }
    if (railName[0]) { objectOut[SFP(HStr_Key_RailName)] = charsToString(railName, HELIO_NAME_MAXSIZE); }
    if (panelName[0]) { objectOut[SFP(HStr_Key_PanelName)] = charsToString(panelName, HELIO_NAME_MAXSIZE); }
}

void HelioActuatorData::fromJSONObject(JsonObjectConst &objectIn)
{
    HelioObjectData::fromJSONObject(objectIn);

    JsonObjectConst outputPinObj = objectIn[SFP(HStr_Key_OutputPin)];
    if (!outputPinObj.isNull()) { outputPin.fromJSONObject(outputPinObj); }
    enableMode = enableModeFromString(objectIn[SFP(HStr_Key_EnableMode)]);
    JsonVariantConst contPowerUsageVar = objectIn[SFP(HStr_Key_ContinuousPowerUsage)];
    if (!contPowerUsageVar.isNull()) { contPowerUsage.fromJSONVariant(contPowerUsageVar); }
    const char *railNameStr = objectIn[SFP(HStr_Key_RailName)];
    if (railNameStr && railNameStr[0]) { strncpy(railName, railNameStr, HELIO_NAME_MAXSIZE); }
    const char *panelNameStr = objectIn[SFP(HStr_Key_PanelName)];
    if (panelNameStr && panelNameStr[0]) { strncpy(panelName, panelNameStr, HELIO_NAME_MAXSIZE); }
}

HelioMotorActuatorData::HelioMotorActuatorData()
    : HelioActuatorData(), outputPin2(), travelRange{0.0f, FLT_UNDEF}, distanceUnits(Helio_UnitsType_Undefined), contSpeed(),
      positionSensor{0}, speedSensor{0}, minTrigger(), maxTrigger(), coastTimeMillis(0)
{
    _size = sizeof(*this);
}

void HelioMotorActuatorData::toJSONObject(JsonObject &objectOut) const
{
    HelioActuatorData::toJSONObject(objectOut);

    if (isValidPin(outputPin2.pin)) {
        JsonObject outputPin2Obj = objectOut.createNestedObject(SFP(HStr_Key_OutputPin2));
        outputPin2.toJSONObject(outputPin2Obj);
    }
    if (!isFPEqual(travelRange[0], 0.0f) || travelRange[1] != FLT_UNDEF) {
        objectOut[SFP(HStr_Key_TravelRange)] = commaStringFromArray(travelRange, 2);
    }
    if (distanceUnits != Helio_UnitsType_Undefined) { objectOut[SFP(HStr_Key_DistanceUnits)] = unitsTypeToSymbol(distanceUnits); }
    if (contSpeed.value > FLT_EPSILON) {
        JsonObject contSpeedObj = objectOut.createNestedObject(SFP(HStr_Key_ContinuousSpeed));
        contSpeed.toJSONObject(contSpeedObj);
    }
    if (positionSensor[0]) { objectOut[SFP(HStr_Key_PositionSensor)] = charsToString(positionSensor, HELIO_NAME_MAXSIZE); }
    if (speedSensor[0]) { objectOut[SFP(HStr_Key_SpeedSensor)] = charsToString(speedSensor, HELIO_NAME_MAXSIZE); }
    if (minTrigger.isSet()) {
        JsonObject minTriggerObj = objectOut.createNestedObject(SFP(HStr_Key_MinTrigger));
        minTrigger.toJSONObject(minTriggerObj);
    }
    if (maxTrigger.isSet()) {
        JsonObject maxTriggerObj = objectOut.createNestedObject(SFP(HStr_Key_MaxTrigger));
        maxTrigger.toJSONObject(maxTriggerObj);
    }
    if (coastTimeMillis) { objectOut["coastTimeMillis"] = coastTimeMillis; }
}

void HelioMotorActuatorData::fromJSONObject(JsonObjectConst &objectIn)
{
    HelioActuatorData::fromJSONObject(objectIn);

    JsonObjectConst outputPin2Obj = objectIn[SFP(HStr_Key_OutputPin2)];
    if (!outputPin2Obj.isNull()) { outputPin2.fromJSONObject(outputPin2Obj); }
    JsonVariantConst travelRangeVar = objectIn[SFP(HStr_Key_TravelRange)];
    commaStringToArray(travelRangeVar, travelRange, 2);
    distanceUnits = unitsTypeFromSymbol(objectIn[SFP(HStr_Key_DistanceUnits)]);
    JsonVariantConst contSpeedVar = objectIn[SFP(HStr_Key_ContinuousSpeed)];
    if (!contSpeedVar.isNull()) { contSpeed.fromJSONVariant(contSpeedVar); }
    const char *positionSensorStr = objectIn[SFP(HStr_Key_PositionSensor)];
    if (positionSensorStr && positionSensorStr[0]) { strncpy(positionSensor, positionSensorStr, HELIO_NAME_MAXSIZE); }
    const char *speedSensorStr = objectIn[SFP(HStr_Key_SpeedSensor)];
    if (speedSensorStr && speedSensorStr[0]) { strncpy(speedSensor, speedSensorStr, HELIO_NAME_MAXSIZE); }
    JsonObjectConst minTriggerObj = objectIn[SFP(HStr_Key_MinTrigger)];
    if (!minTriggerObj.isNull()) { minTrigger.fromJSONObject(minTriggerObj); }
    JsonObjectConst maxTriggerObj = objectIn[SFP(HStr_Key_MaxTrigger)];
    if (!maxTriggerObj.isNull()) { maxTrigger.fromJSONObject(maxTriggerObj); }
    coastTimeMillis = objectIn["coastTimeMillis"] | coastTimeMillis;
}
