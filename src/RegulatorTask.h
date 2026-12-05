#include <MycilaPID.h>
#include <cmath>

static Mycila::PID pidRegulator;
static unsigned long pidLastCompute = 0;
static bool pidComputeScheduled = false;


class RegulatorTask : public LeanTask {
public:
  RegulatorTask(bool _enabled = false, unsigned long _interval = 0) : LeanTask(_enabled, _interval) {}

protected:
  float prevHeatingTarget = 0.0f;
  float prevEtResult = 0.0f;
  float prevPidResult = 0.0f;

  bool indoorSensorsConnected = false;
  //bool outdoorSensorsConnected = false;

  #if defined(ARDUINO_ARCH_ESP32)
  const char* getTaskName() override {
    return "Regulator";
  }
  
  /*BaseType_t getTaskCore() override {
    return 1;
  }*/

  int getTaskPriority() override {
    return 4;
  }
  #endif
  
  void loop() {
    if (vars.states.restarting || vars.states.upgrading) {
      return;
    }

    this->indoorSensorsConnected = Sensors::existsConnectedSensorsByPurpose(Sensors::Purpose::INDOOR_TEMP);
    //this->outdoorSensorsConnected = Sensors::existsConnectedSensorsByPurpose(Sensors::Purpose::OUTDOOR_TEMP);

    if (settings.equitherm.enabled || settings.pid.enabled || settings.opentherm.options.nativeOTC) {
      vars.master.heating.indoorTempControl = true;
      vars.master.heating.minTemp = THERMOSTAT_INDOOR_MIN_TEMP;
      vars.master.heating.maxTemp = THERMOSTAT_INDOOR_MAX_TEMP;

    } else {
      vars.master.heating.indoorTempControl = false;
      vars.master.heating.minTemp = settings.heating.minTemp;
      vars.master.heating.maxTemp = settings.heating.maxTemp;
    }

    // Reset the controller when PID is turned off, so the next enable starts
    // from a clean state instead of a stale (possibly wound-up) integral.
    if (!settings.pid.enabled && pidRegulator.isEnabled()) {
      pidRegulator.pause();
      pidRegulator.reset();
      pidLastCompute = 0;
      pidComputeScheduled = false;

      Log.sinfoln(FPSTR(L_REGULATOR_PID), F("Disabled and reset"));
    }

    this->turbo();
    this->hysteresis();

    vars.master.heating.targetTemp = settings.heating.target;
    vars.master.heating.setpointTemp = roundf(constrain(
      this->getHeatingSetpointTemp(),
      this->getHeatingMinSetpointTemp(),
      this->getHeatingMaxSetpointTemp()
    ), 0);

    Sensors::setValueByType(
      Sensors::Type::HEATING_SETPOINT_TEMP, vars.master.heating.setpointTemp,
      Sensors::ValueType::PRIMARY, true, true
    );
  }

  void turbo() {
    if (settings.heating.turbo) {
      if (!settings.heating.enabled || vars.emergency.state || !this->indoorSensorsConnected) {
        settings.heating.turbo = false;

      } else if (!settings.pid.enabled && !settings.equitherm.enabled) {
        settings.heating.turbo = false;

      } else if (fabsf(settings.heating.target - vars.master.heating.indoorTemp) <= 1.0f) {
        settings.heating.turbo = false;
      }

      if (!settings.heating.turbo) {
        Log.sinfoln(FPSTR(L_REGULATOR), F("Turbo mode auto disabled"));
      }
    }
  }

  void hysteresis() {
    bool useHyst = false;
    if (settings.heating.hysteresis.enabled && this->indoorSensorsConnected) {
      useHyst = settings.equitherm.enabled || settings.pid.enabled || settings.opentherm.options.nativeOTC;
    }

    if (useHyst) {
      if (!vars.master.heating.blocking && vars.master.heating.indoorTemp - settings.heating.target + 0.0001f >= settings.heating.hysteresis.value) {
        vars.master.heating.blocking = true;

      } else if (vars.master.heating.blocking && vars.master.heating.indoorTemp - settings.heating.target - 0.0001f <= -(settings.heating.hysteresis.value)) {
        vars.master.heating.blocking = false;
      }

    } else if (vars.master.heating.blocking) {
      vars.master.heating.blocking = false;
    }
  }

  inline float getHeatingMinSetpointTemp() {
    return settings.opentherm.options.nativeOTC
      ? vars.master.heating.minTemp
      : settings.heating.minTemp;
  }

  inline float getHeatingMaxSetpointTemp() {
    return settings.opentherm.options.nativeOTC
      ? vars.master.heating.maxTemp
      : settings.heating.maxTemp;
  }

  float getHeatingSetpointTemp() {
    float newTemp = 0;

    if (fabsf(prevHeatingTarget - settings.heating.target) > 0.0001f) {
      prevHeatingTarget = settings.heating.target;
      Log.sinfoln(FPSTR(L_REGULATOR), F("New target: %.2f"), settings.heating.target);

      /*if (settings.pid.enabled) {
        pidRegulator.integral = 0.0f;
        Log.sinfoln(FPSTR(L_REGULATOR_PID), F("Integral sum has been reset"));
      }*/
    }

    if (vars.emergency.state) {
      return settings.emergency.target;

    } else if (settings.opentherm.options.nativeOTC) {
      return settings.heating.target;

    } else if (!settings.equitherm.enabled && !settings.pid.enabled) {
      return settings.heating.target;
    }

    // if use equitherm
    if (settings.equitherm.enabled) {
      float tempDelta = settings.heating.target - vars.master.heating.outdoorTemp;
      float maxPoint = settings.heating.target - (
        settings.heating.maxTemp - settings.heating.target
      ) / settings.equitherm.slope;

      float sf = (settings.heating.maxTemp - settings.heating.target) / pow(
        settings.heating.target - maxPoint,
        1.0f / settings.equitherm.exponent
      );
      float etResult = settings.heating.target + settings.equitherm.shift + sf * (
        tempDelta >= 0 
          ? pow(tempDelta, 1.0f / settings.equitherm.exponent) 
          : -(pow(-(tempDelta), 1.0f / settings.equitherm.exponent))
      );

      // add diff
      if (this->indoorSensorsConnected && !settings.pid.enabled && !settings.heating.turbo) {
        etResult += constrain(
          settings.heating.target - vars.master.heating.indoorTemp,
          -3.0f,
          3.0f
        ) * settings.equitherm.targetDiffFactor;
      }

      // limit
      etResult = constrain(etResult, settings.heating.minTemp, settings.heating.maxTemp);

      if (fabsf(prevEtResult - etResult) > 0.09f) {
        prevEtResult = etResult;
        newTemp += etResult;

        Log.sinfoln(FPSTR(L_REGULATOR_EQUITHERM), F("New result: %.2f"), etResult);

      } else {
        newTemp += prevEtResult;
      }
    }

    // if use pid
    if (settings.pid.enabled) {
      //if (vars.parameters.heatingEnabled) {
      if (settings.heating.enabled && this->indoorSensorsConnected) {
        // Regulation modes. CLAMP is the anti-windup: the integral term is kept
        // inside the output limits, so it cannot accumulate past them.
        pidRegulator.setProportionalMode(Mycila::PID::ProportionalMode::ON_ERROR);
        pidRegulator.setIntegralCorrectionMode(Mycila::PID::IntegralCorrectionMode::CLAMP);
        pidRegulator.setDerivativeMode(Mycila::PID::DerivativeMode::ON_ERROR);
        pidRegulator.setReverse(false);
        pidRegulator.setTimeSampling(false);

        // Applying limits also clamps the integral term (CLAMP mode).
        if (pidRegulator.getOutputMin() != settings.pid.minTemp ||
            pidRegulator.getOutputMax() != settings.pid.maxTemp) {
          pidRegulator.setOutputLimits(settings.pid.minTemp, settings.pid.maxTemp);
        }

        // Resume with a neutral initial output: the PID only corrects the
        // equitherm result, so 0 means "no correction".
        if (!pidRegulator.isEnabled()) {
          pidRegulator.resume(settings.equitherm.enabled
            ? 0.0f
            : settings.heating.target
          );

          prevPidResult = pidRegulator.getOutput();
          Log.sinfoln(FPSTR(L_REGULATOR_PID), F("Resumed, initial output: %.2f"), prevPidResult);
        }

        // Gains are per second of the sampling period, as in the upstream
        // MycilaPID port: Ki and Kd already carry the dt factor.
        const float dt = settings.pid.dt;
        float kp = settings.heating.turbo ? 0.0f : settings.pid.p_factor;
        float ki = settings.pid.i_factor * dt;
        float kd = settings.pid.d_factor / dt;

        pidRegulator.setSetpoint(settings.heating.target);

        float error = settings.heating.target - vars.master.heating.indoorTemp;
        bool hasDeadband = settings.pid.deadband.enabled 
          && (error > -(settings.pid.deadband.thresholdHigh))
          && (error < settings.pid.deadband.thresholdLow);

        if (hasDeadband) {
          kp *= settings.pid.deadband.p_multiplier;
          ki *= settings.pid.deadband.i_multiplier;
          kd *= settings.pid.deadband.d_multiplier;
        }

        pidRegulator.setTunings(kp, ki, kd);

        // Sample at settings.pid.dt, like GyverPID::getResultTimer() did.
        const unsigned long now = millis();
        if (!pidComputeScheduled ||
            now - pidLastCompute >= (unsigned long) settings.pid.dt * 1000UL) {
          pidLastCompute = now;
          pidComputeScheduled = true;

          float pidResult = pidRegulator.compute(vars.master.heating.indoorTemp);
          if (std::isfinite(pidResult) && fabsf(prevPidResult - pidResult) > 0.09f) {
            prevPidResult = pidResult;

            Log.sinfoln(FPSTR(L_REGULATOR_PID), F("New result: %.2f"), pidResult);
            Log.straceln(FPSTR(L_REGULATOR_PID), F("Integral: %.2f"), pidRegulator.getITerm());
          }
        }

        newTemp += prevPidResult;

      } else {
        newTemp += prevPidResult;
      }
    }

    // Turbo mode
    if (settings.heating.turbo && (settings.equitherm.enabled || settings.pid.enabled)) {
      newTemp += constrain(
        settings.heating.target - vars.master.heating.indoorTemp,
        -3.0f,
        3.0f
      ) * settings.heating.turboFactor;
    }

    return newTemp;
  }
};
