// clang-format off
/*
** Copyright 2021 Robotic Systems Lab - ETH Zurich:
** Linghao Zhang, Jonas Junger, Lennart Nachtigall
**
** Redistribution and use in source and binary forms, with or without
** modification, are permitted provided that the following conditions are met:
**
** 1. Redistributions of source code must retain the above copyright notice,
**    this list of conditions and the following disclaimer.
**
** 2. Redistributions in binary form must reproduce the above copyright notice,
**    this list of conditions and the following disclaimer in the documentation
**    and/or other materials provided with the distribution.
**
** 3. Neither the name of the copyright holder nor the names of its contributors
**    may be used to endorse or promote products derived from this software without
**    specific prior written permission.
**
** THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
** AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
** IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
** DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
** FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
** DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
** SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
** CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
** OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
** OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
// clang-format on

#define _USE_MATH_DEFINES  // for M_PI
#include <cmath>

#include "maxon_epos_ethercat_sdk/JointUnits.hpp"
#include "maxon_epos_ethercat_sdk/Reading.hpp"

std::ostream& operator<<(std::ostream& os, const maxon::Reading& reading) {
  // TODO(duboisf) make table, remove statusword
  os << std::left << std::setw(30)
     << "Actual Position:" << reading.getActualJointPosition() << "\n" << std::setw(30) 
     << "Actual Velocity:" << reading.getActualJointVelocity() << "\n"<< std::setw(30) 
     << "Estimated Torque:" << reading.getEstJointTorque() << "\n"<< std::setw(30)
     << "Actual Current:" << reading.getActualJointCurrent() << "\n"<< std::setw(30)
     << "Demanded Position:" << reading.getDemandedJointPosition() << "\n"<< std::setw(30)
     << "Demanded Velocity:" << reading.getDemandedJointVelocity() << "\n"<< std::setw(30)
     << "Demanded Current:" << reading.getDemandedJointCurrent() << "\n"<< std::setw(30)
     << "Motor Temperature:" << reading.getMotorTemperature() << "\n"<< std::setw(30)    
     << "I2t Motor:" << reading.getI2tMotor() << "\n"<< std::setw(30)
     << "PSU Temperature:" << reading.getPsuTemperature() << "\n"<< std::setw(30) 
     << "I2t PSU:" << reading.getI2tPSU() << "\n"<< std::setw(30)
     << "Estimated Torque:" << reading.getEstJointTorque() << "\n"
     << "\n"
     << std::setw(30) << "\nStatusword:"
     << "\n"
     << reading.getStatusword() << std::right;
  return os;
}

namespace maxon {
std::string Reading::getDigitalInputString() const {
  std::string binString;
  for (unsigned int i = 0; i < 8 * sizeof(digitalInputs_); i++) {
    if ((digitalInputs_ & (1 << (8 * sizeof(digitalInputs_) - 1 - i))) != 0) {
      binString += "1";
    } else {
      binString += "0";
    }
    if ((i + 1) % 8 == 0) {
      binString += " ";
    }
  }
  binString.erase(binString.end() - 1);
  return binString;
}

DriveState Reading::getDriveState() const {
  return getStatusword().getDriveState();
}

double Reading::getAgeOfLastReadingInMicroseconds() const {
  return std::chrono::duration<double, std::micro>(
      ReadingClock::now() - lastReadingTimePoint_).count();
}

NativeJvptSample Reading::getNativeJvptSample() const {
  return NativeJvptSample(statusword_, actualJointPosition_, actualJointVelocity_,
                          estJointTorque_, actualJointCurrent_, motorTemperature_,
                          motorSensorPosition_, demandedJointPosition_, demandedJointCurent_,
                          motorEncoderJointVelocity_, lastReadingTimePoint_);
}

/*!
 * Raw get methods
 */
int32_t Reading::getActualPositionRaw() const { return actualPosition_; }
int32_t Reading::getActualVelocityRaw() const { return actualVelocity_; }
uint16_t Reading::getRawStatusword() const { return statusword_; }
int16_t Reading::getActualCurrentRaw() const { return actualCurrent_; }
uint16_t Reading::getAnalogInputRaw() const { return analogInput_; }
uint32_t Reading::getBusVoltageRaw() const { return busVoltage_; }

/*!
 * User unit get methods
 */
double Reading::getActualPosition() const {
  return static_cast<double>(actualPosition_) * positionFactorIntegerToRad_;
}
double Reading::getActualVelocity() const {
  return static_cast<double>(actualVelocity_) *
         velocityFactorConfiguredUnitToRadPerSec_;
}
double Reading::getActualCurrent() const {
  return static_cast<double>(actualCurrent_) * currentFactorIntegerToAmp_;
}
// MOTOR-side Nm, not joint-side: actualCurrent_ is per-mille of Motor Rated
// Torque, so this returns e.g. ~3.08 Nm rated / ~7.1 Nm peak for an HEJ90, while
// every max_torque key, the dashboard gauge and walk_manual_control.py are
// joint-side (140 Nm for the same drive). Currently NO CALLERS. Reconcile the
// frame before wiring this anywhere, or values arrive ~20-45x small with no unit
// error to catch it.
double Reading::getActualTorque() const {
  return static_cast<double>(actualCurrent_) * torqueFactorIntegerToNm_;
}
double Reading::getAnalogInput() const {
  return static_cast<double>(analogInput_) * 0.001;
}

double Reading::getDemandPosition() const {
  return static_cast<double>(positionDemand_) / 1000;
}

// Anydrive5 user unit reading methods, these are hardcoded for anydrive 5
// I am not using any configuration file for these values because it is writte
// poorly and I don't trust it

double Reading::getActualJointPosition() const {
  return static_cast<double>(actualJointPosition_) * positionFactorIntegerToRad_;
}

// milli-RPM -> rad/s. NOT the *0.001 the neighbouring getters use: those
// really are milli-SI, this object is not. See JointUnits.hpp.
double Reading::getActualJointVelocity() const {
  return static_cast<double>(actualJointVelocity_) *
         kJointVelocityMilliRpmToRadPerSec;
}

double Reading::getMotorEncoderJointVelocity() const {
  return static_cast<double>(motorEncoderJointVelocity_) * kJointVelocityMilliRpmToRadPerSec;
}

double Reading::getEstJointTorque() const {
  return static_cast<double>(estJointTorque_) * 0.001;
}

double Reading::getMotorSidePosition() const {
  return static_cast<double>(motorSensorPosition_) * motorSensorFactorIntegerToRad_;
}

double Reading::getActualJointCurrent() const {
  return static_cast<double>(actualJointCurrent_) * 0.001;
}


double Reading::getDemandedJointPosition() const {
  return static_cast<double>(demandedJointPosition_) * positionFactorIntegerToRad_;
}

double Reading::getDemandedJointVelocity() const {
  return static_cast<double>(demandedJointVelocity_) * 0.001;
}

double Reading::getDemandedJointCurrent() const {
  return static_cast<double>(demandedJointCurent_) * 0.001;
}

double Reading::getDemandedJointTorque() const {
  return getDemandedJointCurrent() * demandedTorquePerAmp_;
}

double Reading::getMotorTemperature() const {
  return static_cast<double>(motorTemperature_) * 0.1;
}

double Reading::getPsuTemperature() const {
  return static_cast<double>(psuTemperature_) * 0.1;
}

double Reading::getI2tMotor() const {
  return static_cast<double>(i2tMotor_) * 0.01;
}

double Reading::getI2tPSU() const {
  return static_cast<double>(i2tPSU_) * 0.01;
}


/*!
 * Other readings
 */
int32_t Reading::getDigitalInputs() const { return digitalInputs_; }
Statusword Reading::getStatusword() const {
  Statusword statusword;
  statusword.setFromRawStatusword(statusword_);
  return statusword;
}
double Reading::getBusVoltage() const {
  return 0.001 * static_cast<double>(busVoltage_);
}

/*!
 * Raw set methods
 */
void Reading::setActualPosition(int32_t actualPosition) {
  actualPosition_ = actualPosition;
}
void Reading::setDigitalInputs(int32_t digitalInputs) {
  digitalInputs_ = digitalInputs;
}
void Reading::setActualVelocity(int32_t actualVelocity) {
  actualVelocity_ = actualVelocity;
}
void Reading::setDemandVelocity(int32_t demandVelocity) {
  demandVelocity_ = demandVelocity;
}
void Reading::setStatusword(uint16_t statusword) { statusword_ = statusword; }

void Reading::setAnalogInput(int16_t analogInput) {
  analogInput_ = analogInput;
}
void Reading::setActualCurrent(int16_t actualCurrent) {
  actualCurrent_ = actualCurrent;
}
void Reading::setBusVoltage(uint32_t busVoltage) { busVoltage_ = busVoltage; }
void Reading::setTimePointNow() { lastReadingTimePoint_ = ReadingClock::now(); }

void Reading::setPositionFactorIntegerToRad(double positionFactor) {
  positionFactorIntegerToRad_ = positionFactor;
}
void Reading::setCurrentFactorIntegerToAmp(double currentFactor) {
  currentFactorIntegerToAmp_ = currentFactor;
}
void Reading::setTorqueFactorIntegerToNm(double torqueFactor) {
  torqueFactorIntegerToNm_ = torqueFactor;
}

void Reading::setPositionDemand(int32_t positionDemand) {
  positionDemand_ = positionDemand;
}

  //Anydrive5 specific RAW reading methods

  void Reading::setActualJointPositionRAW(int32_t actualJointPosition) {
    actualJointPosition_ = actualJointPosition;
  }

  void Reading::setActualJointVelocityRAW(int32_t actualJointVelocity) {
    actualJointVelocity_ = actualJointVelocity;
  }

  void Reading::setActualJointCurrentRAW(int32_t actualJointCurrent) {
    actualJointCurrent_ = actualJointCurrent;
  }

  void Reading::setEstJointTorqueRAW(int32_t estJointTorque) {
    estJointTorque_ = estJointTorque;
  }

  void Reading::setDemandedJointPositionRAW(int32_t demandedJointPosition) {
    demandedJointPosition_ = demandedJointPosition;
  }

  void Reading::setDemandedJointVelocityRAW(int32_t demandedJointVelocity) {
    demandedJointVelocity_ = demandedJointVelocity;
  }

  void Reading::setDemandedJointCurrentRAW(int32_t demandedJointCurrent) {
    demandedJointCurent_ = demandedJointCurrent;
  }

  void Reading::setMotorTemperatureRAW(int16_t motorTemperature) {
    motorTemperature_ = motorTemperature;
  }

  void Reading::setPsuTemperatureRAW(int16_t psuTemperature) {
    psuTemperature_ = psuTemperature;
  }

  void Reading::setI2tMotorRAW(int16_t i2tMotor) {
    i2tMotor_ = i2tMotor;
  }

  void Reading::setI2tPSURAW(int16_t i2tPSU) {
    i2tPSU_ = i2tPSU;
  }






double Reading::getAgeOfLastErrorInMicroseconds() const {
  ReadingDuration errorDuration = ReadingClock::now() - lastError_.second;
  return errorDuration.count();
}

double Reading::getAgeOfLastFaultInMicroseconds() const {
  ReadingDuration faultDuration = ReadingClock::now() - lastFault_.second;
  return faultDuration.count();
}

void Reading::addError(ErrorType errorType) {
  ErrorPair errorPair;
  errorPair.first = errorType;
  errorPair.second = ReadingClock::now();
  if (lastError_.first == errorType) {
    if (forceAppendEqualError_) {
      errors_.push_front(errorPair);
    } else {
      errors_.pop_front();
      errors_.push_front(errorPair);
    }
  } else {
    errors_.push_front(errorPair);
  }
  lastError_ = errorPair;
  if (errors_.size() > errorStorageCapacity_) {
    errors_.pop_back();
  }
  hasUnreadError_ = true;
}

void Reading::addFault(uint16_t faultCode) {
  FaultPair faultPair;
  faultPair.first = faultCode;
  faultPair.second = ReadingClock::now();
  if (lastFault_.first == faultCode) {
    if (forceAppendEqualFault_) {
      faults_.push_front(faultPair);
    } else {
      faults_.pop_front();
      faults_.push_front(faultPair);
    }
  } else {
    faults_.push_front(faultPair);
  }
  lastFault_ = faultPair;
  if (faults_.size() > faultStorageCapacity_) {
    faults_.pop_back();
  }
  hasUnreadFault_ = true;
}

ErrorTimePairDeque Reading::getErrors() const {
  ReadingTimePoint now = ReadingClock::now();
  ErrorTimePairDeque errors;
  errors.resize(errors_.size());
  ReadingDuration duration;
  for (unsigned int i = 0; i < errors_.size(); i++) {
    errors[i].first = errors_[i].first;
    duration = now - errors_[i].second;
    errors[i].second = duration.count();
  }
  hasUnreadError_ = false;
  return errors;
}

FaultTimePairDeque Reading::getFaults() const {
  ReadingTimePoint now = ReadingClock::now();
  FaultTimePairDeque faults;
  faults.resize(faults_.size());
  ReadingDuration duration;
  for (unsigned int i = 0; i < faults_.size(); i++) {
    faults[i].first = faults_[i].first;
    duration = now - faults_[i].second;
    faults[i].second = duration.count();
  }
  hasUnreadFault_ = false;
  return faults;
}

ErrorType Reading::getLastError() const {
  hasUnreadError_ = false;
  return lastError_.first;
}
uint16_t Reading::getLastFault() const {
  // return 0 if no fault occured
  if (!hasUnreadFault_) {
    return 0;
  }
  hasUnreadFault_ = false;
  return lastFault_.first;
}

void Reading::configureReading(const Configuration& configuration) {
  errorStorageCapacity_ = configuration.errorStorageCapacity;
  faultStorageCapacity_ = configuration.faultStorageCapacity;
  forceAppendEqualError_ = configuration.forceAppendEqualError;
  forceAppendEqualFault_ = configuration.forceAppendEqualFault;

  double currentFactor = configuration.nominalCurrentA / 1000.0;

  velocityFactorConfiguredUnitToRadPerSec_ = configuration.velocityFactorConfiguredUnitToRadPerSec;
  currentFactorIntegerToAmp_ = currentFactor;
  positionFactorIntegerToRad_ =
      (2.0 * M_PI) /
      static_cast<double>(configuration.positionEncoderResolution);
  torqueFactorIntegerToNm_ =
      configuration.nominalCurrentA * configuration.torqueConstantNmA / 1000.0;
}

}  // namespace maxon
