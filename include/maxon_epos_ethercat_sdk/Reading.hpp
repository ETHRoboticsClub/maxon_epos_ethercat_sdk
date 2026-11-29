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

#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#define _USE_MATH_DEFINES
#include <cmath>

#include "maxon_epos_ethercat_sdk/Configuration.hpp"
#include "maxon_epos_ethercat_sdk/DriveState.hpp"
#include "maxon_epos_ethercat_sdk/Error.hpp"
#include "maxon_epos_ethercat_sdk/Statusword.hpp"

namespace maxon {
/*!
 * aliases for time_points, durations and clocks
 */
using ReadingClock = std::chrono::steady_clock;
using ReadingDuration = std::chrono::duration<double, std::milli>;
using ReadingTimePoint = std::chrono::time_point<ReadingClock>;

/*!
 * An alias for a pair of ErrorType and time point
 */
using ErrorPair = std::pair<ErrorType, ReadingTimePoint>;
using FaultPair = std::pair<uint16_t, ReadingTimePoint>;
using ErrorTimePairDeque = std::deque<std::pair<ErrorType, double>>;
using FaultTimePairDeque = std::deque<std::pair<uint16_t, double>>;

// One coherent copy of the fields mapped by TxPdoJVPT. Maxon::getReading()
// copies the owning Reading while holding the device reading lock; this value
// then preserves that exchange without exposing mutable Reading state.
class NativeJvptSample final {
 public:
  NativeJvptSample(uint16_t statusword, int32_t actualJointPositionCounts,
                   int32_t actualJointVelocityMilliRpm, int32_t estimatedJointTorqueMilliNm,
                   int32_t actualJointCurrentMilliA, int16_t motorTemperatureDeciC,
                   int32_t motorPositionCounts, int32_t positionDemandCounts,
                   int32_t currentDemandMilliA, int32_t motorEncoderJointVelocityMilliRpm,
                   ReadingTimePoint receivedAt)
      : statusword_(statusword), actualJointPositionCounts_(actualJointPositionCounts),
        actualJointVelocityMilliRpm_(actualJointVelocityMilliRpm),
        estimatedJointTorqueMilliNm_(estimatedJointTorqueMilliNm),
        actualJointCurrentMilliA_(actualJointCurrentMilliA),
        motorTemperatureDeciC_(motorTemperatureDeciC), motorPositionCounts_(motorPositionCounts),
        positionDemandCounts_(positionDemandCounts), currentDemandMilliA_(currentDemandMilliA),
        motorEncoderJointVelocityMilliRpm_(motorEncoderJointVelocityMilliRpm),
        receivedAt_(receivedAt) {}

  uint16_t statusword() const { return statusword_; }
  int32_t actualJointPositionCounts() const { return actualJointPositionCounts_; }
  int32_t actualJointVelocityMilliRpm() const { return actualJointVelocityMilliRpm_; }
  int32_t estimatedJointTorqueMilliNm() const { return estimatedJointTorqueMilliNm_; }
  int32_t actualJointCurrentMilliA() const { return actualJointCurrentMilliA_; }
  int16_t motorTemperatureDeciC() const { return motorTemperatureDeciC_; }
  int32_t motorPositionCounts() const { return motorPositionCounts_; }
  int32_t positionDemandCounts() const { return positionDemandCounts_; }
  int32_t currentDemandMilliA() const { return currentDemandMilliA_; }
  int32_t motorEncoderJointVelocityMilliRpm() const { return motorEncoderJointVelocityMilliRpm_; }
  ReadingTimePoint receivedAt() const { return receivedAt_; }

 private:
  uint16_t statusword_;
  int32_t actualJointPositionCounts_;
  int32_t actualJointVelocityMilliRpm_;
  int32_t estimatedJointTorqueMilliNm_;
  int32_t actualJointCurrentMilliA_;
  int16_t motorTemperatureDeciC_;
  int32_t motorPositionCounts_;
  int32_t positionDemandCounts_;
  int32_t currentDemandMilliA_;
  int32_t motorEncoderJointVelocityMilliRpm_;
  ReadingTimePoint receivedAt_;
};

class Reading {
 public:
  /*!
   * raw get methods
   */
  int32_t getActualPositionRaw() const;
  int32_t getActualVelocityRaw() const;
  uint16_t getRawStatusword() const;
  int16_t getActualCurrentRaw() const;
  uint16_t getAnalogInputRaw() const;
  uint32_t getBusVoltageRaw() const;

  /*!
   * User units get methods
   */
  double getActualPosition() const;
  double getActualVelocity() const;
  double getActualCurrent() const;
  double getActualTorque() const;
  double getAnalogInput() const;
  double getAgeOfLastReadingInMicroseconds() const;
  double getBusVoltage() const;
  double getDemandPosition() const;

  //Anydrive5 user unit get methods

  double getActualJointPosition() const;
  double getActualJointVelocity() const;
  // 0x34CA: joint-side rad/s from the motor encoder through the gear, at motor-encoder
  // resolution; 0x606C (getActualJointVelocity) moves in whole joint-encoder counts.
  double getMotorEncoderJointVelocity() const;
  double getEstJointTorque() const;
  double getActualJointCurrent() const;

  double getDemandedJointPosition() const;
  double getDemandedJointVelocity() const;
  double getDemandedJointCurrent() const;

  double getMotorTemperature() const;
  // Motor encoder position through the gear, joint-side rad, zero at drive
  // power-up (incremental). NaN when the drive's encoder setup was unusable.
  double getMotorSidePosition() const;
  // Joint-side torque the current loop is set to deliver: current demand
  // (0x30D0) x torque constant x gear. NaN when the gear could not be read.
  double getDemandedJointTorque() const;
  double getPsuTemperature() const;

  double getI2tMotor() const;
  double getI2tPSU() const;

  /*!
   * Other get methods
   */
  int32_t getDigitalInputs() const;
  Statusword getStatusword() const;
  std::string getDigitalInputString() const;
  DriveState getDriveState() const;

  /*!
   * set methods (only raw)
   */
  void setActualPosition(int32_t actualPosition);

  void setDigitalInputs(int32_t digitalInputs);

  void setActualVelocity(int32_t actualVelocity);

  void setDemandVelocity(int32_t demandVelocity);

  void setStatusword(uint16_t statusword);

  void setAnalogInput(int16_t analogInput);

  void setActualCurrent(int16_t actualCurrent);

  void setBusVoltage(uint32_t busVoltage);

  void setPositionDemand(int32_t positionDemand);

  void setTimePointNow();

  ReadingTimePoint getLastReadingTimePoint() const { return lastReadingTimePoint_; }
  NativeJvptSample getNativeJvptSample() const;

  void setPositionFactorIntegerToRad(double positionFactor);

  void setCurrentFactorIntegerToAmp(double currentFactor);

  void setTorqueFactorIntegerToNm(double torqueFactor);

  //Anydrive5 specific RAW reading methods

  void setActualJointPositionRAW(int32_t actualJointPosition);
  int32_t getActualJointPositionRAW() const { return actualJointPosition_; }

  void setActualJointVelocityRAW(int32_t actualJointVelocity);

  void setMotorEncoderJointVelocityRAW(int32_t velocity) { motorEncoderJointVelocity_ = velocity; }

  void setEstJointTorqueRAW(int32_t estJointTorque);

  void setActualJointCurrentRAW(int32_t actualJointCurrent);

  void setMotorSensorPositionRAW(int32_t motorSensorPosition) { motorSensorPosition_ = motorSensorPosition; }
  void setMotorSensorFactorIntegerToRad(double factor) { motorSensorFactorIntegerToRad_ = factor; }
  void setDemandedTorquePerAmp(double nmPerAmp) { demandedTorquePerAmp_ = nmPerAmp; }

  void setDemandedJointPositionRAW(int32_t demandedJointPosition);

  void setDemandedJointVelocityRAW(int32_t demandedJointVelocity);

  void setDemandedJointCurrentRAW(int32_t demandedJointCurrent);

  void setMotorTemperatureRAW(int16_t motorTemperature);

  void setPsuTemperatureRAW(int16_t psuTemperature);

  void setI2tMotorRAW(int16_t i2tMotor);

  void setI2tPSURAW(int16_t i2tPSU);

  //

 protected:
  int32_t actualPosition_{0};
  int32_t digitalInputs_{0};
  int32_t actualVelocity_{0};
  int32_t demandVelocity_{0};
  uint16_t statusword_{0};
  int16_t analogInput_{0};
  int16_t actualCurrent_{0};
  uint32_t busVoltage_{0};
  int32_t positionDemand_{0};

  //Anydrive5 specific RAW reading variables
  int32_t actualJointPosition_{0};
  int32_t actualJointVelocity_{0};
  int32_t motorEncoderJointVelocity_{0};
  int32_t estJointTorque_{0};
  int32_t actualJointCurrent_{0};
  int32_t motorSensorPosition_{0};

  int32_t demandedJointPosition_{0};
  int32_t demandedJointVelocity_{0};
  int32_t demandedJointCurent_{0};

  int16_t motorTemperature_{0};
  int16_t psuTemperature_{0};

  int16_t i2tMotor_{0};
  int16_t i2tPSU_{0};


  double positionFactorIntegerToRad_{1};
  double motorSensorFactorIntegerToRad_{std::numeric_limits<double>::quiet_NaN()};
  double demandedTorquePerAmp_{std::numeric_limits<double>::quiet_NaN()};
  double velocityFactorConfiguredUnitToRadPerSec_ = 2.0 * M_PI / (60.0); //default reading: rpm
  double currentFactorIntegerToAmp_{1};
  double torqueFactorIntegerToNm_{1};

  ReadingTimePoint lastReadingTimePoint_;

 public:
  /*!
   * returns the age of the last added error in microseconds
   * @return	the age
   */
  double getAgeOfLastErrorInMicroseconds() const;
  /*!
   * returns the age of the last added fault in microseconds
   * @return	the age
   */
  double getAgeOfLastFaultInMicroseconds() const;

  /*!
   * get all stored errors and their age in microseconds
   *
   * @return	deque of all stored errors
   */
  ErrorTimePairDeque getErrors() const;
  /*!
   * get all stored faults and ther age in microseconds
   * @return	deque of all stored faults
   */
  FaultTimePairDeque getFaults() const;

  /*!
   * Returns the last Error that occured
   * @return	The error type of tha last error
   */
  ErrorType getLastError() const;

  /*!
   * Returns the last fault that occured
   * @return	the code of the last occuring fault
   */
  uint16_t getLastFault() const;

  /*!
   * Adds an error type to the reading
   * A time point is set automatically
   * @param errorType	The type of the error
   */
  void addError(ErrorType errorType);
  /*!
   * Adds a fault code to the reading
   * A time point is set automatically
   * @param faultCode	The Code of the fault
   */
  void addFault(uint16_t faultCode);

  /*!
   * The default constructor
   * This is used for Readings generated by the user.
   * No configuration of the capacities and appending equal faults / errors is
   * necessary.
   */
  Reading() = default;

  /*!
   * @brief	Load parameters from Configuration object
   * @param[in] configuration	The Configuration with the requested
   * configuration parameters
   */
  void configureReading(const Configuration& configuration);

  /*!
   * The configuration constructor
   * This is called for readings generated inside of the
   * maxon_epos_ethercat_sdk.
   * @param errorStorageCapacity	the number of errors that are stored
   * @param faultStorageCapacity	the number of faults that are stored
   * @param forceAppendEqualError	true if a new errer shall be appended
   * even though it is equal to the last one
   * @param forceAppendEqualFault	true if a new fault shall be appended
   * even though it is equal to the last one
   */
  Reading(unsigned int errorStorageCapacity, unsigned int faultStorageCapacity,
          bool forceAppendEqualError, bool forceAppendEqualFault);

 private:
  std::deque<ErrorPair> errors_;
  std::deque<FaultPair> faults_;

  ErrorPair lastError_;
  FaultPair lastFault_;

  mutable bool hasUnreadError_{false};
  mutable bool hasUnreadFault_{false};

  /*!
   * paramaters changeable with a Configuration object
   */
  unsigned int errorStorageCapacity_{25};
  unsigned int faultStorageCapacity_{25};
  bool forceAppendEqualError_{false};
  bool forceAppendEqualFault_{false};
};

}  // namespace maxon

// stream operator in global namespace
std::ostream& operator<<(std::ostream& os, const maxon::Reading& reading);
