#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "maxon_epos_ethercat_sdk/Command.hpp"
#include "maxon_epos_ethercat_sdk/JointUnits.hpp"

namespace maxon {
namespace {

constexpr double kCountsPerRad = 4096 / (2.0 * M_PI);
constexpr double kCountsPerNm = 250.0;

// Every target of a command, set to this many raw counts.
Command commandOf(double counts) {
  Command command;
  command.setPositionFactorRadToInteger(kCountsPerRad);
  command.setTorqueFactorNmToInteger(kCountsPerNm);
  command.setTargetPosition(counts / kCountsPerRad);
  command.setTargetVelocity(counts);
  command.setTargetTorque(counts / kCountsPerNm);
  command.setTargetJointPosition(counts / kCountsPerRad);
  command.setTargetJointVelocity(counts * kJointVelocityMilliRpmToRadPerSec);
  command.setTargetJointTorque(counts / 1000.0);
  command.doUnitConversion();
  return command;
}

TEST(Command, TargetsGoToTheNearestCount) {
  const struct {
    double counts;
    int32_t raw;
  } cases[] = {{0.0, 0},   {0.4, 0},    {0.6, 1},      {-0.4, 0},
               {-0.6, -1}, {99.7, 100}, {-99.7, -100}, {-99.2, -99}};
  for (const auto& c : cases) {
    SCOPED_TRACE(c.counts);
    const Command command = commandOf(c.counts);
    EXPECT_EQ(command.getTargetPositionRaw(), c.raw);
    EXPECT_EQ(command.getTargetVelocityRaw(), c.raw);
    EXPECT_EQ(command.getTargetTorqueRaw(), c.raw);
    EXPECT_EQ(command.getTargetJointPositionRaw(), c.raw);
    EXPECT_EQ(command.getTargetJointVelocityRaw(), c.raw);
    EXPECT_EQ(command.getTargetJointTorqueRaw(), c.raw);
  }
}

}  // namespace
}  // namespace maxon
