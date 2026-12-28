#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "maxon_epos_ethercat_sdk/Maxon.hpp"

namespace maxon {
namespace {

constexpr uint16_t kSwitchOnDisabled = 1u << 6;
constexpr uint16_t kOperationEnabled = 0x0027;
constexpr uint16_t kQuickStopActive = 0x0007;
constexpr uint16_t kHomingAttained = 1u << 12;
constexpr uint16_t kHomingError = 1u << 13;
constexpr uint16_t kPositionReferenced = 1u << 15;

class ProtocolMaxon final : public Maxon {
 public:
  ProtocolMaxon() {
    configuration_.modesOfOperation = {
        ModeOfOperationEnum::HomingMode,
        ModeOfOperationEnum::CyclicJVPTMode,
    };
    configuration_.positionEncoderResolution = 1000;
    configuration_.nominalCurrentA = 1.0;
    configuration_.torqueConstantNmA = 1.0;
    configuration_.jvptPGain = 120;
    configuration_.jvptDGain = 34;
    reading_.setStatusword(kSwitchOnDisabled);
    reading_.setPositionFactorIntegerToRad(0.001);
    reading_.setActualJointPositionRAW(420);
    reading_.setTimePointNow();
  }

  bool serialReadOk{true};
  bool displayedModeAccepted{true};
  // False: 0x6061 keeps showing HomingMode once homing ran (the JVPT restore fails).
  bool acceptModesAfterHoming{true};
  bool completeOnStart{true};
  // Statusword state bits the drive reports once Method 37 completes; the
  // default keeps whatever state the test armed the drive in.
  std::optional<uint16_t> stateAfterCompletion;
  bool homeReferenceReadOk{true};
  int32_t homeReference{-1628};
  // What it reads once homing ran, whatever the drive says of the homing.
  std::optional<int32_t> homeReferenceAfterHoming;
  // The frame moves this many process-data samples after the start edge; 0: with the edge.
  unsigned homingTakesSamples{0};
  // Where the joint is moved to once the homing was started.
  std::optional<int32_t> movedTo;
  // The drive takes outputs, and shows its inputs, one process-data frame late.
  bool oneFrameLate{false};
  bool silentAfterStart{false};
  bool freshCompletion{true};
  bool includeReferencedBit{true};
  bool includeHomingError{false};
  bool actualPositionReadOk{true};
  std::optional<int32_t> actualPosition; // over the mailbox; default: what the drive holds now
  // 0x6064 in the completion cycle relative to the requested Home Position.
  int32_t pdoOffsetAfterHoming{0};
  // 0x30B0 as read back after completion; default: what was written.
  std::optional<int32_t> homePositionAfterHoming;
  bool homePositionReadOk{true};
  bool storeOk{true};
  unsigned storeCalls{0};
  unsigned actualPositionReads{0};
  std::vector<std::pair<uint8_t, uint32_t>> gainWrites;
  std::vector<uint8_t> gainReads;
  std::optional<uint32_t> observedP, observedD;
  std::vector<int8_t> methodWrites;
  std::vector<int32_t> homePositionWrites;
  std::vector<ModeOfOperationEnum> stagedModes;
  std::vector<Command> stagedCommands;
  std::vector<bool> homingStartEdges;
  std::vector<uint16_t> controlwords;
  std::chrono::milliseconds slept{0};

  void setStatusword(uint16_t statusword) {
    reading_.setStatusword(statusword);
    reading_.setTimePointNow();
  }

 protected:
  bool persistentZeroReadSerial(uint32_t& serial) override {
    serial = 0x12345678;
    return serialReadOk;
  }

  bool persistentZeroVerifyMethod(int8_t method) override {
    methodWrites.push_back(method);
    return true;
  }

  bool persistentZeroVerifyHomePosition(int32_t position) override {
    homePositionWrites.push_back(position);
    return true;
  }

  bool persistentZeroReadHomePosition(int32_t& position) override {
    position = homePositionAfterHoming ? *homePositionAfterHoming
        : homePositionWrites.empty() ? 0 : homePositionWrites.back();
    return homePositionReadOk;
  }

  bool persistentZeroReadDisplayedMode(int8_t& mode) override {
    // 0x6061 follows the last staged mode; a refusing drive stays in JVPT, and
    // one that will not leave homing keeps showing HomingMode after the edge.
    if (!acceptModesAfterHoming && !homingStartEdges.empty()) {
      mode = static_cast<int8_t>(ModeOfOperationEnum::HomingMode);
      return true;
    }
    mode = static_cast<int8_t>(displayedModeAccepted && !stagedModes.empty()
        ? stagedModes.back()
        : ModeOfOperationEnum::CyclicJVPTMode);
    return true;
  }

  bool persistentZeroReadHomeReference(int32_t& value) override {
    value = homeReference;
    return homeReferenceReadOk;
  }

  bool persistentZeroReadActualPosition(int32_t& position) override {
    ++actualPositionReads;
    position = actualPosition.value_or(reading_.getActualJointPositionRAW());
    return actualPositionReadOk;
  }

  bool persistentZeroVerifyJvptGain(uint8_t subindex, uint32_t value) override {
    gainWrites.emplace_back(subindex, value);
    return true;
  }

  bool persistentZeroReadJvptGain(uint8_t subindex, uint32_t& value) override {
    gainReads.push_back(subindex);
    value = subindex == 0x01 ? observedP.value_or(120) : observedD.value_or(34);
    return true;
  }

  bool persistentZeroStoreParameters() override {
    ++storeCalls;
    return storeOk;
  }

  Reading persistentZeroReading() const override { return shown_ ? *shown_ : reading_; }

  void persistentZeroStageCommand(const Command& command) override {
    stagedModes.push_back(command.getModeOfOperation());
    stagedCommands.push_back(command);
    Maxon::persistentZeroStageCommand(command);
  }

  void persistentZeroSetHomingStart(bool start) override {
    Maxon::persistentZeroSetHomingStart(start);
    homingStartEdges.push_back(start);
    controlwords.push_back(controlword_.getRawControlword());
    if (!start) {
      if (oneFrameLate) clearedIn_ = 2;
      else homingDue_.reset();
      return;
    }
    clearedIn_ = 0;
    if (homingTakesSamples > 0) homingDue_ = homingTakesSamples;
    else home();
  }

  void persistentZeroSleepFor(std::chrono::milliseconds duration) override {
    slept += duration;
    if (homingStartEdges.empty() || !freshCompletion || silentAfterStart) return;
    reading_.setTimePointNow();
    if (movedTo && homingStartEdges.size() >= 2) reading_.setActualJointPositionRAW(*movedTo);
    if (oneFrameLate) shown_ = reading_;
    if (homingDue_ && --*homingDue_ == 0) {
      homingDue_.reset();
      home();
    }
    if (clearedIn_ > 0 && --clearedIn_ == 0) homingDue_.reset();
  }

 private:
  void home() {
    if (homeReferenceAfterHoming) homeReference = *homeReferenceAfterHoming;
    if (!completeOnStart) return;
    if (!homePositionWrites.empty()) {
      reading_.setActualJointPositionRAW(homePositionWrites.back() + pdoOffsetAfterHoming);
    }
    const uint16_t state = stateAfterCompletion ? *stateAfterCompletion
        : static_cast<uint16_t>(reading_.getRawStatusword() & 0x006F);
    uint16_t status = state | kHomingAttained;
    if (includeReferencedBit) status |= kPositionReferenced;
    if (includeHomingError) status |= kHomingError;
    reading_.setStatusword(status);
    if (freshCompletion && !silentAfterStart) reading_.setTimePointNow();
  }

  std::optional<unsigned> homingDue_;
  unsigned clearedIn_{0};
  std::optional<Reading> shown_;
  mutable Reading reading_;
};

using Reference = Maxon::PersistentZeroResult::Reference;

// Home Reference unreadable and the new frame 22 counts from the old one: only a homing seen to
// finish shows which of the two the drive has.
Maxon::PersistentZeroResult zeroWithoutOtherEvidence(ProtocolMaxon& drive) {
  drive.homeReferenceReadOk = false;
  return drive.referenceCurrentPositionAs(2.5);
}

TEST(PersistentZeroProtocol, ReferencesAtZeroWithoutEnablingTorque) {
  ProtocolMaxon drive;

  const auto result = drive.referenceCurrentPositionAsZero();

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied);
  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_EQ(drive.methodWrites, std::vector<int8_t>({37}));
  EXPECT_EQ(drive.homePositionWrites, std::vector<int32_t>({0}));
  EXPECT_EQ(drive.stagedModes,
            std::vector<ModeOfOperationEnum>({ModeOfOperationEnum::HomingMode}));
  EXPECT_EQ(drive.homingStartEdges, std::vector<bool>({false, true, false}));
  EXPECT_EQ(drive.actualPositionReads, 1u);
  for (const auto controlword : drive.controlwords) {
    EXPECT_EQ(controlword & (1u << 3), 0u) << "Method 37 must not enable operation";
  }
}

TEST(PersistentZeroProtocol, ReferencesAnEnabledDriveAndRestoresJvptAtTheReference) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.actualPosition = -125;

  const auto result = drive.referenceCurrentPositionAs(-M_PI / 4.0);

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied);
  EXPECT_EQ(result.persistence, Maxon::PersistentZeroResult::Persistence::NotAttempted);
  ASSERT_TRUE(result.homeReference.has_value());
  EXPECT_EQ(*result.homeReference, -1628);
  EXPECT_EQ(drive.homePositionWrites, std::vector<int32_t>({-125}));
  ASSERT_EQ(drive.stagedModes,
            (std::vector<ModeOfOperationEnum>{ModeOfOperationEnum::HomingMode,
                                              ModeOfOperationEnum::CyclicJVPTMode}));
  // The handover target is the reference itself, not a pre-shift sample.
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointPosition(), -M_PI / 4.0);
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointVelocity(), 0.0);
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointTorque(), 0.0);
  EXPECT_EQ(drive.homingStartEdges, std::vector<bool>({false, true, false}));
  EXPECT_EQ(drive.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, EnabledDriveThatDropsOutDuringMethod37IsUnknown) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.stateAfterCompletion = kSwitchOnDisabled;

  const auto result = zeroWithoutOtherEvidence(drive);

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_NE(result.detail.find("left OperationEnabled"), std::string::npos);
  EXPECT_EQ(drive.homingStartEdges.back(), false);
}

TEST(PersistentZeroProtocol, DisabledDriveThatEnablesDuringMethod37IsUnknown) {
  ProtocolMaxon drive;
  drive.stateAfterCompletion = kOperationEnabled;

  const auto result = zeroWithoutOtherEvidence(drive);

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_NE(result.detail.find("left SwitchOnDisabled"), std::string::npos);
}

TEST(PersistentZeroProtocol, UnreadableSerialIsUnchangedWithoutWrites) {
  // The identity read precedes every mutation: its failure leaves the drive
  // exactly as found, and must not be reported as an unknown reference.
  ProtocolMaxon maxon;
  maxon.serialReadOk = false;
  const auto result = maxon.referenceCurrentPositionAsZero();
  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  EXPECT_EQ(result.persistence, Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_NE(result.detail.find("0x1018:04"), std::string::npos);
  EXPECT_TRUE(maxon.methodWrites.empty());
  EXPECT_TRUE(maxon.homePositionWrites.empty());
  EXPECT_TRUE(maxon.stagedModes.empty());
  EXPECT_TRUE(maxon.homingStartEdges.empty());
  const auto persisted = maxon.persistReferencedZero();
  EXPECT_EQ(persisted.persistence, Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_TRUE(maxon.gainWrites.empty());
  EXPECT_EQ(maxon.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, OtherDriveStatesAreRefusedWithoutWrites) {
  ProtocolMaxon drive;
  drive.setStatusword(kQuickStopActive);

  const auto result = drive.referenceCurrentPositionAsZero();

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  EXPECT_TRUE(drive.methodWrites.empty());
  EXPECT_TRUE(drive.stagedModes.empty());
}

TEST(PersistentZeroProtocol, MissingHomeReferenceReadbackKeepsTheAppliedResult) {
  ProtocolMaxon drive;
  drive.homeReferenceReadOk = false;

  const auto result = drive.referenceCurrentPositionAsZero();

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied);
  EXPECT_FALSE(result.homeReference.has_value());
}

TEST(PersistentZeroProtocol, RejectsCompletionWithoutANewerPdoSample) {
  ProtocolMaxon drive;
  drive.freshCompletion = false;

  const auto result = drive.referenceCurrentPositionAsZero();

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_EQ(drive.actualPositionReads, 0u);
  EXPECT_EQ(drive.homingStartEdges.back(), false);
}

TEST(PersistentZeroProtocol, ReferencesAtAnExplicitSignedPosition) {
  ProtocolMaxon drive;
  drive.actualPosition = -125;
  const auto result = drive.referenceCurrentPositionAs(-M_PI / 4.0);
  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied);
  EXPECT_EQ(drive.homePositionWrites, std::vector<int32_t>({-125}));
  EXPECT_EQ(drive.actualPositionReads, 1u);
  for (const auto word : drive.controlwords) EXPECT_EQ(word & (1u << 3), 0u);
}

TEST(PersistentZeroProtocol, ExplicitReferenceIsProvenByTheRegisterNotTheReadback) {
  // 0x30B0 holds the requested 250 counts and the edge was fresh: the frame is
  // set. The 40 counts seen at completion are motion after the latch.
  ProtocolMaxon drive;
  drive.pdoOffsetAfterHoming = 40;
  const auto result = drive.referenceCurrentPositionAs(M_PI / 2.0);
  EXPECT_EQ(drive.homePositionWrites, std::vector<int32_t>({250}));
  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied);
  EXPECT_EQ(result.motionAfterLatchCounts, 40);
  EXPECT_EQ(drive.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, InvalidReferencePerformsNoMutation) {
  for (double position : {std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::infinity(), 1e20}) {
    ProtocolMaxon drive;
    const auto result = drive.referenceCurrentPositionAs(position);
    EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
    EXPECT_TRUE(drive.methodWrites.empty());
    EXPECT_TRUE(drive.homePositionWrites.empty());
    EXPECT_TRUE(drive.homingStartEdges.empty());
  }
}

TEST(PersistentZeroProtocol, RejectsCompletionWithoutReferencedBit) {
  ProtocolMaxon drive;
  drive.includeReferencedBit = false;

  const auto result = zeroWithoutOtherEvidence(drive);

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
}

TEST(PersistentZeroProtocol, RejectsHomingErrorEvenWithCompletionBits) {
  ProtocolMaxon drive;
  drive.includeHomingError = true;

  const auto result = zeroWithoutOtherEvidence(drive);

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_EQ(drive.homingStartEdges.back(), false);
}

TEST(PersistentZeroProtocol, MotionAfterTheLatchIsReportedNotJudged) {
  // Method 37 latches the frame at the homing instant; whatever 0x6064 shows
  // in the completion cycle or at the readback is motion since (a loaded joint
  // handed to the homing-mode position loop is pulled toward its demand). The
  // reference is applied and both deltas are reported in counts.
  for (const int32_t moved : {-30, -2, -1, 1, 2, 29}) {
    ProtocolMaxon drive;
    drive.pdoOffsetAfterHoming = moved;
    drive.actualPosition = 10 * moved;  // the SDO readback comes later
    const auto result = drive.referenceCurrentPositionAsZero();
    EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Applied) << moved;
    EXPECT_EQ(result.motionAfterLatchCounts, moved) << moved;
    EXPECT_EQ(result.motionAtReadbackCounts, 10 * moved) << moved;
    EXPECT_TRUE(result.frameSet);
  }
  ProtocolMaxon still;
  const auto quiet = still.referenceCurrentPositionAsZero();
  EXPECT_EQ(quiet.motionAfterLatchCounts, 0);
  EXPECT_EQ(quiet.motionAtReadbackCounts, 0);
}

TEST(PersistentZeroProtocol, FrameSetIsReportedIndependentlyOfTheReferenceVerdict) {
  // After the frame is proven, the only Unknown verdicts left are the mode
  // restore and the drive-state check on an enabled drive: frameSet stays true.
  ProtocolMaxon restoreFails;
  restoreFails.setStatusword(kOperationEnabled);
  restoreFails.acceptModesAfterHoming = false;
  const auto noJvpt = restoreFails.referenceCurrentPositionAsZero();
  EXPECT_EQ(noJvpt.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_NE(noJvpt.detail.find("CyclicJVPTMode"), std::string::npos) << noJvpt.detail;
  EXPECT_TRUE(noJvpt.frameSet);
  ProtocolMaxon fine;
  EXPECT_TRUE(fine.referenceCurrentPositionAsZero().frameSet);
  ProtocolMaxon serialLess;
  serialLess.serialReadOk = false;
  EXPECT_FALSE(serialLess.referenceCurrentPositionAsZero().frameSet);
  ProtocolMaxon register7;
  register7.homePositionAfterHoming = 7;
  EXPECT_FALSE(register7.referenceCurrentPositionAsZero().frameSet);
  ProtocolMaxon erroring;
  erroring.includeHomingError = true;
  EXPECT_FALSE(zeroWithoutOtherEvidence(erroring).frameSet);
  ProtocolMaxon modeless;
  modeless.setStatusword(kOperationEnabled);
  modeless.displayedModeAccepted = false;
  const auto noHoming = modeless.referenceCurrentPositionAsZero();
  EXPECT_EQ(noHoming.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  EXPECT_FALSE(noHoming.frameSet);
}

TEST(PersistentZeroProtocol, HomePositionRegisterMustStillHoldTheRequestedValue) {
  ProtocolMaxon changed;
  changed.homePositionAfterHoming = 7;
  const auto result = changed.referenceCurrentPositionAs(-M_PI / 4.0);
  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unknown);
  EXPECT_NE(result.detail.find("0x30B0) reads 7 against requested -125"), std::string::npos) << result.detail;
  ProtocolMaxon unreadable;
  unreadable.homePositionReadOk = false;
  EXPECT_EQ(zeroWithoutOtherEvidence(unreadable).reference, Maxon::PersistentZeroResult::Reference::Unknown);
}

TEST(PersistentZeroProtocol, CancellationBeforeMutationPerformsNoWrites) {
  ProtocolMaxon drive;

  const auto result = drive.referenceCurrentPositionAsZero([] { return true; });

  EXPECT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  EXPECT_TRUE(drive.methodWrites.empty());
  EXPECT_TRUE(drive.homePositionWrites.empty());
  EXPECT_TRUE(drive.stagedModes.empty());
  EXPECT_TRUE(drive.homingStartEdges.empty());
}

TEST(PersistentZeroProtocol, FailedModeConfirmationRestoresSafeDisabledTarget) {
  ProtocolMaxon drive;
  drive.displayedModeAccepted = false;

  const auto result = drive.referenceCurrentPositionAsZero();

  ASSERT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  ASSERT_EQ(drive.stagedModes.size(), 2u);
  EXPECT_EQ(drive.stagedModes[0], ModeOfOperationEnum::HomingMode);
  EXPECT_EQ(drive.stagedModes[1], ModeOfOperationEnum::CyclicJVPTMode);
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointPosition(), 0.42);
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointVelocity(), 0.0);
  EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointTorque(), 0.0);
  EXPECT_TRUE(drive.homingStartEdges.empty());
}

TEST(PersistentZeroProtocol, StaleAttainedBitRestoresSafeDisabledTarget) {
  ProtocolMaxon drive;
  drive.setStatusword(kSwitchOnDisabled | kHomingAttained | kPositionReferenced);

  const auto result = drive.referenceCurrentPositionAsZero();

  ASSERT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  ASSERT_EQ(drive.stagedModes.size(), 2u);
  EXPECT_EQ(drive.stagedModes[0], ModeOfOperationEnum::HomingMode);
  EXPECT_EQ(drive.stagedModes[1], ModeOfOperationEnum::CyclicJVPTMode);
  EXPECT_EQ(drive.homingStartEdges, std::vector<bool>({false}));
}

TEST(PersistentZeroProtocol, CancellationAfterPreparationDoesNotTriggerHoming) {
  ProtocolMaxon drive;

  const auto result = drive.referenceCurrentPositionAsZero(
      [&drive] { return !drive.homingStartEdges.empty(); });

  ASSERT_EQ(result.reference, Maxon::PersistentZeroResult::Reference::Unchanged);
  EXPECT_EQ(drive.methodWrites, std::vector<int8_t>({37}));
  EXPECT_EQ(drive.homePositionWrites, std::vector<int32_t>({0}));
  EXPECT_EQ(drive.stagedModes,
            (std::vector<ModeOfOperationEnum>{ModeOfOperationEnum::HomingMode,
                                              ModeOfOperationEnum::CyclicJVPTMode}));
  EXPECT_EQ(drive.homingStartEdges, std::vector<bool>({false}));
}

// From the start edge on, as by an e-stop just then.
std::function<bool()> stoppedOnceStarted(const ProtocolMaxon& drive) {
  return [&drive] { return drive.homingStartEdges.size() >= 2; };
}

TEST(PersistentZeroProtocol, ACancelledHomingThatFinishesIsApplied) {
  for (const bool enabled : {false, true}) {
    SCOPED_TRACE(enabled);
    ProtocolMaxon drive;
    if (enabled) drive.setStatusword(kOperationEnabled);
    drive.homingTakesSamples = 3;
    drive.homeReferenceAfterHoming = 77;
    const auto result = drive.referenceCurrentPositionAs(-M_PI / 4.0, stoppedOnceStarted(drive));
    EXPECT_EQ(result.reference, Reference::Applied) << result.detail;
    EXPECT_TRUE(result.frameSet);
    EXPECT_EQ(result.homeReference, 77);
    EXPECT_NE(result.detail.find("cancelled"), std::string::npos) << result.detail;
    EXPECT_LE(drive.slept.count(), 30) << "a stop waits for the drive meanwhile";
    ASSERT_EQ(drive.stagedModes.size(), enabled ? 2u : 1u) << "no step after the reference";
    if (enabled) EXPECT_DOUBLE_EQ(drive.stagedCommands[1].getTargetJointPosition(), -M_PI / 4.0);
    EXPECT_EQ(drive.homingStartEdges, std::vector<bool>({false, true, false}));
    EXPECT_EQ(drive.storeCalls, 0u);
  }
}

TEST(PersistentZeroProtocol, ACancelledHomingThatNeverRanIsUnchanged) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.completeOnStart = false;
  const auto result = drive.referenceCurrentPositionAsZero(stoppedOnceStarted(drive));
  EXPECT_EQ(result.reference, Reference::Unchanged) << result.detail;
  EXPECT_FALSE(result.frameSet);
  EXPECT_LE(drive.slept.count(), 50);
  ASSERT_EQ(drive.stagedModes.back(), ModeOfOperationEnum::CyclicJVPTMode);
  EXPECT_NEAR(drive.stagedCommands.back().getTargetJointPosition(), 0.42, 1e-9);
}

// The reading from before the frame moved would be a stiff target 420 counts away.
TEST(PersistentZeroProtocol, AHomingSeenOnlyAfterItWasGivenUpIsHeldInItsOwnFrame) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.homingTakesSamples = 1;
  drive.includeReferencedBit = false; // so it is never seen to finish
  drive.homeReferenceAfterHoming = 77;
  const auto result = drive.referenceCurrentPositionAsZero(stoppedOnceStarted(drive));
  EXPECT_EQ(result.reference, Reference::Applied) << result.detail;
  EXPECT_NEAR(drive.stagedCommands.back().getTargetJointPosition(), 0.0, 1e-9);
}

TEST(PersistentZeroProtocol, AHomingThatEndsAsItIsGivenUpLeavesNoTargetInTheOldFrame) {
  for (const bool mailbox : {true, false})
    for (unsigned samples = 1; samples < 30; ++samples) {
      SCOPED_TRACE(testing::Message() << samples << " samples, mailbox " << mailbox);
      ProtocolMaxon drive;
      drive.setStatusword(kOperationEnabled);
      drive.oneFrameLate = true;
      drive.homingTakesSamples = samples;
      drive.homeReferenceAfterHoming = 77;
      drive.homeReferenceReadOk = drive.actualPositionReadOk = mailbox;
      const auto result = drive.referenceCurrentPositionAsZero(stoppedOnceStarted(drive));
      const bool taken = drive.homeReference == 77;
      EXPECT_EQ(result.reference, taken ? Reference::Applied : Reference::Unchanged) << result.detail;
      ASSERT_EQ(drive.stagedModes.back(), ModeOfOperationEnum::CyclicJVPTMode);
      EXPECT_NEAR(drive.stagedCommands.back().getTargetJointPosition(), taken ? 0.0 : 0.42, 1e-9);
    }
}

TEST(PersistentZeroProtocol, HomingModeIsEnteredWithTheMeasuredPositionAsTarget) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  EXPECT_EQ(drive.referenceCurrentPositionAsZero().reference, Reference::Applied);
  ASSERT_EQ(drive.stagedModes.front(), ModeOfOperationEnum::HomingMode);
  EXPECT_NEAR(drive.stagedCommands.front().getTargetJointPosition(), 0.42, 1e-9);
}

TEST(PersistentZeroProtocol, AStopEndsTheWaitForTheDisplayedMode) {
  for (const bool returning : {false, true}) {
    SCOPED_TRACE(returning);
    ProtocolMaxon drive;
    drive.setStatusword(kOperationEnabled);
    (returning ? drive.acceptModesAfterHoming : drive.displayedModeAccepted) = false;
    const std::size_t staged = returning ? 2 : 1;
    std::optional<std::chrono::milliseconds> waited;
    const auto result = drive.referenceCurrentPositionAsZero([&] {
      if (drive.stagedModes.size() < staged) return false;
      if (!waited) waited = drive.slept;
      return drive.slept > *waited;
    });
    EXPECT_EQ(result.reference, returning ? Reference::Applied : Reference::Unchanged) << result.detail;
    EXPECT_LE((drive.slept - *waited).count(), 10);
    EXPECT_EQ(drive.stagedModes.back(), ModeOfOperationEnum::CyclicJVPTMode);
  }
}

// With the same Home Reference, a joint moved to where the zero was wanted probably took no zero, but
// a drive that updates that object late would look the same.
TEST(PersistentZeroProtocol, AJointMovedOntoTheTargetIsNotTakenForAZero) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.completeOnStart = false;
  drive.movedTo = 0; // from 420 of 1000 counts
  const auto result = drive.referenceCurrentPositionAsZero(stoppedOnceStarted(drive));
  EXPECT_EQ(result.reference, Reference::Unknown) << result.detail;
  EXPECT_FALSE(result.frameSet);
}

TEST(PersistentZeroProtocol, WhatTheDriveHoldsSettlesAnErrorATimeoutOrALostReadback) {
  const std::vector<std::pair<const char*, std::function<void(ProtocolMaxon&)>>> endings{
      {"error", [](ProtocolMaxon& d) { d.includeHomingError = true; }},
      {"timeout", [](ProtocolMaxon& d) { d.includeReferencedBit = false; }},
      {"position readback", [](ProtocolMaxon& d) { d.actualPositionReadOk = false; }},
      {"home position readback", [](ProtocolMaxon& d) { d.homePositionReadOk = false; }},
      {"power lost", [](ProtocolMaxon& d) { d.stateAfterCompletion = kSwitchOnDisabled; }},
  };
  for (const auto& [name, end] : endings) {
    SCOPED_TRACE(name);
    ProtocolMaxon taken;
    taken.setStatusword(kOperationEnabled);
    taken.homeReferenceAfterHoming = 77;
    end(taken);
    const auto applied = taken.referenceCurrentPositionAsZero();
    EXPECT_EQ(applied.reference, Reference::Applied) << applied.detail;
    EXPECT_TRUE(applied.frameSet);
    EXPECT_EQ(applied.homeReference, 77);

    ProtocolMaxon byPosition; // from 420 to 0 of 1000 counts
    byPosition.setStatusword(kOperationEnabled);
    byPosition.homeReferenceReadOk = false;
    end(byPosition);
    EXPECT_EQ(byPosition.referenceCurrentPositionAsZero().reference, Reference::Applied);

    ProtocolMaxon close; // 420 to 398: motion could explain it
    close.setStatusword(kOperationEnabled);
    close.homeReferenceReadOk = false;
    end(close);
    const auto unknown = close.referenceCurrentPositionAs(2.5);
    EXPECT_EQ(unknown.reference, Reference::Unknown);
    EXPECT_FALSE(unknown.frameSet);
  }
  ProtocolMaxon kept;
  kept.setStatusword(kOperationEnabled);
  kept.completeOnStart = false;
  EXPECT_EQ(kept.referenceCurrentPositionAsZero().reference, Reference::Unchanged);
}

// One full turn on, Home Reference may read the same.
TEST(PersistentZeroProtocol, AFullTurnIsToldByThePosition) {
  for (const bool homed : {true, false}) {
    SCOPED_TRACE(homed);
    ProtocolMaxon drive;
    drive.setStatusword(kOperationEnabled);
    drive.includeReferencedBit = false;
    drive.completeOnStart = homed;
    const auto result =
        drive.referenceCurrentPositionAs(1420.0 * 2 * M_PI / 1000, stoppedOnceStarted(drive));
    EXPECT_EQ(result.reference, homed ? Reference::Applied : Reference::Unchanged) << result.detail;
    EXPECT_NEAR(drive.stagedCommands.back().getTargetJointPosition(), homed ? 1.42 : 0.42, 1e-9);
  }
}

TEST(PersistentZeroProtocol, ASilentDriveIsUnknownAndGetsNoStiffTarget) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.silentAfterStart = true;
  drive.includeReferencedBit = false;
  const auto result = drive.referenceCurrentPositionAsZero(stoppedOnceStarted(drive));
  EXPECT_EQ(result.reference, Reference::Unknown);
  EXPECT_EQ(drive.stagedModes.back(), ModeOfOperationEnum::HomingMode);
  EXPECT_FALSE(drive.homingStartEdges.back());
  EXPECT_LE(drive.slept.count(), 60);
}

TEST(PersistentZeroProtocol, RestoresBaselineBeforeOneSaveAttempt) {
  ProtocolMaxon drive;

  const auto result = drive.persistReferencedZero();

  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::Persisted);
  EXPECT_EQ(drive.gainWrites,
            (std::vector<std::pair<uint8_t, uint32_t>>{{0x01, 120}, {0x03, 34}}));
  EXPECT_EQ(drive.storeCalls, 1u);
}

TEST(PersistentZeroProtocol, EnabledSaveReadsGainsWithoutChangingThem) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);

  const auto result = drive.persistReferencedZero();

  EXPECT_EQ(result.persistence, Maxon::PersistentZeroResult::Persistence::Persisted);
  EXPECT_EQ(drive.gainReads, (std::vector<uint8_t>{0x01, 0x03}));
  EXPECT_TRUE(drive.gainWrites.empty());
  EXPECT_EQ(drive.storeCalls, 1u);
}

TEST(PersistentZeroProtocol, EnabledSaveRefusesUnexpectedGainWithoutWriting) {
  ProtocolMaxon drive;
  drive.setStatusword(kOperationEnabled);
  drive.observedD = 35;

  const auto result = drive.persistReferencedZero();

  EXPECT_EQ(result.persistence, Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_TRUE(drive.gainWrites.empty());
  EXPECT_EQ(drive.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, LostSaveAcknowledgementIsUnknownAndNotRetried) {
  ProtocolMaxon drive;
  drive.storeOk = false;

  const auto result = drive.persistReferencedZero();

  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::Unknown);
  EXPECT_EQ(drive.storeCalls, 1u);
}

TEST(PersistentZeroProtocol, PersistenceCancellationPerformsNoWrites) {
  ProtocolMaxon drive;

  const auto result = drive.persistReferencedZero([] { return true; });

  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_TRUE(drive.gainWrites.empty());
  EXPECT_EQ(drive.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, CancellationAfterPBaselineDoesNotWriteDOrStore) {
  ProtocolMaxon drive;
  unsigned cancellationChecks = 0;

  const auto result = drive.persistReferencedZero(
      [&cancellationChecks] { return ++cancellationChecks >= 3; });

  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_EQ(drive.gainWrites,
            (std::vector<std::pair<uint8_t, uint32_t>>{{0x01, 120}}));
  EXPECT_EQ(drive.storeCalls, 0u);
}

TEST(PersistentZeroProtocol, CancellationAfterBaselineDoesNotStore) {
  ProtocolMaxon drive;
  unsigned cancellationChecks = 0;

  const auto result = drive.persistReferencedZero(
      [&cancellationChecks] { return ++cancellationChecks >= 4; });

  EXPECT_EQ(result.persistence,
            Maxon::PersistentZeroResult::Persistence::NotAttempted);
  EXPECT_EQ(drive.gainWrites,
            (std::vector<std::pair<uint8_t, uint32_t>>{{0x01, 120}, {0x03, 34}}));
  EXPECT_EQ(drive.storeCalls, 0u);
}

}  // namespace
}  // namespace maxon
