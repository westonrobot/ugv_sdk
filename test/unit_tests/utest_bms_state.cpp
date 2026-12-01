/*
 * utest_bms_state.cpp
 *
 * Description: BMS state readback through the robot base classes.
 * No CAN interface is opened.
 *
 * Copyright (c) 2026 Weston Robot Pte. Ltd.
 */

#include <cstring>
#include <new>
#include <type_traits>

#include "gtest/gtest.h"

#include "ugv_sdk/details/robot_base/bunker_base.hpp"
#include "ugv_sdk/details/robot_base/ranger_base.hpp"
#include "ugv_sdk/details/robot_base/scout_base.hpp"
#include "protocol_v2/agilex_protocol_v2.h"

using namespace westonrobot;

namespace {
// Constructs T over memory filled with a non-zero byte pattern, so a member
// that the constructor leaves default-initialized reads back as non-zero.
template <typename T>
class DirtyStorage {
 public:
  DirtyStorage() {
    std::memset(&buf_, 0xA5, sizeof(buf_));
    obj_ = new (&buf_) T();
  }
  ~DirtyStorage() { obj_->~T(); }
  T &get() { return *obj_; }

 private:
  typename std::aligned_storage<sizeof(T), alignof(T)>::type buf_;
  T *obj_;
};

// Exposes the protected CAN receive path so a test can inject frames.
template <typename RobotBase>
class FrameInjector : public RobotBase {
 public:
  void Inject(can_frame frame) { this->ParseCANFrame(&frame); }
};

// Byte layout follows BmsExtendedFrame in protocol_v2/agilex_protocol_v2.h.
can_frame MakeBmsExtendedFrame() {
  can_frame frame;
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = CAN_MSG_BMS_EXTENDED_ID;
  frame.can_dlc = 8;
  frame.data[0] = 0x11;  // alarm_status_1
  frame.data[1] = 0x22;  // alarm_status_2
  frame.data[2] = 0x33;  // warn_status_1
  frame.data[3] = 0x44;  // warn_status_2
  return frame;
}

void ExpectInjectedExtendedState(const BmsExtendedMessage &state) {
  EXPECT_EQ(state.alarm_status_1, 0x11);
  EXPECT_EQ(state.alarm_status_2, 0x22);
  EXPECT_EQ(state.warn_status_1, 0x33);
  EXPECT_EQ(state.warn_status_2, 0x44);
}

// Some overrides are private in the derived class, so read through the
// robot's public interface, as a caller does.
template <typename Interface, typename RobotBase>
BmsExtendedMessage InjectAndReadExtendedState() {
  FrameInjector<RobotBase> robot;
  robot.Inject(MakeBmsExtendedFrame());
  Interface &iface = robot;
  return iface.GetCommonSensorState().bms_extend_state;
}
}  // namespace

TEST(BmsStateTest, CommonSensorGroupIsZeroBeforeFirstFrame) {
  DirtyStorage<RangerBase> robot;
  auto group = robot.get().GetCommonSensorStateMsgGroup();

  EXPECT_EQ(group.bms_basic_state.battery_soc, 0);
  EXPECT_EQ(group.bms_basic_state.battery_soh, 0);
  EXPECT_EQ(group.bms_basic_state.voltage, 0.0f);
  EXPECT_EQ(group.bms_basic_state.current, 0.0f);
  EXPECT_EQ(group.bms_basic_state.temperature, 0.0f);
  EXPECT_EQ(group.bms_extend_state.alarm_status_1, 0);
  EXPECT_EQ(group.bms_extend_state.alarm_status_2, 0);
  EXPECT_EQ(group.bms_extend_state.warn_status_1, 0);
  EXPECT_EQ(group.bms_extend_state.warn_status_2, 0);
}

TEST(BmsStateTest, RangerReportsExtendedState) {
  ExpectInjectedExtendedState(
      InjectAndReadExtendedState<RangerInterface, RangerBase>());
}

TEST(BmsStateTest, RangerMiniV2ReportsExtendedState) {
  ExpectInjectedExtendedState(
      InjectAndReadExtendedState<RangerInterface, RangerMiniV2Base>());
}

TEST(BmsStateTest, RangerMiniV1ReportsExtendedState) {
  ExpectInjectedExtendedState(
      InjectAndReadExtendedState<RangerInterface, RangerMiniV1Base>());
}

TEST(BmsStateTest, ScoutV2ReportsExtendedState) {
  ExpectInjectedExtendedState(
      InjectAndReadExtendedState<ScoutInterface, ScoutBaseV2>());
}

TEST(BmsStateTest, BunkerMiniReportsExtendedState) {
  ExpectInjectedExtendedState(
      InjectAndReadExtendedState<BunkerInterface, BunkerMini>());
}
