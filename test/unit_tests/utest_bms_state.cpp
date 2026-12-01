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

#include "ugv_sdk/details/robot_base/ranger_base.hpp"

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
