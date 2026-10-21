#include <limits>
#include "gtest/gtest.h"
#include "go1_standing_controller/pd.hpp"
using namespace go1_standing_controller;
// 实际控制器复用同一运算，覆盖饱和、变化率、无效输入和仿真时间看门狗。
TEST(StandingPd, TorqueAndSlewLimits) {
  EXPECT_DOUBLE_EQ(limited_effort(100, 0, 18, 200, .001), .2);
  EXPECT_DOUBLE_EQ(limited_effort(100, 18, 18, 200, .001), 18);
  EXPECT_DOUBLE_EQ(limited_effort(-100, -18, 18, 200, .001), -18);
  EXPECT_DOUBLE_EQ(limited_effort(std::numeric_limits<double>::quiet_NaN(), 2, 18, 200, .001), 0);
}
TEST(StandingPd, FeedbackAndWatchdog) {
  EXPECT_DOUBLE_EQ(pd_effort(.5, .4, .2, 3, 80, 2), 80*(.5-.4)-2*.2+3);
  EXPECT_TRUE(stale(2, 1, .15)); EXPECT_TRUE(stale(0, 1, .15));
  EXPECT_FALSE(stale(1.1, 1, .15));
}
