// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_game_analyzer/attacker_selector.hpp>

namespace crane
{
TEST(AttackerSelectorTest, FirstSelectionTakesTheEarliestRobot)
{
  AttackerSelector selector;
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}}, 0.0), 2);
}

TEST(AttackerSelectorTest, SmallGainNeverSwitches)
{
  AttackerSelector selector;
  selector.select({{1, 1.0}}, 0.0);
  for (double t = 0.0; t < 5.0; t += 0.1) {
    EXPECT_EQ(selector.select({{1, 1.0}, {2, 0.6}}, t), 1);
  }
}

TEST(AttackerSelectorTest, LargeGainSwitchesOnlyAfterItLasts)
{
  AttackerSelector selector;
  selector.select({{1, 2.0}}, 0.0);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}}, 1.00), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}}, 1.05), 1);
  // 差が一度消えたら、数え直す
  EXPECT_EQ(selector.select({{1, 1.1}, {2, 1.0}}, 1.08), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}}, 1.12), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}}, 1.25), 2);
}

// 早いロボットが別のロボットに替わったら、確かめる時間を引き継がない
TEST(AttackerSelectorTest, ConfirmationRestartsWhenChallengerChanges)
{
  AttackerSelector selector;
  selector.select({{1, 2.0}}, 0.0);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.0}, {3, 1.9}}, 1.00), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.9}, {3, 1.0}}, 1.09), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.9}, {3, 1.0}}, 1.12), 1);
  EXPECT_EQ(selector.select({{1, 2.0}, {2, 1.9}, {3, 1.0}}, 1.20), 3);
}

TEST(AttackerSelectorTest, MissingRobotIsReplacedImmediately)
{
  AttackerSelector selector;
  selector.select({{1, 1.0}, {2, 1.4}}, 0.0);
  EXPECT_EQ(selector.select({{2, 1.4}}, 0.01), 2);
  EXPECT_FALSE(selector.select({}, 0.02));
}
}  // namespace crane
