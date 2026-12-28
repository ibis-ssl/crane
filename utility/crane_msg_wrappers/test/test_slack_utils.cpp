// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_msg_wrappers/slack_utils.hpp>
#include <vector>

namespace crane
{
namespace
{
auto makeSlack(uint8_t id, bool reachable, float slack_time = 0.0f) -> crane_msgs::msg::Slack
{
  crane_msgs::msg::Slack slack;
  slack.id = id;
  slack.min.valid = reachable;
  slack.min.slack_time = slack_time;
  return slack;
}
}  // namespace

// 何も設定していないメッセージは「間に合わない」を表す。slack 0 とは読まない。
TEST(SlackUtilsTest, DefaultMessageIsUnreachable)
{
  EXPECT_FALSE(reachableSlack(crane_msgs::msg::Slack()).has_value());
}

TEST(SlackUtilsTest, ReachableSlackOfFindsRobotById)
{
  const std::vector<crane_msgs::msg::Slack> slacks{makeSlack(1, true, 0.4f), makeSlack(2, false)};

  ASSERT_TRUE(reachableSlackOf(slacks, 1).has_value());
  EXPECT_FLOAT_EQ(*reachableSlackOf(slacks, 1), 0.4f);
  EXPECT_FALSE(reachableSlackOf(slacks, 2).has_value());  // 間に合わない
  EXPECT_FALSE(reachableSlackOf(slacks, 3).has_value());  // 記録がない
}

// 間に合わないロボットは、最良の slack の比較に入れない。
TEST(SlackUtilsTest, BestReachableSlackIgnoresUnreachableRobots)
{
  EXPECT_FALSE(bestReachableSlack({}).has_value());
  EXPECT_FALSE(bestReachableSlack({makeSlack(1, false), makeSlack(2, false)}).has_value());

  const auto best =
    bestReachableSlack({makeSlack(1, false), makeSlack(2, true, 0.1f), makeSlack(3, true, 0.7f)});
  ASSERT_TRUE(best.has_value());
  EXPECT_FLOAT_EQ(*best, 0.7f);
}

TEST(SlackUtilsTest, IsOutpacedBy)
{
  // 相手が誰も間に合わなければ競合しない。自分が間に合わなくても同じ
  EXPECT_FALSE(isOutpacedBy(0.2, std::nullopt, 0.3));
  EXPECT_FALSE(isOutpacedBy(std::nullopt, std::nullopt, 0.3));
  // 相手が間に合い、自分が間に合わない
  EXPECT_TRUE(isOutpacedBy(std::nullopt, 0.1, 0.3));
  // 両方間に合う: 相手が margin を超えて早いときだけ
  EXPECT_FALSE(isOutpacedBy(0.2, 0.4, 0.3));
  EXPECT_TRUE(isOutpacedBy(0.2, 0.6, 0.3));
}

}  // namespace crane
