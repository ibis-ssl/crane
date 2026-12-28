// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_msg_wrappers/play_situation_wrapper.hpp>
#include <robocup_ssl_msgs/msg/referee.hpp>

namespace crane
{
using crane_msgs::msg::PlaySituation;
using robocup_ssl_msgs::msg::RefereeCommand;

namespace
{
auto getMargin(uint8_t command, int32_t raw_command) -> PenaltyAreaMargin
{
  PlaySituation situation;
  situation.command.value = command;
  situation.referee_raw.command.value = raw_command;
  return getPenaltyAreaMargin(situation);
}
}  // namespace

TEST(PenaltyAreaMargin, StaysNarrowInPlay)
{
  const auto margin = getMargin(PlaySituation::INPLAY, RefereeCommand::FORCE_START);
  EXPECT_DOUBLE_EQ(margin.ours, 0.1);
  EXPECT_DOUBLE_EQ(margin.theirs, 0.1);
}

TEST(PenaltyAreaMargin, ExpandsBothSidesOnStop)
{
  for (const auto command : {PlaySituation::STOP, PlaySituation::STOP_PRE_OUR_DIRECT_FREE}) {
    const auto margin = getMargin(command, RefereeCommand::STOP);
    EXPECT_DOUBLE_EQ(margin.ours, 0.4);
    EXPECT_DOUBLE_EQ(margin.theirs, 0.4);
  }
}

// セットプレー中に広げるのは相手側だけ。自陣側まで広げると守備が前へ出てしまう
TEST(PenaltyAreaMargin, ExpandsOnlyTheirSideInSetPlay)
{
  for (const auto command :
       {PlaySituation::OUR_DIRECT_FREE, PlaySituation::THEIR_DIRECT_FREE,
        PlaySituation::THEIR_BALL_PLACEMENT}) {
    const auto margin = getMargin(command, RefereeCommand::DIRECT_FREE_YELLOW);
    EXPECT_DOUBLE_EQ(margin.ours, 0.1);
    EXPECT_DOUBLE_EQ(margin.theirs, 0.4);
  }
}
}  // namespace crane
