// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_robot_skills/around_ball_path.hpp>

namespace crane::skills
{
constexpr double TOUCH = 0.09 + 0.0215;
const AroundBallPathConfig CONFIG;

// 静止したボールの周りのどこから始めても、押し込む前の区間はボールに触れない
TEST(AroundBallPath, KeepsClearOfBallFromEveryDirection)
{
  const Point ball(0.3, -0.2);
  for (int kick_deg = 0; kick_deg < 360; kick_deg += 45) {
    const Vector2 kick = getNormVec(deg2rad(static_cast<double>(kick_deg)));
    for (int deg = 0; deg < 360; deg += 5) {
      const Point robot = ball + getNormVec(deg2rad(static_cast<double>(deg))) * 0.5;
      const auto path = planAroundBall(robot, ball, {0.0, 0.0}, kick, 1.0, CONFIG);
      ASSERT_GE(path.vertices.size(), 1u);
      ASSERT_LE(path.vertices.size(), 3u);  // 機体の位置を足して、経路パケットの上限 4 頂点に収まる
      Point from = robot;
      const size_t clear_count = path.vertices.size() - (path.pushing ? 1 : 0);
      for (size_t i = 0; i < clear_count; ++i) {
        const Segment segment{from, path.vertices[i]};
        EXPECT_GT(getClosestPointAndDistance(ball, segment).distance, TOUCH)
          << "kick=" << kick_deg << " robot=" << deg << " segment=" << i;
        from = path.vertices[i];
      }
      // 最後はキック方向へ押し込む
      if (path.pushing) {
        EXPECT_GT((path.vertices.back() - from).normalized().dot(kick), 0.95);
      }
    }
  }
}

TEST(AroundBallPath, KeepsSideWhenDirectlyInFront)
{
  const Vector2 kick(1.0, 0.0);
  for (const double side : {-1.0, 1.0}) {
    for (const double noise : {-0.01, 0.01}) {
      const auto path = planAroundBall({0.5, noise}, {0.0, 0.0}, {0.0, 0.0}, kick, side, CONFIG);
      EXPECT_EQ(path.side, side);
      EXPECT_GT(path.vertices.front().y() * side, 0.0);
    }
  }
}

// 押し込む点は、今の位置ではなく触れる時刻のボールに合わせる
TEST(AroundBallPath, LeadsMovingBall)
{
  const Vector2 kick(1.0, 0.0);
  const auto still = planAroundBall({-0.5, 0.0}, {0.0, 0.0}, {0.0, 0.0}, kick, 1.0, CONFIG);
  const auto moving = planAroundBall({-0.5, 0.0}, {0.0, 0.0}, {0.3, 0.0}, kick, 1.0, CONFIG);
  const double lead = moving.vertices.back().x() - still.vertices.back().x();
  EXPECT_GT(lead, 0.3 * (CONFIG.response_delay + (0.5 - TOUCH) / CONFIG.average_speed));
  EXPECT_LT(lead, 0.3);
}

// 横切るボールの後ろ側を通るとき、まだ手前にいるボールからも間隔を取る
TEST(AroundBallPath, KeepsSideOffsetFromBallThatHasNotMovedYet)
{
  const Vector2 kick(0.0, 1.0);
  const Point robot(0.0, 0.25);
  const auto path = planAroundBall(robot, {0.0, 0.0}, {-0.3, 0.0}, kick, -1.0, CONFIG);
  ASSERT_GE(path.vertices.size(), 2u);
  EXPECT_EQ(path.side, -1.0);  // キック方向に対して右（+x）が、ボールの後ろ側
  const double pass_time = (path.vertices.front() - robot).norm() / CONFIG.average_speed;
  EXPECT_GE(path.vertices.front().x() + 0.3 * pass_time, CONFIG.side_offset - 0.01);
}

TEST(AroundBallPath, AimsBeyondLineToRemoveLateralError)
{
  const auto path = planAroundBall({-0.3, 0.01}, {0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 1.0, CONFIG);
  ASSERT_EQ(path.vertices.size(), 1u);
  EXPECT_LT(path.vertices.front().y(), 0.0);
}
}  // namespace crane::skills
