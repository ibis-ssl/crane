// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <crane_msg_wrappers/world_model_wrapper.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace crane
{
class PassLineTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_pass_line");
    wm = std::make_shared<WorldModelWrapper>(*node, false);
    wm->pass_line = Segment{Point(0.0, 0.0), Point(2.0, 0.0)};
  }

  rclcpp::Node::SharedPtr node;
  WorldModelWrapper::SharedPtr wm;
};

TEST_F(PassLineTest, AllowsEverythingWithoutPass)
{
  wm->pass_line.reset();
  EXPECT_TRUE(wm->isClearOfPass(Point(1.0, 1.0), Point(1.0, 0.0)));
}

TEST_F(PassLineTest, RejectsStoppingNearLine)
{
  EXPECT_FALSE(wm->isClearOfPass(Point(1.0, 1.0), Point(1.0, 0.5)));
  EXPECT_TRUE(wm->isClearOfPass(Point(1.0, 1.0), Point(1.5, 0.7)));
}

TEST_F(PassLineTest, RejectsCrossingLineAndItsEnds)
{
  EXPECT_FALSE(wm->isClearOfPass(Point(1.0, 1.0), Point(1.0, -1.0)));
  EXPECT_FALSE(wm->isClearOfPass(Point(-0.3, 1.0), Point(-0.3, -1.0)));
  EXPECT_FALSE(wm->isClearOfPass(Point(2.3, 1.0), Point(2.3, -1.0)));
  EXPECT_TRUE(wm->isClearOfPass(Point(3.0, 1.0), Point(3.0, -1.0)));
}

// 止まる点が離れていて、線と交わらなくても、途中で線の端に近づく動きは認めない
TEST_F(PassLineTest, RejectsGrazingEnds)
{
  EXPECT_FALSE(wm->isClearOfPass(Point(-0.8, 0.1), Point(1.0, 0.7)));
  EXPECT_FALSE(wm->isClearOfPass(Point(2.8, 0.1), Point(1.0, 0.7)));
  EXPECT_TRUE(wm->isClearOfPass(Point(-0.8, 0.7), Point(1.0, 0.7)));

  wm->pass_line = Segment{Point(0.0, 0.0), Point(3.0, 0.0)};
  EXPECT_FALSE(wm->isClearOfPass(Point(0.0, 0.65), Point(4.0, 0.05)));
}

TEST_F(PassLineTest, WaitPointIsOffLineOnOwnSide)
{
  const Point outside(1.0, 0.65);
  EXPECT_EQ(wm->getWaitPointOffPass(outside), outside);
  for (const Point & from : {Point(1.0, 0.2), Point(1.0, -0.2), Point(2.2, 0.1), Point(1.0, 0.0)}) {
    const Point to = wm->getWaitPointOffPass(from);
    EXPECT_TRUE(wm->isClearOfPass(from, to)) << from.transpose();
    EXPECT_GE(from.y() * to.y(), 0.0) << from.transpose();
  }
}

// 線の近くにいるロボットは、自分の側へ離れられる。線の上なら、どちら側へも出られる
TEST_F(PassLineTest, LetsRobotLeaveLine)
{
  EXPECT_TRUE(wm->isClearOfPass(Point(1.0, 0.3), Point(1.0, 1.0)));
  EXPECT_FALSE(wm->isClearOfPass(Point(1.0, 0.3), Point(1.0, -1.0)));
  EXPECT_TRUE(wm->isClearOfPass(Point(1.0, 0.05), Point(1.0, 1.0)));
  EXPECT_TRUE(wm->isClearOfPass(Point(1.0, 0.05), Point(1.0, -1.0)));
}
}  // namespace crane

auto main(int argc, char ** argv) -> int
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
