// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <cmath>
#include <crane_local_planner/visibility_graph.hpp>
#include <limits>

namespace crane::visibility_graph
{

TEST(VisibilityGraphTest, DirectPathWithoutObstacles)
{
  VisibilityGraph graph;
  const auto path = graph.plan(Point(0.0, 0.0), Point(2.0, 0.0), {});
  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->size(), 2U);
  EXPECT_NEAR(path->front().x(), 0.0, 1e-9);
  EXPECT_NEAR(path->back().x(), 2.0, 1e-9);
  EXPECT_NEAR(pathLength(*path), 2.0, 1e-9);
}

TEST(VisibilityGraphTest, DetoursAroundCircle)
{
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {Obstacle::makeCircle(Point(1.0, 0.0), 0.3)};
  const auto path = graph.plan(Point(0.0, 0.0), Point(2.0, 0.0), obstacles);
  ASSERT_TRUE(path.has_value());
  EXPECT_GT(path->size(), 2U);
  EXPECT_GT(pathLength(*path), 2.0);
  EXPECT_TRUE(graph.isPathVisible(*path, obstacles));
}

TEST(VisibilityGraphTest, RelativeVelocityCapsuleRequiresDetour)
{
  VisibilityGraph graph;
  const Capsule capsule{Segment(Point(0.8, -0.5), Point(0.8, 0.5)), 0.2};
  const std::vector<Obstacle> obstacles = {Obstacle::makeCapsule(capsule, true)};
  const auto path = graph.plan(Point(0.0, 0.0), Point(2.0, 0.0), obstacles);
  ASSERT_TRUE(path.has_value());
  EXPECT_GT(path->size(), 2U);
  EXPECT_TRUE(graph.isPathVisible(*path, obstacles));
}

TEST(VisibilityGraphTest, PredictedCapsuleUsesRelativeVelocityAndBothRadii)
{
  const auto obstacle = makePredictedRobotObstacle(
    Vector2(1.0, 0.0), 0.09, Point(2.0, 1.0), Vector2(-1.0, 0.5), 0.08, 0.5, 0.03);
  ASSERT_EQ(obstacle.type, Obstacle::Type::CAPSULE);
  EXPECT_TRUE(obstacle.is_dynamic_robot);
  EXPECT_NEAR(obstacle.capsule.segment.first.x(), 2.0, 1e-9);
  EXPECT_NEAR(obstacle.capsule.segment.second.x(), 1.0, 1e-9);
  EXPECT_NEAR(obstacle.capsule.segment.second.y(), 1.25, 1e-9);
  EXPECT_NEAR(obstacle.capsule.radius, 0.20, 1e-9);
}

TEST(VisibilityGraphTest, EscapesToNearestOutsidePointWhenInsideDynamicCapsule)
{
  VisibilityGraph graph;
  const auto capsule =
    Obstacle::makeCapsule(Capsule{Segment(Point(-0.5, 0.0), Point(0.5, 0.0)), 0.2}, true);
  const std::vector<Obstacle> obstacles = {capsule};
  const auto escape = graph.nearestDynamicEscape(Point(0.0, 0.05), obstacles);
  ASSERT_TRUE(escape.has_value());
  EXPECT_GT(capsule.signedDistance(*escape), 0.0);
  EXPECT_NEAR(escape->x(), 0.0, 1e-6);
  EXPECT_GT(escape->y(), 0.2);
}

TEST(VisibilityGraphTest, DoesNotMoveTowardCapsuleWhenAlreadyOutside)
{
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeCapsule(Capsule{Segment(Point(-0.5, 0.0), Point(0.5, 0.0)), 0.2}, true)};
  EXPECT_FALSE(graph.nearestDynamicEscape(Point(0.0, 0.5), obstacles).has_value());
}

TEST(VisibilityGraphTest, ReusesSafePathBeforePeriodicReplan)
{
  EXPECT_EQ(decideReplanAction(true, false, false), ReplanAction::REUSE_RETAINED_PATH);
}

TEST(VisibilityGraphTest, ReplansImmediatelyWhenRetainedPathBecomesUnsafeOrGoalChanges)
{
  EXPECT_EQ(decideReplanAction(false, false, false), ReplanAction::RUN_FULL_REPLAN);
}

TEST(VisibilityGraphTest, ReturnsImmediatelyToDirectPathWhenItBecomesVisible)
{
  EXPECT_EQ(decideReplanAction(true, true, false), ReplanAction::USE_DIRECT_PATH);
}

TEST(VisibilityGraphTest, PeriodicallyReplansAStillSafeDetour)
{
  EXPECT_EQ(decideReplanAction(true, false, true), ReplanAction::RUN_FULL_REPLAN);
}

TEST(VisibilityGraphTest, DetoursPenaltyAreaInFrontOfGoal)
{
  VisibilityGraph graph;
  constexpr double FAR = 20.0;
  const double half_width = 4.7;
  const double half_height = 3.2;

  // フィールド境界
  const std::vector<Obstacle> boundary_obstacles = {
    Obstacle::makeBox(Box(Point(-FAR, half_height), Point(FAR, FAR))),
    Obstacle::makeBox(Box(Point(-FAR, -FAR), Point(FAR, -half_height))),
    Obstacle::makeBox(Box(Point(half_width, -FAR), Point(FAR, FAR))),
    Obstacle::makeBox(Box(Point(-FAR, -FAR), Point(-half_width, FAR))),
  };

  // ゴール裏側（-x方向）を -FAR まで拡張した自陣ペナルティエリア障害物
  // ゴール位置: (-4.5, 0.0), PA前面: -3.5 + 0.1 = -3.4, PA幅: [-1.1, 1.1]
  const Box extended_pa(Point(-FAR, -1.1), Point(-3.4, 1.1));
  auto obstacles = boundary_obstacles;
  obstacles.push_back(Obstacle::makeBox(extended_pa));

  // ペナルティエリアの脇同士を結ぶ経路（(-4.2, 1.5) -> (-4.2, -1.5)）
  const auto path = graph.plan(Point(-4.2, 1.5), Point(-4.2, -1.5), obstacles);
  ASSERT_TRUE(path.has_value());

  // ゴールの後ろ (x < -4.5) を通るノードが一切含まれず、
  // ペナルティエリア前方 (x >= -3.4) を迂回すること
  bool detoured_front = false;
  for (const auto & pt : *path) {
    EXPECT_GE(pt.x(), -4.5);
    if (pt.x() >= -3.4 - 1e-3) {
      detoured_front = true;
    }
  }
  EXPECT_TRUE(detoured_front);
  EXPECT_TRUE(graph.isPathVisible(*path, obstacles));
}

// ---- サブゴール退化（2026-09-20 bag, robot 3）の再発防止 ----

TEST(VisibilityGraphTest, FirstWaypointBeyondSkipsDegenerateProjectionPoint)
{
  // path[1] が現在位置から 1mm の射影点。これを目標にすると終端速度だけが跳ねる
  const std::vector<Point> path{
    Point(0.0, 0.0), Point(0.001, 0.0), Point(0.5, 0.3), Point(1.0, 0.3)};
  const auto choice = firstWaypointBeyond(path, 0.05);
  EXPECT_EQ(choice.index, 2U);
  EXPECT_NEAR(choice.arc_length, 0.001 + std::hypot(0.499, 0.3), 1e-9);
}

TEST(VisibilityGraphTest, FirstWaypointBeyondKeepsSufficientlyFarFirstWaypoint)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(0.2, 0.0), Point(1.0, 0.0)};
  const auto choice = firstWaypointBeyond(path, 0.05);
  EXPECT_EQ(choice.index, 1U);
  EXPECT_NEAR(choice.arc_length, 0.2, 1e-9);
}

TEST(VisibilityGraphTest, FirstWaypointBeyondFallsBackToGoalOnShortPath)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(0.01, 0.0), Point(0.02, 0.0)};
  const auto choice = firstWaypointBeyond(path, 0.05);
  EXPECT_EQ(choice.index, 2U);
  EXPECT_NEAR(choice.arc_length, 0.02, 1e-9);

  const std::vector<Point> single{Point(0.0, 0.0)};
  EXPECT_EQ(firstWaypointBeyond(single, 0.05).index, 0U);
  EXPECT_EQ(firstWaypointBeyond({}, 0.05).index, 0U);
}

TEST(VisibilityGraphTest, PlanFromInsideCapsuleYieldsMillimetreSecondWaypoint)
{
  // plan() は始点を障害物の外へ押し出し、元の始点を先頭に残す。1mm 食い込んだ始点からは
  // path[1] が 2mm 先の点になる。この退化を firstWaypointBeyond が読み飛ばせること。
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeCapsule(Capsule{Segment(Point(0.8, -0.5), Point(0.8, 0.5)), 0.2}, true)};
  const auto path = graph.plan(Point(0.601, 0.0), Point(2.0, 0.0), obstacles);
  ASSERT_TRUE(path.has_value());
  ASSERT_GE(path->size(), 3U);
  EXPECT_LT(((*path)[1] - (*path)[0]).norm(), 0.01);
  EXPECT_GE(firstWaypointBeyond(*path, 0.05).index, 2U);
}

TEST(VisibilityGraphTest, TrimPathFromCurrentInsertsProjectionAndDropsPassedWaypoints)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0), Point(1.0, 1.0)};
  const auto trimmed = trimPathFromCurrent(Point(0.5, 0.1), path);
  ASSERT_EQ(trimmed.size(), 4U);
  EXPECT_NEAR(trimmed[0].x(), 0.5, 1e-9);
  EXPECT_NEAR(trimmed[1].x(), 0.5, 1e-9);
  EXPECT_NEAR(trimmed[1].y(), 0.0, 1e-9);
  EXPECT_NEAR(trimmed[2].x(), 1.0, 1e-9);
  EXPECT_NEAR(trimmed[3].y(), 1.0, 1e-9);

  // 経路上にいるときは射影点を挿入しない
  const auto on_path = trimPathFromCurrent(Point(0.5, 0.0), path);
  ASSERT_EQ(on_path.size(), 3U);
  EXPECT_NEAR(on_path[1].x(), 1.0, 1e-9);

  EXPECT_TRUE(trimPathFromCurrent(Point(0.0, 0.0), {Point(0.0, 0.0)}).empty());
}

TEST(VisibilityGraphTest, IsLeadingStubDetectsProjectionBehindRobot)
{
  // 2026-12-19 の実機ログ: 機体 (0.91, 0.59)、頂点 1 は背後の (0.96, 0.61)、
  // 頂点 2 は角 (0.74, 0.40)
  EXPECT_TRUE(isLeadingStub({Point(0.91, 0.59), Point(0.96, 0.61), Point(0.74, 0.40)}));
  // 過去の始点が背後へ連なる場合（機体 (0.47,-0.50)、背後に 2 点、その先が角 (0.74, 0.40)）。
  // 先頭の頂点 1 から順に突起と判定され、除いた後も次の頂点 1 が突起と判定される
  const std::vector<Point> trail{
    Point(0.47, -0.50), Point(0.45, -0.54), Point(0.42, -0.59), Point(0.74, 0.40)};
  EXPECT_TRUE(isLeadingStub(trail));
  // 2026-12-19 の走行で出た、約 0.25 m 背後まで連なる足跡（4 点）。先頭の頂点 1 から順に突起
  const std::vector<Point> long_trail{Point(0.54, -0.40), Point(0.51, -0.46), Point(0.47, -0.51),
                                      Point(0.44, -0.56), Point(0.74, 0.40),  Point(1.0, 0.65)};
  EXPECT_TRUE(isLeadingStub(long_trail));
  EXPECT_TRUE(
    isLeadingStub({long_trail[0], long_trail[2], long_trail[3], long_trail[4], long_trail[5]}));
  EXPECT_TRUE(isLeadingStub({long_trail[0], long_trail[3], long_trail[4], long_trail[5]}));
  EXPECT_FALSE(isLeadingStub({long_trail[0], long_trail[4], long_trail[5]}));
  EXPECT_TRUE(isLeadingStub({trail[0], trail[2], trail[3]}));
  EXPECT_FALSE(isLeadingStub({trail[0], trail[3]}));
  // 進行方向にある通常の頂点 1 は突起ではない
  EXPECT_FALSE(isLeadingStub({Point(0.0, 0.0), Point(0.1, 0.0), Point(1.0, 0.0)}));
  // 直角に折れる（内積 0）角は突起としない
  EXPECT_FALSE(isLeadingStub({Point(0.0, 0.0), Point(0.1, 0.0), Point(0.1, 1.0)}));
  // 十分離れた頂点が逆向きに折れる場合（折り返し経路）は突起ではない
  EXPECT_FALSE(isLeadingStub({Point(0.0, 0.0), Point(1.5, 0.0), Point(0.0, 0.13)}));
}

TEST(VisibilityGraphTest, RemoveProjectionPointDropsOnlySyntheticVertex)
{
  using crane::visibility_graph::removeProjectionPoint;
  using crane::visibility_graph::trimPathFromCurrent;
  const std::vector<Point> original{Point(0.74, 0.31), Point(0.74, 0.40), Point(1.0, 0.65)};
  // 機体が経路から少しずれて進むと射影点が頂点 1 に入る。これは本物の頂点ではない
  const auto trimmed = trimPathFromCurrent(Point(0.75, 0.34), original);
  ASSERT_EQ(trimmed.size(), 4u);
  const auto stored = removeProjectionPoint(trimmed, original);
  ASSERT_EQ(stored.size(), 3u);
  EXPECT_NEAR(stored[1].x(), 0.74, 1e-9);
  EXPECT_NEAR(stored[1].y(), 0.40, 1e-9);
  // 本物の頂点が頂点 1 のとき（射影点なし）は何も除かない
  const std::vector<Point> no_projection{Point(0.74, 0.31), Point(0.74, 0.40), Point(1.0, 0.65)};
  EXPECT_EQ(removeProjectionPoint(no_projection, original).size(), 3u);
}

TEST(VisibilityGraphTest, StoredPathDoesNotAccumulateProjectionPoints)
{
  using crane::visibility_graph::removeProjectionPoint;
  using crane::visibility_graph::trimPathFromCurrent;
  // 機体が経路上を前後しても、保存経路へ射影点・過去の始点が積み重ならない
  std::vector<Point> stored{Point(0.74, 0.31), Point(0.74, 0.40), Point(1.0, 0.65)};
  const std::vector<Point> positions{
    Point(0.75, 0.34), Point(0.75, 0.33), Point(0.75, 0.34), Point(0.76, 0.35), Point(0.75, 0.34)};
  for (const auto & pos : positions) {
    auto retained = trimPathFromCurrent(pos, stored);
    retained.front() = pos;
    stored = removeProjectionPoint(retained, stored);
    EXPECT_LE(stored.size(), 3u);
    EXPECT_NEAR(stored[1].y(), 0.40, 1e-9);
  }
}

TEST(VisibilityGraphTest, DistanceToPathUsesNearestClampedSegment)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0), Point(1.0, 1.0)};
  // 2 区間目のほうが近い
  EXPECT_NEAR(distanceToPath(Point(1.2, 0.5), path), 0.2, 1e-9);
  // 区間の延長上ではなく端点までの距離
  EXPECT_NEAR(distanceToPath(Point(-0.3, 0.4), path), 0.5, 1e-9);
  // 2 点未満の経路は無限大
  EXPECT_TRUE(std::isinf(distanceToPath(Point(0.0, 0.0), {Point(0.0, 0.0)})));
}

TEST(VisibilityGraphTest, PointAtDistanceClampsToGoal)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0), Point(1.0, 1.0)};
  EXPECT_NEAR(pointAtDistance(path, 0.5).x(), 0.5, 1e-9);
  EXPECT_NEAR(pointAtDistance(path, 1.5).y(), 0.5, 1e-9);
  EXPECT_NEAR(pointAtDistance(path, 5.0).y(), 1.0, 1e-9);
  EXPECT_NEAR(pointAtDistance({}, 1.0).norm(), 0.0, 1e-9);
}

// ---- 退避判定は自機速度で膨らんだカプセルに反応しない ----

TEST(VisibilityGraphTest, MakeCapsuleDefaultsEscapeShapeToPlanningShape)
{
  const Capsule capsule{Segment(Point(-0.5, 0.0), Point(0.5, 0.0)), 0.2};
  const auto obstacle = Obstacle::makeCapsule(capsule, true);
  EXPECT_NEAR((obstacle.escape_capsule.segment.first - capsule.segment.first).norm(), 0.0, 1e-9);
  EXPECT_NEAR((obstacle.escape_capsule.segment.second - capsule.segment.second).norm(), 0.0, 1e-9);
  EXPECT_NEAR(obstacle.escape_capsule.radius, capsule.radius, 1e-9);
}

TEST(VisibilityGraphTest, EscapeShapeIgnoresEgoVelocity)
{
  // 自機 1 m/s で静止ロボットへ接近。経路計画用カプセルは自機側へ 0.5 m 伸びるが、
  // 退避判定用の形状は伸びない
  const auto obstacle = makePredictedRobotObstacle(
    Vector2(1.0, 0.0), 0.09, Point(0.5, 0.0), Vector2::Zero(), 0.09, 0.5, 0.03);
  EXPECT_NEAR(obstacle.capsule.segment.second.x(), 0.0, 1e-9);
  EXPECT_NEAR(obstacle.escape_capsule.segment.second.x(), 0.5, 1e-9);
  EXPECT_NEAR(obstacle.escape_capsule.radius, 0.21, 1e-9);

  VisibilityGraph graph;
  // 経路計画上は食い込み（迂回経路が必要）のまま
  EXPECT_LT(obstacle.signedDistance(Point(0.0, 0.0)), 0.0);
  // しかし退避はしない
  EXPECT_FALSE(graph.nearestDynamicEscape(Point(0.0, 0.0), {obstacle}).has_value());
}

TEST(VisibilityGraphTest, EscapeStillFiresWhenOtherRobotChargesAtUs)
{
  const auto obstacle = makePredictedRobotObstacle(
    Vector2::Zero(), 0.09, Point(0.5, 0.0), Vector2(-1.0, 0.0), 0.09, 0.5, 0.03);
  VisibilityGraph graph;
  const auto escape = graph.nearestDynamicEscape(Point(0.0, 0.05), {obstacle});
  ASSERT_TRUE(escape.has_value());
  EXPECT_GT(Obstacle::makeCapsule(obstacle.escape_capsule, true).signedDistance(*escape), 0.0);
}

TEST(VisibilityGraphTest, EscapeFiresOnActualFootprintOverlap)
{
  const auto obstacle = makePredictedRobotObstacle(
    Vector2(1.0, 0.0), 0.09, Point(0.5, 0.0), Vector2::Zero(), 0.09, 0.5, 0.03);
  VisibilityGraph graph;
  const auto escape = graph.nearestDynamicEscape(Point(0.4, 0.0), {obstacle});
  ASSERT_TRUE(escape.has_value());
  EXPECT_LT(escape->x(), 0.4);
  EXPECT_GE(Obstacle::makeCapsule(obstacle.escape_capsule, true).signedDistance(*escape), 0.0);
}

TEST(VisibilityGraphTest, EscapeReleaseMarginKeepsEscapingUntilClear)
{
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeCapsule(Capsule{Segment(Point(-0.5, 0.0), Point(0.5, 0.0)), 0.2}, true)};
  const Point just_outside(0.0, 0.21);
  EXPECT_FALSE(graph.nearestDynamicEscape(just_outside, obstacles).has_value());
  const auto escape = graph.nearestDynamicEscape(just_outside, obstacles, 0.03);
  ASSERT_TRUE(escape.has_value());
  EXPECT_NEAR(escape->x(), 0.0, 1e-6);
  EXPECT_GT(escape->y(), 0.23);
}

TEST(VisibilityGraphTest, EscapeClearanceLeavesRoomBeyondReleaseMargin)
{
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeCapsule(Capsule{Segment(Point(-0.5, 0.0), Point(0.5, 0.0)), 0.2}, true)};
  // 退避中（解除余裕 0.03）に境界から 0.01 外側にいる。退避先が解除線 0.23 とほぼ同じ距離だと
  // 到達許容誤差（CM4 は 0.01）の内側で止まった機体が解除線を越えられず、退避が固着する
  const auto escape = graph.nearestDynamicEscape(Point(0.0, 0.21), obstacles, 0.03, 0.06);
  ASSERT_TRUE(escape.has_value());
  EXPECT_NEAR(escape->x(), 0.0, 1e-6);
  EXPECT_GE(escape->y(), 0.2 + 0.03 + 0.01 + 0.02);
  // escape_clearance を解除余裕より小さく渡しても、解除余裕の外側までは出す
  const auto minimal = graph.nearestDynamicEscape(Point(0.0, 0.21), obstacles, 0.03, 0.0);
  ASSERT_TRUE(minimal.has_value());
  EXPECT_GT(minimal->y(), 0.23);
}

TEST(VisibilityGraphTest, SelectSubgoalUsesLookaheadWhenVisible)
{
  VisibilityGraph graph;
  const std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0)};
  const auto choice = selectSubgoal(graph, path.front(), path, {}, 0.3, 0.05);
  EXPECT_EQ(choice.mode, SubgoalMode::LOOKAHEAD);
  EXPECT_NEAR(choice.point.x(), 0.3, 1e-9);
  EXPECT_NEAR(choice.point.y(), 0.0, 1e-9);
  EXPECT_NEAR(choice.arc_length, 0.3, 1e-9);
}

TEST(VisibilityGraphTest, SelectSubgoalSkipsDegenerateWaypointWhenNextIsVisible)
{
  VisibilityGraph graph;
  // 円は先読み点への弦だけを遮り、1mm 先の path[1] を飛ばした path[2] への弦は遮らない
  const std::vector<Obstacle> obstacles = {Obstacle::makeCircle(Point(0.4, 0.13), 0.05)};
  const std::vector<Point> path{
    Point(0.0, 0.0), Point(0.001, 0.0), Point(0.5, 0.3), Point(1.0, 0.3)};
  ASSERT_TRUE(graph.isPathVisible(path, obstacles));
  ASSERT_FALSE(graph.isPathVisible({path.front(), pointAtDistance(path, 0.8)}, obstacles));
  const auto choice = selectSubgoal(graph, path.front(), path, obstacles, 0.8, 0.05);
  EXPECT_EQ(choice.mode, SubgoalMode::WAYPOINT_SKIP);
  EXPECT_NEAR(choice.point.x(), 0.5, 1e-9);
  EXPECT_NEAR(choice.point.y(), 0.3, 1e-9);
  EXPECT_NEAR(choice.arc_length, 0.001 + std::hypot(0.499, 0.3), 1e-9);
  EXPECT_TRUE(graph.isPathVisible({path.front(), choice.point}, obstacles));
}

TEST(VisibilityGraphTest, SelectSubgoalDoesNotCutBoxCornerWhenSkippingProjectionPoint)
{
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeBox(Box(Point(0.0, 0.0), Point(1.0, 1.0)))};
  // 箱の左側 (x<0) にいて、保持経路（箱の上辺 y=1.01 沿い）から 3cm 横にずれている。
  // path[1] は射影点。これを飛ばして path[2] へ直接向かうと弦が箱の角 (0,1) を切る
  const Point current(-0.04, 0.98);
  const std::vector<Point> path{current, Point(-0.04, 1.01), Point(1.01, 1.01), Point(1.5, 0.5)};
  ASSERT_TRUE(graph.isPathVisible(path, obstacles));
  ASSERT_FALSE(graph.isPathVisible({current, path[2]}, obstacles));
  const auto choice = selectSubgoal(graph, current, path, obstacles, 0.3, 0.05);
  EXPECT_EQ(choice.mode, SubgoalMode::PATH_POINT);
  EXPECT_NEAR(choice.arc_length, 0.05, 1e-9);
  EXPECT_NEAR(choice.point.x(), -0.02, 1e-9);
  EXPECT_NEAR(choice.point.y(), 1.01, 1e-9);
  EXPECT_TRUE(graph.isPathVisible({current, choice.point}, obstacles));
}

TEST(VisibilityGraphTest, TrimPathFromCurrentAdvancesPastCornerWhenOvershooting)
{
  const std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0), Point(1.0, 1.0)};
  // 角 (1.0, 0.0) の外側にふくらんだ位置 (1.05, -0.05) は区間1・区間2の
  // どちらにも等距離 (1.0, 0.0) に射影される。後ろの区間を優先することで
  // 通過済み頂点 (1.0, 0.0) の重複残留を防ぐ。
  const auto trimmed = trimPathFromCurrent(Point(1.05, -0.05), path);
  ASSERT_EQ(trimmed.size(), 3U);
  EXPECT_NEAR(trimmed[0].x(), 1.05, 1e-9);
  EXPECT_NEAR(trimmed[1].x(), 1.0, 1e-9);
  EXPECT_NEAR(trimmed[1].y(), 0.0, 1e-9);
  EXPECT_NEAR(trimmed[2].x(), 1.0, 1e-9);
  EXPECT_NEAR(trimmed[2].y(), 1.0, 1e-9);
}

TEST(VisibilityGraphTest, ComputeCornerLimitedSpeedSlowsBeforeSharpCorner)
{
  // 直線経路では制限なし
  const std::vector<Point> straight{Point(0.0, 0.0), Point(1.0, 0.0), Point(2.0, 0.0)};
  EXPECT_NEAR(computeCornerLimitedSpeed(straight, 0.3, 1.2, 1.3, 0.10, 5.0), 5.0, 1e-9);

  // 90度角の手前 0.3m（頂点まで残り 0.7m）での速度上限
  const std::vector<Point> corner_90{Point(0.0, 0.0), Point(1.0, 0.0), Point(1.0, 1.0)};
  const double limited_far = computeCornerLimitedSpeed(corner_90, 0.3, 1.2, 1.3, 0.10, 5.0);
  const double limited_near = computeCornerLimitedSpeed(corner_90, 0.9, 1.2, 1.3, 0.10, 5.0);
  EXPECT_LT(limited_far, 5.0);
  EXPECT_LT(limited_near, limited_far);
  EXPECT_GT(limited_near, 0.3);

  // 175度折り返しでは頂点速度 0 扱い
  const std::vector<Point> hairpin{Point(0.0, 0.0), Point(1.0, 0.0), Point(0.0, 0.05)};
  const double hairpin_at_corner = computeCornerLimitedSpeed(hairpin, 1.0, 1.2, 1.3, 0.10, 5.0);
  EXPECT_NEAR(hairpin_at_corner, 0.0, 0.05);
}

TEST(VisibilityGraphTest, AppendLookaheadVerticesExtendsPathAndLimitsCornerSpeed)
{
  const VisibilityGraph graph;
  const std::vector<Obstacle> no_obstacles;

  // 先読みなし: 経路は変わらない（単一目標の挙動を保つ）
  std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0)};
  appendLookaheadVertices(graph, path, {}, no_obstacles, 0.05);
  EXPECT_EQ(path.size(), 2U);

  // 先読みあり: 目標の後ろへ足す。直線なら制限なし、鋭い角なら目標手前で減速する
  std::vector<Point> straight{Point(0.0, 0.0), Point(1.0, 0.0)};
  appendLookaheadVertices(graph, straight, {Point(2.0, 0.0)}, no_obstacles, 0.05);
  ASSERT_EQ(straight.size(), 3U);
  EXPECT_NEAR(computeCornerLimitedSpeed(straight, 0.5, 1.2, 1.3, 0.10, 5.0), 5.0, 1e-9);

  std::vector<Point> corner{Point(0.0, 0.0), Point(1.0, 0.0)};
  appendLookaheadVertices(graph, corner, {Point(0.2, 0.55)}, no_obstacles, 0.05);
  ASSERT_EQ(corner.size(), 3U);
  EXPECT_LT(computeCornerLimitedSpeed(corner, 0.5, 1.2, 1.3, 0.10, 5.0), 5.0);
}

TEST(VisibilityGraphTest, AppendLookaheadVerticesSkipsShortSegmentsAndStopsAtBlockedView)
{
  const VisibilityGraph graph;
  const std::vector<Obstacle> no_obstacles;

  // 5 cm 未満の区間になる点は足さない（経路パケットで無効になるため）
  std::vector<Point> path{Point(0.0, 0.0), Point(1.0, 0.0)};
  appendLookaheadVertices(graph, path, {Point(1.02, 0.0), Point(2.0, 0.0)}, no_obstacles, 0.05);
  ASSERT_EQ(path.size(), 3U);
  EXPECT_NEAR(path.back().x(), 2.0, 1e-9);

  // 2 頂点に満たない経路には足さない
  std::vector<Point> single{Point(0.0, 0.0)};
  appendLookaheadVertices(graph, single, {Point(1.0, 0.0)}, no_obstacles, 0.05);
  EXPECT_EQ(single.size(), 1U);
}

TEST(VisibilityGraphTest, GenerationIgnoresProjectionKeptByVisibility)
{
  // 実機 bag（fast_on1）の頂点列: 機体の真横の射影点 (0.74, y) が頂点 1 に残る
  const Point corner(0.74, 0.40);
  const Point goal(1.0, 0.65);
  std::vector<Point> previous;
  int advances = 0;
  for (double y : {0.07, 0.11, 0.13, 0.19, 0.22, 0.25, 0.29}) {
    const std::vector<Point> tx{Point(0.76, y), Point(0.74, y), corner, goal};
    const auto g = generationVertices(tx, true);
    ASSERT_EQ(g.size(), 1U);
    if (shouldAdvanceGeneration(g, previous)) {
      ++advances;
    }
    previous = g;
  }
  EXPECT_EQ(advances, 1);  // 初回（直線→迂回）のみ

  // 射影点を除いた形でも、機体近傍 (5cm 以内) の頂点 1 でも結果は同じ
  EXPECT_EQ(
    generationVertices({Point(0.75, 0.27), Point(0.74, 0.27), corner, goal}, false).size(), 1U);
  EXPECT_FALSE(shouldAdvanceGeneration(
    generationVertices({Point(0.75, 0.27), Point(0.74, 0.27), corner, goal}, false),
    generationVertices({Point(0.74, 0.25), corner, goal}, false)));
}

TEST(VisibilityGraphTest, GenerationAdvancesWhenRealVertexMoves)
{
  const std::vector<Point> prev{Point(0.74, 0.40)};
  // 本物の頂点が 2cm 以上動いたら進める（射影点の有無に依らない）
  EXPECT_TRUE(shouldAdvanceGeneration(
    generationVertices(
      {Point(0.77, 0.38), Point(0.74, 0.38), Point(0.77, 0.40), Point(1.0, 0.65)}, true),
    prev));
  // 同じ頂点なら進めない。先頭通過による除去・終点側の追加は許容
  EXPECT_FALSE(shouldAdvanceGeneration(prev, prev));
  EXPECT_FALSE(shouldAdvanceGeneration({}, prev));
  // 直線→迂回は進める
  EXPECT_TRUE(shouldAdvanceGeneration(prev, {}));
  // 本物の頂点は頂点 1 でも射影扱いにしない（フラグなし・機体から遠い）
  EXPECT_EQ(
    generationVertices({Point(0.5, -0.65), Point(0.74, 0.40), Point(1.0, 0.65)}, false).size(), 1U);
}

TEST(VisibilityGraphTest, DecelerationNeverExceedsWhatMainAllows)
{
  EXPECT_DOUBLE_EQ(achievableDeceleration(4.0, 5.0), 4.0);  // 通常値では計画減速度のまま
  EXPECT_DOUBLE_EQ(achievableDeceleration(4.0, 3.5), 3.5);  // スキルが上限を下げたとき
  EXPECT_DOUBLE_EQ(achievableDeceleration(4.0, 1.0), 3.0);  // Main は 3.0 未満を 3.0 に置き換える
  EXPECT_DOUBLE_EQ(achievableDeceleration(1.2, 1.0), 1.2);
}

TEST(VisibilityGraphTest, ProjectionRemovalCanBreakVisibility)
{
  // 射影点経由では見通せるが、射影点を削って機体から次の頂点へ短絡すると障害物に当たる経路。
  // 保持経路の保存では、この場合に射影点を削ってはならない（planner の storeRetained が判定する）
  VisibilityGraph graph;
  const std::vector<Obstacle> obstacles = {Obstacle::makeCircle(Point(0.0, 0.0), 0.3)};
  const std::vector<Point> original{Point(-0.4, 0.8), Point(0.5, 0.0), Point(1.0, 0.0)};
  const std::vector<Point> trimmed{
    Point(-0.4, 0.5), Point(0.0, 0.5), Point(0.5, 0.0), Point(1.0, 0.0)};
  EXPECT_TRUE(graph.isPathVisible(trimmed, obstacles));
  const auto removed = removeProjectionPoint(trimmed, original);
  ASSERT_EQ(removed.size(), 3U);
  EXPECT_FALSE(graph.isPathVisible({removed[0], removed[1]}, obstacles));
}

TEST(FieldBoundaryTest, GoalOutsideFieldStillHasPath)
{
  // 境界の障害物は x = 5 から外側。目標は場外の x = 8
  constexpr double HALF_WIDTH = 5.0;
  constexpr double HALF_HEIGHT = 4.0;
  const std::vector<Obstacle> obstacles = {
    Obstacle::makeBox(Box(Point(HALF_WIDTH, -20.0), Point(20.0, 20.0)))};
  VisibilityGraph graph;

  // 境界ちょうどに丸めると、接触を交差とみなすので経路が見つからない
  EXPECT_FALSE(graph.plan(Point(0.0, 0.0), Point(HALF_WIDTH, 0.0), obstacles).has_value());

  const Point goal = clampInsideFieldBoundary(Point(8.0, 0.0), HALF_WIDTH, HALF_HEIGHT);
  const auto path = graph.plan(Point(0.0, 0.0), goal, obstacles);
  ASSERT_TRUE(path.has_value());
  EXPECT_NEAR(path->back().x(), HALF_WIDTH, 0.01);
}

constexpr double CRASH_DECELERATION = 3.0;
const Vector2 CRASH_VELOCITY(2.0, 0.0);

TEST(CrashAvoidanceTest, NoLimitWhenFarOrMovingAway)
{
  const CrashAvoidanceConfig config;
  const Point origin(0.0, 0.0);
  const Vector2 still = Vector2::Zero();
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      origin, Vector2(1, 0), CRASH_VELOCITY, Point(6.0, 0.0), still, 5.0, CRASH_DECELERATION,
      config),
    5.0);
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      origin, Vector2(-1, 0), CRASH_VELOCITY, Point(0.4, 0.0), still, 5.0, CRASH_DECELERATION,
      config),
    5.0);
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      origin, Vector2::Zero(), CRASH_VELOCITY, Point(0.4, 0.0), still, 5.0, CRASH_DECELERATION,
      config),
    5.0);
}

TEST(CrashAvoidanceTest, LimitsApproachComponentNearEnemy)
{
  const CrashAvoidanceConfig config;
  const Point origin(0.0, 0.0);
  const Point enemy(0.4, 0.0);
  const Vector2 still = Vector2::Zero();
  // 正面: 許す接近速度 1.5 - 0.3 = 1.2 m/s がそのまま上限になる
  EXPECT_NEAR(
    crashAvoidanceSpeedLimit(
      origin, Vector2(1, 0), CRASH_VELOCITY, enemy, still, 5.0, CRASH_DECELERATION, config),
    1.2, 1e-9);
  // 斜め 30 度: 敵へ向かう成分だけを制限するので、上限は 1/cos 倍
  const Vector2 oblique(std::cos(M_PI / 6), std::sin(M_PI / 6));
  EXPECT_NEAR(
    crashAvoidanceSpeedLimit(
      origin, oblique, CRASH_VELOCITY, enemy, still, 5.0, CRASH_DECELERATION, config),
    1.2 / std::cos(M_PI / 6), 1e-9);
  // もともと遅ければ制限しない
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      origin, Vector2(1, 0), CRASH_VELOCITY, enemy, still, 1.0, CRASH_DECELERATION, config),
    1.0);
}

TEST(CrashAvoidanceTest, KeepsMinimumApproachWhenEnemyRushes)
{
  const CrashAvoidanceConfig config;
  // 敵が 3 m/s で迫る: 引き算では負になるが、敵へ向かう成分は下限まで許す
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 0), CRASH_VELOCITY, Point(0.4, 0.0), Vector2(-3.0, 0.0), 5.0,
      CRASH_DECELERATION, config),
    config.min_approach_speed);
}

TEST(CrashAvoidanceTest, LimitIsContinuousAcrossPerpendicular)
{
  const CrashAvoidanceConfig config;
  // 敵のほぼ真横を通る向き。敵が速く迫っていても、直角の前後で上限が跳ばない
  for (const double angle : {M_PI_2 - 0.02, M_PI_2 + 0.02}) {
    EXPECT_DOUBLE_EQ(
      crashAvoidanceSpeedLimit(
        Point(0.0, 0.0), Vector2(std::cos(angle), std::sin(angle)), CRASH_VELOCITY, Point(0.4, 0.0),
        Vector2(-3.0, 0.0), 5.0, CRASH_DECELERATION, config),
      5.0);
  }
}

TEST(StaticObstacleTest, HoldingInsideStaticObstacleIsDetectedAndEscapes)
{
  const Point robot(0.1, 0.0);
  const std::vector<Obstacle> ball = {Obstacle::makeCircle(Point(0.0, 0.0), 0.5)};
  EXPECT_TRUE(isInsideStaticObstacle(robot, ball));
  EXPECT_FALSE(isInsideStaticObstacle(Point(0.6, 0.0), ball));

  // 目標が現在位置と同じでも、経路探索は外へ出る経路を返す
  VisibilityGraph graph;
  const auto path = graph.plan(robot, robot, ball);
  ASSERT_TRUE(path.has_value());
  EXPECT_GT(path->back().x(), 0.5);

  // 移動ロボットは専用の退避判定が扱うので、対象にしない
  const std::vector<Obstacle> other = {
    Obstacle::makeCapsule(Capsule{Segment(Point(0.0, 0.0), Point(0.0, 0.0)), 0.5}, true)};
  EXPECT_FALSE(isInsideStaticObstacle(robot, other));
}

TEST(CrashAvoidanceTest, SlowsDownInTimeForEnemyAhead)
{
  const CrashAvoidanceConfig config;
  const double contact_speed = config.speed_limit - config.safety_margin;
  // 止まっている敵と、向かってくる敵
  for (const double enemy_approach : {0.0, 0.8}) {
    for (const double distance : {1.0, 1.5, 2.0}) {
      const double limit = crashAvoidanceSpeedLimit(
        Point(0.0, 0.0), Vector2(1, 0), CRASH_VELOCITY, Point(distance, 0.0),
        Vector2(-enemy_approach, 0.0), 5.0, CRASH_DECELERATION, config);
      // 遅れのあいだ進んでから減速すると、接触する距離でちょうど許す接近速度になる
      const double approach = limit + enemy_approach;
      const double needed =
        approach * config.reaction_time +
        (approach * approach - contact_speed * contact_speed) / (2.0 * CRASH_DECELERATION);
      EXPECT_NEAR(needed, distance - config.contact_distance, 1e-6);
    }
  }
}

TEST(CrashAvoidanceTest, DoesNotSlowDownForEnemyPassingClear)
{
  const CrashAvoidanceConfig config;
  const auto limit = [&config](double lateral, const Vector2 & enemy_velocity) {
    return crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 0), CRASH_VELOCITY, Point(1.0, lateral), enemy_velocity, 5.0,
      CRASH_DECELERATION, config);
  };
  const Vector2 oncoming(-3.0, 0.0);
  // 横に 0.5 m 離れてすれ違う敵では減速しない。同じ速さでも正面なら減速する
  EXPECT_DOUBLE_EQ(limit(0.5, oncoming), 5.0);
  EXPECT_LT(limit(0.0, oncoming), 1.0);
  // 今は横にいても、進路へ入ってくる敵では減速する
  EXPECT_LT(limit(0.5, Vector2(0.0, -1.0)), 3.0);
  // 境目で上限が跳ばない
  for (const double lateral : {config.collision_distance, config.clear_distance}) {
    EXPECT_NEAR(limit(lateral - 1e-6, oncoming), limit(lateral + 1e-6, oncoming), 1e-3);
  }
}

TEST(CrashAvoidanceTest, KeepsLimitWhenAnySpeedLeadsToCollision)
{
  const CrashAvoidanceConfig config;
  // 正面の敵をよける向きへ変えた直後。まだ前へ 3 m/s で進んでいる
  EXPECT_LT(
    crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 1), Vector2(3.0, 0.0), Point(0.8, 0.0), Vector2::Zero(), 5.0,
      CRASH_DECELERATION, config),
    3.0);
  // ゆっくり進んでいて、横切る敵と出会う。速く走る前提で見ると、すれ違う敵に見える
  EXPECT_LT(
    crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 0), Vector2(0.25, 0.0), Point(0.3, 1.1), Vector2(0.0, -1.5), 5.0,
      CRASH_DECELERATION, config),
    3.5);
  // 前の敵が同じ速さで離れていく。加速すると追いつく
  EXPECT_LT(
    crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 0), Vector2(1.2, 0.0), Point(0.55, 0.0), Vector2(1.2, 0.0), 5.0,
      CRASH_DECELERATION, config),
    3.0);
  // 速度が分からなくても、上限は有限の値になる
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(
    crashAvoidanceSpeedLimit(
      Point(0.0, 0.0), Vector2(1, 0), Vector2(nan, nan), Point(0.4, 0.0), Vector2::Zero(), 5.0,
      CRASH_DECELERATION, config),
    config.speed_limit - config.safety_margin);
}

TEST(BoxApproachTest, RobotStopsBeforeTheBox)
{
  const Box box(Point(3.4, -1.1), Point(20.0, 1.1));
  constexpr double DECELERATION = 4.0;
  constexpr double LAG = 0.2;
  const Point position(2.4, 0.2);
  const Vector2 heading = Vector2(3.0, 0.5).normalized();
  const double limit = boxApproachSpeedLimit(position, heading * 3.0, box, DECELERATION, LAG, 5.0);
  EXPECT_LT(limit, 3.0);
  // 遅れのあいだ進んでから減速しても、面までの 1.0 m に収まる
  const double normal_speed = limit * heading.x();
  EXPECT_NEAR(normal_speed * LAG + normal_speed * normal_speed / (2.0 * DECELERATION), 1.0, 1e-6);
}

TEST(BoxApproachTest, DoesNotLimitMotionThatMissesTheBox)
{
  const Box box(Point(3.4, -1.1), Point(20.0, 1.1));
  // 面に沿う、離れる、横を通り過ぎる、止まっている、すでに中にいる
  EXPECT_EQ(boxApproachSpeedLimit(Point(3.3, 0.0), Vector2(0.0, 2.0), box, 4.0, 0.2, 5.0), 5.0);
  EXPECT_EQ(boxApproachSpeedLimit(Point(3.3, 0.0), Vector2(-2.0, 0.0), box, 4.0, 0.2, 5.0), 5.0);
  EXPECT_EQ(boxApproachSpeedLimit(Point(2.0, 1.5), Vector2(2.0, 0.0), box, 4.0, 0.2, 5.0), 5.0);
  EXPECT_EQ(boxApproachSpeedLimit(Point(3.3, 0.0), Vector2::Zero(), box, 4.0, 0.2, 5.0), 5.0);
  EXPECT_EQ(boxApproachSpeedLimit(Point(4.0, 0.0), Vector2(1.0, 0.0), box, 4.0, 0.2, 5.0), 5.0);
}

TEST(BoxApproachTest, SmallDriftWhileFollowingTheFaceDoesNotStopTheRobot)
{
  const Box box(Point(3.4, -1.1), Point(20.0, 1.1));
  EXPECT_GT(boxApproachSpeedLimit(Point(3.4, 0.0), Vector2(0.05, 2.0), box, 4.0, 0.2, 5.0), 2.0);
}

}  // namespace crane::visibility_graph
