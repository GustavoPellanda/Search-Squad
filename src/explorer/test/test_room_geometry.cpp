#include <cmath>
#include <gtest/gtest.h>
#include <explorer/room_geometry.hpp>

// Construct a synthetic closed room with an entrance, independently of the implementation:
nav_msgs::msg::OccupancyGrid make_room()
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.width = 60;
    map.info.height = 50;
    map.info.resolution = 0.1;
    map.info.origin.orientation.w = 1.0;
    map.data.assign(3000, -1);
    for(int row = 10; row <= 40; ++row) {
        for(int column = 5; column <= 50; ++column) {
            const bool wall = row == 10 || row == 40 || column == 5 || column == 50;
            map.data[row * 60 + column] = wall ? 100 : 0;
        }
    }
    for(int column = 23; column <= 32; ++column) map.data[10 * 60 + column] = 0;
    return map;
}


// A measured doorway provides a normal, not true room dimensions:
geometry_msgs::msg::PoseStamped doorway()
{
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 2.75;
    pose.pose.position.y = 1.05;
    pose.pose.orientation.z = std::sqrt(0.5);
    pose.pose.orientation.w = std::sqrt(0.5);
    return pose;
}


TEST(RoomGeometry, ClosedObservedRoomHasNoFrontiers)
{
    auto map = make_room();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    EXPECT_TRUE(analysis.seed_valid);
    EXPECT_FALSE(analysis.touches_extent);
    EXPECT_FALSE(analysis.reaches_corridor);
    EXPECT_TRUE(analysis.jambs_observed);
    EXPECT_TRUE(analysis.frontiers.empty());
    EXPECT_GT(analysis.known_cells, 1000U);
}


TEST(RoomGeometry, RegisteredRotationPreservesTheRoomAndEntryLeg)
{
    auto map = make_room();
    geometry_msgs::msg::Point unrotated_robot;
    unrotated_robot.x = 2.75;
    unrotated_robot.y = 1.35;
    const explorer::RoomGeometry unrotated(map, doorway(), 1.0, 0.22);
    const auto reference = unrotated.analyze(unrotated_robot);
    auto door = doorway();
    const double half_turn = std::sqrt(0.5);
    map.info.origin.position.x = 4.0;
    map.info.origin.position.y = -2.0;
    map.info.origin.orientation.z = half_turn;
    map.info.origin.orientation.w = half_turn;
    door.pose.position.x = 4.0 - 1.05;
    door.pose.position.y = -2.0 + 2.75;
    door.pose.orientation.z = 1.0;
    door.pose.orientation.w = 0.0;

    explorer::RoomGeometry geometry(map, door, 1.0, 0.22);
    geometry_msgs::msg::Point robot;
    robot.x = 4.0 - 1.35;
    robot.y = -2.0 + 2.75;
    const auto analysis = geometry.analyze(robot);
    ASSERT_TRUE(analysis.seed_valid);
    EXPECT_TRUE(analysis.jambs_observed);
    EXPECT_EQ(analysis.known_cells, reference.known_cells);

    const auto plan = geometry.plan_observation(analysis, robot, {}, {});
    ASSERT_EQ(plan.waypoints.size(), 1U);
    const auto & view = plan.waypoints.front();
    EXPECT_NEAR(view.x, robot.x - 0.55, 1e-6);
    EXPECT_NEAR(view.y, robot.y, 1e-6);
    EXPECT_TRUE(geometry.return_segment_is_clear(robot, view));
}


TEST(RoomGeometry, UnobservedAreaRemainsAFrontier)
{
    auto map = make_room();
    for(int row = 30; row < 40; ++row) {
        for(int column = 6; column < 20; ++column) map.data[row * 60 + column] = -1;
    }
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    ASSERT_FALSE(analysis.frontiers.empty());
    const auto plan = geometry.plan_observation(analysis, seed, {}, {});
    ASSERT_FALSE(plan.waypoints.empty());
    const auto & target = plan.waypoints.back();
    EXPECT_EQ(map.data[geometry.index(target.x, target.y)], 0);
    EXPECT_TRUE(analysis.safe[geometry.index(target.x, target.y)]);

    // Keep the destination while any sample motivating the view is still unknown:
    ASSERT_FALSE(plan.unknown_in_view.empty());
    EXPECT_FALSE(geometry.view_is_observed(plan.unknown_in_view));
    for(const auto & sample : plan.unknown_in_view) {
        const int cell = geometry.index(sample.x, sample.y);
        ASSERT_GE(cell, 0);
        map.data[cell] = 0;
    }
    const auto & remaining = plan.unknown_in_view.back();
    const int remaining_cell = geometry.index(remaining.x, remaining.y);
    map.data[remaining_cell] = -1;
    EXPECT_FALSE(geometry.view_is_observed(plan.unknown_in_view));
    map.data[remaining_cell] = 100;
    EXPECT_TRUE(geometry.view_is_observed(plan.unknown_in_view));
}


TEST(RoomGeometry, UnknownSeedCannotProduceAValidRegion)
{
    auto map = make_room();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 0.1;
    seed.y = 0.1;
    EXPECT_FALSE(geometry.analyze(seed).seed_valid);
}


TEST(RoomGeometry, CroppedGridEdgeRemainsAnObservationTarget)
{
    auto map = make_room();
    map.info.height = 34;
    map.data.resize(map.info.width * map.info.height);
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    ASSERT_TRUE(analysis.touches_extent);
    ASSERT_FALSE(analysis.frontiers.empty());
    const auto plan = geometry.plan_observation(analysis, seed, {}, {}).waypoints;
    ASSERT_FALSE(plan.empty());
    EXPECT_TRUE(analysis.safe[geometry.index(plan.back().x, plan.back().y)]);
    EXPECT_GT(plan.back().y, seed.y);
    EXPECT_FALSE(geometry.estimate_coverage(seed));
}


TEST(RoomGeometry, UnknownUnderTheRobotUsesObservedFloorWithinTheFootprint)
{
    auto map = make_room();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point robot;
    robot.x = 2.75;
    robot.y = 1.65;
    const int underfoot = geometry.index(robot.x, robot.y);
    map.data[underfoot] = -1;

    const auto analysis = geometry.analyze(robot);
    ASSERT_TRUE(analysis.seed_valid);
    EXPECT_FALSE(analysis.region[underfoot]);
    const auto plan = geometry.plan_observation(analysis, robot, {}, {}).waypoints;
    ASSERT_EQ(plan.size(), 1U);
    EXPECT_TRUE(analysis.safe[geometry.index(plan.front().x, plan.front().y)]);
    EXPECT_EQ(map.data[underfoot], -1);

    // A reported obstacle under the robot cannot be used as a free-space seed.
    map.data[underfoot] = 100;
    EXPECT_FALSE(geometry.analyze(robot).seed_valid);
}


TEST(RoomGeometry, ThinWallPinholeDoesNotBecomeUnseenFloor)
{
    auto map = make_room();
    map.data[40 * 60 + 12] = -1;
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    EXPECT_TRUE(geometry.analyze(seed).frontiers.empty());
    EXPECT_EQ(map.data[40 * 60 + 12], -1);
}


TEST(RoomGeometry, UnobservedWideOpeningRemainsUnresolved)
{
    auto map = make_room();
    for(int column = 20; column <= 35; ++column) map.data[40 * 60 + column] = -1;
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    EXPECT_FALSE(geometry.analyze(seed).frontiers.empty());
    EXPECT_FALSE(geometry.estimate_coverage(seed));
}


TEST(RoomGeometry, MaskNeverModifiesTheStructuralDoorway)
{
    auto map = make_room();
    const auto original = map.data;
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    EXPECT_EQ(map.data, original);
    EXPECT_EQ(analysis.region[geometry.index(2.75, 1.05)], 0);
    EXPECT_EQ(map.data[geometry.index(2.75, 1.05)], 0);
}


TEST(RoomGeometry, FiniteDoorSealLeavesTheCorridorOutOfTheRoom)
{
    auto map = make_room();
    for(int row = 2; row < 10; ++row) {
        for(int column = 6; column < 50; ++column) map.data[row * 60 + column] = 0;
    }
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    EXPECT_FALSE(analysis.reaches_corridor);
    EXPECT_FALSE(analysis.region[geometry.index(2.75, 0.65)]);

    // A second opening away from the measured door connects the interior to the corridor.
    map.data[10 * 60 + 12] = 0;
    EXPECT_TRUE(geometry.analyze(seed).reaches_corridor);

    // A recovery can use measured floor on the room side while leaving the leak
    // visible to the coverage check and preserving every structural map cell.
    for(int row = 32; row < 40; ++row) {
        for(int column = 10; column < 22; ++column) map.data[row * 60 + column] = -1;
    }
    const auto original = map.data;
    EXPECT_TRUE(geometry.analyze(seed).reaches_corridor);
    const auto recovery = geometry.analyze(seed, true);
    ASSERT_TRUE(recovery.seed_valid);
    EXPECT_FALSE(recovery.reaches_corridor);
    EXPECT_FALSE(recovery.region[geometry.index(2.75, 0.65)]);
    const auto plan = geometry.plan_observation(recovery, seed, {}, {});
    ASSERT_FALSE(plan.waypoints.empty());
    for(const auto & waypoint : plan.waypoints) {
        EXPECT_GT(waypoint.y, 1.25);
    }
    EXPECT_EQ(map.data, original);
}


TEST(RoomGeometry, EnclosedRasterHoleIsExcludedWithoutFillingTheGrid)
{
    auto map = make_room();
    map.data[24 * 60 + 19] = -1;
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    EXPECT_TRUE(analysis.frontiers.empty());
    EXPECT_GT(analysis.discarded_cells, 0U);
    EXPECT_EQ(map.data[24 * 60 + 19], -1);

    // A larger adjoining unknown area still needs a measurement.
    map.data[24 * 60 + 20] = -1;
    EXPECT_FALSE(geometry.analyze(seed).frontiers.empty());
}


// Place a central obstacle with two routes to the same hidden floor:
nav_msgs::msg::OccupancyGrid make_room_with_detour()
{
    auto map = make_room();
    for(int row = 17; row <= 23; ++row) {
        for(int column = 19; column <= 35; ++column) map.data[row * 60 + column] = 100;
    }
    for(int row = 29; row <= 37; ++row) {
        for(int column = 18; column <= 36; ++column) map.data[row * 60 + column] = -1;
    }
    return map;
}


TEST(RoomGeometry, ObservationRouteKeepsItsDestinationBeyondTheFirstBend)
{
    const auto map = make_room_with_detour();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.35;
    const auto analysis = geometry.analyze(seed);
    const auto plan = geometry.plan_observation(analysis, seed, {}, {}).waypoints;
    ASSERT_GE(plan.size(), 2U);
    EXPECT_GT(std::abs(plan.front().x - seed.x), 0.4);
    EXPECT_GT(plan.back().y, 2.35);
    auto previous = seed;
    for(const auto & target : plan) {
        EXPECT_TRUE(analysis.safe[geometry.index(target.x, target.y)]);
        EXPECT_LE(std::hypot(target.x - previous.x, target.y - previous.y), 2.0);
        previous = target;
    }
}


// Two equivalent frontier views sit on opposite sides of a partition:
nav_msgs::msg::OccupancyGrid make_room_with_two_views()
{
    auto map = make_room();
    for(int row = 11; row < 40; ++row) map.data[row * 60 + 6] = 100;
    for(int row = 17; row < 40; ++row) {
        for(int column = 24; column <= 32; ++column) map.data[row * 60 + column] = 100;
    }
    for(int row = 30; row < 40; ++row) {
        for(int column = 7; column < 24; ++column) {
            map.data[row * 60 + column] = -1;
            map.data[row * 60 + 56 - column] = -1;
        }
    }
    return map;
}


TEST(RoomGeometry, SimilarViewsFavorTheRecentTravelDirection)
{
    const auto map = make_room_with_two_views();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point robot;
    robot.x = 2.85;
    robot.y = 1.35;
    const auto analysis = geometry.analyze(robot);
    explorer::ObservationPreferences preferences;
    preferences.recent_heading_in_map = 0.0;
    const auto eastward = geometry.plan_observation(analysis, robot, {}, {}, preferences).waypoints;
    ASSERT_FALSE(eastward.empty());
    EXPECT_GT(eastward.front().x, robot.x + 0.4);

    preferences.recent_heading_in_map = std::acos(-1.0);
    const auto westward = geometry.plan_observation(analysis, robot, {}, {}, preferences).waypoints;
    ASSERT_FALSE(westward.empty());
    EXPECT_LT(westward.front().x, robot.x - 0.4);
}


TEST(RoomGeometry, TraversedDetourLosesToAFreshRouteAroundTheObstacle)
{
    const auto map = make_room_with_two_views();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point robot;
    robot.x = 2.85;
    robot.y = 1.35;
    const auto analysis = geometry.analyze(robot);
    const auto original = geometry.plan_observation(analysis, robot, {}, {}).waypoints;
    ASSERT_FALSE(original.empty());

    explorer::ObservationPreferences preferences;
    preferences.travelled_in_map.push_back(robot);
    const auto same_prefix = geometry.plan_observation(
        analysis, robot, {}, {}, preferences
    ).waypoints;
    EXPECT_EQ(same_prefix, original);

    auto from = robot;
    for(const auto & waypoint : original) {
        const double dx = waypoint.x - from.x;
        const double dy = waypoint.y - from.y;
        const int steps = std::ceil(std::hypot(dx, dy) / 0.30);
        for(int step = 1; step <= steps; ++step) {
            geometry_msgs::msg::Point sample;
            sample.x = from.x + dx * step / steps;
            sample.y = from.y + dy * step / steps;
            preferences.travelled_in_map.push_back(sample);
        }
        from = waypoint;
    }
    const auto alternative = geometry.plan_observation(
        analysis, robot, {}, {}, preferences
    ).waypoints;
    ASSERT_FALSE(alternative.empty());
    EXPECT_LT((alternative.front().x - robot.x) * (original.front().x - robot.x), 0.0);
}


TEST(RoomGeometry, ClearanceRecoveryRequiresAnActualDisplacement)
{
    auto map = make_room();
    for(int row = 30; row < 40; ++row) {
        for(int column = 6; column < 20; ++column) map.data[row * 60 + column] = -1;
    }
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    const auto analysis = geometry.analyze(seed);
    geometry_msgs::msg::Point robot;
    robot.x = 0.76;
    robot.y = 2.25;
    ASSERT_FALSE(analysis.safe[geometry.index(robot.x, robot.y)]);
    const auto plan = geometry.plan_observation(analysis, robot, {}, {}).waypoints;
    ASSERT_EQ(plan.size(), 1U);
    const auto & target = plan.front();
    EXPECT_GE(std::hypot(target.x - robot.x, target.y - robot.y), 0.14);
    EXPECT_TRUE(analysis.safe[geometry.index(target.x, target.y)]);

    // A failed clearance leg must have an alternative endpoint before being retried:
    const auto alternative_plan = geometry.plan_observation(analysis, robot, {}, {target}).waypoints;
    ASSERT_EQ(alternative_plan.size(), 1U);
    const auto & alternative = alternative_plan.front();
    EXPECT_GE(std::hypot(target.x - alternative.x, target.y - alternative.y), 0.18);
}


TEST(RoomGeometry, EnclosedUnknownFloorReducesEstimatedCoverage)
{
    auto map = make_room();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point seed;
    seed.x = 2.75;
    seed.y = 1.65;
    for(int row = 29; row < 34; ++row) {
        for(int column = 15; column < 20; ++column) map.data[row * 60 + column] = -1;
    }
    const auto original = map.data;
    const auto coverage = geometry.estimate_coverage(seed);
    ASSERT_TRUE(coverage);
    EXPECT_GT(*coverage, 0.95);
    EXPECT_LT(*coverage, 1.0);
    EXPECT_FALSE(geometry.analyze(seed).frontiers.empty());
    EXPECT_EQ(map.data, original);

    for(int row = 22; row < 34; ++row) {
        for(int column = 15; column < 25; ++column) map.data[row * 60 + column] = -1;
    }
    const auto with_large_gap = geometry.estimate_coverage(seed);
    ASSERT_TRUE(with_large_gap);
    EXPECT_LT(*with_large_gap, 0.95);
}


TEST(RoomGeometry, ReturnRouteUsesKnownFloorAndEndsAtTheObservedEntry)
{
    auto map = make_room();
    explorer::RoomGeometry geometry(map, doorway(), 1.0, 0.22);
    geometry_msgs::msg::Point entry;
    entry.x = 2.75;
    entry.y = 1.45;
    geometry_msgs::msg::Point robot;
    robot.x = 2.75;
    robot.y = 3.65;
    for(int row = 21; row <= 28; ++row) {
        for(int column = 22; column <= 31; ++column) map.data[row * 60 + column] = 100;
    }
    const auto analysis = geometry.analyze(entry);
    const auto route = geometry.plan_return(analysis, robot, entry, {});
    ASSERT_GE(route.size(), 2U);
    EXPECT_FALSE(geometry.return_segment_is_clear(robot, entry));
    EXPECT_TRUE(geometry.return_segment_is_clear(robot, route.front()));
    EXPECT_NEAR(route.back().x, entry.x, 0.051);
    EXPECT_NEAR(route.back().y, entry.y, 0.051);
    EXPECT_GT(std::abs(route.front().x - robot.x), 0.5);
}
