#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "perception/corridor_geometry.hpp"

namespace
{
// Add measured wall support and a missing-return separator in scan order:
void add_segment(
    std::vector<perception::Point> & points,
    perception::Point first,
    perception::Point last
)
{
    for(int index = 0; index <= 60; ++index) {
        const double fraction = index / 60.0;
        points.push_back({
            first.x + fraction * (last.x - first.x), first.y + fraction * (last.y - first.y)
        });
    }
    const double unavailable = std::numeric_limits<double>::quiet_NaN();
    points.push_back({unavailable, unavailable});
}


void add_wall(std::vector<perception::Point> & points, double start, double end, double side)
{
    add_segment(points, {start, side}, {end, side});
}


// Sample the visible faces of an elbow, including the outer wall on both
// sides of the LiDAR's angular origin. Mirror the geometry for a right bend:
std::vector<perception::Point> elbow(int direction)
{
    std::vector<perception::Point> points;
    add_wall(points, -3.0, 0.0, direction * 0.925);
    add_wall(points, -3.0, 1.75, -direction * 0.925);
    add_segment(points, {1.75, direction * 0.04}, {1.75, direction * 3.0});
    add_segment(points, {1.75, -direction * 0.925}, {1.75, -direction * 0.04});
    add_segment(points, {0.0, direction * 0.925}, {0.0, direction * 2.4});
    return points;
}


// Construct a corridor with no supplied centerline or expected width in the estimator:
std::vector<perception::Point> corridor(double half_width = 0.925)
{
    std::vector<perception::Point> points;
    add_wall(points, -3.0, 3.0, half_width);
    add_wall(points, -3.0, 3.0, -half_width);
    return points;
}

TEST(CorridorGeometry, MeasuresWidthAndSignedLateralError)
{
    perception::CorridorGeometry geometry({});
    const auto estimate = geometry.estimate(corridor(), {{0.0, 0.2}, 0.0}, 1.0);
    ASSERT_TRUE(estimate.axis_valid);
    EXPECT_NEAR(estimate.width, 1.85, 0.001);
    EXPECT_NEAR(estimate.lateral_error, 0.2, 0.001);
    EXPECT_NEAR(estimate.left_distance, 0.725, 0.001);
    EXPECT_NEAR(estimate.right_distance, 1.125, 0.001);
}

TEST(CorridorGeometry, EstimatesHeadingRatherThanUsingRobotHeadingAsTruth)
{
    perception::CorridorGeometry geometry({});
    perception::CorridorEstimate estimate;
    for(int index = 1; index <= 25; ++index) {
        estimate = geometry.estimate(corridor(), {{0.0, 0.0}, 0.1}, index * 0.1);
    }
    ASSERT_TRUE(estimate.axis_valid);
    EXPECT_NEAR(estimate.heading, 0.0, 0.001);
    EXPECT_NEAR(estimate.heading_error, 0.1, 0.001);
}

TEST(CorridorGeometry, OppositeDoorsDoNotSelectWallsInsideRooms)
{
    perception::CorridorGeometry geometry({});
    std::vector<perception::Point> points;
    for(double side : {-0.925, 0.925}) {
        add_wall(points, -3.0, -0.6, side);
        add_wall(points, 0.6, 3.0, side);
        add_wall(points, -0.5, 0.5, side * 3.0);
    }
    const auto estimate = geometry.estimate(points, {{0.0, 0.0}, 0.0}, 1.0);
    ASSERT_TRUE(estimate.axis_valid);
    EXPECT_NEAR(estimate.width, 1.85, 0.001);
    ASSERT_EQ(estimate.left_openings.size(), 1U);
    ASSERT_EQ(estimate.right_openings.size(), 1U);
    EXPECT_NEAR(estimate.left_openings[0].length, 1.2, 0.001);
}

TEST(CorridorGeometry, MissingWallIsPredictedAndExpires)
{
    perception::CorridorGeometry geometry({});
    geometry.estimate(corridor(), {{0.0, 0.0}, 0.0}, 1.0);
    std::vector<perception::Point> right_only;
    add_wall(right_only, -3.0, 3.0, -0.925);
    const auto predicted = geometry.estimate(right_only, {{0.0, 0.0}, 0.0}, 2.0);
    EXPECT_TRUE(predicted.axis_valid);
    EXPECT_FALSE(predicted.left_measured);
    EXPECT_TRUE(predicted.left_predicted);
    EXPECT_NEAR(predicted.left_age, 1.0, 0.001);
    const auto expired = geometry.estimate(right_only, {{0.0, 0.0}, 0.0}, 22.0);
    EXPECT_FALSE(expired.axis_valid);
    EXPECT_TRUE(std::isnan(expired.left_distance));
}

TEST(CorridorGeometry, PredictionExpiresByDistanceAndRepeatedScansAreNotNewEvidence)
{
    perception::CorridorGeometry geometry({});
    geometry.estimate(corridor(), {{0.0, 0.0}, 0.0}, 1.0);
    EXPECT_FALSE(geometry.estimate(corridor(), {{0.0, 0.0}, 0.0}, 1.0).axis_valid);
    EXPECT_FALSE(geometry.estimate({}, {{2.0, 0.0}, 0.0}, 2.0).axis_valid);
}

TEST(CorridorGeometry, TransverseEvidenceRequiresCorridorCoverage)
{
    perception::CorridorGeometry geometry({});
    auto points = corridor();
    for(int index = 0; index <= 40; ++index) {
        points.push_back({2.0, -0.2 + index * 0.01});
    }
    EXPECT_FALSE(geometry.estimate(points, {{0.0, 0.0}, 0.0}, 1.0).terminal_candidate);
    points = corridor();
    for(int index = 0; index <= 80; ++index) {
        points.push_back({2.0, -0.925 + index * 1.85 / 80.0});
    }
    EXPECT_TRUE(geometry.estimate(points, {{0.0, 0.0}, 0.0}, 2.0).terminal_candidate);
}

TEST(CorridorGeometry, SupportsDifferentWidthsAndRejectsInvalidConfiguration)
{
    perception::CorridorGeometry geometry({});
    EXPECT_NEAR(geometry.estimate(corridor(0.6), {{0.0, 0.0}, 0.0}, 1.0).width, 1.2, 0.001);
    perception::GeometryConfiguration invalid;
    invalid.max_width = invalid.min_width;
    EXPECT_THROW(perception::CorridorGeometry estimator(invalid), std::invalid_argument);
}
TEST(CorridorGeometry, TerminalWallCanStraddleTheScanAngularOrigin)
{
    perception::CorridorGeometry geometry({});
    auto points = corridor();
    for(int index = 0; index <= 40; ++index) points.push_back({2.0, index * 0.925 / 40.0});
    const double unavailable = std::numeric_limits<double>::quiet_NaN();
    points.push_back({unavailable, unavailable});
    for(int index = 0; index <= 40; ++index) points.push_back({2.0, -index * 0.925 / 40.0});
    EXPECT_TRUE(geometry.estimate(points, {{0.0, 0.0}, 0.0}, 1.0).terminal_candidate);
}
TEST(CorridorGeometry, CloseNoisyTerminalWallRetainsItsShortMeasuredFragments)
{
    // Reproduce the actual near-wall scan topology: front wall across angular
    // origin, two corners and side walls, with the Burger's 1 cm range noise.
    // A 35 cm minimum discarded the ~34 cm central fragments at this distance.
    perception::GeometryConfiguration configuration;
    configuration.min_segment_length = 0.15;
    perception::CorridorGeometry geometry(configuration);
    std::mt19937 generator(7);
    std::normal_distribution<double> noise(0.0, 0.01);
    const double pi = std::acos(-1.0);
    for(int sample = 1; sample <= 20; ++sample) {
        std::vector<perception::Point> points;
        for(int beam = 0; beam < 360; ++beam) {
            const double angle = beam * 2 * pi / 360;
            const double forward = std::cos(angle);
            const double lateral = std::sin(angle);
            const double front_range = forward > 0.0 ? 0.40 / forward : 100.0;
            const double side_range = std::abs(lateral) > 0.00001 ?
                0.925 / std::abs(lateral) : 100.0;
            const double range = std::min(front_range, side_range) + noise(generator);
            if(range <= 3.5) {
                points.push_back({range * forward - 0.032, range * lateral});
            }
            else {
                const double missing = std::numeric_limits<double>::quiet_NaN();
                points.push_back({missing, missing});
            }
        }
        const auto estimate = geometry.estimate(points, {{0.0, 0.0}, 0.0}, sample * 0.1);
        ASSERT_TRUE(estimate.axis_valid);
        EXPECT_TRUE(estimate.terminal_candidate) << "Near-wall sample " << sample;
        EXPECT_NEAR(estimate.width, 1.85, 0.04);
    }
}


TEST(CorridorGeometry, ConfirmsEitherBendDirectionFromDistinctScans)
{
    for(int direction : {1, -1}) {
        perception::CorridorGeometry geometry({});
        const auto points = elbow(direction);
        const perception::Pose2D robot{{0.7, 0.0}, 0.0};
        const perception::Point laser{0.67, 0.0};

        const auto first = geometry.estimate(points, robot, 1.0, laser);
        EXPECT_TRUE(first.terminal_candidate);
        EXPECT_FALSE(first.bend);
        EXPECT_FALSE(geometry.estimate(points, robot, 1.0, laser).bend);
        EXPECT_FALSE(geometry.estimate(points, robot, 1.1, laser).bend);
        const auto confirmed = geometry.estimate(points, robot, 1.2, laser);
        ASSERT_TRUE(confirmed.bend);
        EXPECT_EQ(confirmed.bend->direction, direction);
        EXPECT_NEAR(confirmed.bend->intersection.x, 0.875, 0.01);
        EXPECT_NEAR(confirmed.bend->intersection.y, 0.0, 0.01);
        EXPECT_NEAR(confirmed.bend->heading, direction * std::acos(-1.0) / 2.0, 0.01);

        EXPECT_FALSE(geometry.estimate(points, robot, 1.7, laser).bend);
        EXPECT_FALSE(geometry.estimate({}, robot, 1.8, laser).bend);
        EXPECT_FALSE(geometry.estimate(points, robot, 1.9, laser).bend);
    }
}


TEST(CorridorGeometry, ReacquiresTheNewAxisOnlyNearTheConfirmedBend)
{
    for(int direction : {1, -1}) {
        perception::CorridorGeometry geometry({});
        const auto points = elbow(direction);
        const perception::Pose2D approach{{0.7, 0.0}, 0.0};
        const perception::Point laser{0.67, 0.0};
        geometry.estimate(points, approach, 1.0, laser);
        geometry.estimate(points, approach, 1.1, laser);
        ASSERT_TRUE(geometry.estimate(points, approach, 1.2, laser).bend);

        const double outgoing_yaw = direction * std::acos(-1.0) / 2.0;
        const auto away = geometry.estimate(points, {{0.2, 0.0}, outgoing_yaw}, 1.3);
        EXPECT_NEAR(away.heading, 0.0, 0.01);
        const auto rotating = geometry.estimate(points, {{0.875, 0.0}, outgoing_yaw / 2}, 1.4);
        EXPECT_NEAR(rotating.heading, 0.0, 0.01);

        const auto aligned = geometry.estimate(points, {{0.875, 0.0}, outgoing_yaw}, 1.5);
        ASSERT_TRUE(aligned.axis_valid);
        EXPECT_TRUE(aligned.left_measured && aligned.right_measured);
        EXPECT_NEAR(aligned.heading, outgoing_yaw, 0.01);
        EXPECT_NEAR(aligned.width, 1.75, 0.01);
        EXPECT_FALSE(aligned.bend);
    }
}


TEST(CorridorGeometry, DoorAndTerminalWallDoNotConfirmABend)
{
    perception::CorridorGeometry geometry({});
    std::vector<perception::Point> points;
    add_wall(points, -3.0, 0.0, 0.925);
    add_wall(points, 1.2, 2.0, 0.925);
    add_wall(points, -3.0, 2.0, -0.925);
    add_segment(points, {0.0, 0.925}, {0.0, 2.9});
    add_segment(points, {1.2, 0.925}, {1.2, 2.9});
    add_segment(points, {2.0, -0.925}, {2.0, 0.925});

    for(int scan = 0; scan < 4; ++scan) {
        const auto estimate = geometry.estimate(
            points, {{0.6, 0.0}, 0.0}, 1.0 + scan * 0.1, perception::Point{0.57, 0.0}
        );
        EXPECT_TRUE(estimate.terminal_candidate);
        ASSERT_EQ(estimate.left_openings.size(), 1U);
        EXPECT_FALSE(estimate.bend);
    }
}


TEST(CorridorGeometry, WallPairWithoutRaysThroughTheMouthDoesNotConfirmABend)
{
    perception::CorridorGeometry geometry({});
    const auto points = elbow(1);
    for(int scan = 0; scan < 4; ++scan) {
        const auto estimate = geometry.estimate(
            points, {{-2.0, 0.0}, 0.0}, 1.0 + scan * 0.1, perception::Point{-2.03, 0.0}
        );
        EXPECT_TRUE(estimate.terminal_candidate);
        EXPECT_FALSE(estimate.bend);
    }
}
}  // namespace
