#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace explorer
{

struct RoomAnalysis {
    std::vector<std::uint8_t> region;
    std::vector<std::uint8_t> safe;
    std::vector<std::uint8_t> wide;
    std::vector<std::vector<int>> frontiers;
    std::uint32_t known_cells = 0;
    std::uint32_t discarded_cells = 0;
    bool touches_extent = false;
    bool seed_valid = false;
    bool reaches_corridor = false;
    bool jambs_observed = false;
};

// Weights and measured travel used only to rank observation routes in map.
struct ObservationPreferences {
    double travel_cost_weight = 0.55;  // Inverse metres of clearance-weighted travel.
    double direction_change_weight = 0.20;
    double revisit_weight = 0.30;
    double revisit_radius = 0.26;  // Metres from a measured travel sample.
    std::optional<double> recent_heading_in_map;
    std::vector<geometry_msgs::msg::Point> travelled_in_map;
};

struct ObservationPlan {
    std::vector<geometry_msgs::msg::Point> waypoints;
    std::vector<geometry_msgs::msg::Point> unknown_in_view;  // Unseen samples that justify this view.
};

/* Geometry-only frontier analysis, shared by the task node and synthetic tests. */
class RoomGeometry
{
    public:

    RoomGeometry(
        const nav_msgs::msg::OccupancyGrid & map,
        const geometry_msgs::msg::PoseStamped & threshold,  // Door center and inward yaw in map.
        double doorway_width,                               // Observed clear opening, metres.
        double clearance                                    // Planning circle radius, metres.
    );
    RoomAnalysis analyze(
        const geometry_msgs::msg::Point & seed,
        bool restrict_to_room_side = false
    ) const;
    std::optional<double> estimate_coverage(const geometry_msgs::msg::Point & seed) const;
    ObservationPlan plan_observation(
        const RoomAnalysis & analysis,
        const geometry_msgs::msg::Point & robot,                // Current position in map.
        const std::vector<geometry_msgs::msg::Point> & observed, // Recent observation positions.
        const std::vector<geometry_msgs::msg::Point> & blocked,  // Legs stopped by protection.
        const ObservationPreferences & preferences = {}
    ) const;
    bool view_is_observed(const std::vector<geometry_msgs::msg::Point> & unknown_in_view) const;
    std::vector<geometry_msgs::msg::Point> plan_return(
        const RoomAnalysis & analysis,
        const geometry_msgs::msg::Point & robot,
        const geometry_msgs::msg::Point & entry,
        const std::vector<geometry_msgs::msg::Point> & blocked
    ) const;
    bool return_segment_is_clear(
        const geometry_msgs::msg::Point & start,
        const geometry_msgs::msg::Point & end
    ) const;
    int index(double x, double y) const;
    geometry_msgs::msg::Point point(int index) const;

    private:

    using Point = geometry_msgs::msg::Point;
    struct Routes {
        std::vector<std::uint8_t> allowed;
        std::vector<double> travel;
        std::vector<int> parent;
    };

    double depth(const geometry_msgs::msg::Point & position) const;
    double lateral(const geometry_msgs::msg::Point & position) const;
    bool door_cell(int cell) const;
    bool free(int index) const;
    bool occupied(int index) const;
    bool unknown(int index) const;
    bool wall_edge(int free_cell, int unknown_cell) const;
    bool raster_hole(int cell) const;
    bool jamb_observed(double side) const;
    bool has_clearance(int cell, double radius_m) const;
    int nearby_floor_seed(const geometry_msgs::msg::Point & position) const;
    std::vector<int> neighbors(int index, bool diagonal = false) const;
    bool near_observed_obstacle(int cell) const;
    bool clear_segment(
        const geometry_msgs::msg::Point & start,
        const geometry_msgs::msg::Point & end,
        const std::vector<std::uint8_t> & allowed,
        double initial_unknown_radius = 0.0
    ) const;
    std::vector<Point> clearance_step(
        const RoomAnalysis & analysis,
        const Point & robot,
        const std::vector<Point> & blocked,
        double minimum_depth
    ) const;
    std::vector<Point> entry_observation_step(
        const Point & robot,
        const std::vector<Point> & blocked
    ) const;
    Routes find_routes(const RoomAnalysis & analysis, int start,
        const std::vector<Point> & blocked) const;
    std::vector<Point> straighten_route(const Routes & routes, const Point & robot,
        int start, int goal
    ) const;

    const nav_msgs::msg::OccupancyGrid & map_;
    double door_x_;
    double door_y_;
    double normal_x_;
    double normal_y_;
    double half_width_;
    double clearance_;
    double grid_cosine_ = 1.0;
    double grid_sine_ = 0.0;
};

}
