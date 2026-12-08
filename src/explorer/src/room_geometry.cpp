#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

#include <explorer/room_geometry.hpp>

namespace explorer
{
namespace
{
// Allow for the scanned wall thickness and the uncertainty of the projected jambs.
constexpr double DOOR_DEPTH_MARGIN = 0.20;
constexpr double DOOR_EDGE_MARGIN = 0.20;
constexpr double JAMB_SEARCH_DISTANCE = 0.35;
constexpr double WALL_GAP_TOLERANCE = 0.10;
constexpr double RASTER_HOLE_AREA = 0.01;  // Square metres, enclosed by observed cells.
constexpr double VIEW_RANGE = 2.8;
constexpr double VIEW_SAMPLE_SPACING = 0.20;
constexpr double UNKNOWN_LOOKAHEAD = 0.85;
constexpr double SIMILAR_VIEW_COSINE = 0.94;  // Approximately 20 degrees.
constexpr double MAX_SEGMENT_LENGTH = 2.0;
constexpr double MIN_CLEARANCE_STEP = 0.14;
constexpr double MIN_VIEW_TRAVEL = 0.35;
constexpr double VISIT_SEPARATION = 0.40;
constexpr double REVISIT_CHECK_SPACING = 0.10;  // Maximum metres between route samples.
constexpr double BLOCKED_LEG_SEPARATION = 0.18;
constexpr double WIDE_CLEARANCE = 0.36;  // Prefer a path outside the LiDAR slowdown margin.
constexpr double FLOOR_CLEARANCE = 0.12;  // Metres from measured surfaces for coverage.
// LiDAR may leave a small shadow under the body at a confirmed ingress pose.
constexpr double START_FOOTPRINT_RADIUS = 0.12;
constexpr std::array<std::array<int, 2>, 4> GRID_DIRECTIONS{{
    {-1, 0}, {1, 0}, {0, -1}, {0, 1}
}};


// Check whether a candidate is within the spacing of a previous attempt:
bool near_position(
    const geometry_msgs::msg::Point & candidate,
    const std::vector<geometry_msgs::msg::Point> & previous_positions,
    double separation
)
{
    for(const auto & previous : previous_positions) {
        if(std::hypot(candidate.x - previous.x, candidate.y - previous.y) < separation) return true;
    }
    return false;
}


// Measure the repeated fraction along the actual planned segments:
double repeated_route_fraction(
    const geometry_msgs::msg::Point & start,
    const std::vector<geometry_msgs::msg::Point> & route,
    const ObservationPreferences & preferences
)
{
    double checked_length = 0.0;
    double repeated_length = 0.0;
    // Every route starts alongside the last driven segment. Omit that prefix
    // once, even if it extends across the first waypoint.
    double initial_length = preferences.revisit_radius;
    auto from = start;
    for(const auto & end : route) {
        const auto origin = from;
        from = end;
        const double dx = end.x - origin.x;
        const double dy = end.y - origin.y;
        const double length = std::hypot(dx, dy);
        const double skipped = std::min(initial_length, length);
        initial_length -= skipped;
        const double measured = length - skipped;
        if(measured <= 0.0) continue;

        // Weight by segment length. A dense cluster of history samples should
        // count the same as one sample covering this part of the candidate path.
        const int samples = static_cast<int>(std::ceil(measured / REVISIT_CHECK_SPACING));
        const double step = measured / samples;
        for(int index = 0; index < samples; ++index) {
            const double fraction = (skipped + (index + 0.5) * step) / length;
            geometry_msgs::msg::Point position;
            position.x = origin.x + fraction * dx;
            position.y = origin.y + fraction * dy;
            if(near_position(position, preferences.travelled_in_map, preferences.revisit_radius)) {
                repeated_length += step;
            }
        }
        checked_length += measured;
    }
    return checked_length > 0.0 ? std::min(1.0, repeated_length / checked_length) : 0.0;
}
}


// Record the measured entrance and the live grid in the shared map frame:
RoomGeometry::RoomGeometry(
    const nav_msgs::msg::OccupancyGrid & map,
    const geometry_msgs::msg::PoseStamped & threshold,
    double doorway_width,
    double clearance
)
    : map_(map), door_x_(threshold.pose.position.x), door_y_(threshold.pose.position.y),
      half_width_(doorway_width / 2.0), clearance_(clearance)
{
    const auto & q = threshold.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    normal_x_ = std::cos(yaw);
    normal_y_ = std::sin(yaw);
    const auto & grid_rotation = map_.info.origin.orientation;
    const double grid_yaw = 2.0 * std::atan2(grid_rotation.z, grid_rotation.w);
    grid_cosine_ = std::cos(grid_yaw);
    grid_sine_ = std::sin(grid_yaw);
}


// Convert metric map coordinates to a bounded row-major grid index:
int RoomGeometry::index(double x, double y) const
{
    const double dx = x - map_.info.origin.position.x;
    const double dy = y - map_.info.origin.position.y;
    const double grid_x = grid_cosine_ * dx + grid_sine_ * dy;
    const double grid_y = -grid_sine_ * dx + grid_cosine_ * dy;
    const double column = std::floor(grid_x / map_.info.resolution);
    const double row = std::floor(grid_y / map_.info.resolution);
    if(!std::isfinite(column) || !std::isfinite(row)) return -1;
    if(column < 0 || row < 0 || column >= map_.info.width || row >= map_.info.height) return -1;
    return int(row) * map_.info.width + int(column);
}


// Use cell centers consistently for route search and visualization:
geometry_msgs::msg::Point RoomGeometry::point(int cell) const
{
    geometry_msgs::msg::Point result;
    const double grid_x = (cell % map_.info.width + 0.5) * map_.info.resolution;
    const double grid_y = (cell / map_.info.width + 0.5) * map_.info.resolution;
    result.x = map_.info.origin.position.x + grid_cosine_ * grid_x - grid_sine_ * grid_y;
    result.y = map_.info.origin.position.y + grid_sine_ * grid_x + grid_cosine_ * grid_y;
    return result;
}


// Positive depth lies along the inward door normal:
double RoomGeometry::depth(const geometry_msgs::msg::Point & position) const
{
    return (position.x - door_x_) * normal_x_ + (position.y - door_y_) * normal_y_;
}


// Lateral distance projects onto the perpendicular to the inward normal:
double RoomGeometry::lateral(const geometry_msgs::msg::Point & position) const
{
    return -(position.x - door_x_) * normal_y_ + (position.y - door_y_) * normal_x_;
}


// Seal the finite aperture in the search grid, accounting for rasterization at oblique doors:
bool RoomGeometry::door_cell(int cell) const
{
    const auto position = point(cell);
    const double half_diagonal = map_.info.resolution / std::sqrt(2.0);
    return std::abs(depth(position)) <= DOOR_DEPTH_MARGIN + half_diagonal &&
        std::abs(lateral(position)) <= half_width_ + DOOR_EDGE_MARGIN + half_diagonal;
}


bool RoomGeometry::free(int cell) const
{
    return cell >= 0 && map_.data[cell] >= 0 && map_.data[cell] <= 35;
}


bool RoomGeometry::occupied(int cell) const
{
    return cell >= 0 && map_.data[cell] >= 65;
}


bool RoomGeometry::unknown(int cell) const
{
    return cell >= 0 && !free(cell) && !occupied(cell);
}


// Allow only short uncertain gaps backed by an observed wall:
bool RoomGeometry::wall_edge(int free_cell, int unknown_cell) const
{
    const auto floor = point(free_cell);
    const auto gap = point(unknown_cell);
    const double dx = gap.x - floor.x;
    const double dy = gap.y - floor.y;
    const int steps = std::lround(WALL_GAP_TOLERANCE / map_.info.resolution);
    bool wall_on_left = false;
    bool wall_on_right = false;
    for(int step = 1; step <= steps; ++step) {
        // The outward ray must encounter a measured surface before any more free floor:
        const int outward = index(gap.x + step * dx, gap.y + step * dy);
        if(occupied(outward)) return true;
        if(!unknown(outward)) break;
    }
    for(int step = 1; step <= steps; ++step) {
        // A pinhole in a thin wall is backed by occupied cells along both sides:
        wall_on_left |= occupied(index(gap.x - step * dy, gap.y + step * dx));
        wall_on_right |= occupied(index(gap.x + step * dy, gap.y - step * dx));
    }
    return wall_on_left && wall_on_right;
}


// Bound isolated grid holes by their size and an entirely measured border:
bool RoomGeometry::raster_hole(int cell) const
{
    const double cell_area = map_.info.resolution * map_.info.resolution;
    std::vector<int> component{cell};
    for(std::size_t i = 0; i < component.size(); ++i) {
        if(component.size() * cell_area > RASTER_HOLE_AREA + 1e-8) return false;
        const auto adjacent = neighbors(component[i], true);
        if(adjacent.size() != 8) return false;
        for(const int neighbor : adjacent) {
            if(unknown(neighbor) && std::find(component.begin(), component.end(), neighbor) ==
                component.end()) {
                component.push_back(neighbor);
            }
        }
    }
    return true;
}


// Require observed structural returns near each endpoint of the virtual seal:
bool RoomGeometry::jamb_observed(double side) const
{
    const double step = map_.info.resolution / 2.0;
    const double jamb_x = door_x_ - side * half_width_ * normal_y_;
    const double jamb_y = door_y_ + side * half_width_ * normal_x_;
    for(double dy = -JAMB_SEARCH_DISTANCE; dy <= JAMB_SEARCH_DISTANCE; dy += step) {
        for(double dx = -JAMB_SEARCH_DISTANCE; dx <= JAMB_SEARCH_DISTANCE; dx += step) {
            if(std::hypot(dx, dy) <= JAMB_SEARCH_DISTANCE &&
                occupied(index(jamb_x + dx, jamb_y + dy))) return true;
        }
    }
    return false;
}


// Keep the circular clearance inside measured free space, including near the virtual door:
bool RoomGeometry::has_clearance(int cell, double radius_m) const
{
    const auto center = point(cell);
    const int radius = std::ceil(radius_m / map_.info.resolution);
    for(int dy = -radius; dy <= radius; ++dy) {
        for(int dx = -radius; dx <= radius; ++dx) {
            if(std::hypot(dx, dy) * map_.info.resolution > radius_m) continue;
            const double offset_x = (grid_cosine_ * dx - grid_sine_ * dy) * map_.info.resolution;
            const double offset_y = (grid_sine_ * dx + grid_cosine_ * dy) * map_.info.resolution;
            if(!free(index(center.x + offset_x, center.y + offset_y))) return false;
        }
    }
    return true;
}


// A nearby observed cell can seed the floor when the body covers an unknown pixel:
int RoomGeometry::nearby_floor_seed(const geometry_msgs::msg::Point & position) const
{
    const int current = index(position.x, position.y);
    if(current < 0 || door_cell(current) || occupied(current) || depth(position) <= 0.0) return -1;
    if(free(current)) return current;

    int seed = -1;
    double shortest = START_FOOTPRINT_RADIUS;
    const double resolution = map_.info.resolution;
    const int radius = std::ceil(START_FOOTPRINT_RADIUS / resolution);
    for(int dy = -radius; dy <= radius; ++dy) {
        for(int dx = -radius; dx <= radius; ++dx) {
            const int cell = index(position.x + dx * resolution, position.y + dy * resolution);
            if(!free(cell) || door_cell(cell)) continue;
            const auto candidate = point(cell);
            const double distance = std::hypot(candidate.x - position.x, candidate.y - position.y);
            if(distance < shortest) {
                shortest = distance;
                seed = cell;
            }
        }
    }
    return seed;
}


// Do not let row-major adjacency wrap around a map edge:
std::vector<int> RoomGeometry::neighbors(int cell, bool diagonal) const
{
    std::vector<int> result;
    const int x = cell % map_.info.width;
    const int y = cell / map_.info.width;
    for(int dy = -1; dy <= 1; ++dy) {
        for(int dx = -1; dx <= 1; ++dx) {
            if(dx == 0 && dy == 0) continue;
            if(!diagonal && std::abs(dx) + std::abs(dy) != 1) continue;
            if(x + dx < 0 || y + dy < 0 || x + dx >= int(map_.info.width) ||
                y + dy >= int(map_.info.height)) continue;
            result.push_back((y + dy) * map_.info.width + x + dx);
        }
    }
    return result;
}


// Grow observed floor and group frontiers, with a room-side limit for recovery:
RoomAnalysis RoomGeometry::analyze(const Point & seed, bool restrict_to_room_side) const
{
    RoomAnalysis result;
    result.region.resize(map_.data.size(), 0);
    result.safe.resize(map_.data.size(), 0);
    result.wide.resize(map_.data.size(), 0);
    const int first = nearby_floor_seed(seed);
    if(first < 0 || (restrict_to_room_side && depth(point(first)) <= DOOR_DEPTH_MARGIN)) {
        return result;
    }

    // The free-space flood cannot cross the sealed aperture. Its other bounds
    // come from the map. Reaching the outside of the door indicates a leak.
    result.seed_valid = true;
    result.jambs_observed = jamb_observed(-1.0) && jamb_observed(1.0);
    std::vector<int> interior{first};
    result.region[first] = true;
    for(std::size_t i = 0; i < interior.size(); ++i) {
        const int cell = interior[i];
        const int x = cell % map_.info.width;
        const int y = cell / map_.info.width;
        if(x == 0 || y == 0 || x + 1 == int(map_.info.width) || y + 1 == int(map_.info.height)) {
            result.touches_extent = true;
        }
        const auto p = point(cell);
        if(depth(p) < -clearance_ && std::abs(lateral(p)) < half_width_) {
            result.reaches_corridor = true;
        }
        for(const int neighbor : neighbors(cell)) {
            if(result.region[neighbor] || !free(neighbor) || door_cell(neighbor)) continue;
            // A displaced wall can leave a connection outside the finite door
            // seal. Limit recovery routes to observed floor in front of the wall plane:
            if(restrict_to_room_side && depth(point(neighbor)) <= DOOR_DEPTH_MARGIN) continue;
            result.region[neighbor] = true;
            interior.push_back(neighbor);
        }
    }
    result.known_cells = interior.size();
    if(result.reaches_corridor) return result;

    // Exclude wall-backed gaps and tiny enclosed raster holes. The occupancy
    // grid and the free-space clearance checks retain their original cells.
    std::vector<std::uint8_t> frontier(map_.data.size(), 0);
    for(const int cell : interior) {
        result.safe[cell] = has_clearance(cell, clearance_);
        if(result.safe[cell]) result.wide[cell] = has_clearance(cell, WIDE_CLEARANCE);
        bool supported_gap = false;
        const auto adjacent = neighbors(cell);
        // The map's current rectangle is an output of SLAM. Its edge is an
        // unresolved observation boundary, even before another cell is allocated.
        if(adjacent.size() < GRID_DIRECTIONS.size()) frontier[cell] = true;
        for(const int neighbor : adjacent) {
            if(!unknown(neighbor) || door_cell(neighbor)) continue;
            if(restrict_to_room_side && depth(point(neighbor)) <= DOOR_DEPTH_MARGIN) continue;
            if(wall_edge(cell, neighbor) || raster_hole(neighbor)) supported_gap = true;
            else frontier[cell] = true;
        }
        if(supported_gap && !frontier[cell]) ++result.discarded_cells;
    }

    // Group adjacent boundary cells; a cluster represents one observation opportunity.
    for(const int cell : interior) {
        if(!frontier[cell]) continue;
        std::vector<int> cluster{cell};
        frontier[cell] = false;
        for(std::size_t i = 0; i < cluster.size(); ++i) {
            for(const int neighbor : neighbors(cluster[i], true)) {
                if(!frontier[neighbor]) continue;
                frontier[neighbor] = false;
                cluster.push_back(neighbor);
            }
        }
        result.frontiers.push_back(std::move(cluster));
    }
    return result;
}


// Exclude the strip next to occupied cells from the estimated room floor:
bool RoomGeometry::near_observed_obstacle(int cell) const
{
    const auto center = point(cell);
    const double resolution = map_.info.resolution;
    const int radius = std::ceil(FLOOR_CLEARANCE / resolution);
    for(int dy = -radius; dy <= radius; ++dy) {
        for(int dx = -radius; dx <= radius; ++dx) {
            if(std::hypot(dx, dy) * resolution >= FLOOR_CLEARANCE) continue;
            if(occupied(index(center.x + dx * resolution, center.y + dy * resolution))) return true;
        }
    }
    return false;
}


// Flood the accessible enclosure with both free and unknown floor. The
// footprint margin closes narrow raster slits in a measured wall. An opening
// wide enough to reach the corridor or grid edge leaves the area unavailable:
std::optional<double> RoomGeometry::estimate_coverage(const Point & seed) const
{
    const int first = nearby_floor_seed(seed);
    if(first < 0 || near_observed_obstacle(first)) return std::nullopt;
    if(!jamb_observed(-1.0) || !jamb_observed(1.0)) return std::nullopt;

    // Count observed cells within the flood. Unseen floor adds to the denominator:
    std::vector<std::uint8_t> visited(map_.data.size(), false);
    std::vector<int> interior{first};
    visited[first] = true;
    std::size_t observed = 0;
    for(std::size_t i = 0; i < interior.size(); ++i) {
        const int cell = interior[i];
        const auto position = point(cell);
        const auto adjacent = neighbors(cell);
        const bool reaches_extent = adjacent.size() < GRID_DIRECTIONS.size();
        if(reaches_extent) return std::nullopt;
        const bool reaches_corridor = depth(position) < -clearance_ &&
            std::abs(lateral(position)) < half_width_;
        if(reaches_corridor) return std::nullopt;

        if(free(cell)) ++observed;
        for(const int neighbor : adjacent) {
            if(visited[neighbor]) continue;
            visited[neighbor] = true;
            if(!door_cell(neighbor) && !near_observed_obstacle(neighbor)) {
                interior.push_back(neighbor);
            }
        }
    }
    return double(observed) / interior.size();
}


// Sample a segment at half-cell spacing through the permitted grid cells:
bool RoomGeometry::clear_segment(
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & end,
    const std::vector<std::uint8_t> & allowed,
    double initial_unknown_radius
) const
{
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length = std::hypot(dx, dy);
    const int steps = std::max(1, int(std::ceil(length / (map_.info.resolution * 0.5))));
    for(int step = 0; step <= steps; ++step) {
        const double fraction = double(step) / steps;
        const int cell = index(start.x + fraction * dx, start.y + fraction * dy);
        if(cell < 0) return false;
        if(allowed[cell]) continue;
        // Only the initial blind area occupied by the robot may be unknown.
        // Observed obstacles, the door seal and unknown farther ahead block the leg.
        if(initial_unknown_radius <= 0.0 || fraction * length > initial_unknown_radius ||
            !unknown(cell) || door_cell(cell)) {
            return false;
        }
    }
    return true;
}


// Reach the nearest clearance cell from the entry or from a stopped leg.
std::vector<RoomGeometry::Point> RoomGeometry::clearance_step(
    const RoomAnalysis & analysis,
    const Point & robot,
    const std::vector<Point> & blocked,
    double minimum_depth
) const
{
    const int first = index(robot.x, robot.y);
    if(first < 0) return {};
    const bool underfoot_unknown = unknown(first) && !door_cell(first) && depth(robot) > clearance_;
    if(!analysis.region[first] && !underfoot_unknown) return {};

    int nearest = -1;
    const double blind_radius = underfoot_unknown ? START_FOOTPRINT_RADIUS : 0.0;
    double nearest_distance = clearance_ + 2.0 * map_.info.resolution + blind_radius;
    for(std::size_t cell = 0; cell < analysis.safe.size(); ++cell) {
        if(!analysis.safe[cell]) continue;
        const auto candidate = point(cell);
        if(depth(candidate) < minimum_depth) continue;
        const double distance = std::hypot(candidate.x - robot.x, candidate.y - robot.y);
        if(distance < MIN_CLEARANCE_STEP || distance >= nearest_distance ||
            near_position(candidate, blocked, BLOCKED_LEG_SEPARATION) ||
            !clear_segment(robot, candidate, analysis.region, blind_radius)) continue;
        nearest = cell;
        nearest_distance = distance;
    }
    if(nearest < 0) return {};
    return {point(nearest)};
}


// Continue inward from the doorway where a direct measured leg can expose more floor:
std::vector<RoomGeometry::Point> RoomGeometry::entry_observation_step(
    const Point & robot,
    const std::vector<Point> & blocked
) const
{
    const double start_depth = depth(robot);
    if(start_depth < clearance_ || start_depth >= 2.0 * clearance_ ||
        std::abs(lateral(robot)) > half_width_ - clearance_) {
        return {};
    }

    // Try a meaningful straight leg before allowing lateral frontier moves at the jambs:
    for(const double length : {0.55, 0.45, 0.35}) {
        Point candidate = robot;
        candidate.x += length * normal_x_;
        candidate.y += length * normal_y_;
        if(!near_position(candidate, blocked, BLOCKED_LEG_SEPARATION) &&
            return_segment_is_clear(robot, candidate)) {
            return {candidate};
        }
    }
    return {};
}


// Find minimum travel costs on the same clearance grid for observation and
// return. Diagonal moves keep both adjacent side cells clear at a corner.
RoomGeometry::Routes RoomGeometry::find_routes(
    const RoomAnalysis & analysis,
    int start,
    const std::vector<Point> & blocked
) const
{
    Routes routes;
    routes.allowed = analysis.safe;
    routes.travel.resize(map_.data.size(), std::numeric_limits<double>::infinity());
    routes.parent.resize(map_.data.size(), -1);
    const auto origin = point(start);
    for(std::size_t cell = 0; cell < routes.allowed.size(); ++cell) {
        if(!routes.allowed[cell]) continue;
        const auto position = point(cell);
        // Keep a few cells available around the starting pose so the robot
        // can retreat from the obstacle that blocked the previous leg.
        if(std::hypot(position.x - origin.x, position.y - origin.y) > MIN_CLEARANCE_STEP &&
            near_position(position, blocked, BLOCKED_LEG_SEPARATION)) routes.allowed[cell] = false;
    }

    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    queue.emplace(0.0, start);
    routes.travel[start] = 0.0;
    const int width = map_.info.width;
    while(!queue.empty()) {
        const auto [cost, current] = queue.top();
        queue.pop();
        if(cost > routes.travel[current]) continue;
        for(const int neighbor : neighbors(current, true)) {
            if(!routes.allowed[neighbor]) continue;
            const int dx = neighbor % width - current % width;
            const int dy = neighbor / width - current / width;
            if(dx != 0 && dy != 0 && (!routes.allowed[current + dx] ||
                !routes.allowed[current + dy * width])) continue;
            const double length = std::hypot(dx, dy) * map_.info.resolution;
            // A short detour can cost less time than driving alongside a wall.
            const double next = cost + length * (analysis.wide[neighbor] ? 1.0 : 1.8);
            if(next >= routes.travel[neighbor]) continue;
            routes.travel[neighbor] = next;
            routes.parent[neighbor] = current;
            queue.emplace(next, neighbor);
        }
    }
    return routes;
}


// Skip grid corners when the entire straight line has the required clearance:
std::vector<RoomGeometry::Point> RoomGeometry::straighten_route(
    const Routes & routes,
    const Point & robot,
    int start,
    int goal
) const
{
    // Follow the route parents back from the goal. Consume them from the other end:
    std::vector<int> reversed;
    for(int cell = goal; cell != start; cell = routes.parent[cell]) {
        reversed.push_back(cell);
    }

    std::vector<Point> waypoints;
    Point from = robot;
    while(!reversed.empty()) {
        // Try the farthest route cell within the leg length, then work back until clear:
        std::size_t next = reversed.size() - 1;
        while(next > 0) {
            const Point candidate = point(reversed[next - 1]);
            const double length = std::hypot(candidate.x - from.x, candidate.y - from.y);
            const bool within_leg_length = length <= MAX_SEGMENT_LENGTH;
            if(!within_leg_length) break;
            --next;
        }
        for(; next < reversed.size(); ++next) {
            if(clear_segment(from, point(reversed[next]), routes.allowed)) break;
        }
        if(next == reversed.size()) return {};

        from = point(reversed[next]);
        waypoints.push_back(from);
        reversed.resize(next);
    }
    return waypoints;
}


// Select an informative view and plan all interior legs before starting to move:
ObservationPlan RoomGeometry::plan_observation(
    const RoomAnalysis & analysis,
    const Point & robot,
    const std::vector<Point> & observed,
    const std::vector<Point> & blocked,
    const ObservationPreferences & preferences
) const
{
    // Precompute reachable routes from the Explorer's current map cell:
    const int first = index(robot.x, robot.y);
    if(first < 0 || !analysis.seed_valid || analysis.reaches_corridor) return {};
    auto entry_step = entry_observation_step(robot, blocked);
    if(!entry_step.empty()) return {std::move(entry_step), {}};
    const double robot_depth = depth(robot);
    // During entry, prefer space deeper into the room over another stop beside the jambs:
    const double minimum_depth = robot_depth < 0.80 && std::abs(lateral(robot)) < half_width_ ?
        robot_depth + 0.10 : -std::numeric_limits<double>::infinity();
    if(!analysis.safe[first]) {
        return {clearance_step(analysis, robot, blocked, minimum_depth), {}};
    }
    const auto routes = find_routes(analysis, first, blocked);

    // Sample the unknown-facing edge of each frontier to estimate its observation value:
    struct FrontierEdge {
        geometry_msgs::msg::Point position;
        double outward_x;
        double outward_y;
        double depth;
        double area;
        std::vector<geometry_msgs::msg::Point> prior_views;
    };
    std::vector<FrontierEdge> edges;
    const double resolution = map_.info.resolution;
    for(const auto & cluster : analysis.frontiers) {
        const std::size_t stride = std::max<std::size_t>(1, cluster.size() / 24);
        for(std::size_t sample = 0; sample < cluster.size(); sample += stride) {
            const int cell = cluster[sample];
            const auto boundary = point(cell);
            const double edge_length = std::min(stride, cluster.size() - sample) * resolution;
            for(const auto & direction : GRID_DIRECTIONS) {
                const double outward_x = grid_cosine_ * direction[0] - grid_sine_ * direction[1];
                const double outward_y = grid_sine_ * direction[0] + grid_cosine_ * direction[1];
                const int neighbor = index(
                    boundary.x + resolution * outward_x,
                    boundary.y + resolution * outward_y
                );
                if(neighbor >= 0 && (!unknown(neighbor) || door_cell(neighbor) ||
                    wall_edge(cell, neighbor) || raster_hole(neighbor))) {
                    continue;
                }

                // Approximate the unseen patch as a rectangle extending along the edge normal:
                double depth = resolution;
                while(depth + resolution <= UNKNOWN_LOOKAHEAD) {
                    const double lookahead = depth + resolution;
                    const int lookahead_cell = index(
                        boundary.x + lookahead * outward_x,
                        boundary.y + lookahead * outward_y
                    );
                    if(lookahead_cell >= 0 && !unknown(lookahead_cell)) break;
                    depth = lookahead;
                }
                FrontierEdge edge{boundary, outward_x, outward_y, depth, edge_length * depth, {}};

                // Retain prior views with a clear ray to this edge to downweight similar views:
                for(const auto & previous : observed) {
                    if(std::hypot(boundary.x - previous.x, boundary.y - previous.y) <= VIEW_RANGE &&
                        clear_segment(previous, boundary, analysis.region)) {
                        edge.prior_views.push_back(previous);
                    }
                }
                edges.push_back(std::move(edge));
            }
        }
    }

    // Score reachable viewpoints by observable area and the cost of reaching them:
    const auto score_view = [&](int candidate, std::vector<Point> * unknown_in_view) {
        const auto position = point(candidate);
        double visible_area = 0.0;
        for(const auto & edge : edges) {
            const double dx = edge.position.x - position.x;
            const double dy = edge.position.y - position.y;
            const double range = std::hypot(dx, dy);
            if(range < clearance_ || range > VIEW_RANGE) continue;

            // The normalized dot product is largest for a head-on view of the unknown edge:
            const double incidence = (dx * edge.outward_x + dy * edge.outward_y) / range;
            if(incidence <= 0.15 || !clear_segment(position, edge.position, analysis.region)) {
                continue;
            }

            // If an observation from the same side and a comparable range
            // left this cell unknown, prefer a different bearing around the
            // occluder or a substantially closer view. Keep the edge unresolved.
            double novelty = 1.0;
            for(const auto & previous : edge.prior_views) {
                const double previous_dx = edge.position.x - previous.x;
                const double previous_dy = edge.position.y - previous.y;
                const double previous_range = std::hypot(previous_dx, previous_dy);
                const double dot = dx * previous_dx + dy * previous_dy;
                if(previous_range <= 1.25 * range &&
                    dot > SIMILAR_VIEW_COSINE * range * previous_range) {
                    novelty = 0.2;
                    break;
                }
            }
            const double range_penalty = 1.0 + range * range;
            visible_area += novelty * edge.area * incidence / range_penalty;
            if(unknown_in_view) {
                // Keep the unknown samples behind each visible edge for the
                // selected destination. Coordinates remain valid if the grid resizes.
                for(double depth = resolution; depth <= edge.depth; depth += resolution) {
                    Point unseen = edge.position;
                    unseen.x += depth * edge.outward_x;
                    unseen.y += depth * edge.outward_y;
                    unknown_in_view->push_back(unseen);
                }
            }
        }
        const double travel_cost = preferences.travel_cost_weight * routes.travel[candidate];
        return visible_area / (1.0 + travel_cost);
    };

    // Sample reachable cells at metric spacing and keep the best complete route:
    ObservationPlan best;
    int best_view = -1;
    double best_score = 0.0;
    const int spacing = std::max(1, int(std::lround(VIEW_SAMPLE_SPACING / resolution)));
    for(std::size_t row = 0; row < map_.info.height; row += spacing) {
        for(std::size_t column = 0; column < map_.info.width; column += spacing) {
            const int candidate = row * map_.info.width + column;
            if(!std::isfinite(routes.travel[candidate])) continue;
            const auto position = point(candidate);
            if(depth(position) < minimum_depth) continue;
            if(std::hypot(robot.x - position.x, robot.y - position.y) < MIN_VIEW_TRAVEL) continue;
            if(near_position(position, observed, VISIT_SEPARATION)) continue;
            const double clearance_factor = analysis.wide[candidate] ? 1.0 : 0.6;
            const double base_score = score_view(candidate, nullptr) * clearance_factor;

            // Turn and revisit penalties lower the score, so prune before building a route:
            if(base_score <= best_score) continue;
            auto route = straighten_route(routes, robot, first, candidate);
            if(route.empty()) continue;
            if(std::isfinite(minimum_depth) &&
                depth(route.front()) < robot_depth - resolution) continue;

            double turn_cost = 0.0;
            if(preferences.recent_heading_in_map && preferences.direction_change_weight > 0.0) {
                const double dx = route.front().x - robot.x;
                const double dy = route.front().y - robot.y;
                const double turn = std::atan2(dy, dx) - *preferences.recent_heading_in_map;
                // Same direction costs zero. A reversal incurs the full turn weight.
                turn_cost = preferences.direction_change_weight * (1.0 - std::cos(turn)) / 2.0;
            }
            double revisit_cost = 0.0;
            if(preferences.revisit_weight > 0.0 && !preferences.travelled_in_map.empty()) {
                revisit_cost = preferences.revisit_weight *
                    repeated_route_fraction(robot, route, preferences);
            }
            // Divide by the relative costs so a revisit remains eligible if it is the only route:
            const double score = base_score / (1.0 + turn_cost + revisit_cost);
            if(score <= best_score) continue;
            best_score = score;
            best_view = candidate;
            best.waypoints = std::move(route);
        }
    }

    // Store only the winning view's targets so motion can stop if they are mapped en route:
    if(best_view >= 0) {
        score_view(best_view, &best.unknown_in_view);
    }
    return best;
}


// A planned view is redundant once every sampled target has map evidence:
bool RoomGeometry::view_is_observed(const std::vector<Point> & unknown_in_view) const
{
    if(unknown_in_view.empty()) return false;
    for(const auto & position : unknown_in_view) {
        const int cell = index(position.x, position.y);
        if(cell < 0 || (!free(cell) && !occupied(cell))) return false;
    }
    return true;
}


// Return to the measured entry pose on mapped floor. A short final segment
// can reach the entry even if the planning margin overlaps a jamb or unknown.
std::vector<RoomGeometry::Point> RoomGeometry::plan_return(
    const RoomAnalysis & analysis,
    const Point & robot,
    const Point & entry,
    const std::vector<Point> & blocked
) const
{
    const int first = index(robot.x, robot.y);
    const int goal = index(entry.x, entry.y);
    if(first < 0 || goal < 0 || !analysis.seed_valid || analysis.reaches_corridor ||
        !analysis.region[goal] || near_position(entry, blocked, BLOCKED_LEG_SEPARATION)) {
        return {};
    }
    if(!analysis.safe[first]) {
        return clearance_step(analysis, robot, blocked, -std::numeric_limits<double>::infinity());
    }

    const auto routes = find_routes(analysis, first, blocked);
    int best = -1;
    double best_cost = std::numeric_limits<double>::infinity();
    for(std::size_t cell = 0; cell < routes.travel.size(); ++cell) {
        if(!std::isfinite(routes.travel[cell])) continue;
        const auto position = point(cell);
        const double tail = std::hypot(position.x - entry.x, position.y - entry.y);
        const double cost = routes.travel[cell] + 2.0 * tail;
        if(tail > clearance_ + map_.info.resolution || cost >= best_cost ||
            !clear_segment(position, entry, analysis.region)) continue;
        best = cell;
        best_cost = cost;
    }
    if(best < 0) return {};
    auto waypoints = straighten_route(routes, robot, first, best);
    if(best != first && waypoints.empty()) return {};
    if(waypoints.empty() || std::hypot(waypoints.back().x - entry.x,
        waypoints.back().y - entry.y) > map_.info.resolution / 2.0) waypoints.push_back(entry);
    return waypoints;
}


// Connect the current pose to a measured checkpoint without cutting a corner:
bool RoomGeometry::return_segment_is_clear(const Point & start, const Point & end) const
{
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length = std::hypot(dx, dy);
    const double resolution = map_.info.resolution;
    const int samples = std::max(1, static_cast<int>(std::ceil(length / (0.5 * resolution))));
    for(int sample = 0; sample <= samples; ++sample) {
        const double fraction = static_cast<double>(sample) / samples;
        const double travelled = fraction * length;
        const int cell = index(start.x + fraction * dx, start.y + fraction * dy);
        if(cell < 0 || door_cell(cell) || occupied(cell)) return false;
        // Use the same short allowance for the shadow under the body as the
        // observation planner. The rest of the segment requires measured floor.
        if(!free(cell) && travelled > START_FOOTPRINT_RADIUS) return false;
        if(travelled > clearance_ && !has_clearance(cell, clearance_)) return false;
    }
    return true;
}

}
