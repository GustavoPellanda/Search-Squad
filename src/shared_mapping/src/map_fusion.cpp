#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <squad_interfaces/msg/entrance_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{
constexpr double DOOR_SEAL_MARGIN = 0.20;  // Metres for wall depth and jamb uncertainty.
constexpr double CORRIDOR_SEED_DEPTH = 0.75;
constexpr double ROOM_SEED_DEPTH = 0.60;
constexpr int MAX_FREE_OCCUPANCY = 35;
constexpr int MIN_WALL_OCCUPANCY = 65;

struct Doorway
{
    double x;
    double y;
    double inward_x;
    double inward_y;
    double half_width;

    double depth(double map_x, double map_y) const
    {
        return (map_x - x) * inward_x + (map_y - y) * inward_y;
    }

    double lateral(double map_x, double map_y) const
    {
        return -(map_x - x) * inward_y + (map_y - y) * inward_x;
    }
};

// Index cells in the axis-aligned output raster in map coordinates.
class Raster
{
    public:

    explicit Raster(const nav_msgs::msg::MapMetaData & info)
        : width_(info.width), height_(info.height), resolution_(info.resolution),
          origin_x_(info.origin.position.x), origin_y_(info.origin.position.y) {}

    int index(double x, double y) const;
    int offset(int cell, int dx, int dy) const;
    std::pair<double, double> center(int cell) const;
    std::array<int, 4> neighbors(int cell) const;

    private:

    int width_;
    int height_;
    double resolution_;
    double origin_x_;
    double origin_y_;
};


// Convert map coordinates to a cell, reporting points outside the shared grid:
int Raster::index(double x, double y) const
{
    const double column = std::floor((x - origin_x_) / resolution_);
    const double row = std::floor((y - origin_y_) / resolution_);
    if(!std::isfinite(column) || !std::isfinite(row) ||
        column < 0 || column >= width_ || row < 0 || row >= height_) return -1;
    return int(row) * width_ + int(column);
}


std::pair<double, double> Raster::center(int cell) const
{
    return {origin_x_ + (cell % width_ + 0.5) * resolution_,
            origin_y_ + (cell / width_ + 0.5) * resolution_};
}


// Apply a grid offset without wrapping into the next row:
int Raster::offset(int cell, int dx, int dy) const
{
    const int column = cell % width_ + dx;
    const int row = cell / width_ + dy;
    if(column < 0 || column >= width_ || row < 0 || row >= height_) return -1;
    return row * width_ + column;
}


// Use edge-sharing connectivity so a flood cannot pass diagonally through a corner:
std::array<int, 4> Raster::neighbors(int cell) const
{
    const int column = cell % width_;
    const int row = cell / width_;
    return {column > 0 ? cell - 1 : -1, column + 1 < width_ ? cell + 1 : -1,
            row > 0 ? cell - width_ : -1, row + 1 < height_ ? cell + width_ : -1};
}


bool is_free(int8_t value)
{
    return value >= 0 && value <= MAX_FREE_OCCUPANCY;
}
}

/*
Compose independently optimized local SLAM grids into the sole structural /map.
Each input replaces its previous snapshot. Every output starts unknown and is
rebuilt from the latest complete snapshots, so changed local maps do not leave
permanently accumulated pixels behind. A temporarily stale source keeps its last
registered structure while current inputs continue mapping. Alignment comes from TF.
In the dispatched mission, Scout supplies the corridor and Explorer grids
contribute measured cells connected to reserved doorways on the room side.
*/
class MapFusion : public rclcpp::Node
{
    public:

    MapFusion();

    private:

    struct Source
    {
        std::string name;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr pending;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
        tf2::Transform map_from_local;
        tf2::Transform map_from_grid;
        std::size_t known = 0;
        bool fresh = false;
        std::vector<Doorway> rooms;
        rclcpp::Subscription<squad_interfaces::msg::EntranceArray>::SharedPtr rooms_subscription;
    };

    void receive_map(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, std::size_t index);
    void receive_rooms(squad_interfaces::msg::EntranceArray::ConstSharedPtr rooms, std::size_t index);
    bool validate_map(const nav_msgs::msg::OccupancyGrid & grid, const Source & source) const;
    void compose_map();
    bool prepare_sources();
    void register_pending_map(Source & source, const rclcpp::Time & current_time);
    bool allocate_shared_grid(nav_msgs::msg::OccupancyGrid & result);
    void project_source(const Source & source, const nav_msgs::msg::MapMetaData & info,
        std::vector<int8_t> & cells) const;
    std::vector<uint8_t> scout_corridor(const nav_msgs::msg::OccupancyGrid & scout) const;
    std::vector<uint8_t> scout_wall_guard(const nav_msgs::msg::OccupancyGrid & scout,
        const std::vector<uint8_t> & corridor) const;
    void merge_rooms(const Source & source, const std::vector<uint8_t> & corridor,
        const std::vector<uint8_t> & wall_guard,
        nav_msgs::msg::OccupancyGrid & result) const;
    void publish_status(bool usable);

    std::vector<Source> sources_;
    std::vector<rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr> subscriptions_;
    double resolution_ = 0.05;
    double map_timeout_ = 3.0;
    double corridor_wall_guard_ = 0.0;
    std::size_t max_cells_ = 2000000;
    bool room_only_fusion_ = false;
    bool dirty_ = true;
    bool has_complete_map_ = false;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};


MapFusion::MapFusion() : Node("map_fusion"), buffer_(get_clock()), listener_(buffer_)
{
    const auto names = declare_parameter<std::vector<std::string>>(
        "robots", {"scout", "explorer_1", "explorer_2"}
    );
    if(names != std::vector<std::string>{"scout", "explorer_1", "explorer_2"}) {
        throw std::invalid_argument("robots must be scout, explorer_1, explorer_2 in order");
    }
    resolution_ = declare_parameter("resolution", 0.05);
    map_timeout_ = declare_parameter("map_timeout", 3.0);
    corridor_wall_guard_ = declare_parameter("corridor_wall_guard", 0.0);
    room_only_fusion_ = declare_parameter("room_only_fusion", false);
    const int max_cells = declare_parameter("max_cells", 2000000);
    if(!std::isfinite(resolution_) || resolution_ < 0.02 || resolution_ > 0.2 ||
        !std::isfinite(map_timeout_) || map_timeout_ <= 0.0 || max_cells < 100) {
        throw std::invalid_argument("Invalid fusion resolution, timeout or grid size limit");
    }
    if(!std::isfinite(corridor_wall_guard_) || corridor_wall_guard_ < 0.0 ||
        corridor_wall_guard_ > 1.0) {
        throw std::invalid_argument("corridor_wall_guard must be between 0 and 1 metre");
    }
    max_cells_ = static_cast<std::size_t>(max_cells);
    sources_.resize(names.size());
    for(std::size_t index = 0; index < names.size(); ++index) {
        sources_[index].name = names[index];
        subscriptions_.push_back(create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/" + names[index] + "/local_map", rclcpp::QoS(1).reliable().transient_local(),
            [this, index](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
                receive_map(grid, index);
            }
        ));
        if(room_only_fusion_ && index != 0) {
            sources_[index].rooms_subscription =
                create_subscription<squad_interfaces::msg::EntranceArray>(
                    "/" + names[index] + "/mapping_rooms",
                    rclcpp::QoS(1).reliable().transient_local(),
                    [this, index](squad_interfaces::msg::EntranceArray::ConstSharedPtr rooms) {
                        receive_rooms(rooms, index);
                    }
                );
        }
    }
    map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(1).reliable().transient_local()
    );
    status_publisher_ = create_publisher<std_msgs::msg::String>(
        "/mapping/contributions", rclcpp::QoS(1).reliable().transient_local()
    );
    timer_ = create_wall_timer(std::chrono::milliseconds(500),
        std::bind(&MapFusion::compose_map, this));
}


// Validate before replacing a source; malformed messages never erase a valid snapshot:
void MapFusion::receive_map(
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, std::size_t index
)
{
    auto & source = sources_[index];
    if(!validate_map(*grid, source)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Rejected %s map: check frame, uniform resolution and grid metadata", source.name.c_str());
        return;
    }
    const double age = (now() - rclcpp::Time(grid->header.stamp)).seconds();
    if(age < -0.05 || age > map_timeout_) return;
    const auto & latest = source.pending ? source.pending : source.grid;
    if(latest && rclcpp::Time(grid->header.stamp) < rclcpp::Time(latest->header.stamp)) return;
    source.pending = grid;
}


// Accept a complete retained snapshot of the reserved entrances in the shared frame:
void MapFusion::receive_rooms(
    squad_interfaces::msg::EntranceArray::ConstSharedPtr rooms, std::size_t index
)
{
    if(rooms->header.frame_id != "map") return;
    std::vector<Doorway> doorways;
    for(const auto & entrance : rooms->entrances) {
        const auto & position = entrance.pose.position;
        const auto & rotation = entrance.pose.orientation;
        const double length_squared = rotation.z * rotation.z + rotation.w * rotation.w;
        if(entrance.header.frame_id != "map" || !std::isfinite(position.x) ||
            !std::isfinite(position.y) || !std::isfinite(entrance.width) ||
            entrance.width <= 0.0 || !std::isfinite(length_squared) ||
            std::abs(length_squared - 1.0) > 0.01 ||
            !(std::abs(rotation.x) <= 0.001 && std::abs(rotation.y) <= 0.001)) return;
        const double yaw = 2.0 * std::atan2(rotation.z, rotation.w);
        doorways.push_back({position.x, position.y, std::cos(yaw), std::sin(yaw),
                            entrance.width / 2.0});
    }
    sources_[index].rooms = std::move(doorways);
    dirty_ = true;
}


// Validate geometry before the local grid can contribute to the shared raster:
bool MapFusion::validate_map(
    const nav_msgs::msg::OccupancyGrid & grid, const Source & source
) const
{
    const std::string expected_frame = source.name == "scout" ? "map" : source.name + "/slam_map";
    if(grid.header.frame_id != expected_frame || grid.header.stamp.sec < 0 ||
        grid.header.stamp.nanosec >= 1000000000U) return false;
    const auto cells = static_cast<std::size_t>(grid.info.width) * grid.info.height;
    if(cells == 0 || cells > max_cells_ || grid.data.size() != cells) return false;
    // This increment uses uniform-resolution SLAMs; do not silently undersample
    // coarser cells by projecting just their centers into a finer output grid.
    if(!std::isfinite(grid.info.resolution) ||
        std::abs(grid.info.resolution - resolution_) > 1e-6) return false;
    const auto & p = grid.info.origin.position;
    const auto & q = grid.info.origin.orientation;
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(norm) ||
        std::abs(norm - 1.0) > 0.01 || std::abs(q.x) > 0.001 || std::abs(q.y) > 0.001) {
        return false;
    }
    return std::all_of(grid.data.begin(), grid.data.end(),
        [](int8_t value) { return value >= -1 && value <= 100; });
}


void MapFusion::compose_map()
{
    if(!prepare_sources()) {
        // Keep the last coherent retained map, without refreshing its acquisition stamp.
        publish_status(false);
        return;
    }
    if(!dirty_) {
        publish_status(true);
        return;
    }
    nav_msgs::msg::OccupancyGrid result;
    if(!allocate_shared_grid(result)) {
        publish_status(false);
        return;
    }
    if(room_only_fusion_) {
        project_source(sources_.front(), result.info, result.data);
        const auto corridor = scout_corridor(result);
        if(!corridor.empty()) {
            const auto wall_guard = scout_wall_guard(result, corridor);
            for(std::size_t index = 1; index < sources_.size(); ++index) {
                merge_rooms(sources_[index], corridor, wall_guard, result);
            }
        }
    }
    else {
        for(const auto & source : sources_) project_source(source, result.info, result.data);
    }
    map_publisher_->publish(result);
    has_complete_map_ = true;
    publish_status(true);
    dirty_ = false;
}


// Bootstrap with all sources, then keep known structure if a source stops updating:
bool MapFusion::prepare_sources()
{
    const auto current_time = now();
    bool all_registered = true;
    bool all_fresh = true;
    bool any_fresh = false;
    for(auto & source : sources_) {
        register_pending_map(source, current_time);
        source.fresh = false;
        if(!source.grid) {
            all_registered = false;
            all_fresh = false;
            continue;
        }
        const double age = (current_time - rclcpp::Time(source.grid->header.stamp)).seconds();
        if(age < -0.05) all_registered = false;
        source.fresh = age >= -0.05 && age <= map_timeout_;
        all_fresh = all_fresh && source.fresh;
        any_fresh = any_fresh || source.fresh;
    }
    return all_registered && (has_complete_map_ ? any_fresh : all_fresh);
}


// Register a complete grid against the fixed map anchor before replacing the accepted grid:
void MapFusion::register_pending_map(Source & source, const rclcpp::Time & current_time)
{
    if(!source.pending) return;
    const double age = (current_time - rclcpp::Time(source.pending->header.stamp)).seconds();
    if(age < -0.05 || age > map_timeout_) {
        source.pending.reset();
        return;
    }

    // SLAM establishes this static map-to-map edge once. Only the grid origin
    // may move as observed bounds grow. Keep both parts of each accepted snapshot.
    if(!source.grid) {
        try {
            if(source.name == "scout") source.map_from_local.setIdentity();
            else {
                tf2::fromMsg(buffer_.lookupTransform(
                    "map", source.pending->header.frame_id, tf2::TimePointZero).transform,
                    source.map_from_local);
            }
        }
        catch(const tf2::TransformException &) {
            return;
        }
    }
    tf2::Transform local_from_grid;
    tf2::fromMsg(source.pending->info.origin, local_from_grid);
    source.map_from_grid = source.map_from_local * local_from_grid;
    source.grid = std::move(source.pending);
    source.known = static_cast<std::size_t>(std::count_if(
        source.grid->data.begin(), source.grid->data.end(), [](int8_t value) { return value >= 0; }
    ));
    dirty_ = true;
}


// Find the union of all four transformed corners, including rotated grid origins:
bool MapFusion::allocate_shared_grid(nav_msgs::msg::OccupancyGrid & result)
{
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = min_x;
    double max_x = -min_x;
    double max_y = -min_x;
    rclcpp::Time stamp(0, 0, get_clock()->get_clock_type());
    for(const auto & source : sources_) {
        const auto & info = source.grid->info;
        const double width = info.width * info.resolution;
        const double height = info.height * info.resolution;
        for(const double x : {0.0, width}) {
            for(const double y : {0.0, height}) {
                const auto corner = source.map_from_grid * tf2::Vector3(x, y, 0.0);
                min_x = std::min(min_x, corner.x());
                min_y = std::min(min_y, corner.y());
                max_x = std::max(max_x, corner.x());
                max_y = std::max(max_y, corner.y());
            }
        }
        stamp = std::max(stamp, rclcpp::Time(source.grid->header.stamp));
    }
    min_x = std::floor(min_x / resolution_) * resolution_;
    min_y = std::floor(min_y / resolution_) * resolution_;
    const double width = std::ceil((max_x - min_x) / resolution_);
    const double height = std::ceil((max_y - min_y) / resolution_);
    if(!std::isfinite(width * height) || width * height > max_cells_ ||
        width <= 0 || height <= 0) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
            "Aligned map union exceeds configured max_cells");
        return false;
    }
    result.header.frame_id = "map";
    result.header.stamp = stamp;
    result.info.resolution = resolution_;
    result.info.width = static_cast<uint32_t>(width);
    result.info.height = static_cast<uint32_t>(height);
    result.info.origin.position.x = min_x;
    result.info.origin.position.y = min_y;
    result.info.origin.orientation.w = 1.0;
    result.data.assign(result.info.width * result.info.height, -1);
    return true;
}


// Sample source evidence at each output cell center using its registered grid transform:
void MapFusion::project_source(
    const Source & source, const nav_msgs::msg::MapMetaData & info,
    std::vector<int8_t> & cells
) const
{
    const auto & grid = *source.grid;
    const auto grid_from_map = source.map_from_grid.inverse();
    for(uint32_t row = 0; row < info.height; ++row) {
        for(uint32_t column = 0; column < info.width; ++column) {
            // Sample the source cell covering this output center. Forward projection
            // of source centers leaves holes and duplicates when maps are rotated.
            const auto center = grid_from_map * tf2::Vector3(
                info.origin.position.x + (column + 0.5) * resolution_,
                info.origin.position.y + (row + 0.5) * resolution_, 0.0
            );
            const int x = static_cast<int>(std::floor(center.x() / grid.info.resolution));
            const int y = static_cast<int>(std::floor(center.y() / grid.info.resolution));
            if(x < 0 || y < 0 || x >= static_cast<int>(grid.info.width) ||
                y >= static_cast<int>(grid.info.height)) continue;
            auto & target = cells[column + row * info.width];
            // Conservative independent-map fusion: occupied wins over free.
            // Start over for every composition; repeated grids do not increase confidence.
            target = std::max(target, grid.data[x + y * grid.info.width]);
        }
    }
}


// Trace Scout-observed corridor floor from the outside of reserved doors:
std::vector<uint8_t> MapFusion::scout_corridor(
    const nav_msgs::msg::OccupancyGrid & scout
) const
{
    std::vector<Doorway> doors;
    for(const auto & source : sources_) {
        doors.insert(doors.end(), source.rooms.begin(), source.rooms.end());
    }
    if(doors.empty()) return {};

    const Raster raster(scout.info);
    std::vector<uint8_t> sealed(scout.data.size(), false);
    const double seal_margin = DOOR_SEAL_MARGIN + resolution_ / std::sqrt(2.0);
    for(std::size_t cell = 0; cell < sealed.size(); ++cell) {
        const auto [x, y] = raster.center(cell);
        // Seal finite openings for the flood only. The output keeps the actual doorway.
        sealed[cell] = std::any_of(doors.begin(), doors.end(),
            [x, y, seal_margin](const Doorway & door) {
                return std::abs(door.depth(x, y)) <= seal_margin &&
                    std::abs(door.lateral(x, y)) <= door.half_width + seal_margin;
            });
    }

    std::vector<uint8_t> corridor(scout.data.size(), false);
    std::vector<int> pending;
    const auto enqueue = [&](int cell) {
        if(cell < 0 || sealed[cell] || corridor[cell] || !is_free(scout.data[cell])) return;
        corridor[cell] = true;
        pending.push_back(cell);
    };
    for(const auto & door : doors) {
        // Check a short strip outside each threshold for measured corridor floor.
        for(double depth = seal_margin + resolution_; depth <= CORRIDOR_SEED_DEPTH;
            depth += resolution_) {
            for(double side : {0.0, -door.half_width / 2.0, door.half_width / 2.0}) {
                enqueue(raster.index(door.x - depth * door.inward_x - side * door.inward_y,
                                     door.y - depth * door.inward_y + side * door.inward_x));
            }
        }
    }
    if(pending.empty()) return {};
    for(std::size_t index = 0; index < pending.size(); ++index) {
        for(const int neighbor : raster.neighbors(pending[index])) enqueue(neighbor);
    }
    return corridor;
}


// Reserve a band around Scout walls that directly border the mapped corridor:
std::vector<uint8_t> MapFusion::scout_wall_guard(
    const nav_msgs::msg::OccupancyGrid & scout, const std::vector<uint8_t> & corridor
) const
{
    std::vector<uint8_t> guard(scout.data.size(), false);
    if(corridor_wall_guard_ == 0.0) return guard;

    std::vector<std::pair<int, int>> offsets;
    const int radius = static_cast<int>(std::ceil(corridor_wall_guard_ / resolution_));
    for(int dy = -radius; dy <= radius; ++dy) {
        for(int dx = -radius; dx <= radius; ++dx) {
            if(std::hypot(dx, dy) * resolution_ <= corridor_wall_guard_) {
                offsets.emplace_back(dx, dy);
            }
        }
    }
    const Raster raster(scout.info);
    for(std::size_t cell = 0; cell < scout.data.size(); ++cell) {
        if(scout.data[cell] < MIN_WALL_OCCUPANCY) continue;
        const auto neighbors = raster.neighbors(cell);
        const bool borders_corridor = std::any_of(neighbors.begin(), neighbors.end(),
            [&corridor](int neighbor) { return neighbor >= 0 && corridor[neighbor]; });
        if(!borders_corridor) continue;
        for(const auto & [dx, dy] : offsets) {
            const int nearby = raster.offset(cell, dx, dy);
            if(nearby >= 0) guard[nearby] = true;
        }
    }
    return guard;
}


// Merge measured room floor and the surfaces bordering it, without crossing the corridor:
void MapFusion::merge_rooms(
    const Source & source, const std::vector<uint8_t> & corridor,
    const std::vector<uint8_t> & wall_guard,
    nav_msgs::msg::OccupancyGrid & result
) const
{
    if(source.rooms.empty()) return;
    std::vector<int8_t> observed(result.data.size(), -1);
    project_source(source, result.info, observed);
    const Raster raster(result.info);
    const double cell_margin = resolution_ / std::sqrt(2.0);
    for(const auto & door : source.rooms) {
        std::vector<uint8_t> accepted(observed.size(), false);
        std::vector<int> floor;
        const auto accept = [&](int cell) {
            if(cell < 0 || corridor[cell] || accepted[cell] || observed[cell] < 0) return;
            const auto [x, y] = raster.center(cell);
            const double depth = door.depth(x, y);
            if(depth <= cell_margin) return;
            accepted[cell] = true;

            // Preserve measured free floor across the aperture where a shifted wall
            // from the Explorer could otherwise close the Scout's opening.
            const bool in_opening = depth <= DOOR_SEAL_MARGIN + cell_margin &&
                std::abs(door.lateral(x, y)) <= door.half_width;

            // A shifted copy can land beyond the last Scout wall cell, on
            // unknown floor. Reserve that wall's neighborhood for the Scout
            // while keeping observed free room cells eligible for fusion.
            const bool duplicate_wall_band = wall_guard[cell] && !is_free(observed[cell]);
            if(!duplicate_wall_band && !(in_opening && is_free(result.data[cell]))) {
                result.data[cell] = std::max(result.data[cell], observed[cell]);
            }
            if(is_free(observed[cell])) floor.push_back(cell);
        };

        // Start on measured floor just inside the opening. Grow through only
        // edge-connected free cells, and include the measured surfaces they touch.
        for(double depth = resolution_; depth <= ROOM_SEED_DEPTH; depth += resolution_) {
            for(double side : {0.0, -door.half_width / 2.0, door.half_width / 2.0}) {
                const int seed = raster.index(door.x + depth * door.inward_x - side * door.inward_y,
                                              door.y + depth * door.inward_y + side * door.inward_x);
                if(seed >= 0 && is_free(observed[seed])) accept(seed);
            }
        }
        for(std::size_t index = 0; index < floor.size(); ++index) {
            for(const int neighbor : raster.neighbors(floor[index])) accept(neighbor);
        }
    }
}


// Report full freshness separately from continued use of a complete snapshot:
void MapFusion::publish_status(bool usable)
{
    const bool ready = usable && std::all_of(sources_.begin(), sources_.end(),
        [](const Source & source) { return source.fresh; });
    std::ostringstream text;
    text << "{\"ready\":" << (ready ? "true" : "false")
         << ",\"usable\":" << (usable ? "true" : "false") << ",\"sources\":[";
    for(std::size_t index = 0; index < sources_.size(); ++index) {
        if(index != 0) text << ',';
        text << "{\"robot\":\"" << sources_[index].name
             << "\",\"known_cells\":" << sources_[index].known
             << ",\"fresh\":" << (sources_[index].fresh ? "true" : "false") << '}';
    }
    text << "]}";
    std_msgs::msg::String status;
    status.data = text.str();
    status_publisher_->publish(status);
}


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapFusion>());
    rclcpp::shutdown();
    return 0;
}
