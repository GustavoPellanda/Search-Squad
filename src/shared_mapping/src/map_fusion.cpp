#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/*
Compose independently optimized local SLAM grids into the sole structural /map.
Each input replaces its previous snapshot. Every output starts unknown and is
rebuilt from the latest complete snapshots, so changed local maps do not leave
permanently accumulated pixels behind. A temporarily stale source keeps its last
registered structure while current inputs continue mapping. Alignment comes from TF.
Within the sampled Scout track, its observed free floor takes precedence over
conflicting Explorer wall cells that could block corridor navigation.
This conservative raster fusion does not optimize trajectories between robots.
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
    };

    void receive_map(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid, std::size_t index);
    bool validate_map(const nav_msgs::msg::OccupancyGrid & grid, const Source & source) const;
    void compose_map();
    void record_scout_position();
    bool prepare_sources();
    void register_pending_map(Source & source, const rclcpp::Time & current_time);
    bool allocate_shared_grid(nav_msgs::msg::OccupancyGrid & result);
    void project_source(const Source & source, nav_msgs::msg::OccupancyGrid & result) const;
    void preserve_scout_floor(nav_msgs::msg::OccupancyGrid & result) const;
    static std::optional<int8_t> sample_grid(
        const nav_msgs::msg::OccupancyGrid & grid,
        const tf2::Vector3 & position_in_grid
    );
    void publish_status(bool usable);

    std::vector<Source> sources_;
    std::vector<rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr> subscriptions_;
    double resolution_ = 0.05;
    double map_timeout_ = 3.0;
    double scout_corridor_radius_ = 0.0;
    std::vector<tf2::Vector3> scout_track_;
    std::size_t max_cells_ = 2000000;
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
    scout_corridor_radius_ = declare_parameter("scout_corridor_radius", 0.0);
    const int max_cells = declare_parameter("max_cells", 2000000);
    if(!std::isfinite(resolution_) || resolution_ < 0.02 || resolution_ > 0.2 ||
        !std::isfinite(map_timeout_) || map_timeout_ <= 0.0 || max_cells < 100) {
        throw std::invalid_argument("Invalid fusion resolution, timeout or grid size limit");
    }
    if(!std::isfinite(scout_corridor_radius_) || scout_corridor_radius_ < 0.0) {
        throw std::invalid_argument("scout_corridor_radius must be finite and nonnegative");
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


// Validate grid dimensions, the expected map frame and planar map origin:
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


// Rebuild the public grid from registered snapshots and the measured Scout track:
void MapFusion::compose_map()
{
    record_scout_position();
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
    for(const auto & source : sources_) {
        project_source(source, result);
    }
    preserve_scout_floor(result);
    map_publisher_->publish(result);
    has_complete_map_ = true;
    publish_status(true);
    dirty_ = false;
}


// Record actual Scout positions in map from its SLAM and encoder TF chain:
void MapFusion::record_scout_position()
{
    if(scout_corridor_radius_ == 0.0) return;
    try {
        const auto pose = buffer_.lookupTransform(
            "map",
            sources_.front().name + "/base_footprint",
            tf2::TimePointZero
        );
        const double age = (now() - rclcpp::Time(pose.header.stamp)).seconds();
        const auto & translation = pose.transform.translation;
        if(age < -0.05 || age > 1.0 || !std::isfinite(translation.x) ||
            !std::isfinite(translation.y)) {
            return;
        }

        // Samples three grid cells apart overlap at the configured corridor radius.
        // Only add a disk at a measured pose, including when TF jumps across cells:
        const tf2::Vector3 point(translation.x, translation.y, 0.0);
        if(scout_track_.empty() || point.distance(scout_track_.back()) >= 3.0 * resolution_) {
            scout_track_.push_back(point);
            dirty_ = true;
        }
    }
    catch(const tf2::TransformException &) {
        // The first Scout map-to-odom transform arrives after its first accepted scan.
    }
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


// Project each source independently so occupied observations can be combined:
void MapFusion::project_source(
    const Source & source, nav_msgs::msg::OccupancyGrid & result
) const
{
    const auto & grid = *source.grid;
    const auto grid_from_map = source.map_from_grid.inverse();
    for(uint32_t row = 0; row < result.info.height; ++row) {
        for(uint32_t column = 0; column < result.info.width; ++column) {
            // Sample the source cell covering this output center. Forward projection
            // of source centers leaves holes and duplicates when maps are rotated.
            const auto center = grid_from_map * tf2::Vector3(
                result.info.origin.position.x + (column + 0.5) * resolution_,
                result.info.origin.position.y + (row + 0.5) * resolution_, 0.0
            );
            const auto occupancy = sample_grid(grid, center);
            if(!occupancy) continue;
            auto & target = result.data[column + row * result.info.width];
            target = std::max(target, *occupancy);
        }
    }
}


// Prefer Scout free observations only near the path it physically traversed:
void MapFusion::preserve_scout_floor(nav_msgs::msg::OccupancyGrid & result) const
{
    if(scout_track_.empty()) return;
    const auto & scout = sources_.front();
    const auto scout_grid_from_map = scout.map_from_grid.inverse();
    const double radius_squared = scout_corridor_radius_ * scout_corridor_radius_;
    const auto & origin = result.info.origin.position;

    for(const auto & point : scout_track_) {
        // Inspect a small grid rectangle around this pose, then keep only centers
        // within the circular band. Unknown Scout cells retain the ordinary fusion:
        const auto first_column = std::max(
            0.0, std::floor((point.x() - scout_corridor_radius_ - origin.x) / resolution_)
        );
        const auto first_row = std::max(
            0.0, std::floor((point.y() - scout_corridor_radius_ - origin.y) / resolution_)
        );
        const auto end_column = std::min(
            static_cast<double>(result.info.width),
            std::ceil((point.x() + scout_corridor_radius_ - origin.x) / resolution_)
        );
        const auto end_row = std::min(
            static_cast<double>(result.info.height),
            std::ceil((point.y() + scout_corridor_radius_ - origin.y) / resolution_)
        );
        if(first_column >= end_column || first_row >= end_row) continue;

        for(auto row = static_cast<uint32_t>(first_row); row < end_row; ++row) {
            for(auto column = static_cast<uint32_t>(first_column); column < end_column; ++column) {
                auto & target = result.data[column + row * result.info.width];
                if(target <= 0) continue;
                const tf2::Vector3 center(
                    origin.x + (column + 0.5) * resolution_,
                    origin.y + (row + 0.5) * resolution_,
                    0.0
                );
                if(center.distance2(point) > radius_squared) continue;

                const auto occupancy = sample_grid(*scout.grid, scout_grid_from_map * center);
                if(occupancy && *occupancy == 0) {
                    target = 0;
                }
            }
        }
    }
}


// Sample the cell containing a point expressed from the source grid origin:
std::optional<int8_t> MapFusion::sample_grid(
    const nav_msgs::msg::OccupancyGrid & grid,
    const tf2::Vector3 & position_in_grid
)
{
    const double column = std::floor(position_in_grid.x() / grid.info.resolution);
    const double row = std::floor(position_in_grid.y() / grid.info.resolution);
    if(column < 0 || row < 0 || column >= grid.info.width || row >= grid.info.height) {
        return std::nullopt;
    }
    return grid.data[static_cast<std::size_t>(column) +
        static_cast<std::size_t>(row) * grid.info.width];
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
