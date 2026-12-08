#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <explorer/room_geometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>
#include <squad_interfaces/action/explore_room.hpp>
#include <squad_interfaces/msg/control_lease.hpp>
#include <squad_interfaces/msg/robot_event.hpp>
#include <squad_interfaces/srv/set_control.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

/*
Coordinate one ExploreRoom task. Approach and entry may be delivered by the
dispatcher. Inside the room, select views in the robot's registered local grid
and track short legs and the return trace in encoder odometry. Only the leased
reactive source can move the robot. Mapping and the verified exit are independent.
*/
class RoomExplorer : public rclcpp::Node
{
    public:

    RoomExplorer();

    private:

    using Task = squad_interfaces::action::ExploreRoom;
    using TaskHandle = rclcpp_action::ServerGoalHandle<Task>;
    using Navigate = nav2_msgs::action::NavigateToPose;
    using NavHandle = rclcpp_action::ClientGoalHandle<Navigate>;
    using Pose = geometry_msgs::msg::Pose;
    using StampedPose = geometry_msgs::msg::PoseStamped;
    using Point = geometry_msgs::msg::Point;

    enum class Stage {
        IDLE, CLAIM, APPROACH, ENTER, OBSERVE, EXPLORE, SWEEP,
        RETURN, EXIT, REPORT, CANCEL_WAIT, FAULT
    };
    enum class Motion { MOVING, REACHED, STALLED };

    // Simulated seconds for motion and observation, monotonic seconds for lease/service expiry.
    static constexpr double SUPERVISOR_TIMEOUT = 0.8;
    static constexpr double CONTROL_ACK_TIMEOUT = 3.0;
    static constexpr double MAP_TIMEOUT = 2.5;
    static constexpr double LEG_TIMEOUT = 52.0;  // A 2 m leg may be slowed near obstacles.
    static constexpr double EXIT_WALL_TIMEOUT = 45.0;
    static constexpr double STALL_TIMEOUT = 6.0;
    static constexpr double POSITION_TOLERANCE = 0.07;
    static constexpr double RETURN_LINE_TOLERANCE = 0.045;
    static constexpr double RETURN_LEG_LENGTH = 1.75;
    static constexpr double ENTRY_VIEW_TRAVEL = 0.65;
    static constexpr double TRAVEL_SPEED = 0.12;
    static constexpr double TURN_SPEED = 0.38;
    static constexpr double EXIT_SPEED = 0.10;
    static constexpr double EXIT_TURN_SPEED = 0.35;
    static constexpr double EXIT_LOOKAHEAD = 0.50;
    static constexpr double EXIT_STAGING_DEPTH = 0.50;
    static constexpr double EXIT_DOOR_SEARCH_DEPTH = 0.85;  // Metres from the assigned wall plane.
    static constexpr double EXIT_HEADING_TOLERANCE = 0.28;
    static constexpr double EXIT_RECHECK_SECONDS = 4.0;  // Wall time to find the same opening.
    static constexpr double EXIT_SETTLE_SECONDS = 0.30;   // Scan time after requesting a stop.
    static constexpr int MAX_EXIT_RECHECKS = 2;
    static constexpr double MIN_ROOM_AREA = 1.0;  // Square metres before a region can close.
    static constexpr double RETRY_AREA_GAIN = 0.5;  // Square metres before retesting blocked legs.
    static constexpr double EXPLORATION_AREA_GAIN = 0.5;  // Square metres of new connected floor.
    static constexpr double EXPLORATION_COVERAGE_GAIN = 0.02;  // Newly resolved room fraction.
    static constexpr double SWEEP_SECONDS = 5.0;
    static constexpr int COMPLETION_MAPS = 4;
    static constexpr int UNRESOLVED_MAPS = 4;
    static constexpr int RETURN_PLANS = 3;
    static constexpr int RETURN_RECOVERIES = 2;
    static constexpr double RECOVERY_TRAVEL = 0.45;
    static constexpr double RECOVERY_SPEED = 0.07;

    struct Waypoint {
        Point map;
        Point odom;
    };
    struct ReturnRecovery {
        Point start;
        double heading;
        double direction;
    };
    struct ExitRecheck {
        std::chrono::steady_clock::time_point started;
        double first_scan_time;
    };

    void validate_parameters() const;
    rclcpp_action::GoalResponse receive_task(
        const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal> goal
    );
    rclcpp_action::CancelResponse cancel_task(const std::shared_ptr<TaskHandle> goal);
    void accept_task(const std::shared_ptr<TaskHandle> goal);
    void map_callback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message);
    void scan_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr message);
    void lease_callback(squad_interfaces::msg::ControlLease::ConstSharedPtr message);
    void control_loop();
    bool mode_ready(const std::string & mode);
    void mode_response(rclcpp::Client<squad_interfaces::srv::SetControl>::SharedFuture future);
    void navigate(const StampedPose & pose, Stage stage);
    void navigation_response(const NavHandle::SharedPtr & handle);
    void navigation_result(const NavHandle::WrappedResult & result);
    bool read_map_pose(StampedPose & pose);
    bool read_odometry(const rclcpp::Time & stamp, Pose & pose);
    void start_exploration(const StampedPose & pose);
    void start_observation();
    void observe(const StampedPose & pose, const Pose & odometry);
    void evaluate_room(const StampedPose & pose, const Pose & odometry);
    bool start_entry_view(const Pose & pose, const Pose & odometry);
    bool entry_strip_is_clear(double travel);
    bool exploration_progress_expired() const;
    void set_route(const std::vector<Point> & route, const Pose & pose, const Pose & odometry);
    bool target_matches_map(const Pose & pose, const Pose & odometry) const;
    void explore(const StampedPose & pose, const Pose & odometry);
    bool current_view_is_observed();
    void record_exploration_travel(const Point & position_in_map, const Point & position_in_odom);
    void record_return_point(const Point & position_in_odom);
    void sweep();
    Motion drive_to(
        const Point & target,
        const Pose & odometry,
        bool allow_reverse,
        const Pose * progress = nullptr
    );
    bool motion_stalled(const Pose & measured_pose);
    void publish_motion(double linear, double angular);
    void begin_return(const std::string & reason);
    void follow_return_path(const Pose & pose, const Pose & odometry);
    void plan_return(const Pose & pose, const Pose & odometry);
    void follow_return_trace(const Pose & pose, const Pose & odometry);
    bool select_return_checkpoint(const Pose & pose, const Pose & odometry);
    bool near_assigned_door(const Pose & pose) const;
    bool wait_for_exit_observation(const Pose & pose);
    bool try_start_exit(const Pose & pose, const Pose & odometry);
    std::optional<Point> observe_exit_door(const Point & center, double inward);
    bool start_return_recovery(const Pose & pose, const Pose & odometry);
    void recover_return(const Pose & odometry);
    void prepare_exit(const Pose & pose, const Pose & odometry,
        const std::optional<Point> & observed_door = std::nullopt);
    void cross_exit(const Pose & pose, const Pose & odometry);
    void recheck_exit(const Pose & pose, const Pose & odometry);
    void project_exit_into_map(const Pose & pose, const Pose & odometry);
    void finish_task();
    void complete_action(bool success);
    void fault(const std::string & reason);
    void transition(Stage stage, const std::string & detail);
    void publish_status();
    void publish_markers(
        const explorer::RoomGeometry & geometry, const explorer::RoomAnalysis & analysis
    );
    std::string phase() const;

    static double yaw(const geometry_msgs::msg::Quaternion & rotation);
    static double distance(const Point & a, const Point & b);
    static Point project_point(const Point & point, const Pose & from, const Pose & to);
    double doorway_depth(const Point & point) const;
    double doorway_lateral(const Point & point) const;
    double odometric_doorway_depth(const Point & point) const;

    std::string robot_;
    Stage stage_ = Stage::IDLE;
    std::shared_ptr<TaskHandle> task_;
    Task::Goal assignment_;
    std::string mapping_status_ = "NOT_STARTED";
    std::string reason_;
    bool entered_ = false;
    bool returned_ = false;
    bool entry_already_reached_ = false;
    bool require_local_map_ = false;
    bool cancel_requested_ = false;
    bool cancel_sent_ = false;
    bool nav_pending_ = false;
    bool nav_done_ = false;
    bool nav_success_ = false;
    NavHandle::SharedPtr nav_handle_;

    // Anchor the doorway at ingress, or renew it with both jambs seen by LiDAR.
    Point entry_in_map_;
    Point door_in_odom_;
    double inward_yaw_in_odom_ = 0.0;
    Point exit_center_in_odom_;
    double exit_yaw_in_odom_ = 0.0;
    Point exit_center_in_map_;
    double exit_yaw_in_map_ = 0.0;
    std::optional<ExitRecheck> exit_recheck_;
    std::optional<std::chrono::steady_clock::time_point> door_observation_started_;
    int exit_rechecks_ = 0;
    bool reverse_exit_ = true;
    // Encoder checkpoints survive a SLAM correction while we plan in map.
    std::vector<Point> return_path_in_odom_;
    std::optional<std::size_t> return_checkpoint_;
    std::vector<Waypoint> route_;
    int return_plans_ = 0;
    int return_recoveries_ = 0;
    bool retracing_ = false;
    std::optional<ReturnRecovery> return_recovery_;
    std::chrono::steady_clock::time_point return_started_at_{};
    Pose progress_pose_;
    bool reverse_leg_ = false;
    double motion_started_ = -1.0;
    double progress_time_ = 0.0;

    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
    std::vector<Point> observed_in_odom_;
    std::vector<Point> blocked_in_odom_;
    std::vector<Point> unknown_in_current_view_;
    // Observation preferences use the measured map-frame trace. Keep the
    // matching encoder sample to distinguish travel from a map correction.
    explorer::ObservationPreferences observation_preferences_;
    Point last_travel_sample_in_odom_;
    double travel_sample_spacing_ = 0.30;
    double last_map_stamp_ = -1.0;
    double floor_at_retry_ = 0.0;
    double largest_observed_floor_ = 0.0;
    double floor_at_progress_ = 0.0;
    double coverage_at_progress_ = 0.0;
    double last_exploration_progress_ = 0.0;
    std::uint32_t frontier_count_ = 0;
    std::uint32_t known_cells_ = 0;
    int stable_checks_ = 0;
    int unresolved_checks_ = 0;
    int failed_goals_ = 0;
    int maximum_failures_ = 6;
    bool swept_without_a_target_ = false;
    bool entry_view_started_ = false;
    double clearance_ = 0.25;
    double passage_clearance_ = 0.25;
    double observation_seconds_ = 2.5;
    double minimum_coverage_ = 0.95;
    double exploration_timeout_ = 330.0;
    double exploration_no_progress_timeout_ = 60.0;
    double return_timeout_ = 240.0;
    double entered_time_ = 0.0;
    double observation_start_ = -1.0;
    double last_status_time_ = -1.0;

    std::string accepted_mode_;
    std::string requested_mode_;
    bool mode_pending_ = false;
    bool scan_valid_ = false;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
    bool lease_valid_ = false;
    double scan_stamp_ = 0.0;
    std::chrono::steady_clock::time_point scan_arrival_{};
    std::chrono::steady_clock::time_point lease_arrival_{};
    std::chrono::steady_clock::time_point stage_arrival_{};
    std::chrono::steady_clock::time_point mode_request_time_{};

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp_action::Server<Task>::SharedPtr task_server_;
    rclcpp_action::Client<Navigate>::SharedPtr nav_client_;
    rclcpp::Client<squad_interfaces::srv::SetControl>::SharedPtr mode_client_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    rclcpp::Subscription<squad_interfaces::msg::ControlLease>::SharedPtr lease_subscription_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr motion_publisher_;
    rclcpp::Publisher<squad_interfaces::msg::RobotEvent>::SharedPtr event_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};


// Connect the task, sensor inputs and the supervised motion interfaces:
RoomExplorer::RoomExplorer()
    : Node("room_explorer"), buffer_(get_clock()), listener_(buffer_)
{
    robot_ = std::string(get_namespace()).substr(1);
    clearance_ = declare_parameter("clearance", clearance_);
    passage_clearance_ = declare_parameter("passage_clearance", passage_clearance_);
    observation_seconds_ = declare_parameter("observation_seconds", observation_seconds_);
    minimum_coverage_ = declare_parameter("minimum_coverage", minimum_coverage_);
    exploration_timeout_ = declare_parameter("exploration_timeout", exploration_timeout_);
    exploration_no_progress_timeout_ = declare_parameter(
        "exploration_no_progress_timeout", exploration_no_progress_timeout_
    );
    return_timeout_ = declare_parameter("return_timeout", return_timeout_);
    maximum_failures_ = declare_parameter("maximum_failed_goals", maximum_failures_);
    observation_preferences_.travel_cost_weight = declare_parameter(
        "travel_cost_weight", observation_preferences_.travel_cost_weight
    );
    observation_preferences_.direction_change_weight = declare_parameter(
        "direction_change_weight", observation_preferences_.direction_change_weight
    );
    observation_preferences_.revisit_weight = declare_parameter(
        "revisit_weight", observation_preferences_.revisit_weight
    );
    observation_preferences_.revisit_radius = declare_parameter(
        "revisit_radius", observation_preferences_.revisit_radius
    );
    travel_sample_spacing_ = declare_parameter("travel_sample_spacing", travel_sample_spacing_);
    entry_already_reached_ = declare_parameter("entry_already_reached", false);
    require_local_map_ = declare_parameter("require_local_map", false);
    validate_parameters();

    heartbeat_publisher_ = create_publisher<std_msgs::msg::Empty>("task_heartbeat", 1);
    motion_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("room_motion", 1);
    mode_client_ = create_client<squad_interfaces::srv::SetControl>("set_control");
    nav_client_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    task_server_ = rclcpp_action::create_server<Task>(
        this, "explore_room",
        std::bind(&RoomExplorer::receive_task, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&RoomExplorer::cancel_task, this, std::placeholders::_1),
        std::bind(&RoomExplorer::accept_task, this, std::placeholders::_1)
    );

    // Keep other robots' displaced walls out of the room's planning grid:
    const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        require_local_map_ ? "local_map" : "/map",
        map_qos,
        std::bind(&RoomExplorer::map_callback, this, std::placeholders::_1)
    );
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        std::bind(&RoomExplorer::scan_callback, this, std::placeholders::_1)
    );
    lease_subscription_ = create_subscription<squad_interfaces::msg::ControlLease>(
        "control_lease", 1, std::bind(&RoomExplorer::lease_callback, this, std::placeholders::_1)
    );

    event_publisher_ = create_publisher<squad_interfaces::msg::RobotEvent>("/fleet/events", 20);
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "room_markers", rclcpp::QoS(1).transient_local()
    );
    timer_ = create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&RoomExplorer::control_loop, this)
    );
}


// Reject configuration that cannot bound the movement or observation stages:
void RoomExplorer::validate_parameters() const
{
    for(const std::string name : {"clearance", "passage_clearance", "observation_seconds",
        "exploration_timeout", "exploration_no_progress_timeout", "return_timeout",
        "revisit_radius", "travel_sample_spacing"}) {
        const double value = get_parameter(name).as_double();
        if(!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(name + " must be finite and positive");
        }
    }
    for(const std::string name : {
        "travel_cost_weight", "direction_change_weight", "revisit_weight"
    }) {
        const double value = get_parameter(name).as_double();
        if(!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument(name + " must be finite and nonnegative");
        }
    }
    if(maximum_failures_ < 1 || maximum_failures_ > 50) {
        throw std::invalid_argument("maximum_failed_goals must be between 1 and 50");
    }
    if(!std::isfinite(minimum_coverage_) || minimum_coverage_ <= 0.0 || minimum_coverage_ > 1.0) {
        throw std::invalid_argument("minimum_coverage must be a fraction in (0, 1]");
    }
}


// Accept a single approach, a measured opening and an interior entry, all in map:
rclcpp_action::GoalResponse RoomExplorer::receive_task(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal> goal
)
{
    if(stage_ != Stage::IDLE || task_ || goal->task_id.empty() ||
        !std::isfinite(goal->doorway_width) || goal->doorway_width <= 2.0 * clearance_ ||
        !std::isfinite(goal->exploration_timeout) || goal->exploration_timeout < 0.0) {
        return rclcpp_action::GoalResponse::REJECT;
    }
    for(const auto * pose : {&goal->approach, &goal->threshold, &goal->entry}) {
        const auto & p = pose->pose.position;
        const auto & q = pose->pose.orientation;
        const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if(pose->header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(norm) || std::abs(norm - 1.0) > 0.05) {
            return rclcpp_action::GoalResponse::REJECT;
        }
    }

    // Project each goal relative to the door center along its inward normal.
    const auto & door = goal->threshold.pose;
    const double inward = yaw(door.orientation);
    const auto & approach = goal->approach.pose.position;
    const auto & entry = goal->entry.pose.position;
    const double outside = (approach.x - door.position.x) * std::cos(inward) +
        (approach.y - door.position.y) * std::sin(inward);
    const double inside = (entry.x - door.position.x) * std::cos(inward) +
        (entry.y - door.position.y) * std::sin(inward);
    if(outside >= -passage_clearance_ || inside < clearance_) {
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}


// Cancellation asks the loop to stop the active leg and preserve the return trace:
rclcpp_action::CancelResponse RoomExplorer::cancel_task(const std::shared_ptr<TaskHandle> goal)
{
    if(goal != task_) return rclcpp_action::CancelResponse::REJECT;
    cancel_requested_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
}


// Start with no observation evidence or motion targets from the previous room:
void RoomExplorer::accept_task(const std::shared_ptr<TaskHandle> goal)
{
    task_ = goal;
    assignment_ = *goal->get_goal();
    mapping_status_ = "NOT_STARTED";
    entered_ = false;
    returned_ = false;
    exit_recheck_.reset();
    exit_rechecks_ = 0;
    cancel_requested_ = false;
    cancel_sent_ = false;
    nav_done_ = false;
    stable_checks_ = 0;
    unresolved_checks_ = 0;
    failed_goals_ = 0;
    motion_started_ = -1.0;
    floor_at_retry_ = 0.0;
    largest_observed_floor_ = 0.0;
    floor_at_progress_ = 0.0;
    coverage_at_progress_ = 0.0;
    swept_without_a_target_ = false;
    entry_view_started_ = false;
    known_cells_ = 0;
    frontier_count_ = 0;
    observed_in_odom_.clear();
    blocked_in_odom_.clear();
    unknown_in_current_view_.clear();
    observation_preferences_.travelled_in_map.clear();
    observation_preferences_.recent_heading_in_map.reset();
    route_.clear();
    return_path_in_odom_.clear();
    return_checkpoint_.reset();
    accepted_mode_.clear();
    reason_.clear();
    transition(Stage::CLAIM, "Room task accepted; entrance reserved");
}


// Accept the selected grid and express its origin in map for doorway and route calculations:
void RoomExplorer::map_callback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message)
{
    const std::string expected_frame = require_local_map_ ? robot_ + "/slam_map" : "map";
    if(message->header.frame_id != expected_frame || message->info.width < 3 ||
        message->info.height < 3 || !std::isfinite(message->info.resolution) ||
        message->info.resolution < 0.01 || message->data.size() !=
        std::size_t(message->info.width) * message->info.height ||
        message->data.size() > 2000000 || message->header.stamp.sec < 0 ||
        message->header.stamp.nanosec >= 1000000000U) return;
    const auto & origin = message->info.origin;
    const auto & rotation = origin.orientation;
    if(!std::isfinite(origin.position.x) || !std::isfinite(origin.position.y) ||
        !std::isfinite(rotation.x) || !std::isfinite(rotation.y) ||
        !std::isfinite(rotation.z) || !std::isfinite(rotation.w)) return;
    const double planar_norm = rotation.z * rotation.z + rotation.w * rotation.w;
    if(std::abs(rotation.x) > 1e-6 || std::abs(rotation.y) > 1e-6 ||
        std::abs(planar_norm - 1.0) > 1e-6) return;
    if(map_ && rclcpp::Time(message->header.stamp) < rclcpp::Time(map_->header.stamp)) return;
    if(!require_local_map_) {
        map_ = message;
        return;
    }

    try {
        // The launch establishes a static map <- slam_map anchor. Compose it
        // with the grid origin and keep the measured cells on their own lattice:
        const auto anchor = buffer_.lookupTransform("map", expected_frame, tf2::TimePointZero);
        const double heading = yaw(anchor.transform.rotation);
        const double cosine = std::cos(heading);
        const double sine = std::sin(heading);
        auto registered_grid = std::make_shared<nav_msgs::msg::OccupancyGrid>(*message);
        registered_grid->header.frame_id = "map";
        auto & registered_origin = registered_grid->info.origin;
        registered_origin.position.x = anchor.transform.translation.x +
            cosine * origin.position.x - sine * origin.position.y;
        registered_origin.position.y = anchor.transform.translation.y +
            sine * origin.position.x + cosine * origin.position.y;
        const double grid_yaw = heading + yaw(rotation);
        registered_origin.orientation.z = std::sin(grid_yaw / 2.0);
        registered_origin.orientation.w = std::cos(grid_yaw / 2.0);
        map_ = std::move(registered_grid);
    }
    catch(const tf2::TransformException &) {
        // The retained local grid can arrive before its static anchor at startup.
    }
}


// A fresh map cannot hide a disconnected or malformed local LiDAR stream:
void RoomExplorer::scan_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr message)
{
    const auto & stamp = message->header.stamp;
    const bool valid_stamp = stamp.sec >= 0 && stamp.nanosec < 1000000000U;
    const bool valid_frame = message->header.frame_id == robot_ + "/base_scan";
    const bool valid_angles = std::isfinite(message->angle_min) &&
        std::isfinite(message->angle_increment) && message->angle_increment > 0.0 &&
        message->angle_increment * message->ranges.size() > 6.0;
    const bool valid_bounds = std::isfinite(message->range_min) &&
        std::isfinite(message->range_max) && message->range_min > 0.0 &&
        message->range_max > message->range_min;
    scan_valid_ = valid_stamp && valid_frame && valid_angles && valid_bounds &&
        message->ranges.size() >= 180;
    for(const auto range : message->ranges) {
        if(std::isnan(range) || range < message->range_min ||
            (std::isfinite(range) && range > message->range_max)) scan_valid_ = false;
    }
    scan_stamp_ = scan_valid_ ? rclcpp::Time(stamp).seconds() : 0.0;
    scan_ = scan_valid_ ? message : nullptr;
    scan_arrival_ = std::chrono::steady_clock::now();
}


// Detect loss of supervision independently of command expiry at the gate:
void RoomExplorer::lease_callback(squad_interfaces::msg::ControlLease::ConstSharedPtr message)
{
    const auto & stamp = message->header.stamp;
    lease_valid_ = stamp.sec >= 0 && stamp.nanosec < 1000000000U;
    if(lease_valid_) {
        const double age = (now() - rclcpp::Time(stamp)).seconds();
        lease_valid_ = age >= -0.1 && age < SUPERVISOR_TIMEOUT;
    }
    lease_arrival_ = std::chrono::steady_clock::now();
}


// Advance only while sensor, pose and supervisor inputs are current:
void RoomExplorer::control_loop()
{
    const double time = now().seconds();
    if(time - last_status_time_ > 1.0) {
        publish_status();
        last_status_time_ = time;
    }
    if(!task_) return;

    // The supervisor requires a heartbeat for as long as this action owns the robot:
    heartbeat_publisher_->publish(std_msgs::msg::Empty());
    const auto wall = std::chrono::steady_clock::now();
    const double stage_age = std::chrono::duration<double>(wall - stage_arrival_).count();
    const double lease_age = std::chrono::duration<double>(wall - lease_arrival_).count();
    const bool supervisor_ready = lease_valid_ && lease_age < SUPERVISOR_TIMEOUT;
    if(stage_ != Stage::CLAIM && !supervisor_ready) {
        fault("SUPERVISOR_LOST");
        return;
    }

    // Report the action result after the supervisor acknowledges release:
    if(stage_ == Stage::REPORT) {
        if(mode_ready("release")) {
            complete_action(true);
            transition(Stage::IDLE, "Release acknowledged; available for another room task");
        }
        else if(stage_age > 5.0) {
            fault("RELEASE_TIMEOUT");
        }
        return;
    }

    // Use ROS time for acquisition age and wall time to catch a paused scan stream:
    StampedPose pose;
    const double scan_arrival_age = std::chrono::duration<double>(wall - scan_arrival_).count();
    const double scan_age = time - scan_stamp_;
    const double map_age = map_ ? time - rclcpp::Time(map_->header.stamp).seconds() : -1.0;
    const bool scan_current = scan_valid_ && scan_arrival_age < 0.8 &&
        scan_age >= -0.1 && scan_age < 0.8;
    const bool map_current = map_age >= -0.1 && map_age < MAP_TIMEOUT;
    const bool sensors_ready = scan_current && map_current;
    const bool ready = map_ && sensors_ready && read_map_pose(pose);

    // Start observation after a dispatcher handover, or use Nav2 to approach the room:
    if(stage_ == Stage::CLAIM) {
        if(stage_age > 45.0) {
            fault("READINESS_TIMEOUT");
            return;
        }
        const bool navigation_ready = entry_already_reached_ ||
            nav_client_->action_server_is_ready();
        if(ready && supervisor_ready && navigation_ready && mode_ready("task")) {
            if(entry_already_reached_) {
                start_exploration(pose);
            }
            else if(cancel_requested_) {
                transition(Stage::CANCEL_WAIT, "Canceled before approach");
            }
            else {
                navigate(assignment_.approach, Stage::APPROACH);
            }
        }
        return;
    }
    if(!ready) {
        fault("DATA_INVALID");
        return;
    }

    // Cancel Nav2 before moving reactively. A canceled ingress may leave the body
    // in the doorway, so check its position before releasing the room:
    if(cancel_requested_ && stage_ != Stage::RETURN && stage_ != Stage::EXIT &&
        stage_ != Stage::CANCEL_WAIT) {
        publish_motion(0.0, 0.0);
        transition(Stage::CANCEL_WAIT, "Canceling active motion before return");
    }
    if(stage_ == Stage::CANCEL_WAIT) {
        if(nav_handle_ && !cancel_sent_) {
            nav_client_->async_cancel_goal(nav_handle_);
            cancel_sent_ = true;
        }
        if(!nav_handle_ && !nav_pending_ && mode_ready("hold")) {
            reason_ = "DISPATCHER_REQUEST";
            if(entered_) {
                begin_return(reason_);
            }
            else if(doorway_depth(pose.pose.position) < -passage_clearance_) {
                finish_task();
            }
            else {
                // Continue through the door using the same odometric exit check.
                start_exploration(pose);
            }
        }
        return;
    }

    // Each Nav2 leg ends in hold before the next owner can send a motion command:
    if(stage_ == Stage::APPROACH && nav_done_) {
        if(!nav_success_) {
            fault("APPROACH_FAILED");
        }
        else if(mode_ready("hold")) {
            navigate(assignment_.entry, Stage::ENTER);
        }
        return;
    }
    if(stage_ == Stage::ENTER && nav_done_) {
        if(!nav_success_) {
            fault("ENTRY_FAILED");
        }
        else if(mode_ready("hold")) {
            start_exploration(pose);
        }
        return;
    }
    if(stage_ == Stage::APPROACH || stage_ == Stage::ENTER) return;

    // Match continuous encoder odometry to the map pose's timestamp before moving locally:
    Pose odometry;
    if(!read_odometry(rclcpp::Time(pose.header.stamp), odometry)) {
        fault("ODOMETRY_UNAVAILABLE");
        return;
    }

    // Exploration uses simulated time. The exit deadline runs even if simulation pauses:
    const bool exploring = stage_ == Stage::OBSERVE || stage_ == Stage::EXPLORE ||
        stage_ == Stage::SWEEP;
    const double limit = assignment_.exploration_timeout > 0.0 ?
        assignment_.exploration_timeout : exploration_timeout_;
    if(exploring && time - entered_time_ >= limit) {
        begin_return("TIME_LIMIT");
    }
    else if(stage_ == Stage::OBSERVE) {
        observe(pose, odometry);
    }
    else if(stage_ == Stage::EXPLORE) {
        explore(pose, odometry);
    }
    else if(stage_ == Stage::SWEEP) {
        sweep();
    }
    else if(stage_ == Stage::RETURN) {
        follow_return_path(pose.pose, odometry);
    }
    else if(stage_ == Stage::EXIT) {
        if(stage_age > EXIT_WALL_TIMEOUT) {
            fault("EXIT_TIMEOUT");
        }
        else {
            cross_exit(pose.pose, odometry);
        }
    }
}


// Retry mode selection after Nav2's finishing hold without blocking callbacks:
bool RoomExplorer::mode_ready(const std::string & mode)
{
    if(!mode_pending_ && accepted_mode_ == mode) return true;
    const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - mode_request_time_
    ).count();
    if(mode_pending_ && age > CONTROL_ACK_TIMEOUT) {
        fault("CONTROL_ACK_TIMEOUT");
        return false;
    }
    if(!mode_pending_ && mode_client_->service_is_ready() && age > 0.25) {
        auto request = std::make_shared<squad_interfaces::srv::SetControl::Request>();
        request->mode = mode;
        requested_mode_ = mode;
        mode_pending_ = true;
        mode_request_time_ = std::chrono::steady_clock::now();
        mode_client_->async_send_request(
            request, std::bind(&RoomExplorer::mode_response, this, std::placeholders::_1)
        );
    }
    return false;
}


// Wait for supervisor acknowledgement before enabling the next maneuver:
void RoomExplorer::mode_response(
    rclcpp::Client<squad_interfaces::srv::SetControl>::SharedFuture future
)
{
    mode_pending_ = false;
    const auto response = future.get();
    if(!task_) return;
    if(response->accepted) accepted_mode_ = requested_mode_;
    else if(response->message == "FAULT") fault("NAVIGATION_FAULT");
}


// The standalone room task uses the public supervisor action for approach and entry:
void RoomExplorer::navigate(const StampedPose & pose, Stage stage)
{
    Navigate::Goal goal;
    goal.pose = pose;
    goal.pose.header.stamp = now();
    accepted_mode_.clear();
    nav_done_ = false;
    nav_pending_ = true;
    cancel_sent_ = false;
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = std::bind(
        &RoomExplorer::navigation_response, this, std::placeholders::_1
    );
    options.result_callback = std::bind(
        &RoomExplorer::navigation_result, this, std::placeholders::_1
    );
    nav_client_->async_send_goal(goal, options);
    transition(stage, "Sending supervised Nav2 goal x=" + std::to_string(pose.pose.position.x) +
        " y=" + std::to_string(pose.pose.position.y));
}


// A rejected navigation goal still completes its handover:
void RoomExplorer::navigation_response(const NavHandle::SharedPtr & handle)
{
    nav_pending_ = false;
    if(!task_) {
        if(handle) nav_client_->async_cancel_goal(handle);
        return;
    }
    nav_handle_ = handle;
    if(!handle) {
        nav_done_ = true;
        nav_success_ = false;
    }
}


// Record terminal navigation before the loop can issue another goal:
void RoomExplorer::navigation_result(const NavHandle::WrappedResult & result)
{
    nav_handle_.reset();
    nav_pending_ = false;
    nav_done_ = true;
    nav_success_ = result.code == rclcpp_action::ResultCode::SUCCEEDED;
}


// Use the newest map-frame pose, subject to a freshness check:
bool RoomExplorer::read_map_pose(StampedPose & pose)
{
    try {
        const auto transform = buffer_.lookupTransform(
            "map", robot_ + "/base_footprint", tf2::TimePointZero
        );
        const double age = (now() - rclcpp::Time(transform.header.stamp)).seconds();
        const auto & position = transform.transform.translation;
        const auto & rotation = transform.transform.rotation;
        if(age < -0.1 || age > 0.7 || !std::isfinite(position.x) ||
            !std::isfinite(position.y) || !std::isfinite(yaw(rotation))) return false;
        pose.header = transform.header;
        pose.pose.position.x = position.x;
        pose.pose.position.y = position.y;
        pose.pose.orientation = rotation;
        return true;
    }
    catch(const tf2::TransformException &) {
        return false;
    }
}


// Read the encoder pose at the exact time of the map-frame pose:
bool RoomExplorer::read_odometry(const rclcpp::Time & stamp, Pose & pose)
{
    try {
        const auto transform = buffer_.lookupTransform(
            robot_ + "/odom", robot_ + "/base_footprint", stamp
        );
        const auto & position = transform.transform.translation;
        const auto & rotation = transform.transform.rotation;
        if(!std::isfinite(position.x) || !std::isfinite(position.y) ||
            !std::isfinite(yaw(rotation))) return false;
        pose.position.x = position.x;
        pose.position.y = position.y;
        pose.orientation = rotation;
        return true;
    }
    catch(const tf2::TransformException &) {
        return false;
    }
}


// Anchor the real entry pose and door before observing or attempting an interrupted exit:
void RoomExplorer::start_exploration(const StampedPose & pose)
{
    const auto & position = pose.pose.position;
    if(stage_ != Stage::CANCEL_WAIT) {
        if(doorway_depth(position) < clearance_ ||
            distance(position, assignment_.entry.pose.position) > 0.18) {
            fault("ENTRY_NOT_CONFIRMED");
            return;
        }
    }
    Pose odometry;
    if(!read_odometry(rclcpp::Time(pose.header.stamp), odometry)) {
        fault("ENTRY_ODOMETRY_UNAVAILABLE");
        return;
    }
    door_in_odom_ = project_point(assignment_.threshold.pose.position, pose.pose, odometry);
    inward_yaw_in_odom_ = yaw(assignment_.threshold.pose.orientation) +
        yaw(odometry.orientation) - yaw(pose.pose.orientation);
    entry_in_map_ = position;

    if(stage_ == Stage::CANCEL_WAIT) {
        prepare_exit(pose.pose, odometry);
        return;
    }
    return_path_in_odom_.push_back(odometry.position);
    observation_preferences_.travelled_in_map.push_back(position);
    last_travel_sample_in_odom_ = odometry.position;
    entered_ = true;
    entered_time_ = now().seconds();
    last_exploration_progress_ = entered_time_;
    mapping_status_ = "IN_PROGRESS";
    start_observation();
}


// Stop the active source and require an observation acquired after that leg:
void RoomExplorer::start_observation()
{
    publish_motion(0.0, 0.0);
    observation_start_ = -1.0;
    transition(Stage::OBSERVE, "Waiting for LiDAR and map updates at the observation point");
}


// Use the 360-degree LiDAR from a stopped pose and wait for the mapper to integrate it:
void RoomExplorer::observe(const StampedPose & pose, const Pose & odometry)
{
    if(!mode_ready("hold")) return;
    if(observation_start_ < 0.0) {
        observation_start_ = now().seconds();
        last_map_stamp_ = observation_start_;
        return;
    }
    if(now().seconds() - observation_start_ < observation_seconds_) return;

    const double map_stamp = rclcpp::Time(map_->header.stamp).seconds();
    if(map_stamp <= last_map_stamp_ || scan_stamp_ <= observation_start_) return;
    last_map_stamp_ = map_stamp;

    // A stop after an interrupted leg also provides a real 360-degree view.
    // Record it once, only after its scan has reached the map.
    const auto already_observed = [&](const Point & previous) {
        return distance(odometry.position, previous) <= POSITION_TOLERANCE;
    };
    if(std::none_of(observed_in_odom_.begin(), observed_in_odom_.end(), already_observed)) {
        observed_in_odom_.push_back(odometry.position);
    }
    evaluate_room(pose, odometry);
}


// Check spatial completion or start the next reachable observation leg:
void RoomExplorer::evaluate_room(const StampedPose & pose, const Pose & odometry)
{
    if(!entry_view_started_ && require_local_map_ && start_entry_view(pose.pose, odometry)) {
        return;
    }

    // Bound the measured interior on the planning grid by closing the assigned doorway:
    const explorer::RoomGeometry geometry(
        *map_,
        assignment_.threshold,
        assignment_.doorway_width,
        clearance_
    );
    Point seed = entry_in_map_;
    auto analysis = geometry.analyze(seed);

    // The recorded entry pixel can become occupied or unknown after another
    // scan match. Try the robot's observed floor as the seed while odometry
    // still places it inside, and apply the same jamb and containment checks:
    if(!analysis.seed_valid && odometric_doorway_depth(odometry.position) > clearance_) {
        seed = pose.pose.position;
        analysis = geometry.analyze(seed);
    }
    // A leak in the mapped wall cannot justify completion. Keep exploring the
    // measured part of the room by excluding the corridor from the route search:
    const bool leaked_to_corridor = analysis.reaches_corridor;
    if(leaked_to_corridor) {
        analysis = geometry.analyze(pose.pose.position, true);
    }
    frontier_count_ = analysis.frontiers.size();
    known_cells_ = analysis.known_cells;
    publish_markers(geometry, analysis);

    const double resolution = map_->info.resolution;
    const double floor_area = known_cells_ * resolution * resolution;
    const bool known_interior = analysis.seed_valid && !analysis.reaches_corridor;
    if(known_interior) {
        largest_observed_floor_ = std::max(largest_observed_floor_, floor_area);
    }
    if(known_interior && floor_area >= floor_at_retry_ + RETRY_AREA_GAIN) {
        // A substantially larger region can open a new route around a blocked leg.
        floor_at_retry_ = floor_area;
        blocked_in_odom_.clear();
        failed_goals_ = 0;
    }

    // Estimate coverage only after the grid contains both jambs and bounds the floor:
    const bool bounded = known_interior && !leaked_to_corridor &&
        !analysis.touches_extent && analysis.jambs_observed && floor_area >= MIN_ROOM_AREA;
    const bool closed = bounded && analysis.frontiers.empty();
    const auto coverage = bounded && !closed ? geometry.estimate_coverage(seed) : std::nullopt;
    // A SLAM revision can disconnect floor that the robot had already seen.
    // Keep the lost fraction in the estimate so a smaller room cannot raise it.
    const double retained_floor = largest_observed_floor_ > 0.0 ?
        floor_area / largest_observed_floor_ : 0.0;
    const double room_fraction = (closed ? 1.0 : coverage.value_or(0.0)) * retained_floor;

    // Track new map evidence across viewpoints. Repeated motion, fresh stamps
    // on an unchanged grid and recovery from a temporary contraction do not
    // extend the visit. Small gains can accumulate against each saved value.
    const bool gained_floor = known_interior &&
        floor_area >= floor_at_progress_ + EXPLORATION_AREA_GAIN;
    const bool gained_coverage = room_fraction >= coverage_at_progress_ + EXPLORATION_COVERAGE_GAIN;
    if(gained_floor) floor_at_progress_ = floor_area;
    if(gained_coverage) coverage_at_progress_ = room_fraction;
    if(gained_floor || gained_coverage) last_exploration_progress_ = now().seconds();

    // Require the coverage target across consecutive map evaluations before declaring success:
    if(room_fraction >= minimum_coverage_) {
        unresolved_checks_ = 0;
        if(++stable_checks_ >= COMPLETION_MAPS) {
            mapping_status_ = "MAPPED";
            if(!closed) {
                RCLCPP_INFO(
                    get_logger(),
                    "Estimated room coverage %.1f%% (%u frontiers)",
                    100.0 * room_fraction,
                    frontier_count_
                );
            }
            begin_return(closed ? "NO_REACHABLE_FRONTIERS" : "COVERAGE_TARGET_REACHED");
        }
        return;
    }
    stable_checks_ = 0;
    if(exploration_progress_expired()) {
        RCLCPP_INFO(
            get_logger(),
            "No material mapping gain for %.0f s at %.2f m² observed floor",
            now().seconds() - last_exploration_progress_,
            floor_area
        );
        begin_return("NO_MAPPING_PROGRESS");
        return;
    }

    // Project measured stops from continuous odometry into the current map frame.
    // This keeps them aligned to the robot after a SLAM correction:
    std::vector<Point> observed;
    std::vector<Point> blocked;
    for(const auto & point : observed_in_odom_) {
        observed.push_back(project_point(point, odometry, pose.pose));
    }
    for(const auto & point : blocked_in_odom_) {
        blocked.push_back(project_point(point, odometry, pose.pose));
    }
    explorer::ObservationPlan plan;
    if(known_interior && !analysis.frontiers.empty()) {
        // Exploratory legs drive forward. Score the first segment against the
        // current body heading, which may differ from the previous path's direction:
        observation_preferences_.recent_heading_in_map = yaw(pose.pose.orientation);
        plan = geometry.plan_observation(
            analysis,
            pose.pose.position,
            observed,
            blocked,
            observation_preferences_
        );
    }
    if(!plan.waypoints.empty()) {
        unresolved_checks_ = 0;
        set_route(plan.waypoints, pose.pose, odometry);
        unknown_in_current_view_ = std::move(plan.unknown_in_view);
        transition(Stage::EXPLORE, "Driving to observation point x=" +
            std::to_string(plan.waypoints.back().x) + " y=" +
            std::to_string(plan.waypoints.back().y) + " via " +
            std::to_string(plan.waypoints.size()) + " segments");
        return;
    }

    // Give unresolved frontiers one protected sweep before returning without a route:
    if(++unresolved_checks_ >= UNRESOLVED_MAPS) {
        const bool new_scan_may_help = (known_interior && !analysis.frontiers.empty()) ||
            (!analysis.seed_valid && odometric_doorway_depth(odometry.position) > clearance_);
        if(new_scan_may_help && !swept_without_a_target_) {
            // A stopped SLAM may publish the same evidence at new timestamps.
            // Try one protected turn to acquire a new scan match before giving up.
            swept_without_a_target_ = true;
            observation_start_ = -1.0;
            unresolved_checks_ = 0;
            transition(Stage::SWEEP, "Acquiring a new scan before retrying unresolved frontiers");
        }
        else {
            if(!known_interior || leaked_to_corridor || analysis.touches_extent) {
                RCLCPP_WARN(
                    get_logger(),
                    "Room region uncertain: seed_valid=%d corridor=%d edge=%d",
                    analysis.seed_valid,
                    leaked_to_corridor,
                    analysis.touches_extent
                );
            }
            begin_return(!leaked_to_corridor && known_interior && !analysis.frontiers.empty() ?
                "UNRESOLVED_FRONTIERS" : "REGION_UNCERTAIN");
        }
    }
}


// Walk straight into the room for the first useful view when the LiDAR sees the strip:
bool RoomExplorer::start_entry_view(const Pose & pose, const Pose & odometry)
{
    const double depth = odometric_doorway_depth(odometry.position);
    const double heading = yaw(odometry.orientation);
    const double heading_error = std::remainder(
        heading - inward_yaw_in_odom_,
        2.0 * std::acos(-1.0)
    );
    if(depth < clearance_ || depth >= 0.80 || std::abs(heading_error) > 0.35 ||
        !entry_strip_is_clear(ENTRY_VIEW_TRAVEL)) {
        return false;
    }

    Point target_in_odom = odometry.position;
    target_in_odom.x += ENTRY_VIEW_TRAVEL * std::cos(heading);
    target_in_odom.y += ENTRY_VIEW_TRAVEL * std::sin(heading);
    set_route({project_point(target_in_odom, odometry, pose)}, pose, odometry);
    unknown_in_current_view_.clear();
    entry_view_started_ = true;
    transition(Stage::EXPLORE, "Following a forward strip observed by LiDAR");
    return true;
}


// Verify the footprint-wide forward strip in the laser scan's base frame:
bool RoomExplorer::entry_strip_is_clear(double travel)
{
    const double scan_age = now().seconds() - scan_stamp_;
    if(!scan_ || scan_age < 0.0 || scan_age > 0.25) return false;
    geometry_msgs::msg::TransformStamped mount;
    try {
        mount = buffer_.lookupTransform(
            robot_ + "/base_footprint", scan_->header.frame_id, rclcpp::Time(scan_->header.stamp)
        );
    }
    catch(const tf2::TransformException &) {
        return false;
    }

    const auto & sensor = mount.transform.translation;
    const double mount_yaw = yaw(mount.transform.rotation);
    const double far_edge = travel + clearance_;
    if(!std::isfinite(sensor.x) || !std::isfinite(sensor.y) ||
        !std::isfinite(mount_yaw) || sensor.x >= far_edge) return false;
    std::array<bool, 5> observed{};
    for(std::size_t index = 0; index < scan_->ranges.size(); ++index) {
        const double range = scan_->ranges[index];
        const bool hit = std::isfinite(range);
        const double measured = hit ? range : scan_->range_max;
        const double angle = mount_yaw + scan_->angle_min + index * scan_->angle_increment;
        const double x = sensor.x + measured * std::cos(angle);
        const double y = sensor.y + measured * std::sin(angle);
        // Reject a return inside the swept strip. A no-return ray measures
        // clearance only as far as the scanner's declared range:
        if(hit && x >= 0.0 && x <= far_edge && std::abs(y) <= clearance_) return false;
        if(x < far_edge) continue;

        // Sample the far edge across its width so a single clear ray is insufficient:
        const double fraction = (far_edge - sensor.x) / (x - sensor.x);
        const double far_y = sensor.y + fraction * (y - sensor.y);
        if(std::abs(far_y) > clearance_) continue;
        const double relative = (far_y + clearance_) / (2.0 * clearance_);
        observed[std::min(4, static_cast<int>(relative * observed.size()))] = true;
    }
    return std::all_of(observed.begin(), observed.end(), [](bool visible) { return visible; });
}


bool RoomExplorer::exploration_progress_expired() const
{
    return now().seconds() - last_exploration_progress_ >= exploration_no_progress_timeout_;
}


// Keep the first target at the back for consumption, with both reference frames
// tied to the same pose sample at planning time.
void RoomExplorer::set_route(const std::vector<Point> & route, const Pose & pose, const Pose & odometry)
{
    route_.clear();
    for(auto point = route.rbegin(); point != route.rend(); ++point) {
        route_.push_back({*point, project_point(*point, pose, odometry)});
    }
    motion_started_ = -1.0;
}


bool RoomExplorer::target_matches_map(const Pose & pose, const Pose & odometry) const
{
    const auto & target = route_.back();
    return distance(project_point(target.odom, odometry, pose), target.map) <= clearance_;
}


// Follow all mapped legs to the selected view before requesting a fresh stop and scan.
void RoomExplorer::explore(const StampedPose & pose, const Pose & odometry)
{
    record_exploration_travel(pose.pose.position, odometry.position);

    // A long leg can consume the progress window. Acquire a new stopped
    // observation before deciding whether this visit has stopped adding evidence.
    if(exploration_progress_expired()) {
        start_observation();
        return;
    }

    // A SLAM update can shift a planned leg. Stop and re-evaluate if the
    // frozen odometric target no longer corresponds to its map position.
    if(!target_matches_map(pose.pose, odometry)) {
        start_observation();
        return;
    }
    if(current_view_is_observed()) {
        RCLCPP_INFO(get_logger(), "Map already contains the planned view; selecting the next view");
        start_observation();
        return;
    }
    const Motion motion = drive_to(route_.back().odom, odometry, false);
    if(motion == Motion::MOVING) return;

    // A failed waypoint blocks its neighbourhood in the next route search.
    // The observation after the stop records only where the robot actually is.
    if(motion == Motion::REACHED) {
        route_.pop_back();
        motion_started_ = -1.0;
        if(!route_.empty()) return;
    }
    else {
        const auto & blocked_leg = route_.back();
        blocked_in_odom_.push_back(blocked_leg.odom);
        RCLCPP_INFO(get_logger(), "Observation leg stalled toward x=%.2f y=%.2f",
            blocked_leg.map.x, blocked_leg.map.y);
    }
    if(motion == Motion::STALLED && ++failed_goals_ >= maximum_failures_) begin_return("BLOCKED");
    else start_observation();
}


// Check each new map revision for evidence resolving the selected goal:
bool RoomExplorer::current_view_is_observed()
{
    if(unknown_in_current_view_.empty()) return false;
    const double map_stamp = rclcpp::Time(map_->header.stamp).seconds();
    if(map_stamp <= last_map_stamp_) return false;
    last_map_stamp_ = map_stamp;
    const explorer::RoomGeometry geometry(
        *map_, assignment_.threshold, assignment_.doorway_width, clearance_
    );
    return geometry.view_is_observed(unknown_in_current_view_);
}


// Record measured travel for viewpoint ranking, independently of the return trace:
void RoomExplorer::record_exploration_travel(
    const Point & position_in_map,
    const Point & position_in_odom
)
{
    auto & travelled = observation_preferences_.travelled_in_map;
    const auto & previous = travelled.back();
    // Encoder motion alone can include wheel slip, and the map pose alone can
    // move after scan matching. Require translation in both before sampling.
    if(distance(position_in_odom, last_travel_sample_in_odom_) < travel_sample_spacing_ ||
        distance(position_in_map, previous) < travel_sample_spacing_) return;

    travelled.push_back(position_in_map);
    last_travel_sample_in_odom_ = position_in_odom;
    record_return_point(position_in_odom);
}


// Keep the route home short when exploration physically rejoins a checkpoint:
void RoomExplorer::record_return_point(const Point & position_in_odom)
{
    const auto revisited = std::find_if(
        return_path_in_odom_.begin(),
        return_path_in_odom_.end(),
        [&](const Point & previous) {
            return distance(position_in_odom, previous) <= RETURN_LINE_TOLERANCE;
        }
    );
    if(revisited != return_path_in_odom_.end()) {
        return_path_in_odom_.erase(revisited + 1, return_path_in_odom_.end());
    }
    else {
        return_path_in_odom_.push_back(position_in_odom);
    }
}


// Acquire new scan geometry in place when the mapped route cannot advance:
void RoomExplorer::sweep()
{
    if(!mode_ready("scan")) return;
    if(observation_start_ < 0.0) observation_start_ = now().seconds();
    if(now().seconds() - observation_start_ >= SWEEP_SECONDS) start_observation();
}


// Follow a verified segment forward, allowing reverse on the way back:
RoomExplorer::Motion RoomExplorer::drive_to(
    const Point & target,
    const Pose & odometry,
    bool allow_reverse,
    const Pose * progress
)
{
    const double remaining = distance(target, odometry.position);
    if(remaining <= POSITION_TOLERANCE) {
        publish_motion(0.0, 0.0);
        return Motion::REACHED;
    }
    if(!mode_ready("room_motion")) return Motion::MOVING;
    const double pi = std::acos(-1.0);
    const double bearing = std::atan2(
        target.y - odometry.position.y, target.x - odometry.position.x
    );
    const double forward_error = std::remainder(bearing - yaw(odometry.orientation), 2.0 * pi);

    // The travelled line is already known. When it leads behind the robot,
    // reverse along it without a full turn next to an obstacle. Keep the
    // chosen drive direction until this waypoint is reached.
    if(motion_started_ < 0.0) {
        reverse_leg_ = allow_reverse && std::abs(forward_error) > pi / 2.0;
    }
    if(motion_stalled(progress ? *progress : odometry)) {
        publish_motion(0.0, 0.0);
        return Motion::STALLED;
    }

    const double error = reverse_leg_ ? std::remainder(forward_error + pi, 2.0 * pi) : forward_error;
    const double angular = std::clamp(1.7 * error, -TURN_SPEED, TURN_SPEED);
    // Blend translation in below 0.20 rad so tiny heading corrections do not
    // switch repeatedly between a stopped turn and full forward speed:
    const double alignment = std::clamp((0.20 - std::abs(error)) / 0.12, 0.0, 1.0);
    const double linear = alignment * std::clamp(0.6 * remaining, 0.04, TRAVEL_SPEED);
    publish_motion(reverse_leg_ ? -linear : linear, angular);
    return Motion::MOVING;
}


// Bound each leg and detect a protective stop that persists without physical progress:
bool RoomExplorer::motion_stalled(const Pose & measured_pose)
{
    const double time = now().seconds();
    if(motion_started_ < 0.0) {
        motion_started_ = time;
        progress_time_ = time;
        progress_pose_ = measured_pose;
    }
    const double turn = std::remainder(
        yaw(measured_pose.orientation) - yaw(progress_pose_.orientation), 2.0 * std::acos(-1.0)
    );
    if(distance(measured_pose.position, progress_pose_.position) > 0.035 || std::abs(turn) > 0.08) {
        progress_pose_ = measured_pose;
        progress_time_ = time;
    }
    return time - motion_started_ >= LEG_TIMEOUT || time - progress_time_ >= STALL_TIMEOUT;
}


// Send a short-lived body-frame request upstream of the leased LiDAR controller:
void RoomExplorer::publish_motion(double linear, double angular)
{
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = now();
    command.header.frame_id = robot_ + "/base_footprint";
    command.twist.linear.x = linear;
    command.twist.angular.z = angular;
    motion_publisher_->publish(command);
}


// Report the mapping outcome and prepare to route back to the entry.
void RoomExplorer::begin_return(const std::string & reason)
{
    publish_motion(0.0, 0.0);
    reason_ = reason;
    if(mapping_status_ != "MAPPED") mapping_status_ = "PARTIAL";
    route_.clear();
    return_plans_ = 0;
    return_recoveries_ = 0;
    return_recovery_.reset();
    return_checkpoint_.reset();
    door_observation_started_.reset();
    blocked_in_odom_.clear();
    retracing_ = false;
    motion_started_ = -1.0;
    return_started_at_ = std::chrono::steady_clock::now();
    transition(Stage::RETURN, "Mapping result " + mapping_status_ + "; " + reason_);
}


// Prefer a short route over mapped floor. A blocked leg is excluded on the
// next plan, and the measured exploration trace remains available for retracing.
void RoomExplorer::follow_return_path(const Pose & pose, const Pose & odometry)
{
    const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - return_started_at_
    ).count();
    if(age > return_timeout_) {
        fault("RETURN_TIMEOUT");
        return;
    }
    if(return_recovery_) {
        recover_return(odometry);
        return;
    }
    if(try_start_exit(pose, odometry)) return;
    if(retracing_) {
        follow_return_trace(pose, odometry);
        return;
    }
    if(route_.empty()) {
        plan_return(pose, odometry);
        if(route_.empty()) {
            retracing_ = true;
            motion_started_ = -1.0;
            follow_return_trace(pose, odometry);
            return;
        }
    }
    if(!target_matches_map(pose, odometry)) {
        publish_motion(0.0, 0.0);
        route_.clear();
        return;
    }
    // Steer from the current map pose. The saved odometric target above
    // still bounds changes large enough to invalidate the planned segment.
    const Point target = project_point(route_.back().map, pose, odometry);
    const Motion motion = drive_to(target, odometry, true, &pose);
    if(motion == Motion::MOVING) return;
    if(motion == Motion::STALLED) {
        blocked_in_odom_.push_back(target);
        route_.clear();
        RCLCPP_INFO(get_logger(), "Return segment stalled; planning another route");
    }
    else {
        route_.pop_back();
        // A driven segment gives the next one its own retry budget. A route
        // ending at the current pose must still exhaust its budget if no exit is possible.
        if(motion_started_ >= 0.0) return_plans_ = 0;
    }
    motion_started_ = -1.0;
}


// Plan to a reachable point on the doorway axis within the exit staging range:
void RoomExplorer::plan_return(const Pose & pose, const Pose & odometry)
{
    if(return_plans_ >= RETURN_PLANS) return;
    ++return_plans_;
    const double inward = yaw(assignment_.threshold.pose.orientation);
    const explorer::RoomGeometry geometry(
        *map_, assignment_.threshold, assignment_.doorway_width, clearance_
    );
    auto analysis = geometry.analyze(pose.position);
    if(!analysis.seed_valid) analysis = geometry.analyze(entry_in_map_);
    if(analysis.reaches_corridor) analysis = geometry.analyze(pose.position, true);
    std::vector<Point> blocked;
    for(const auto & point : blocked_in_odom_) {
        blocked.push_back(project_point(point, odometry, pose));
    }

    // A fringe of unknown or occupied cells can isolate one staging point.
    // Try nearby depths that satisfy the same measured exit handover:
    for(const double offset : {0.0, 0.10, 0.20, -0.10}) {
        const double depth = EXIT_STAGING_DEPTH + offset;
        if(depth < clearance_ || depth > EXIT_STAGING_DEPTH + clearance_) continue;
        Point staging = assignment_.threshold.pose.position;
        staging.x += depth * std::cos(inward);
        staging.y += depth * std::sin(inward);
        const auto route = geometry.plan_return(analysis, pose.position, staging, blocked);
        if(!route.empty()) {
            set_route(route, pose, odometry);
            return;
        }
    }
}


// Rejoin the exploration trace, then retry the direct route to the door:
void RoomExplorer::follow_return_trace(const Pose & pose, const Pose & odometry)
{
    if(!return_checkpoint_ && !select_return_checkpoint(pose, odometry)) {
        if(!start_return_recovery(pose, odometry) && !wait_for_exit_observation(pose)) {
            fault("RETURN_BLOCKED");
        }
        return;
    }
    const Point target = return_path_in_odom_[*return_checkpoint_];
    const Motion motion = drive_to(target, odometry, true, &pose);
    if(!task_ || motion == Motion::MOVING) return;
    if(motion == Motion::STALLED) {
        blocked_in_odom_.push_back(target);
        return_checkpoint_.reset();
        motion_started_ = -1.0;
        if(!start_return_recovery(pose, odometry) && !wait_for_exit_observation(pose)) {
            fault("RETURN_BLOCKED");
        }
    }
    else {
        // Commit the connection after reaching its encoder checkpoint:
        return_path_in_odom_.resize(*return_checkpoint_);
        return_checkpoint_.reset();
        return_plans_ = 0;
        retracing_ = false;
        motion_started_ = -1.0;
    }
}


// Join the earliest nearby checkpoint with a clear segment in the live grid:
bool RoomExplorer::select_return_checkpoint(const Pose & pose, const Pose & odometry)
{
    const explorer::RoomGeometry geometry(
        *map_, assignment_.threshold, assignment_.doorway_width, clearance_
    );
    for(std::size_t index = 0; index < return_path_in_odom_.size(); ++index) {
        const auto & checkpoint = return_path_in_odom_[index];
        const double length = distance(odometry.position, checkpoint);
        if(length <= POSITION_TOLERANCE || length > RETURN_LEG_LENGTH) continue;
        const auto blocked = [&](const Point & previous) {
            return distance(previous, checkpoint) < clearance_;
        };
        const auto checkpoint_in_map = project_point(checkpoint, odometry, pose);
        if(std::any_of(blocked_in_odom_.begin(), blocked_in_odom_.end(), blocked) ||
            !geometry.return_segment_is_clear(pose.position, checkpoint_in_map)) continue;
        return_checkpoint_ = index;
        RCLCPP_INFO(get_logger(), "Returning via a measured checkpoint %.2f m away", length);
        return true;
    }
    return false;
}


// Identify poses close enough to the assigned aperture to search for its jambs:
bool RoomExplorer::near_assigned_door(const Pose & pose) const
{
    const double depth = doorway_depth(pose.position);
    return depth >= -passage_clearance_ && depth <= EXIT_STAGING_DEPTH + 2.0 * clearance_ &&
        std::abs(doorway_lateral(pose.position)) <= assignment_.doorway_width / 2.0;
}


// With no interior path left near the opening, allow a time-matched scan to arrive:
bool RoomExplorer::wait_for_exit_observation(const Pose & pose)
{
    if(!near_assigned_door(pose)) return false;
    const auto wall = std::chrono::steady_clock::now();
    if(!door_observation_started_) door_observation_started_ = wall;
    publish_motion(0.0, 0.0);
    return wall - *door_observation_started_ < std::chrono::duration<double>(EXIT_RECHECK_SECONDS);
}


// Switch from the mapped interior route to a short, measured doorway crossing:
bool RoomExplorer::try_start_exit(const Pose & pose, const Pose & odometry)
{
    if(!near_assigned_door(pose)) return false;
    const double maximum_depth = EXIT_STAGING_DEPTH + clearance_;
    const double map_depth = doorway_depth(pose.position);
    const double half_passage = assignment_.doorway_width / 2.0 - clearance_;
    const double lateral_margin = std::min(0.20, half_passage);
    const bool map_aligned = map_depth >= clearance_ && map_depth <= maximum_depth &&
        std::abs(doorway_lateral(pose.position)) <= lateral_margin;

    const double anchored_depth = odometric_doorway_depth(odometry.position);
    std::optional<Point> observed_door;
    if(!map_aligned || anchored_depth <= 0.0 || anchored_depth > maximum_depth) {
        const auto & threshold = assignment_.threshold.pose;
        const double inward = yaw(threshold.orientation) +
            yaw(odometry.orientation) - yaw(pose.orientation);
        const Point expected = project_point(threshold.position, pose, odometry);
        observed_door = observe_exit_door(expected, inward);
        if(!observed_door) observed_door = observe_exit_door(door_in_odom_, inward);
        if(!observed_door) return false;

        // The mapped approach can already have brought us just past the real
        // opening. In that case finish clearing it from the measured pose.
        const double dx = odometry.position.x - observed_door->x;
        const double dy = odometry.position.y - observed_door->y;
        const double observed_depth = dx * std::cos(inward) + dy * std::sin(inward);
        const double observed_lateral = -dx * std::sin(inward) + dy * std::cos(inward);
        if(observed_depth < -passage_clearance_ - POSITION_TOLERANCE ||
            observed_depth > maximum_depth + POSITION_TOLERANCE ||
            std::abs(observed_lateral) > half_passage) {
            return false;
        }
        RCLCPP_INFO(get_logger(),
            "Doorway reobserved for exit (map depth %.2f m, ingress anchor %.2f m, LiDAR %.2f m)",
            map_depth, anchored_depth, observed_depth);
    }

    publish_motion(0.0, 0.0);
    motion_started_ = -1.0;
    prepare_exit(pose, odometry, observed_door);
    return true;
}


// Use the map to search for the doorway and measure it independently in odom:
std::optional<RoomExplorer::Point> RoomExplorer::observe_exit_door(
    const Point & center,
    double inward
)
{
    const double scan_age = now().seconds() - scan_stamp_;
    if(!scan_ || scan_age < 0.0 || scan_age > 0.35) return std::nullopt;

    // Get the laser pose in encoder odometry at the time the rays were acquired:
    geometry_msgs::msg::TransformStamped sensor;
    try {
        sensor = buffer_.lookupTransform(
            robot_ + "/odom",
            scan_->header.frame_id,
            rclcpp::Time(scan_->header.stamp)
        );
    }
    catch(const tf2::TransformException &) {
        return std::nullopt;
    }

    // In the doorway frame, depth increases into the room and lateral is along the wall:
    const auto & position = sensor.transform.translation;
    const double cosine = std::cos(inward);
    const double sine = std::sin(inward);
    const double dx = position.x - center.x;
    const double dy = position.y - center.y;
    const double sensor_depth = dx * cosine + dy * sine;
    const double sensor_lateral = -dx * sine + dy * cosine;
    const double sensor_heading = yaw(sensor.transform.rotation) - inward;
    const double expected_half_width = assignment_.doorway_width / 2.0;
    constexpr double jamb_search = 0.28;  // Metres around the expected left and right edges.
    constexpr double wall_alignment = 0.14;  // Maximum difference in jamb depths, metres.

    struct RayEnd {
        double depth;
        double lateral;
        bool hit;
    };
    std::vector<RayEnd> rays;
    rays.reserve(scan_->ranges.size());
    std::vector<RayEnd> left_jambs;
    std::vector<RayEnd> right_jambs;

    // Express each ray endpoint in the doorway frame. Keep rays without a return
    // for the clearance check, and collect jamb candidates from wall hits only:
    for(std::size_t index = 0; index < scan_->ranges.size(); ++index) {
        const double range = scan_->ranges[index];
        const bool hit = std::isfinite(range);
        const double length = hit ? range : scan_->range_max;
        const double bearing = sensor_heading + scan_->angle_min + index * scan_->angle_increment;
        const RayEnd end{
            sensor_depth + length * std::cos(bearing),
            sensor_lateral + length * std::sin(bearing),
            hit
        };
        rays.push_back(end);
        const double lateral_distance = std::abs(end.lateral);
        if(!hit || std::abs(end.depth) > EXIT_DOOR_SEARCH_DEPTH ||
            std::abs(lateral_distance - expected_half_width) > jamb_search) {
            continue;
        }
        auto & jambs = end.lateral < 0.0 ? left_jambs : right_jambs;
        jambs.push_back(end);
    }

    // A jamb has depth. Pair returns from the same wall face, favoring the expected
    // width and center, and use the more outward of the two for the crossing check:
    double best_error = std::numeric_limits<double>::infinity();
    double door_depth = 0.0;
    double door_lateral = 0.0;
    for(const auto & left : left_jambs) {
        for(const auto & right : right_jambs) {
            const double measured_width = right.lateral - left.lateral;
            const double width_error = std::abs(measured_width - assignment_.doorway_width);
            const double depth_error = std::abs(left.depth - right.depth);
            if(measured_width <= 2.0 * clearance_ || width_error > jamb_search ||
                depth_error > wall_alignment) {
                continue;
            }
            const double lateral = (left.lateral + right.lateral) / 2.0;
            const double depth = (left.depth + right.depth) / 2.0;
            const double error = depth_error + width_error +
                0.5 * std::abs(lateral) + 0.15 * std::abs(depth);
            if(error >= best_error) continue;
            best_error = error;
            door_depth = std::min(left.depth, right.depth);
            door_lateral = lateral;
        }
    }
    if(!std::isfinite(best_error)) return std::nullopt;

    // Project rays onto a plane past the door in the viewing direction. The three
    // sectors confirm clearance across the strip even when the scanner is at the jambs:
    const double across = sensor_depth >= door_depth ? -1.0 : 1.0;
    const double strip_distance = std::abs(door_depth - sensor_depth) +
        passage_clearance_ + POSITION_TOLERANCE;
    std::array<bool, 3> strip_observed{};
    for(const auto & end : rays) {
        const double projected_range = across * (end.depth - sensor_depth);
        if(end.hit && projected_range > 0.0 && projected_range < strip_distance &&
            std::abs(end.lateral - door_lateral) <= clearance_) {
            return std::nullopt;
        }
        if(projected_range < strip_distance) continue;
        const double fraction = strip_distance / projected_range;
        const double lateral = sensor_lateral + fraction * (end.lateral - sensor_lateral);
        const double offset = lateral - door_lateral;
        if(std::abs(offset) > clearance_) continue;
        const double relative = (offset + clearance_) / (2.0 * clearance_);
        const auto sector = std::min(2, static_cast<int>(3 * relative));
        strip_observed[sector] = true;
    }
    if(!strip_observed[0] || !strip_observed[1] || !strip_observed[2]) return std::nullopt;

    // Rotate the observed midpoint back from the doorway frame into odometry:
    Point door = center;
    door.x += door_depth * cosine - door_lateral * sine;
    door.y += door_depth * sine + door_lateral * cosine;
    return door;
}


// A nearby obstacle can block a turn while leaving one straight direction
// open. Check the recent LiDAR strip and choose the end with more clearance.
// As for other requests, the gate verifies the measured swept footprint.
bool RoomExplorer::start_return_recovery(const Pose & pose, const Pose & odometry)
{
    if(return_recoveries_ >= RETURN_RECOVERIES || !scan_ ||
        now().seconds() - scan_stamp_ > 0.22) return false;
    geometry_msgs::msg::TransformStamped mount;
    try {
        mount = buffer_.lookupTransform(robot_ + "/base_footprint", scan_->header.frame_id,
            rclcpp::Time(scan_->header.stamp));
    }
    catch(const tf2::TransformException &) {
        return false;
    }
    const auto & translation = mount.transform.translation;
    const double mount_yaw = yaw(mount.transform.rotation);
    const double heading = yaw(odometry.orientation);
    if(!std::isfinite(translation.x) || !std::isfinite(translation.y) ||
        !std::isfinite(mount_yaw)) return false;
    constexpr double half_strip = 0.15;  // Lateral check for a straight Burger movement.
    constexpr double end_margin = 0.17;  // Inspect the scan beyond the proposed stopping point.
    double best_clearance = 0.25;
    double selected = 0.0;
    for(const double direction : {-1.0, 1.0}) {
        const double travel = direction * RECOVERY_TRAVEL;
        Point end = odometry.position;
        end.x += travel * std::cos(heading);
        end.y += travel * std::sin(heading);
        // Keep this interior maneuver away from the entry aperture.
        const Point end_in_map = project_point(end, odometry, pose);
        if(std::min(doorway_depth(pose.position), doorway_depth(end_in_map)) < clearance_) {
            continue;
        }
        double clearance = scan_->range_max;
        bool clear = true;
        for(std::size_t ray = 0; ray < scan_->ranges.size(); ++ray) {
            const double range = scan_->ranges[ray];
            if(!std::isfinite(range)) continue;
            const double angle = mount_yaw + scan_->angle_min + ray * scan_->angle_increment;
            const double x = translation.x + range * std::cos(angle);
            const double y = translation.y + range * std::sin(angle);
            if(direction * x >= 0.0 && direction * x <= RECOVERY_TRAVEL + end_margin &&
                std::abs(y) <= half_strip) {
                clear = false;
                break;
            }
            clearance = std::min(clearance, std::hypot(x - travel, y));
        }
        if(clear && clearance > best_clearance) {
            best_clearance = clearance;
            selected = direction;
        }
    }
    if(selected == 0.0) return false;
    ++return_recoveries_;
    return_recovery_ = ReturnRecovery{odometry.position, heading, selected};
    motion_started_ = -1.0;
    RCLCPP_INFO(get_logger(), "Return blocked at a turn; clearing space along the current heading");
    return true;
}


// Move straight by the measured encoder distance, then resume route planning:
void RoomExplorer::recover_return(const Pose & odometry)
{
    const auto & recovery = *return_recovery_;
    const double dx = odometry.position.x - recovery.start.x;
    const double dy = odometry.position.y - recovery.start.y;
    const double travelled = recovery.direction *
        (dx * std::cos(recovery.heading) + dy * std::sin(recovery.heading));
    if(travelled >= RECOVERY_TRAVEL) {
        publish_motion(0.0, 0.0);
        return_recovery_.reset();
        route_.clear();
        return_plans_ = 0;
        retracing_ = false;
        motion_started_ = -1.0;
        return;
    }
    if(!mode_ready("room_motion")) return;
    const double turn = std::remainder(yaw(odometry.orientation) - recovery.heading,
        2.0 * std::acos(-1.0));
    if(std::abs(turn) > 0.15 || motion_stalled(odometry)) {
        fault("RETURN_BLOCKED");
        return;
    }
    publish_motion(recovery.direction * RECOVERY_SPEED, 0.0);
}


// Record the current disagreement before moving, after the measured route is retraced:
void RoomExplorer::prepare_exit(
    const Pose & pose,
    const Pose & odometry,
    const std::optional<Point> & observed_door
)
{
    // Freeze the steering line for this crossing. A scan-based renewal ties
    // the independent depth to a physical opening instead of a SLAM shift.
    exit_center_in_odom_ = project_point(assignment_.threshold.pose.position, pose, odometry);
    exit_yaw_in_odom_ = yaw(assignment_.threshold.pose.orientation) +
        yaw(odometry.orientation) - yaw(pose.orientation);
    if(observed_door) {
        door_in_odom_ = *observed_door;
        inward_yaw_in_odom_ = exit_yaw_in_odom_;
        exit_center_in_odom_ = *observed_door;
    }
    project_exit_into_map(pose, odometry);
    const double pi = std::acos(-1.0);
    const double incoming_heading = std::remainder(
        yaw(odometry.orientation) - exit_yaw_in_odom_, 2.0 * pi
    );
    reverse_exit_ = std::abs(incoming_heading) <= pi / 2.0;
    transition(Stage::EXIT, "Clearing the original door along the measured entry line");
}


// Steer through the original aperture and require both frames to confirm clearance:
void RoomExplorer::cross_exit(const Pose & pose, const Pose & odometry)
{
    if(exit_recheck_) {
        recheck_exit(pose, odometry);
        return;
    }

    // Resolve the position along and across the frozen steering line in encoder odometry:
    const double dx = odometry.position.x - exit_center_in_odom_.x;
    const double dy = odometry.position.y - exit_center_in_odom_.y;
    const double cosine = std::cos(exit_yaw_in_odom_);
    const double sine = std::sin(exit_yaw_in_odom_);
    const double depth = odometric_doorway_depth(odometry.position);
    const double aligned_depth = dx * cosine + dy * sine;
    const double lateral = -dx * sine + dy * cosine;

    // Repeat the projection in map. Its pose can change when the next scan is matched:
    const double map_dx = pose.position.x - exit_center_in_map_.x;
    const double map_dy = pose.position.y - exit_center_in_map_.y;
    const double map_cosine = std::cos(exit_yaw_in_map_);
    const double map_sine = std::sin(exit_yaw_in_map_);
    const double map_depth = map_dx * map_cosine + map_dy * map_sine;
    const double map_lateral = -map_dx * map_sine + map_dy * map_cosine;

    // Compare the same frozen line in both frames. The separate encoder
    // doorway measured at ingress still participates in clearance below.
    const double frame_disagreement = std::hypot(map_depth - aligned_depth, map_lateral - lateral);
    if(frame_disagreement > clearance_) {
        if(exit_rechecks_ >= MAX_EXIT_RECHECKS) {
            fault("EXIT_LOCALIZATION_INCONSISTENT");
            return;
        }
        publish_motion(0.0, 0.0);
        ++exit_rechecks_;
        exit_recheck_ = ExitRecheck{
            std::chrono::steady_clock::now(),
            now().seconds() + EXIT_SETTLE_SECONDS
        };
        RCLCPP_INFO(
            get_logger(),
            "Exit paused for doorway recheck after a %.2f m localization change",
            frame_disagreement
        );
        return;
    }

    // The short, frozen exit line determines how far to drive. The independent
    // encoder anchor and live map both have to place the body outside.
    const double target_depth = doorway_depth(assignment_.approach.pose.position);
    const bool passage_clear = map_depth < -passage_clearance_ && depth < -passage_clearance_;
    if(aligned_depth <= target_depth && passage_clear) {
        publish_motion(0.0, 0.0);
        if(mode_ready("hold")) finish_task();
        return;
    }

    // Give normal alignment uncertainty room to clear the threshold while
    // bounding travel toward the opposite wall of the corridor.
    if(aligned_depth <= target_depth - clearance_) {
        fault("EXIT_NOT_CONFIRMED");
        return;
    }
    const double jamb_margin = assignment_.doorway_width / 2.0 - clearance_;
    if(std::abs(map_depth) <= clearance_ &&
        (std::abs(lateral) > jamb_margin || std::abs(map_lateral) > jamb_margin)) {
        fault("EXIT_ALIGNMENT_LOST");
        return;
    }
    if(!mode_ready("room_motion")) return;
    if(motion_stalled(pose)) {
        if(entered_ && aligned_depth > clearance_ && start_return_recovery(pose, odometry)) {
            transition(Stage::RETURN, "Exit blocked on the room side; retrying from clear floor");
        }
        else {
            fault("EXIT_BLOCKED");
        }
        return;
    }

    // Aim toward the frozen centerline at the lookahead distance. Use the end of the
    // robot already facing the opening and submit the command to the directional LiDAR gate:
    const double correction = std::clamp(std::atan2(lateral, EXIT_LOOKAHEAD), -0.32, 0.32);
    const double pi = std::acos(-1.0);
    const double desired_heading = exit_yaw_in_odom_ + correction + (reverse_exit_ ? 0.0 : pi);
    const double error = std::remainder(
        desired_heading - yaw(odometry.orientation),
        2.0 * pi
    );
    const double angular = std::clamp(1.5 * error, -EXIT_TURN_SPEED, EXIT_TURN_SPEED);
    const double speed = reverse_exit_ ? -EXIT_SPEED : EXIT_SPEED;
    const double linear = std::abs(error) <= EXIT_HEADING_TOLERANCE ? speed * std::cos(error) : 0.0;
    publish_motion(linear, angular);
}


// Reobserve the assigned doorway after stopping, keeping the exit deadline:
void RoomExplorer::recheck_exit(const Pose & pose, const Pose & odometry)
{
    publish_motion(0.0, 0.0);
    const auto age = std::chrono::steady_clock::now() - exit_recheck_->started;
    if(age >= std::chrono::duration<double>(EXIT_RECHECK_SECONDS)) {
        fault("EXIT_LOCALIZATION_INCONSISTENT");
        return;
    }
    if(!mode_ready("hold") || scan_stamp_ < exit_recheck_->first_scan_time) return;

    // Search around the last physical line, since the new map pose may
    // already place the robot outside while its body is still in the opening.
    const auto observed = observe_exit_door(exit_center_in_odom_, exit_yaw_in_odom_);
    if(!observed || distance(*observed, exit_center_in_odom_) > clearance_) return;

    door_in_odom_ = *observed;
    inward_yaw_in_odom_ = exit_yaw_in_odom_;
    exit_center_in_odom_ = *observed;
    project_exit_into_map(pose, odometry);
    exit_recheck_.reset();
    motion_started_ = -1.0;
    RCLCPP_INFO(get_logger(), "Assigned doorway confirmed by LiDAR; resuming the exit");
}


// Freeze the measured line in the current map frame while retaining the odom line:
void RoomExplorer::project_exit_into_map(const Pose & pose, const Pose & odometry)
{
    exit_center_in_map_ = project_point(exit_center_in_odom_, odometry, pose);
    exit_yaw_in_map_ = exit_yaw_in_odom_ + yaw(pose.orientation) - yaw(odometry.orientation);
}


double RoomExplorer::odometric_doorway_depth(const Point & point) const
{
    return (point.x - door_in_odom_.x) * std::cos(inward_yaw_in_odom_) +
        (point.y - door_in_odom_.y) * std::sin(inward_yaw_in_odom_);
}


// A confirmed physical return still needs an acknowledged supervisor release:
void RoomExplorer::finish_task()
{
    returned_ = true;
    accepted_mode_.clear();
    transition(Stage::REPORT, "Return verified; waiting for task release acknowledgement");
}


// Keep physical return evidence separate from the action status:
void RoomExplorer::complete_action(bool success)
{
    auto result = std::make_shared<Task::Result>();
    result->mapping_status = mapping_status_;
    result->reason = reason_;
    result->returned = returned_;
    result->passage_clear = returned_;
    if(task_->is_canceling()) task_->canceled(result);
    else if(success) task_->succeed(result);
    else task_->abort(result);
    task_.reset();
}


// Stop through the supervisor; a robot with unverified clearance retains its reservation:
void RoomExplorer::fault(const std::string & reason)
{
    if(!task_) return;
    publish_motion(0.0, 0.0);
    reason_ = reason;
    if(mapping_status_ != "MAPPED") mapping_status_ = entered_ ? "PARTIAL" : "NOT_STARTED";
    if(nav_handle_) nav_client_->async_cancel_goal(nav_handle_);
    auto request = std::make_shared<squad_interfaces::srv::SetControl::Request>();
    request->mode = "stop";
    if(mode_client_->service_is_ready()) mode_client_->async_send_request(request);
    transition(Stage::FAULT, "Task stopped; reservation retained: " + reason);
    complete_action(false);
}


// Keep the mapping and operation phases visible to the dispatcher and mission log:
std::string RoomExplorer::phase() const
{
    switch(stage_) {
        case Stage::IDLE: return "IDLE";
        case Stage::CLAIM: return "ASSIGNED";
        case Stage::APPROACH: return "GOING_TO_ROOM";
        case Stage::ENTER: return "ENTERING";
        case Stage::OBSERVE: return "OBSERVING";
        case Stage::EXPLORE: return "EXPLORING";
        case Stage::SWEEP: return "OBSERVING";
        case Stage::RETURN: return "RETURNING";
        case Stage::EXIT: return "EXITING";
        case Stage::REPORT: return mapping_status_ == "MAPPED" ? "COMPLETED" : "INCOMPLETE";
        case Stage::CANCEL_WAIT: return "CANCELING";
        case Stage::FAULT: return "FAILED";
    }
    return "FAILED";
}


// Record phase changes immediately and publish periodic feedback separately:
void RoomExplorer::transition(Stage stage, const std::string & detail)
{
    stage_ = stage;
    stage_arrival_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "%s: %s", phase().c_str(), detail.c_str());
    publish_status();
}


// Feed the mission logger and the task owner from the same state:
void RoomExplorer::publish_status()
{
    squad_interfaces::msg::RobotEvent event;
    event.header.stamp = now();
    event.robot = robot_;
    event.task_id = assignment_.task_id;
    event.phase = phase();
    event.mapping_status = mapping_status_;
    event.detail = reason_;
    event.frontier_count = frontier_count_;
    event.known_cells = known_cells_;
    event.returned = returned_;
    event_publisher_->publish(event);
    if(task_ && task_->is_active()) {
        auto feedback = std::make_shared<Task::Feedback>();
        feedback->phase = event.phase;
        feedback->mapping_status = mapping_status_;
        feedback->frontier_count = frontier_count_;
        feedback->known_cells = known_cells_;
        task_->publish_feedback(feedback);
    }
}


// Show the inferred floor and unresolved frontier cells without changing the map:
void RoomExplorer::publish_markers(
    const explorer::RoomGeometry & geometry, const explorer::RoomAnalysis & analysis
)
{
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker region;
    region.header = map_->header;
    region.ns = "room_region";
    region.id = 0;
    region.type = visualization_msgs::msg::Marker::POINTS;
    region.action = visualization_msgs::msg::Marker::ADD;
    region.pose.orientation.w = 1.0;
    region.scale.x = map_->info.resolution;
    region.scale.y = map_->info.resolution;
    region.color.g = 0.7;
    region.color.a = 0.18;
    for(std::size_t cell = 0; cell < analysis.region.size(); ++cell) {
        if(analysis.region[cell]) region.points.push_back(geometry.point(cell));
    }
    markers.markers.push_back(region);
    region.ns = "frontiers";
    region.id = 1;
    region.color.r = 1.0;
    region.color.g = 0.4;
    region.color.a = 1.0;
    region.points.clear();
    for(const auto & cluster : analysis.frontiers) {
        for(const auto cell : cluster) region.points.push_back(geometry.point(cell));
    }
    markers.markers.push_back(region);
    marker_publisher_->publish(markers);
}


// Extract planar orientation from the TF or doorway quaternion:
double RoomExplorer::yaw(const geometry_msgs::msg::Quaternion & rotation)
{
    return std::atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z));
}


double RoomExplorer::distance(const Point & a, const Point & b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}


// Project a point using the robot's two poses at the same timestamp:
RoomExplorer::Point RoomExplorer::project_point(
    const Point & point, const Pose & from, const Pose & to
)
{
    // The relative yaw rotates the displacement from the robot in the source
    // frame into the destination frame. Add the robot's destination position.
    const double rotation = yaw(to.orientation) - yaw(from.orientation);
    const double dx = point.x - from.position.x;
    const double dy = point.y - from.position.y;
    Point result;
    result.x = to.position.x + std::cos(rotation) * dx - std::sin(rotation) * dy;
    result.y = to.position.y + std::sin(rotation) * dx + std::cos(rotation) * dy;
    return result;
}


// Project the center of the robot onto the reserved door's inward normal in map:
double RoomExplorer::doorway_depth(const Point & point) const
{
    const auto & door = assignment_.threshold.pose;
    const double inward = yaw(door.orientation);
    return (point.x - door.position.x) * std::cos(inward) +
        (point.y - door.position.y) * std::sin(inward);
}


// The perpendicular coordinate measures how close the body is to either jamb.
double RoomExplorer::doorway_lateral(const Point & point) const
{
    const auto & door = assignment_.threshold.pose;
    const double inward = yaw(door.orientation);
    return -(point.x - door.position.x) * std::sin(inward) +
        (point.y - door.position.y) * std::cos(inward);
}


// Serialize the action, sensor and control decisions in the node's ROS executor:
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RoomExplorer>());
    rclcpp::shutdown();
    return 0;
}
