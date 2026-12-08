#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <squad_interfaces/action/explore_room.hpp>
#include <squad_interfaces/msg/entrance_array.hpp>
#include <squad_interfaces/msg/robot_event.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/*
Queue detected entrances in discovery order and reserve one at a time per explorer.
Hold each reservation through the supervised approach, entry and ExploreRoom action.
After confirmed exit and release, the explorer can take another pending entrance.
Pending poses follow the Scout snapshots. The geometry used by an active visit is
frozen so its approach, entry and return share the same threshold in map.
*/
class EntranceDispatcher : public rclcpp::Node
{
    public:

    EntranceDispatcher();

    private:

    using Navigate = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
    using Explore = squad_interfaces::action::ExploreRoom;
    using VisitHandle = rclcpp_action::ClientGoalHandle<Explore>;
    using GetState = lifecycle_msgs::srv::GetState;
    using Entrance = squad_interfaces::msg::Entrance;
    enum class Stage {
        AVAILABLE, APPROACH_SENT, APPROACH_RECOVERY, ENTRY_READY, ENTRY_SENT,
        ENTRY_RECOVERY, VISIT_READY, VISIT_SENT, UNAVAILABLE
    };
    enum class RoomState { PENDING, RESERVED, VISITED, FAILED };
    static constexpr std::chrono::seconds ENTRY_HANDOVER_TIMEOUT{30};
    static constexpr std::chrono::seconds VISIT_HANDOVER_TIMEOUT{15};
    static constexpr std::chrono::seconds STATE_QUERY_PERIOD{1};
    static constexpr std::chrono::seconds STATE_VALIDITY{2};

    struct Room {
        std::string id;
        std::optional<Entrance> entrance;
        RoomState state = RoomState::PENDING;
        std::optional<Explore::Result> result;
        std::vector<std::string> attempted_by;
    };

    struct DoorAnchor {
        geometry_msgs::msg::Point center;
        double inward_yaw;
    };

    struct Assignment {
        std::string robot;
        std::optional<std::size_t> room_index;
        std::uint64_t visit_number = 0;
        int returned_visits = 0;
        std::string visit_id;
        Stage stage = Stage::AVAILABLE;
        geometry_msgs::msg::PoseStamped approach;
        geometry_msgs::msg::PoseStamped entry;
        std::optional<DoorAnchor> entry_door_in_odom;
        std::optional<double> entry_retry_after;
        bool navigator_active = false;
        bool navigator_idle = false;
        bool navigator_faulted = false;
        double navigation_sent_at = -1.0;
        double supervisor_event_stamp = -1.0;
        std::optional<std::int64_t> state_request;
        std::chrono::steady_clock::time_point last_state_request{};
        std::chrono::steady_clock::time_point last_state_reply{};
        std::chrono::steady_clock::time_point handover_started_at{};
        std::string retry_reason;
        rclcpp_action::Client<Navigate>::SharedPtr navigation;
        rclcpp_action::Client<Explore>::SharedPtr exploration;
        rclcpp::Client<GetState>::SharedPtr navigator_state;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_subscription;
    };

    void read_parameters();
    void initialize_communication();
    void entrances_callback(squad_interfaces::msg::EntranceArray::ConstSharedPtr message);
    bool entrance_is_valid(const Entrance & entrance) const;
    void navigation_event_callback(squad_interfaces::msg::RobotEvent::ConstSharedPtr message);
    void costmap_callback(std::size_t index, nav_msgs::msg::OccupancyGrid::ConstSharedPtr message);
    void dispatch_loop();
    void publish_mission_result();
    void assign_next_room(std::size_t index);
    void request_navigator_state(std::size_t index);
    void navigator_state_callback(
        std::size_t index, rclcpp::Client<GetState>::SharedFuture response
    );
    bool navigator_is_ready(const Assignment & assignment) const;
    std::optional<geometry_msgs::msg::Point> robot_position(
        const std::string & robot,
        const std::string & frame = "map"
    );
    bool costmap_is_current(const Assignment & assignment) const;
    std::optional<std::size_t> cell_index(
        const nav_msgs::msg::OccupancyGrid & grid,
        const geometry_msgs::msg::Point & point
    ) const;
    static bool cell_is_traversable(const nav_msgs::msg::OccupancyGrid & grid, std::size_t index);
    static bool connected_to_goal(
        const nav_msgs::msg::OccupancyGrid & grid,
        std::size_t start_index,
        const std::set<std::size_t> & goal_cells
    );
    bool approach_is_reachable(
        const Assignment & assignment,
        const geometry_msgs::msg::Point & robot,
        const geometry_msgs::msg::Point & goal
    ) const;
    bool entry_passage_is_clear(const Assignment & assignment,
        const geometry_msgs::msg::Point & entry);
    geometry_msgs::msg::PoseStamped calculate_goal(const Entrance & entrance, double offset);
    std::optional<geometry_msgs::msg::PoseStamped> select_reachable_entry(
        const Assignment & assignment,
        const geometry_msgs::msg::Point & position_in_map
    );
    void send_assignment(std::size_t index, const geometry_msgs::msg::PoseStamped & pose);
    void goal_response(std::size_t index, std::uint64_t visit, Stage stage,
        const GoalHandle::SharedPtr & goal);
    void goal_result(std::size_t index, std::uint64_t visit, Stage stage,
        const GoalHandle::WrappedResult & result);
    void begin_approach_recovery(Assignment & assignment, const std::string & reason);
    bool clear_of_entrance(const Assignment & assignment);
    std::optional<DoorAnchor> anchor_entry_door(const Assignment & assignment);
    bool corridor_side(
        const geometry_msgs::msg::Point & position,
        const geometry_msgs::msg::Point & door_center,
        double inward_yaw
    ) const;
    void recover_entry(Assignment & assignment);
    bool entry_still_clear(const Assignment & assignment);
    void release_for_retry(Assignment & assignment);
    void send_visit(std::size_t index);
    void visit_response(std::size_t index, std::uint64_t visit, const VisitHandle::SharedPtr & goal);
    void visit_result(std::size_t index, std::uint64_t visit,
        const VisitHandle::WrappedResult & result);
    void fail_assignment(Assignment & assignment, const std::string & phase,
        const std::string & detail, const Explore::Result * result = nullptr);
    void report(const Assignment & assignment, const std::string & phase,
        const std::string & detail, const Explore::Result * visit_result = nullptr);

    double entry_distance_ = 0.0;  // Metres past the threshold into the room.
    double approach_distance_ = 0.0;  // Metres before the threshold in the corridor.
    double entry_lateral_search_ = 0.0;
    double entry_jamb_margin_ = 0.0;
    double approach_goal_tolerance_ = 0.0;
    double passage_robot_distance_ = 0.0;
    int rooms_per_explorer_ = 0;
    std::size_t expected_rooms_ = 0;
    bool scout_finished_ = false;
    bool mission_result_published_ = false;
    std::vector<std::string> traffic_robots_;
    std::vector<Assignment> assignments_;
    std::vector<Room> rooms_;
    std::uint64_t next_visit_number_ = 0;
    tf2_ros::Buffer transform_buffer_;
    tf2_ros::TransformListener transform_listener_;
    rclcpp::Subscription<squad_interfaces::msg::EntranceArray>::SharedPtr entrance_subscription_;
    rclcpp::Publisher<squad_interfaces::msg::RobotEvent>::SharedPtr event_publisher_;
    rclcpp::Publisher<squad_interfaces::msg::RobotEvent>::SharedPtr mission_result_publisher_;
    rclcpp::Subscription<squad_interfaces::msg::RobotEvent>::SharedPtr event_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};


// Establish the explorer slots before connecting their callbacks and processing timer:
EntranceDispatcher::EntranceDispatcher()
    : Node("entrance_dispatcher"),
      transform_buffer_(get_clock()),
      transform_listener_(transform_buffer_)
{
    read_parameters();
    initialize_communication();
    timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&EntranceDispatcher::dispatch_loop, this)
    );
}


// Read explorer namespaces and the geometry used to approach detected doors:
void EntranceDispatcher::read_parameters()
{
    const auto robots = declare_parameter("robots", std::vector<std::string>{});
    entry_distance_ = declare_parameter("entry_distance", 0.40);
    approach_distance_ = declare_parameter("approach_distance", 0.55);
    entry_lateral_search_ = declare_parameter("entry_lateral_search", 0.30);
    entry_jamb_margin_ = declare_parameter("entry_jamb_margin", 0.30);
    approach_goal_tolerance_ = declare_parameter("approach_goal_tolerance", 0.12);
    passage_robot_distance_ = declare_parameter("passage_robot_distance", 0.40);
    rooms_per_explorer_ = declare_parameter("rooms_per_explorer", 0);
    const int expected_rooms = declare_parameter("expected_rooms", 0);
    if(robots.empty()) throw std::invalid_argument("Expected at least one explorer namespace");
    if(rooms_per_explorer_ < 0) {
        throw std::invalid_argument("rooms_per_explorer must be nonnegative (zero is unlimited)");
    }
    if(expected_rooms < 0) {
        throw std::invalid_argument("expected_rooms must be nonnegative (zero disables reporting)");
    }
    expected_rooms_ = static_cast<std::size_t>(expected_rooms);
    if(!std::isfinite(entry_distance_) || entry_distance_ <= 0.0) {
        throw std::invalid_argument("entry_distance must be finite and positive");
    }
    if(!std::isfinite(approach_distance_) || approach_distance_ <= 0.0) {
        throw std::invalid_argument("approach_distance must be finite and positive");
    }
    if(!std::isfinite(entry_lateral_search_) || entry_lateral_search_ < 0.0 ||
        !std::isfinite(entry_jamb_margin_) || entry_jamb_margin_ <= 0.0) {
        throw std::invalid_argument("Entry search must be finite; jamb margin must be positive");
    }
    if(!std::isfinite(approach_goal_tolerance_) || approach_goal_tolerance_ < 0.0 ||
        approach_goal_tolerance_ >= approach_distance_) {
        throw std::invalid_argument("approach_goal_tolerance must be below approach_distance");
    }
    if(!std::isfinite(passage_robot_distance_) || passage_robot_distance_ <= 0.0) {
        throw std::invalid_argument("passage_robot_distance must be finite and positive");
    }
    const std::set<std::string> unique_robots(robots.begin(), robots.end());
    if(unique_robots.size() != robots.size()) {
        throw std::invalid_argument("Explorer namespaces must be unique");
    }
    for(const auto & robot : robots) {
        if(robot.empty() || robot.front() == '/') {
            throw std::invalid_argument("Expected nonempty relative explorer namespaces");
        }
        Assignment assignment;
        assignment.robot = robot;
        assignments_.push_back(assignment);
    }
    traffic_robots_ = declare_parameter("traffic_robots", std::vector<std::string>{});
    for(const auto & robot : traffic_robots_) {
        if(robot.empty() || robot.front() == '/') {
            throw std::invalid_argument("Expected nonempty relative traffic robot namespaces");
        }
    }
    traffic_robots_.insert(traffic_robots_.end(), robots.begin(), robots.end());
}


// Subscribe to complete retained entrance lists and use only supervised public goal endpoints:
void EntranceDispatcher::initialize_communication()
{
    entrance_subscription_ = create_subscription<squad_interfaces::msg::EntranceArray>(
        "entrances",
        rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&EntranceDispatcher::entrances_callback, this, std::placeholders::_1)
    );
    event_publisher_ = create_publisher<squad_interfaces::msg::RobotEvent>("events", 20);
    if(expected_rooms_ > 0) {
        // Retain the one terminal result for a viewer that connects after dispatch:
        mission_result_publisher_ = create_publisher<squad_interfaces::msg::RobotEvent>(
            "mission_result",
            rclcpp::QoS(1).reliable().transient_local()
        );
    }
    event_subscription_ = create_subscription<squad_interfaces::msg::RobotEvent>(
        "events", 20,
        std::bind(&EntranceDispatcher::navigation_event_callback, this, std::placeholders::_1)
    );
    for(std::size_t index = 0; index < assignments_.size(); ++index) {
        auto & assignment = assignments_[index];
        assignment.navigation = rclcpp_action::create_client<Navigate>(
            this, assignment.robot + "/navigate_to_pose"
        );
        assignment.exploration = rclcpp_action::create_client<Explore>(
            this, assignment.robot + "/explore_room"
        );
        assignment.navigator_state = create_client<GetState>(
            assignment.robot + "/nav2/bt_navigator/get_state"
        );
        assignment.costmap_subscription = create_subscription<nav_msgs::msg::OccupancyGrid>(
            assignment.robot + "/nav2/global_costmap/costmap",
            rclcpp::QoS(1).reliable().transient_local(),
            [this, index](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
                costmap_callback(index, message);
            }
        );
    }
}


// Update pending projections in place so repeated snapshots preserve discovery order:
void EntranceDispatcher::entrances_callback(
    squad_interfaces::msg::EntranceArray::ConstSharedPtr message
)
{
    for(auto & room : rooms_) {
        if(room.state == RoomState::PENDING) room.entrance.reset();
    }
    if(message->header.frame_id != "map") return;
    for(const auto & entrance : message->entrances) {
        if(entrance.id.empty() || !entrance_is_valid(entrance)) continue;
        const auto existing = std::find_if(rooms_.begin(), rooms_.end(),
            [&entrance](const Room & room) { return room.id == entrance.id; });
        if(existing == rooms_.end()) {
            rooms_.push_back({entrance.id, entrance, RoomState::PENDING, std::nullopt, {}});
        }
        else if(existing->state == RoomState::PENDING) {
            existing->entrance = entrance;
        }
    }
}


// The public supervisor reports idle only after its stopping/handover stage finishes:
void EntranceDispatcher::navigation_event_callback(
    squad_interfaces::msg::RobotEvent::ConstSharedPtr message
)
{
    if(!message->task_id.empty()) return;
    if(message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000U) return;
    const double stamp = rclcpp::Time(message->header.stamp).seconds();
    const double age = now().seconds() - stamp;
    if(age < -0.1 || age > 2.0) return;

    if(message->robot == "scout" && message->phase == "FINISHED") {
        // The follower reports FINISHED after verifying the corridor end and stopping:
        scout_finished_ = true;
        return;
    }
    if(message->phase != "WAITING_FOR_TASK" && message->phase != "NAVIGATING" &&
        message->phase != "FAULT") return;
    for(auto & assignment : assignments_) {
        if(message->robot != assignment.robot) continue;
        if(stamp < assignment.supervisor_event_stamp || stamp < assignment.navigation_sent_at) {
            return;
        }
        assignment.supervisor_event_stamp = stamp;
        if(message->phase == "WAITING_FOR_TASK") {
            assignment.navigator_idle = true;
            assignment.navigator_faulted = false;
        }
        else if(message->phase == "NAVIGATING") {
            assignment.navigator_idle = false;
        }
        else if(message->phase == "FAULT") {
            assignment.navigator_idle = false;
            assignment.navigator_faulted = true;
        }
    }
}


// Keep the actual private planning grid; it may initially cover only the corridor:
void EntranceDispatcher::costmap_callback(
    std::size_t index,
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr message
)
{
    assignments_[index].costmap = message;
}


// Accept only finite map-frame doorway geometry with a normalized planar inward orientation:
bool EntranceDispatcher::entrance_is_valid(const Entrance & entrance) const
{
    const auto & position = entrance.pose.position;
    const auto & q = entrance.pose.orientation;
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    const bool finite_geometry = std::isfinite(position.x) && std::isfinite(position.y) &&
        std::isfinite(position.z) && std::isfinite(entrance.width) && entrance.width > 0.0;
    const bool planar_orientation = std::isfinite(norm) && std::abs(norm - 1.0) < 0.01 &&
        std::abs(q.x) < 0.001 && std::abs(q.y) < 0.001;
    return entrance.header.frame_id == "map" && finite_geometry && planar_orientation;
}


// Advance each explorer independently through the two stopped Nav2 handovers:
void EntranceDispatcher::dispatch_loop()
{
    for(std::size_t index = 0; index < assignments_.size(); ++index) {
        auto & assignment = assignments_[index];
        if(assignment.stage == Stage::AVAILABLE) {
            assign_next_room(index);
            continue;
        }
        const auto handover_age = std::chrono::steady_clock::now() -
            assignment.handover_started_at;
        if(assignment.stage == Stage::APPROACH_RECOVERY) {
            if(assignment.navigator_idle && clear_of_entrance(assignment)) {
                release_for_retry(assignment);
            }
            else if(handover_age >= ENTRY_HANDOVER_TIMEOUT) {
                fail_assignment(assignment, "ENTRANCE_NAVIGATION_FAILED",
                    assignment.retry_reason + "; stopped corridor pose unconfirmed");
            }
            continue;
        }
        if(assignment.stage == Stage::ENTRY_RECOVERY) {
            recover_entry(assignment);
            continue;
        }
        if(assignment.stage == Stage::VISIT_READY) {
            if(assignment.navigator_idle && assignment.exploration->action_server_is_ready()) {
                send_visit(index);
            }
            else if(handover_age >= VISIT_HANDOVER_TIMEOUT) {
                fail_assignment(assignment, "ROOM_VISIT_FAILED", "Exploration handover timed out");
            }
            continue;
        }
        if(assignment.stage == Stage::ENTRY_READY) {
            request_navigator_state(index);
            const auto position_in_map = robot_position(assignment.robot);
            if(assignment.navigator_idle && position_in_map && navigator_is_ready(assignment)) {
                const auto entry = select_reachable_entry(assignment, *position_in_map);
                if(entry && entry_passage_is_clear(assignment, entry->pose.position)) {
                    send_assignment(index, *entry);
                    continue;
                }
            }
            if(handover_age >= ENTRY_HANDOVER_TIMEOUT) {
                // No entry command was sent. Release only after the corridor
                // pose and the supervisor's stopped handover are confirmed.
                begin_approach_recovery(assignment, "Entry was unavailable or occupied");
            }
        }
    }
    publish_mission_result();
}


// Report the finished traversal after every expected doorway has been cleared:
void EntranceDispatcher::publish_mission_result()
{
    if(!mission_result_publisher_ || mission_result_published_ || !scout_finished_ ||
        rooms_.size() != expected_rooms_) {
        return;
    }

    // VISITED is assigned only after the room action verifies return and passage clearance:
    for(const auto & room : rooms_) {
        if(room.state != RoomState::VISITED || !room.result) return;
    }
    for(const auto & assignment : assignments_) {
        if(assignment.stage != Stage::AVAILABLE) return;
    }

    // The physical traversal can finish even when one or more room maps remain partial:
    const auto mapped_rooms = std::count_if(rooms_.begin(), rooms_.end(), [](const Room & room) {
        return room.result->mapping_status == "MAPPED";
    });
    squad_interfaces::msg::RobotEvent event;
    event.header.frame_id = "map";
    event.header.stamp = now();
    event.robot = "fleet";
    event.phase = "MISSION_FINISHED";
    event.mapping_status = static_cast<std::size_t>(mapped_rooms) == rooms_.size() ?
        "MAPPED" : "PARTIAL";
    event.returned = true;
    event.detail = std::to_string(rooms_.size()) + " rooms visited, " +
        std::to_string(mapped_rooms) + " reported MAPPED";
    mission_result_published_ = true;
    mission_result_publisher_->publish(event);
    event_publisher_->publish(event);
}


// Reserve the first currently projected pending door before issuing its approach goal:
void EntranceDispatcher::assign_next_room(std::size_t index)
{
    auto & assignment = assignments_[index];
    const auto eligible = [](const Room & room, const Assignment & candidate) {
        const auto & attempts = room.attempted_by;
        return room.state == RoomState::PENDING && room.entrance.has_value() &&
            std::find(attempts.begin(), attempts.end(), candidate.robot) == attempts.end();
    };
    request_navigator_state(index);
    if(!navigator_is_ready(assignment)) return;
    const auto position = robot_position(assignment.robot);
    if(!position) return;
    const auto can_approach = [&](const Room & room) {
        if(!eligible(room, assignment)) return false;
        const auto approach = calculate_goal(*room.entrance, -approach_distance_);
        return approach_is_reachable(assignment, *position, approach.pose.position);
    };
    const auto pending = std::find_if(rooms_.begin(), rooms_.end(), can_approach);
    if(pending == rooms_.end()) return;
    const auto approach = calculate_goal(*pending->entrance, -approach_distance_);

    // Prefer an explorer below its quota when it can take this room now.
    // A busy or unavailable explorer must not leave a pending room unserved.
    if(rooms_per_explorer_ > 0 && assignment.returned_visits >= rooms_per_explorer_) {
        const auto can_take_room_under_quota = [&](const Assignment & other) {
            if(other.stage != Stage::AVAILABLE || other.returned_visits >= rooms_per_explorer_ ||
                !navigator_is_ready(other) || !eligible(*pending, other)) return false;
            const auto other_position = robot_position(other.robot);
            return other_position &&
                approach_is_reachable(other, *other_position, approach.pose.position);
        };
        if(std::any_of(assignments_.begin(), assignments_.end(), can_take_room_under_quota)) return;
    }

    // The executor serializes reservations with snapshot and result callbacks.
    // Mark the room now so the next explorer in this timer tick cannot take it:
    pending->state = RoomState::RESERVED;
    pending->result.reset();
    assignment.room_index = static_cast<std::size_t>(pending - rooms_.begin());
    assignment.entry_door_in_odom.reset();
    assignment.entry_retry_after.reset();
    assignment.visit_number = ++next_visit_number_;
    assignment.visit_id = pending->id + "/" + std::to_string(assignment.visit_number);
    send_assignment(index, approach);
}


// Check lifecycle readiness without a fixed startup delay or blocking the entrance subscription:
void EntranceDispatcher::request_navigator_state(std::size_t index)
{
    auto & assignment = assignments_[index];
    const auto wall = std::chrono::steady_clock::now();
    if(wall - assignment.last_state_request < STATE_QUERY_PERIOD) return;
    if(assignment.state_request) {
        assignment.navigator_state->remove_pending_request(*assignment.state_request);
        assignment.state_request.reset();
    }
    if(!assignment.navigator_state->service_is_ready()) return;
    assignment.last_state_request = wall;
    const auto request = assignment.navigator_state->async_send_request(
        std::make_shared<GetState::Request>(),
        [this, index](rclcpp::Client<GetState>::SharedFuture response) {
            navigator_state_callback(index, response);
        }
    );
    assignment.state_request = request.request_id;
}


// A discovered action server alone is insufficient while its lifecycle node is inactive:
void EntranceDispatcher::navigator_state_callback(
    std::size_t index,
    rclcpp::Client<GetState>::SharedFuture response
)
{
    auto & assignment = assignments_[index];
    assignment.state_request.reset();
    assignment.last_state_reply = std::chrono::steady_clock::now();
    assignment.navigator_active = response.get()->current_state.id ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}


// Require current lifecycle readiness and both supervised action endpoints:
bool EntranceDispatcher::navigator_is_ready(const Assignment & assignment) const
{
    return assignment.navigator_active && !assignment.navigator_faulted &&
        std::chrono::steady_clock::now() - assignment.last_state_reply < STATE_VALIDITY &&
        assignment.navigation->action_server_is_ready() &&
        assignment.exploration->action_server_is_ready();
}


// Read the robot centre from a current base transform in map or encoder odometry:
std::optional<geometry_msgs::msg::Point> EntranceDispatcher::robot_position(
    const std::string & robot,
    const std::string & frame
)
{
    try {
        const auto pose = transform_buffer_.lookupTransform(
            frame,
            robot + "/base_footprint",
            tf2::TimePointZero
        );
        const double age = (now() - rclcpp::Time(pose.header.stamp)).seconds();
        const auto & position = pose.transform.translation;
        if(age < -0.1 || age >= 0.6 || !std::isfinite(position.x) ||
            !std::isfinite(position.y)) return std::nullopt;
        geometry_msgs::msg::Point point;
        point.x = position.x;
        point.y = position.y;
        return point;
    }
    catch(const tf2::TransformException &) {
        return std::nullopt;
    }
}


// Reject empty or stale planning grids before any approach or entry lookup:
bool EntranceDispatcher::costmap_is_current(const Assignment & assignment) const
{
    if(!assignment.costmap || assignment.costmap->header.frame_id != "map") return false;
    const auto & grid = *assignment.costmap;
    const auto & info = grid.info;
    if(grid.header.stamp.sec < 0 || grid.header.stamp.nanosec >= 1000000000U) return false;
    const double age = (now() - rclcpp::Time(grid.header.stamp)).seconds();
    return age >= -0.1 && age <= 2.0 && std::isfinite(info.resolution) &&
        info.resolution > 0.0 && info.width > 0 && info.height > 0 &&
        std::size_t(info.width) * info.height == grid.data.size();
}


// Invert the grid origin rotation before dividing map distances by cell resolution:
std::optional<std::size_t> EntranceDispatcher::cell_index(
    const nav_msgs::msg::OccupancyGrid & grid,
    const geometry_msgs::msg::Point & point
) const
{
    const auto & info = grid.info;
    const double yaw = 2 * std::atan2(info.origin.orientation.z, info.origin.orientation.w);
    const double dx = point.x - info.origin.position.x;
    const double dy = point.y - info.origin.position.y;
    const double grid_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double grid_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double column = std::floor(grid_x / info.resolution);
    const double row = std::floor(grid_y / info.resolution);
    if(!std::isfinite(column) || !std::isfinite(row) || column < 0 || row < 0 ||
        column >= info.width || row >= info.height) return std::nullopt;
    return std::size_t(column) + std::size_t(row) * info.width;
}


// Unknown, inscribed and lethal cells cannot be crossed by the canonical NavFn:
bool EntranceDispatcher::cell_is_traversable(
    const nav_msgs::msg::OccupancyGrid & grid,
    std::size_t index
)
{
    const int cost = grid.data[index];
    return cost >= 0 && cost < 99;
}


// Wait for the whole corridor route to be connected in the private planning grid:
bool EntranceDispatcher::approach_is_reachable(
    const Assignment & assignment,
    const geometry_msgs::msg::Point & robot,
    const geometry_msgs::msg::Point & goal
) const
{
    if(!costmap_is_current(assignment)) return false;
    const auto & grid = *assignment.costmap;
    const auto start_index = cell_index(grid, robot);
    const auto goal_index = cell_index(grid, goal);
    if(!start_index || !goal_index) return false;

    // The approach may end at any traversable cell within NavFn's goal tolerance.
    std::set<std::size_t> goal_cells;
    if(cell_is_traversable(grid, *goal_index)) goal_cells.insert(*goal_index);
    const double step = std::max(0.01, grid.info.resolution / 2.0);
    for(double dx = -approach_goal_tolerance_; dx <= approach_goal_tolerance_; dx += step) {
        for(double dy = -approach_goal_tolerance_; dy <= approach_goal_tolerance_; dy += step) {
            auto neighbour = goal;
            neighbour.x += dx;
            neighbour.y += dy;
            const auto index = cell_index(grid, neighbour);
            if(index && cell_is_traversable(grid, *index)) goal_cells.insert(*index);
        }
    }
    if(goal_cells.empty()) return false;
    return connected_to_goal(grid, *start_index, goal_cells);
}


// Follow four-neighbour connections in the private costmap until a goal is reachable:
bool EntranceDispatcher::connected_to_goal(
    const nav_msgs::msg::OccupancyGrid & grid,
    std::size_t start_index,
    const std::set<std::size_t> & goal_cells
)
{
    // NavFn clears its own start cell, so apply the cost check to subsequent cells:
    std::vector<bool> visited(grid.data.size(), false);
    std::queue<std::size_t> frontier;
    visited[start_index] = true;
    frontier.push(start_index);
    const auto enqueue = [&](std::size_t index) {
        if(visited[index] || !cell_is_traversable(grid, index)) return;
        visited[index] = true;
        frontier.push(index);
    };
    const std::size_t width = grid.info.width;
    while(!frontier.empty()) {
        const std::size_t index = frontier.front();
        frontier.pop();
        if(goal_cells.count(index) > 0) return true;

        const std::size_t column = index % width;
        if(column > 0) enqueue(index - 1);
        if(column + 1 < width) enqueue(index + 1);
        if(index >= width) enqueue(index - width);
        if(index + width < grid.data.size()) enqueue(index + width);
    }
    return false;
}


// Wait at the approach while a measured robot occupies the short doorway crossing:
bool EntranceDispatcher::entry_passage_is_clear(
    const Assignment & assignment,
    const geometry_msgs::msg::Point & entry
)
{
    const auto & start = assignment.approach.pose.position;
    const double dx = entry.x - start.x;
    const double dy = entry.y - start.y;
    const double squared_length = dx * dx + dy * dy;
    if(squared_length <= 0.0) return false;
    for(const auto & robot : traffic_robots_) {
        if(robot == assignment.robot) continue;
        const auto position = robot_position(robot);
        if(!position) continue;
        // Closest point on the centre line from approach to interior goal.
        const double tx = position->x - start.x;
        const double ty = position->y - start.y;
        const double fraction = std::clamp((tx * dx + ty * dy) / squared_length, 0.0, 1.0);
        if(std::hypot(tx - fraction * dx, ty - fraction * dy) < passage_robot_distance_) {
            return false;
        }
    }
    return true;
}


// Negative offset approaches from the corridor; positive offset crosses into the room:
geometry_msgs::msg::PoseStamped EntranceDispatcher::calculate_goal(
    const Entrance & entrance,
    double offset
)
{
    const auto & q = entrance.pose.orientation;
    const double inward_yaw = 2 * std::atan2(q.z, q.w);
    const double inward_x = std::cos(inward_yaw);
    const double inward_y = std::sin(inward_yaw);
    geometry_msgs::msg::PoseStamped entry;
    entry.header.frame_id = "map";
    entry.header.stamp = now();  // Goal creation time, not a new doorway measurement.
    entry.pose = entrance.pose;
    // goal = threshold + signed_offset * inward_normal; preserve the room-facing heading:
    entry.pose.position.x += offset * inward_x;
    entry.pose.position.y += offset * inward_y;
    entry.pose.position.z = 0.0;
    return entry;
}


// Choose a reachable interior goal from the current position on the corridor side:
std::optional<geometry_msgs::msg::PoseStamped> EntranceDispatcher::select_reachable_entry(
    const Assignment & assignment,
    const geometry_msgs::msg::Point & position_in_map
)
{
    if(!costmap_is_current(assignment)) return std::nullopt;
    const auto & grid = *assignment.costmap;
    if(assignment.entry_retry_after &&
        rclcpp::Time(grid.header.stamp).seconds() <= *assignment.entry_retry_after) {
        return std::nullopt;
    }
    const auto start_index = cell_index(grid, position_in_map);
    if(!start_index) return std::nullopt;

    const auto & entrance = *rooms_[*assignment.room_index].entrance;
    const auto centered = calculate_goal(entrance, entry_distance_);
    const auto & rotation = centered.pose.orientation;
    const double inward_yaw = 2 * std::atan2(rotation.z, rotation.w);
    const double available_half_width = entrance.width / 2.0 - entry_jamb_margin_;
    if(available_half_width < 0.0) return std::nullopt;
    const double limit = std::min(entry_lateral_search_, available_half_width);
    // Prefer the centre, then try lateral offsets inside the jamb margin. A free
    // interior cell may be isolated behind an unknown or inflated doorway cell:
    for(double fraction : {0.0, 0.25, -0.25, 0.5, -0.5, 0.75, -0.75, 1.0, -1.0}) {
        auto candidate = centered;
        const double offset = fraction * limit;
        candidate.pose.position.x -= std::sin(inward_yaw) * offset;
        candidate.pose.position.y += std::cos(inward_yaw) * offset;
        const auto goal_index = cell_index(grid, candidate.pose.position);
        if(goal_index && cell_is_traversable(grid, *goal_index) &&
            connected_to_goal(grid, *start_index, {*goal_index})) {
            return candidate;
        }
    }
    return std::nullopt;
}


// Record the goal and callback phase before invoking public supervised navigation:
void EntranceDispatcher::send_assignment(
    std::size_t index,
    const geometry_msgs::msg::PoseStamped & pose
)
{
    auto & assignment = assignments_[index];
    Navigate::Goal goal;
    const bool entering = assignment.stage == Stage::ENTRY_READY;
    goal.pose = pose;
    if(entering) {
        assignment.entry = pose;
        assignment.entry_door_in_odom = anchor_entry_door(assignment);
    }
    else {
        assignment.approach = pose;
    }
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    const auto sent_stage = entering ? Stage::ENTRY_SENT : Stage::APPROACH_SENT;
    options.goal_response_callback = std::bind(
        &EntranceDispatcher::goal_response, this, index, assignment.visit_number,
        sent_stage, std::placeholders::_1
    );
    options.result_callback = std::bind(
        &EntranceDispatcher::goal_result, this, index, assignment.visit_number,
        sent_stage, std::placeholders::_1
    );
    assignment.stage = sent_stage;
    assignment.navigation_sent_at = now().seconds();
    assignment.navigator_idle = false;
    assignment.navigation->async_send_goal(goal, options);
    report(assignment, entering ? "ENTERING_ROOM" : "ENTRANCE_ASSIGNED", "Goal in map: x=" +
        std::to_string(goal.pose.pose.position.x) + ", y=" +
        std::to_string(goal.pose.pose.position.y));
}


// Apply rejection only to the visit and navigation phase that sent this goal:
void EntranceDispatcher::goal_response(
    std::size_t index, std::uint64_t visit, Stage stage, const GoalHandle::SharedPtr & goal
)
{
    auto & assignment = assignments_[index];
    if(goal || assignment.visit_number != visit || assignment.stage != stage) return;
    // A refused public goal never moved the robot. If it has completed a
    // stopped handover outside, another explorer can safely take the room.
    begin_approach_recovery(assignment, "Public navigation action rejected the goal");
}


// Wait for the supervisor to finish stopping before granting the room action control:
void EntranceDispatcher::goal_result(
    std::size_t index, std::uint64_t visit, Stage stage, const GoalHandle::WrappedResult & result
)
{
    auto & assignment = assignments_[index];
    if(assignment.visit_number != visit || assignment.stage != stage) return;
    if(result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        assignment.handover_started_at = std::chrono::steady_clock::now();
        if(assignment.stage == Stage::APPROACH_SENT) {
            assignment.stage = Stage::ENTRY_READY;
            report(assignment, "AT_ENTRANCE",
                "Approach reached; waiting for an observed entry point");
        }
        else {
            assignment.stage = Stage::VISIT_READY;
            report(assignment, "ROOM_ENTERED", "Reached the entry pose; waiting for handover");
        }
    }
    else if(stage == Stage::APPROACH_SENT) {
        // The supervisor reports the action result before its stopping handover.
        // Keep the reservation until the stopped pose can be checked.
        begin_approach_recovery(assignment, result.code == rclcpp_action::ResultCode::CANCELED ?
            "Approach canceled" : "Approach aborted");
    }
    else if(result.code == rclcpp_action::ResultCode::ABORTED) {
        // Nav2 reports abort for both plan and motion failures. Wait for standstill
        // and verify clearance before treating it as a retryable pre-entry failure:
        assignment.retry_reason = "Entry navigation aborted";
        assignment.handover_started_at = std::chrono::steady_clock::now();
        assignment.stage = Stage::ENTRY_RECOVERY;
    }
    else {
        fail_assignment(assignment, "ENTRANCE_NAVIGATION_FAILED", result.code ==
            rclcpp_action::ResultCode::CANCELED ? "Navigation canceled before reaching the entry pose" :
            "Navigation ended before reaching the entry pose");
    }
}


// Start the bounded stopped-pose check for a visit that has not crossed the threshold:
void EntranceDispatcher::begin_approach_recovery(
    Assignment & assignment,
    const std::string & reason
)
{
    assignment.retry_reason = reason;
    assignment.handover_started_at = std::chrono::steady_clock::now();
    assignment.stage = Stage::APPROACH_RECOVERY;
}


// Verify jamb clearance on the corridor side of the reserved doorway in map:
bool EntranceDispatcher::clear_of_entrance(const Assignment & assignment)
{
    const auto & entrance = *rooms_[*assignment.room_index].entrance;
    const auto position = robot_position(assignment.robot);
    if(!position) return false;
    const auto & rotation = entrance.pose.orientation;
    const double inward = 2.0 * std::atan2(rotation.z, rotation.w);
    return corridor_side(*position, entrance.pose.position, inward);
}


// Freeze the doorway in odom from a fresh pose on the corridor side before moving:
std::optional<EntranceDispatcher::DoorAnchor> EntranceDispatcher::anchor_entry_door(
    const Assignment & assignment
)
{
    const auto & door = rooms_[*assignment.room_index].entrance->pose;
    try {
        const auto base_in_map = transform_buffer_.lookupTransform(
            "map", assignment.robot + "/base_footprint", tf2::TimePointZero
        );
        const auto stamp = rclcpp::Time(base_in_map.header.stamp);
        const double age = (now() - stamp).seconds();
        if(age < -0.1 || age >= 0.6) return std::nullopt;
        geometry_msgs::msg::Point position;
        position.x = base_in_map.transform.translation.x;
        position.y = base_in_map.transform.translation.y;
        const double inward = 2.0 * std::atan2(door.orientation.z, door.orientation.w);
        if(!corridor_side(position, door.position, inward)) return std::nullopt;

        // Use the same time as the verified corridor pose, since SLAM can
        // publish map-to-odom slightly ahead of the current encoder pose:
        const auto transform = transform_buffer_.lookupTransform(
            assignment.robot + "/odom", "map", stamp
        );
        const auto & origin = transform.transform.translation;
        const auto & q = transform.transform.rotation;
        const double bearing = 2.0 * std::atan2(q.z, q.w);
        const double cosine = std::cos(bearing);
        const double sine = std::sin(bearing);
        DoorAnchor anchor;
        anchor.center.x = origin.x + cosine * door.position.x - sine * door.position.y;
        anchor.center.y = origin.y + sine * door.position.x + cosine * door.position.y;
        anchor.inward_yaw = bearing + inward;
        return anchor;
    }
    catch(const tf2::TransformException &) {
        return std::nullopt;
    }
}


// Require clearance from the threshold plane in the coordinate frame of both inputs:
bool EntranceDispatcher::corridor_side(
    const geometry_msgs::msg::Point & position,
    const geometry_msgs::msg::Point & door_center,
    double inward_yaw
) const
{
    const double dx = position.x - door_center.x;
    const double dy = position.y - door_center.y;
    const double depth = dx * std::cos(inward_yaw) + dy * std::sin(inward_yaw);
    return depth < -entry_jamb_margin_;
}


// Retry one failed entry after standstill and a newly published planning grid:
void EntranceDispatcher::recover_entry(Assignment & assignment)
{
    if(assignment.navigator_idle && entry_still_clear(assignment)) {
        if(assignment.entry_retry_after) {
            release_for_retry(assignment);
            return;
        }
        assignment.entry_retry_after = now().seconds();
        assignment.handover_started_at = std::chrono::steady_clock::now();
        assignment.stage = Stage::ENTRY_READY;
        report(assignment, "ENTRANCE_ENTRY_RETRY",
            "Stopped outside the doorway; waiting for a fresh reachable entry");
        return;
    }

    const auto handover_age = std::chrono::steady_clock::now() - assignment.handover_started_at;
    if(handover_age >= ENTRY_HANDOVER_TIMEOUT) {
        fail_assignment(assignment, "ENTRANCE_NAVIGATION_FAILED",
            assignment.retry_reason + "; stopped corridor clearance unconfirmed");
    }
}


// Confirm the stopped robot is outside both the current map door and the frozen odom door:
bool EntranceDispatcher::entry_still_clear(const Assignment & assignment)
{
    if(!assignment.entry_door_in_odom || !clear_of_entrance(assignment)) return false;
    const auto position_in_odom = robot_position(assignment.robot, assignment.robot + "/odom");
    if(!position_in_odom) return false;

    const auto & anchor = *assignment.entry_door_in_odom;
    return corridor_side(*position_in_odom, anchor.center, anchor.inward_yaw);
}


// Requeue a physically clear room at most once per eligible explorer:
void EntranceDispatcher::release_for_retry(Assignment & assignment)
{
    auto & room = rooms_[*assignment.room_index];
    room.attempted_by.push_back(assignment.robot);
    const auto alternative = [&](const Assignment & candidate) {
        return candidate.stage != Stage::UNAVAILABLE && !candidate.navigator_faulted &&
            std::find(room.attempted_by.begin(), room.attempted_by.end(), candidate.robot) ==
            room.attempted_by.end();
    };
    if(std::any_of(assignments_.begin(), assignments_.end(), alternative)) {
        room.state = RoomState::PENDING;
        report(assignment, "ENTRANCE_REQUEUED", assignment.retry_reason);
    }
    else {
        room.state = RoomState::FAILED;
        report(assignment, "ENTRANCE_NAVIGATION_FAILED",
            assignment.retry_reason + "; all available attempts exhausted");
    }
    assignment.room_index.reset();
    assignment.stage = Stage::AVAILABLE;
}


// Preserve the detected threshold and the actual goals selected for this entrance:
void EntranceDispatcher::send_visit(std::size_t index)
{
    auto & assignment = assignments_[index];
    const auto & entrance = *rooms_[*assignment.room_index].entrance;
    Explore::Goal goal;
    goal.task_id = assignment.visit_id;
    goal.threshold.header = entrance.header;
    goal.threshold.pose = entrance.pose;
    goal.approach = assignment.approach;
    goal.entry = assignment.entry;
    goal.doorway_width = entrance.width;
    rclcpp_action::Client<Explore>::SendGoalOptions options;
    options.goal_response_callback = std::bind(
        &EntranceDispatcher::visit_response, this, index, assignment.visit_number,
        std::placeholders::_1
    );
    options.result_callback = std::bind(
        &EntranceDispatcher::visit_result, this, index, assignment.visit_number,
        std::placeholders::_1
    );
    assignment.stage = Stage::VISIT_SENT;
    assignment.exploration->async_send_goal(goal, options);
    report(assignment, "ROOM_VISIT_ASSIGNED", "Starting exploration in " +
        entrance.id);
}


// A rejected visit leaves the explorer stopped at its interior entry:
void EntranceDispatcher::visit_response(
    std::size_t index, std::uint64_t visit, const VisitHandle::SharedPtr & goal
)
{
    auto & assignment = assignments_[index];
    if(goal || assignment.visit_number != visit || assignment.stage != Stage::VISIT_SENT) return;
    fail_assignment(assignment, "ROOM_VISIT_FAILED", "Room exploration action rejected the task");
}


// Require a confirmed exit independently of the mapping result:
void EntranceDispatcher::visit_result(
    std::size_t index, std::uint64_t visit, const VisitHandle::WrappedResult & result
)
{
    auto & assignment = assignments_[index];
    if(assignment.visit_number != visit || assignment.stage != Stage::VISIT_SENT) return;
    const bool canceled = result.code == rclcpp_action::ResultCode::CANCELED;
    const bool finished = result.code == rclcpp_action::ResultCode::SUCCEEDED || canceled;
    const bool returned = finished && result.result &&
        result.result->returned && result.result->passage_clear;
    if(!returned) {
        const std::string reason = result.result ? result.result->reason :
            "Room action ended without a result";
        fail_assignment(assignment, "ROOM_VISIT_FAILED", reason, result.result.get());
        return;
    }

    auto & room = rooms_[*assignment.room_index];
    room.result = *result.result;
    if(canceled) {
        report(assignment, "ROOM_VISIT_CANCELED", room.result->reason, &*room.result);
        if(room.result->mapping_status != "MAPPED") {
            assignment.retry_reason = "Visit canceled with passage clear";
            release_for_retry(assignment);
            return;
        }
    }
    room.state = RoomState::VISITED;
    ++assignment.returned_visits;
    if(!canceled) report(assignment, "ROOM_VISIT_RETURNED", room.result->reason, &*room.result);
    assignment.room_index.reset();
    assignment.stage = Stage::AVAILABLE;
}


// Keep the failed reservation linked to its explorer while occupancy is unverified:
void EntranceDispatcher::fail_assignment(
    Assignment & assignment, const std::string & phase, const std::string & detail,
    const Explore::Result * result
)
{
    auto & room = rooms_[*assignment.room_index];
    room.state = RoomState::FAILED;
    if(result) room.result = *result;
    assignment.stage = Stage::UNAVAILABLE;
    report(assignment, phase, detail, room.result ? &*room.result : nullptr);
}


// Expose only assignment milestones in the existing mission log, never periodic goal chatter:
void EntranceDispatcher::report(
    const Assignment & assignment,
    const std::string & phase,
    const std::string & detail,
    const Explore::Result * visit_result
)
{
    squad_interfaces::msg::RobotEvent event;
    event.header.frame_id = "map";
    event.header.stamp = now();
    event.robot = assignment.robot;
    event.task_id = assignment.visit_id;
    event.phase = phase;
    event.detail = detail;
    if(visit_result) {
        event.mapping_status = visit_result->mapping_status;
        event.returned = visit_result->returned;
    }
    event_publisher_->publish(event);
    RCLCPP_INFO(
        get_logger(),
        "%s -> %s | %s | %s",
        assignment.robot.c_str(),
        assignment.visit_id.c_str(),
        phase.c_str(),
        detail.c_str()
    );
}


// Serialize entrance, lifecycle and action callbacks with the standard single-threaded executor:
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EntranceDispatcher>());
    rclcpp::shutdown();
    return 0;
}
