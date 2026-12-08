#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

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
Receive complete entrance snapshots from the Scout and keep doors in discovery order.
For each ready Explorer, reserve a door and send two NavigateToPose goals: approach
from the corridor, then cross the threshold at a point observed in its global costmap.
Once the navigation supervisor reports idle after entry, send ExploreRoom. A
successful return with a clear doorway releases the Explorer for the next visit.
Active visits keep the doorway geometry from the moment of reservation.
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
        AVAILABLE,
        APPROACH_SENT,
        ENTRY_READY,
        ENTRY_SENT,
        VISIT_READY,
        VISIT_SENT,
        UNAVAILABLE
    };

    enum class RoomState { PENDING, RESERVED, VISITED, FAILED };

    // Wall-clock limits for the waits after the approach and entry goals:
    static constexpr std::chrono::seconds ENTRY_HANDOVER_TIMEOUT{30};
    static constexpr std::chrono::seconds VISIT_HANDOVER_TIMEOUT{15};

    struct Room {
        std::string id;
        std::optional<Entrance> entrance;
        RoomState state = RoomState::PENDING;
        std::optional<Explore::Result> result;
    };

    struct Assignment {
        std::string robot;
        std::optional<std::size_t> room_index;
        std::uint64_t visit_number = 0;
        std::string visit_id;
        Stage stage = Stage::AVAILABLE;
        geometry_msgs::msg::PoseStamped approach;
        geometry_msgs::msg::PoseStamped entry;

        // Lifecycle readiness and supervisor handover are separate signals:
        bool navigator_active = false;
        bool navigator_idle = false;
        bool state_request_pending = false;
        std::chrono::steady_clock::time_point last_state_request{};
        std::chrono::steady_clock::time_point handover_started_at{};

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
    void assign_next_room(std::size_t index);
    void request_navigator_state(std::size_t index);
    void navigator_state_callback(
        std::size_t index, rclcpp::Client<GetState>::SharedFuture response
    );
    bool localization_is_ready(const Assignment & assignment);
    geometry_msgs::msg::PoseStamped calculate_goal(const Entrance & entrance, double offset);
    std::optional<geometry_msgs::msg::PoseStamped> select_observed_entry(Assignment & assignment);
    void send_assignment(std::size_t index, const geometry_msgs::msg::PoseStamped & pose);
    void goal_response(
        std::size_t index,
        std::uint64_t visit,
        Stage stage,
        const GoalHandle::SharedPtr & goal
    );
    void goal_result(
        std::size_t index,
        std::uint64_t visit,
        Stage stage,
        const GoalHandle::WrappedResult & result
    );
    void send_visit(std::size_t index);
    void visit_response(std::size_t index, std::uint64_t visit, const VisitHandle::SharedPtr & goal);
    void visit_result(
        std::size_t index, std::uint64_t visit, const VisitHandle::WrappedResult & result
    );
    void publish_mission_result();
    void fail_assignment(
        Assignment & assignment,
        const std::string & phase,
        const std::string & detail,
        const Explore::Result * result = nullptr
    );
    void report(
        const Assignment & assignment,
        const std::string & phase,
        const std::string & detail,
        const Explore::Result * visit_result = nullptr
    );

    // Doorway goal geometry and mission completion criteria:
    double entry_distance_ = 0.0;  // Metres past the threshold into the room.
    double approach_distance_ = 0.0;  // Metres before the threshold in the corridor.
    double entry_lateral_search_ = 0.0;
    double entry_jamb_margin_ = 0.0;
    std::size_t expected_rooms_ = 0;
    bool scout_finished_ = false;
    bool mission_result_published_ = false;

    // Explorer slots follow configuration order; room slots follow discovery order:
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
    const auto expected_rooms = declare_parameter("expected_rooms", 0);

    if(expected_rooms < 0) throw std::invalid_argument("expected_rooms cannot be negative");
    expected_rooms_ = static_cast<std::size_t>(expected_rooms);
    if(robots.empty()) throw std::invalid_argument("Expected at least one explorer namespace");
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

    // Each namespace must identify a distinct set of Explorer endpoints:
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
}


// Connect the fleet topics and the public action endpoints for each Explorer:
void EntranceDispatcher::initialize_communication()
{
    entrance_subscription_ = create_subscription<squad_interfaces::msg::EntranceArray>(
        "entrances",
        rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&EntranceDispatcher::entrances_callback, this, std::placeholders::_1)
    );

    event_publisher_ = create_publisher<squad_interfaces::msg::RobotEvent>("events", 20);
    if(expected_rooms_ > 0) {
        // Retain the single result so a visualization client can also join later.
        mission_result_publisher_ = create_publisher<squad_interfaces::msg::RobotEvent>(
            "mission_result", rclcpp::QoS(1).reliable().transient_local()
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


// Refresh pending doorway poses while retaining discovery order and active reservations:
void EntranceDispatcher::entrances_callback(
    squad_interfaces::msg::EntranceArray::ConstSharedPtr message
)
{
    // Missing IDs in a complete snapshot lose their pending map pose until reobserved:
    for(auto & room : rooms_) {
        if(room.state == RoomState::PENDING) room.entrance.reset();
    }

    if(message->header.frame_id != "map") return;

    for(const auto & entrance : message->entrances) {
        if(entrance.id.empty() || !entrance_is_valid(entrance)) continue;
        const auto existing = std::find_if(
            rooms_.begin(),
            rooms_.end(),
            [&entrance](const Room & room) { return room.id == entrance.id; }
        );
        if(existing == rooms_.end()) {
            rooms_.push_back({entrance.id, entrance, RoomState::PENDING, std::nullopt});
        }
        else if(existing->state == RoomState::PENDING) {
            existing->entrance = entrance;
        }
    }
}


// Store the Scout's confirmed end and the explorers' public handover state:
void EntranceDispatcher::navigation_event_callback(
    squad_interfaces::msg::RobotEvent::ConstSharedPtr message
)
{
    if(message->robot == "scout" && message->phase == "FINISHED") {
        scout_finished_ = true;
        publish_mission_result();
        return;
    }

    // The public supervisor reports idle only after it finishes stopping.
    for(auto & assignment : assignments_) {
        if(message->robot != assignment.robot) continue;
        if(message->phase == "WAITING_FOR_TASK") assignment.navigator_idle = true;
        else if(message->phase == "NAVIGATING" || message->phase == "FAULT") {
            assignment.navigator_idle = false;
        }
    }
}


// Cache the Explorer's global costmap for the doorway entry search:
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


// Assign available Explorers and advance visits once each navigation handover is ready:
void EntranceDispatcher::dispatch_loop()
{
    for(std::size_t index = 0; index < assignments_.size(); ++index) {
        auto & assignment = assignments_[index];
        if(assignment.stage == Stage::AVAILABLE) {
            assign_next_room(index);
            continue;
        }

        // The wait begins at goal success and uses wall time, even if simulation pauses:
        const auto handover_age = std::chrono::steady_clock::now() -
            assignment.handover_started_at;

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
            if(assignment.navigator_idle && localization_is_ready(assignment) &&
                assignment.navigation->action_server_is_ready()) {
                const auto entry = select_observed_entry(assignment);
                if(entry) {
                    send_assignment(index, *entry);
                    continue;
                }
            }
            if(handover_age >= ENTRY_HANDOVER_TIMEOUT) {
                fail_assignment(
                    assignment,
                    "ENTRANCE_NAVIGATION_FAILED",
                    "No ready navigator and observed entry point within the handover limit"
                );
            }
        }
    }
}


// Reserve the first currently projected pending door before issuing its approach goal:
void EntranceDispatcher::assign_next_room(std::size_t index)
{
    const auto pending = std::find_if(
        rooms_.begin(),
        rooms_.end(),
        [](const Room & room) {
            return room.state == RoomState::PENDING && room.entrance.has_value();
        }
    );
    if(pending == rooms_.end()) return;

    auto & assignment = assignments_[index];
    request_navigator_state(index);
    if(!assignment.navigator_active || !assignment.navigation->action_server_is_ready()) return;
    if(!localization_is_ready(assignment)) return;

    // The executor serializes reservations with snapshot and result callbacks.
    // Mark the room now so the next explorer in this timer tick cannot take it:
    pending->state = RoomState::RESERVED;
    assignment.room_index = static_cast<std::size_t>(pending - rooms_.begin());

    // Carry a fleet-wide visit number through callbacks and use it in the public task ID:
    assignment.visit_number = ++next_visit_number_;
    assignment.visit_id = pending->id + "/" + std::to_string(assignment.visit_number);
    send_assignment(index, calculate_goal(*pending->entrance, -approach_distance_));
}


// Check lifecycle readiness without a fixed startup delay or blocking the entrance subscription:
void EntranceDispatcher::request_navigator_state(std::size_t index)
{
    auto & assignment = assignments_[index];
    if(assignment.navigator_active || assignment.state_request_pending ||
        !assignment.navigator_state->service_is_ready()) return;
    const auto wall = std::chrono::steady_clock::now();
    if(wall - assignment.last_state_request < std::chrono::seconds(1)) return;
    assignment.last_state_request = wall;
    assignment.state_request_pending = true;
    assignment.navigator_state->async_send_request(
        std::make_shared<GetState::Request>(),
        [this, index](rclcpp::Client<GetState>::SharedFuture response) {
            navigator_state_callback(index, response);
        }
    );
}


// A discovered action server alone is insufficient while its lifecycle node is inactive:
void EntranceDispatcher::navigator_state_callback(
    std::size_t index,
    rclcpp::Client<GetState>::SharedFuture response
)
{
    auto & assignment = assignments_[index];
    assignment.state_request_pending = false;
    assignment.navigator_active = response.get()->current_state.id ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}


// Require a recent measured/estimated robot transform from the existing localization authority:
bool EntranceDispatcher::localization_is_ready(const Assignment & assignment)
{
    try {
        const auto pose = transform_buffer_.lookupTransform(
            "map", assignment.robot + "/base_footprint", tf2::TimePointZero
        );
        // Use the latest map-to-base estimate because readiness concerns the current pose:
        const double age = (now() - rclcpp::Time(pose.header.stamp)).seconds();
        const auto & position = pose.transform.translation;
        return age >= -0.1 && age < 0.6 &&
            std::isfinite(position.x) && std::isfinite(position.y);
    }
    catch(const tf2::TransformException &) {
        return false;
    }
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


// Pick an observed entry pose from the Explorer's current map-frame costmap:
std::optional<geometry_msgs::msg::PoseStamped> EntranceDispatcher::select_observed_entry(
    Assignment & assignment
)
{
    if(!assignment.costmap || assignment.costmap->header.frame_id != "map") return std::nullopt;
    const auto & grid = *assignment.costmap;
    const auto & info = grid.info;
    const double age = (now() - rclcpp::Time(grid.header.stamp)).seconds();
    if(age < -0.1 || age > 2.0 || !std::isfinite(info.resolution) || info.resolution <= 0.0 ||
        std::size_t(info.width) * info.height != grid.data.size()) return std::nullopt;

    // Offset inward from the reserved door, with lateral room to clear the jambs:
    const auto & entrance = *rooms_[*assignment.room_index].entrance;
    const auto centered = calculate_goal(entrance, entry_distance_);
    const auto & rotation = centered.pose.orientation;
    const double inward_yaw = 2 * std::atan2(rotation.z, rotation.w);
    const double yaw = 2 * std::atan2(info.origin.orientation.z, info.origin.orientation.w);
    const double available_half_width = entrance.width / 2.0 - entry_jamb_margin_;
    if(available_half_width < 0.0) return std::nullopt;
    const double limit = std::min(entry_lateral_search_, available_half_width);

    // Test the centre first, then bounded offsets along the wall. Laser observations
    // may leave the exact centre unknown while a neighbouring strip is observed free:
    for(double fraction : {0.0, 0.25, -0.25, 0.5, -0.5, 0.75, -0.75, 1.0, -1.0}) {
        auto candidate = centered;
        const double offset = fraction * limit;
        candidate.pose.position.x -= std::sin(inward_yaw) * offset;
        candidate.pose.position.y += std::cos(inward_yaw) * offset;

        // Subtract the grid origin and undo its yaw to convert map metres to grid cells:
        const double dx = candidate.pose.position.x - info.origin.position.x;
        const double dy = candidate.pose.position.y - info.origin.position.y;
        const double grid_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
        const double column = std::floor(grid_x / info.resolution);
        const double row = std::floor((-std::sin(yaw) * dx + std::cos(yaw) * dy) / info.resolution);
        if(!std::isfinite(column) || !std::isfinite(row) || column < 0 || row < 0 ||
            column >= info.width || row >= info.height) continue;

        // Read the row-major grid; unknown, inscribed and lethal cells are unavailable:
        const int cost = grid.data[std::size_t(column) + std::size_t(row) * info.width];
        if(cost >= 0 && cost < 99) return candidate;
    }
    return std::nullopt;
}


// Latch the single attempt before invoking the asynchronous public navigation action:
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
    }
    else {
        assignment.approach = pose;
    }

    // Bind the visit and phase so late callbacks cannot affect a later goal:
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

    // Clear the previous idle acknowledgement before the next supervisor handover:
    assignment.stage = sent_stage;
    assignment.navigator_idle = false;
    assignment.navigation->async_send_goal(goal, options);
    report(
        assignment,
        entering ? "ENTERING_ROOM" : "ENTRANCE_ASSIGNED",
        "Goal in map: x=" + std::to_string(goal.pose.pose.position.x) +
            ", y=" + std::to_string(goal.pose.pose.position.y)
    );
}


// Apply rejection only to the visit and navigation phase that sent this goal:
void EntranceDispatcher::goal_response(
    std::size_t index, std::uint64_t visit, Stage stage, const GoalHandle::SharedPtr & goal
)
{
    auto & assignment = assignments_[index];
    if(goal || assignment.visit_number != visit || assignment.stage != stage) return;
    fail_assignment(
        assignment,
        "ENTRANCE_NAVIGATION_FAILED",
        "Public navigation action rejected the goal"
    );
}


// Move to the appropriate handover after navigation succeeds, or record its failure:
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
            report(
                assignment,
                "AT_ENTRANCE",
                "Approach reached; waiting for an observed entry point"
            );
        }
        else {
            assignment.stage = Stage::VISIT_READY;
            report(assignment, "ROOM_ENTERED", "Reached the entry pose; waiting for handover");
        }
    }
    else {
        const bool approach_failed = assignment.stage == Stage::APPROACH_SENT;
        fail_assignment(
            assignment,
            "ENTRANCE_NAVIGATION_FAILED",
            approach_failed ? "Navigation ended before reaching the approach" :
                "Navigation ended before reaching the entry pose"
        );
    }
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
    report(assignment, "ROOM_VISIT_ASSIGNED", "Starting brief exploration in " + entrance.id);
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


// Require a confirmed exit independently of the partial mapping result:
void EntranceDispatcher::visit_result(
    std::size_t index, std::uint64_t visit, const VisitHandle::WrappedResult & result
)
{
    auto & assignment = assignments_[index];
    if(assignment.visit_number != visit || assignment.stage != Stage::VISIT_SENT) return;
    const bool returned = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
        result.result->returned && result.result->passage_clear;
    if(!returned) {
        const std::string reason = result.result ? result.result->reason :
            "Room action ended without a result";
        fail_assignment(assignment, "ROOM_VISIT_FAILED", reason, result.result.get());
        return;
    }

    auto & room = rooms_[*assignment.room_index];
    room.result = *result.result;
    room.state = RoomState::VISITED;
    report(assignment, "ROOM_VISIT_RETURNED", room.result->reason, &*room.result);
    assignment.room_index.reset();
    assignment.stage = Stage::AVAILABLE;
    publish_mission_result();
}


// Publish one fleet result once Scout is finished and every expected visit is complete:
void EntranceDispatcher::publish_mission_result()
{
    if(!mission_result_publisher_ || mission_result_published_ || !scout_finished_ ||
        rooms_.size() != expected_rooms_) {
        return;
    }

    // VISITED means the action confirmed both return and a clear doorway.
    // Partial room mapping still counts as a finished physical visit.
    std::size_t mapped_rooms = 0;
    for(const auto & room : rooms_) {
        if(room.state != RoomState::VISITED || !room.result) return;
        if(room.result->mapping_status == "MAPPED") ++mapped_rooms;
    }

    squad_interfaces::msg::RobotEvent event;
    event.header.frame_id = "map";
    event.header.stamp = now();
    event.robot = "fleet";
    event.phase = "MISSION_FINISHED";
    event.mapping_status = mapped_rooms == expected_rooms_ ? "MAPPED" : "PARTIAL";
    event.returned = true;
    event.detail = std::to_string(expected_rooms_) + " visits with confirmed exit | " +
        std::to_string(mapped_rooms) + " rooms reported as mapped";

    mission_result_published_ = true;
    mission_result_publisher_->publish(event);
    event_publisher_->publish(event);
}


// Keep the failed reservation linked to its explorer while occupancy is unverified:
void EntranceDispatcher::fail_assignment(
    Assignment & assignment,
    const std::string & phase,
    const std::string & detail,
    const Explore::Result * result
)
{
    auto & room = rooms_[*assignment.room_index];
    room.state = RoomState::FAILED;
    if(result) room.result = *result;
    assignment.stage = Stage::UNAVAILABLE;
    report(assignment, phase, detail, room.result ? &*room.result : nullptr);
}


// Report assignment milestones with the same task ID from approach through exit:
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
