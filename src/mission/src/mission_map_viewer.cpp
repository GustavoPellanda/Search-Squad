#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>

#include <QApplication>
#include <QColor>
#include <QFont>
#include <QImage>
#include <QLabel>
#include <QPainter>
#include <QPixmap>
#include <QRectF>
#include <QScreen>
#include <QTimer>
#include <QTransform>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <squad_interfaces/msg/robot_event.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/*
Wait for confirmed fleet completion and show a single comparison image.
The three local grids use the same map-to-map anchors as fusion. All four
panels share the fused map's bounds, orientation and pixels per metre.
*/
class MissionMapViewer : public rclcpp::Node
{
    public:

    MissionMapViewer();
    void show_when_ready();

    private:

    using Grid = nav_msgs::msg::OccupancyGrid;
    using RobotEvent = squad_interfaces::msg::RobotEvent;

    struct Panel {
        const char * topic;
        const char * frame;
        const char * title;
        Grid::ConstSharedPtr grid;
    };

    void grid_callback(std::size_t index, Grid::ConstSharedPtr grid);
    void result_callback(RobotEvent::ConstSharedPtr result);
    QImage render_comparison();
    static QImage rasterize_grid(const Grid & grid);
    static bool draw_grid(
        QPainter & painter,
        const QRectF & viewport,
        const Grid & grid,
        const tf2::Transform & map_from_grid,
        const Grid & shared_grid
    );

    std::array<Panel, 4> panels_{{
        {"/scout/local_map", "map", "Scout", {}},
        {"/explorer_1/local_map", "explorer_1/slam_map", "Explorer 1", {}},
        {"/explorer_2/local_map", "explorer_2/slam_map", "Explorer 2", {}},
        {"/map", "map", "Fused map", {}},
    }};
    // Let the periodic SLAM and fusion publications catch up after the last exit.
    static constexpr auto MAP_UPDATE_GRACE = std::chrono::seconds(2);
    tf2_ros::Buffer transform_buffer_;
    tf2_ros::TransformListener transform_listener_;
    std::array<rclcpp::Subscription<Grid>::SharedPtr, 4> map_subscriptions_;
    rclcpp::Subscription<RobotEvent>::SharedPtr result_subscription_;
    RobotEvent::ConstSharedPtr result_;
    std::chrono::steady_clock::time_point show_after_{};
    QLabel window_;
    bool shown_ = false;
};


// Subscribe to retained grids and results before creating any visible window:
MissionMapViewer::MissionMapViewer()
    : Node("mission_map_viewer"),
      transform_buffer_(get_clock()),
      transform_listener_(transform_buffer_)
{
    const auto retained = rclcpp::QoS(1).reliable().transient_local();
    for(std::size_t index = 0; index < panels_.size(); ++index) {
        map_subscriptions_[index] = create_subscription<Grid>(
            panels_[index].topic,
            retained,
            [this, index](Grid::ConstSharedPtr grid) {
                grid_callback(index, grid);
            }
        );
    }
    result_subscription_ = create_subscription<RobotEvent>(
        "mission_result",
        retained,
        std::bind(&MissionMapViewer::result_callback, this, std::placeholders::_1)
    );
    window_.setWindowTitle("Search Squad | Mission maps");
    window_.setAlignment(Qt::AlignCenter);
}


// Keep a complete snapshot per panel and discard malformed or older grids:
void MissionMapViewer::grid_callback(std::size_t index, Grid::ConstSharedPtr grid)
{
    if(shown_) return;
    auto & panel = panels_[index];
    const auto & info = grid->info;
    const auto cell_count = static_cast<std::size_t>(info.width) * info.height;
    if(grid->header.frame_id != panel.frame || info.width == 0 || info.height == 0 ||
        info.width > std::numeric_limits<int>::max() ||
        info.height > std::numeric_limits<int>::max() ||
        grid->header.stamp.sec < 0 || grid->header.stamp.nanosec >= 1000000000U ||
        cell_count != grid->data.size() || !std::isfinite(info.resolution) ||
        info.resolution <= 0.0) {
        return;
    }

    const auto & position = info.origin.position;
    const auto & rotation = info.origin.orientation;
    const double norm = rotation.z * rotation.z + rotation.w * rotation.w;
    if(!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z) || !std::isfinite(norm) ||
        rotation.x != 0.0 || rotation.y != 0.0 || std::abs(norm - 1.0) > 0.01) {
        return;
    }
    if(panel.grid && rclcpp::Time(grid->header.stamp) < rclcpp::Time(panel.grid->header.stamp)) {
        return;
    }
    panel.grid = grid;
}


// Allow a final local-grid publication and fusion pass after the verified returns:
void MissionMapViewer::result_callback(RobotEvent::ConstSharedPtr result)
{
    if(result_ || result->robot != "fleet" || result->phase != "MISSION_FINISHED" ||
        !result->returned) {
        return;
    }
    result_ = result;
    show_after_ = std::chrono::steady_clock::now() + MAP_UPDATE_GRACE;
    RCLCPP_INFO(get_logger(), "Mission finished. Waiting for the final map grids and alignment.");
}


// Render once the four valid grids and their map anchors are available:
void MissionMapViewer::show_when_ready()
{
    if(shown_ || !result_ || std::chrono::steady_clock::now() < show_after_) return;
    for(const auto & panel : panels_) {
        if(!panel.grid) return;
    }
    const QImage comparison = render_comparison();
    if(comparison.isNull()) return;

    QPixmap pixmap = QPixmap::fromImage(comparison);
    if(const auto * screen = QApplication::primaryScreen()) {
        // Reserve screen space for window decorations.
        const QSize decoration_margin(60, 80);
        const QSize available = screen->availableGeometry().size() - decoration_margin;
        if(available.isValid() && (pixmap.width() > available.width() ||
            pixmap.height() > available.height())) {
            pixmap = pixmap.scaled(available, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        }
    }
    window_.setPixmap(pixmap);
    window_.setFixedSize(pixmap.size());
    window_.show();
    shown_ = true;
    RCLCPP_INFO(get_logger(), "Displayed Scout, Explorer 1, Explorer 2 and fused maps");
}


// Register each source in map and draw the four grids with a common viewport:
QImage MissionMapViewer::render_comparison()
{
    const auto & shared_grid = *panels_.back().grid;
    std::array<tf2::Transform, 4> map_from_grids;
    try {
        for(std::size_t index = 0; index < panels_.size(); ++index) {
            const auto & grid = *panels_[index].grid;
            tf2::Transform map_from_local = tf2::Transform::getIdentity();
            if(grid.header.frame_id != shared_grid.header.frame_id) {
                // Fusion also uses this static map-to-map alignment:
                const auto alignment = transform_buffer_.lookupTransform(
                    shared_grid.header.frame_id,
                    grid.header.frame_id,
                    tf2::TimePointZero
                );
                tf2::fromMsg(alignment.transform, map_from_local);
            }
            tf2::Transform local_from_grid;
            tf2::fromMsg(grid.info.origin, local_from_grid);
            map_from_grids[index] = map_from_local * local_from_grid;
        }
    }
    catch(const tf2::TransformException &) {
        return {};
    }

    constexpr int margin = 24;
    constexpr int header_height = 96;
    constexpr int panel_width = 586;
    constexpr int panel_height = 380;
    constexpr int panel_gap = 20;
    constexpr int columns = 2;
    const int rows = static_cast<int>((panels_.size() + columns - 1) / columns);
    const int width = 2 * margin + columns * panel_width + (columns - 1) * panel_gap;
    const int height = header_height + rows * panel_height + (rows - 1) * panel_gap + margin;

    const QColor canvas_color("#151e24");
    const QColor panel_color("#24323a");
    const QColor text_color("#f1f5f7");
    QImage image(width, height, QImage::Format_RGB32);
    image.fill(canvas_color);
    QPainter painter(&image);
    painter.setRenderHint(QPainter::TextAntialiasing);
    painter.setPen(text_color);
    painter.setFont(QFont("Sans Serif", 22, QFont::DemiBold));
    painter.drawText(28, 45, "Mission maps");
    painter.setPen(QColor("#bad0db"));
    painter.setFont(QFont("Sans Serif", 12));
    painter.drawText(29, 72, QString::fromStdString(result_->detail));

    for(std::size_t index = 0; index < panels_.size(); ++index) {
        const int x = margin + (panel_width + panel_gap) * static_cast<int>(index % columns);
        const int y = header_height +
            (panel_height + panel_gap) * static_cast<int>(index / columns);
        const QRect panel(x, y, panel_width, panel_height);
        painter.fillRect(panel, panel_color);
        painter.setPen(text_color);
        painter.setFont(QFont("Sans Serif", 14, QFont::DemiBold));
        painter.drawText(x + 16, y + 27, panels_[index].title);
        if(!draw_grid(
            painter,
            QRectF(x + 14, y + 40, panel.width() - 28, panel.height() - 54),
            *panels_[index].grid,
            map_from_grids[index],
            shared_grid
        )) return {};
    }
    painter.end();
    return image;
}


// Convert occupancy values to pixels. The raster starts at the top, ROS rows at the bottom.
QImage MissionMapViewer::rasterize_grid(const Grid & grid)
{
    const int width = static_cast<int>(grid.info.width);
    const int height = static_cast<int>(grid.info.height);
    QImage raster(width, height, QImage::Format_RGB32);
    if(raster.isNull()) return {};

    const QRgb unknown = qRgb(81, 99, 108);
    constexpr int free_shade = 243;
    constexpr int occupied_shade = 30;
    constexpr int fully_occupied = 100;
    for(int row = 0; row < height; ++row) {
        auto * pixels = reinterpret_cast<QRgb *>(raster.scanLine(height - 1 - row));
        const auto row_start = static_cast<std::size_t>(row) * width;
        for(int column = 0; column < width; ++column) {
            const int occupancy = grid.data[row_start + column];
            const int shade = free_shade - (free_shade - occupied_shade) *
                std::clamp(occupancy, 0, fully_occupied) / fully_occupied;
            pixels[column] = occupancy < 0 ? unknown : qRgb(shade, shade, shade);
        }
    }
    return raster;
}


// Fit the fused map's metric bounds and draw one registered source inside them:
bool MissionMapViewer::draw_grid(
    QPainter & painter,
    const QRectF & viewport,
    const Grid & grid,
    const tf2::Transform & map_from_grid,
    const Grid & shared_grid
)
{
    const QImage raster = rasterize_grid(grid);
    if(raster.isNull()) return false;
    const auto & bounds = shared_grid.info;
    const double width_m = bounds.width * static_cast<double>(bounds.resolution);
    const double height_m = bounds.height * static_cast<double>(bounds.resolution);
    const double pixels_per_m = std::min(
        viewport.width() / width_m,
        viewport.height() / height_m
    );
    const QSizeF size(width_m * pixels_per_m, height_m * pixels_per_m);
    QRectF map_area(QPointF(), size);
    map_area.moveCenter(viewport.center());

    // Fusion publishes axis-aligned bounds. Convert the local raster's top-left
    // corner to map metres, then invert map Y for QPainter's downward screen Y.
    const double resolution = grid.info.resolution;
    const auto upper_left = map_from_grid * tf2::Vector3(0.0, grid.info.height * resolution, 0.0);
    const double screen_x = map_area.left() +
        (upper_left.x() - bounds.origin.position.x) * pixels_per_m;
    const double screen_y = map_area.top() +
        (bounds.origin.position.y + height_m - upper_left.y()) * pixels_per_m;
    const double yaw = tf2::getYaw(map_from_grid.getRotation());
    const double pixel_scale = resolution * pixels_per_m;
    const double cosine = pixel_scale * std::cos(yaw);
    const double sine = pixel_scale * std::sin(yaw);

    painter.fillRect(map_area, QColor(81, 99, 108));
    painter.save();
    painter.setClipRect(map_area);
    painter.setWorldTransform(QTransform(cosine, -sine, sine, cosine, screen_x, screen_y));
    painter.drawImage(QPointF(0.0, 0.0), raster);
    painter.restore();
    return true;
}


// Run ROS callbacks and Qt drawing on the same application thread:
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    QApplication application(argc, argv);
    auto viewer = std::make_shared<MissionMapViewer>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(viewer);

    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&]() {
        if(!rclcpp::ok()) {
            application.quit();
            return;
        }
        executor.spin_some();
        viewer->show_when_ready();
    });
    timer.start(100);
    const int result = application.exec();
    if(rclcpp::ok()) rclcpp::shutdown();
    return result;
}
