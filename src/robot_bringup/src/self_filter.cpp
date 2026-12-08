#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class SelfFilter : public rclcpp::Node
{
public:
  SelfFilter() : Node("lidar_self_filter")
  {
    const auto xyz = declare_parameter<std::vector<double>>("lidar_xyz");
    const auto rpy = declare_parameter<std::vector<double>>("lidar_rpy");
    origin_ = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    rotation_ = Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX());
    body_boxes_ = declare_parameter<std::vector<double>>("body_boxes");
    shadow_boxes_ = declare_parameter<std::vector<double>>("shadow_boxes", std::vector<double>{});
    const auto corners = declare_parameter<std::vector<double>>("screen_corners", std::vector<double>{});
    if (!corners.empty()) {
      if (corners.size() != 9) {
        throw std::invalid_argument("screen_corners requires three XYZ corners");
      }
      const Eigen::Vector3d corner = Eigen::Vector3d(corners.data());
      const Eigen::Vector3d width = Eigen::Vector3d(corners.data() + 3) - corner;
      const Eigen::Vector3d height = Eigen::Vector3d(corners.data() + 6) - corner;
      const Eigen::Vector3d normal = width.cross(height);
      screen_ = Screen{corner - origin_, normal,
        height.cross(normal) / normal.squaredNorm(), normal.cross(width) / normal.squaredNorm()};
    }
    const double min_range = declare_parameter("min_range", 0.15);
    min_range_squared_ = min_range * min_range;
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("lslidar_point_cloud", rclcpp::QoS(10));
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "lslidar_point_cloud_raw", rclcpp::QoS(10),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) { filter(*cloud); });
  }

private:
  struct Screen
  {
    Eigen::Vector3d corner, normal, u, v;
  };

  bool insideBody(const Eigen::Vector3d & point) const
  {
    for (size_t i = 0; i < body_boxes_.size(); i += 6) {
      if (point.x() >= body_boxes_[i] && point.y() >= body_boxes_[i + 1] &&
        point.z() >= body_boxes_[i + 2] && point.x() <= body_boxes_[i + 3] &&
        point.y() <= body_boxes_[i + 4] && point.z() <= body_boxes_[i + 5])
      {
        return true;
      }
    }
    return false;
  }

  bool hitsScreen(const Eigen::Vector3d & direction) const
  {
    if (!screen_) {
      return false;
    }
    const auto & screen = *screen_;
    const double projection = screen.normal.dot(direction);
    if (projection == 0.0) {
      return false;
    }
    const double t = screen.normal.dot(screen.corner) / projection;
    if (t <= 0.0 || t > 1.0) {
      return false;
    }
    const Eigen::Vector3d hit = t * direction - screen.corner;
    const double u = screen.u.dot(hit);
    const double v = screen.v.dot(hit);
    return u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0;
  }

  bool behindShadowBox(const Eigen::Vector3d & direction) const
  {
    for (size_t i = 0; i < shadow_boxes_.size(); i += 6) {
      double enter = 0.0;
      double leave = 1.0;
      for (int axis = 0; axis < 3; ++axis) {
        const double low = shadow_boxes_[i + axis];
        const double high = shadow_boxes_[i + axis + 3];
        if (std::abs(direction[axis]) < 1e-12) {
          if (origin_[axis] < low || origin_[axis] > high) {
            leave = -1.0;
            break;
          }
          continue;
        }
        const double a = (low - origin_[axis]) / direction[axis];
        const double b = (high - origin_[axis]) / direction[axis];
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
      }
      if (enter <= leave) {
        return true;
      }
    }
    return false;
  }

  void filter(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    auto output = std::make_unique<sensor_msgs::msg::PointCloud2>(cloud);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    size_t kept = 0;
    for (size_t i = 0; i < cloud.width * cloud.height; ++i, ++x, ++y, ++z) {
      const Eigen::Vector3d point(*x, *y, *z);
      if (!point.allFinite() || point.squaredNorm() < min_range_squared_) {
        continue;
      }
      const Eigen::Vector3d direction = rotation_ * point;
      if (insideBody(origin_ + direction) || hitsScreen(direction) || behindShadowBox(direction)) {
        continue;
      }
      // Copy the whole point: keep intensity, ring, relative time and padding unchanged.
      std::memmove(output->data.data() + kept * cloud.point_step,
        output->data.data() + i * cloud.point_step, cloud.point_step);
      ++kept;
    }
    output->height = 1;
    output->width = kept;
    output->row_step = kept * cloud.point_step;
    output->data.resize(output->row_step);
    publisher_->publish(std::move(output));
  }

  Eigen::Vector3d origin_;
  Eigen::Matrix3d rotation_;
  std::vector<double> body_boxes_;
  std::vector<double> shadow_boxes_;
  std::optional<Screen> screen_;
  double min_range_squared_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SelfFilter>());
  rclcpp::shutdown();
}
