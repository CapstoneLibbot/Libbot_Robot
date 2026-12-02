#include <algorithm>
#include <chrono>
#include <cmath>
#include <list>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "nav2_costmap_2d/range_sensor_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2/exceptions.h"

namespace libot_range_layer
{
class ExpiringRangeLayer : public nav2_costmap_2d::RangeSensorLayer
{
public:
  void onInitialize() override
  {
    nav2_costmap_2d::RangeSensorLayer::onInitialize();
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("range layer node is unavailable");
    }
    if (!node->has_parameter(name_ + ".observation_timeout")) {
      node->declare_parameter(name_ + ".observation_timeout", rclcpp::ParameterValue(10.0));
    }
    node->get_parameter(name_ + ".observation_timeout", timeout_seconds_);
    std::vector<std::string> topics;
    node->get_parameter(name_ + ".topics", topics);
    expected_streams_ = topics.size();
    if (timeout_seconds_ <= 0.0 || layered_costmap_->isRolling()) {
      throw std::runtime_error("expiring range layer needs a positive timeout and a non-rolling costmap");
    }
  }

  void reset() override
  {
    nav2_costmap_2d::RangeSensorLayer::reset();
    confirmed_.clear();
    stream_seen_.clear();
  }

  void updateBounds(double x, double y, double yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    using Clock = std::chrono::steady_clock;
    std::list<sensor_msgs::msg::Range> messages;
    {
      std::lock_guard<std::mutex> lock(range_message_mutex_);
      messages = range_msgs_buffer_;
    }
    struct Return { double x, y, yaw, distance, half_fov; };
    std::vector<Return> returns;
    bool tf_failed = false;
    const auto now = Clock::now();
    for (const auto & m : messages) {
      if (!std::isfinite(m.range) || m.range < m.min_range) {
        stream_seen_.erase(m.header.frame_id);
        continue;
      }
      stream_seen_[m.header.frame_id] = now;
      if (m.range >= m.max_range) {
        continue;
      }
      try {
        const auto t = tf_->lookupTransform(global_frame_, m.header.frame_id,
          rclcpp::Time(m.header.stamp), rclcpp::Duration::from_seconds(0.0));
        returns.push_back({t.transform.translation.x, t.transform.translation.y,
          tf2::getYaw(t.transform.rotation), m.range, m.field_of_view / 2.0});
      } catch (const tf2::TransformException &) {
        tf_failed = true;
      }
    }
    nav2_costmap_2d::RangeSensorLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
    bool streams_ready = expected_streams_ > 0 && stream_seen_.size() >= expected_streams_;
    for (const auto & stream : stream_seen_) {
      if (std::chrono::duration<double>(now - stream.second).count() > 1.5) {
        streams_ready = false;
      }
    }
    const auto size = getSizeInCellsX() * getSizeInCellsY();
    if (confirmed_.size() != size || origin_x_ != getOriginX() || origin_y_ != getOriginY()) {
      confirmed_.assign(size, Clock::time_point{});
      origin_x_ = getOriginX(); origin_y_ = getOriginY();
    }
    const auto mark = to_cost(mark_threshold_);
    const auto resolution = getResolution();
    for (unsigned int cy = 0; cy < getSizeInCellsY(); ++cy) {
      for (unsigned int cx = 0; cx < getSizeInCellsX(); ++cx) {
        const auto i = getIndex(cx, cy);
        const auto cost = getCost(cx, cy);
        if (cost == getDefaultValue() || cost == nav2_costmap_2d::NO_INFORMATION) {
          confirmed_[i] = Clock::time_point{};
          continue;
        }
        if (cost > mark) {
          confirmed_[i] = now;
          continue;
        }
        double wx, wy;
        mapToWorld(cx, cy, wx, wy);
        bool observed = false;
        for (const auto & r : returns) {
          const double dx = wx - r.x, dy = wy - r.y;
          const double distance = std::hypot(dx, dy);
          const double angle = std::atan2(std::sin(std::atan2(dy, dx) - r.yaw),
            std::cos(std::atan2(dy, dx) - r.yaw));
          const double tolerance = std::max(2.0 * resolution, 0.08 * r.distance);
          const double angular_tolerance = std::atan2(resolution, std::max(distance, resolution));
          const bool in_observed_distance = cost > mark ?
            std::abs(distance - r.distance) <= tolerance : distance <= r.distance + tolerance;
          if (in_observed_distance && std::abs(angle) <= r.half_fov + angular_tolerance) {
            observed = true;
            break;
          }
        }
        if (observed || confirmed_[i] == Clock::time_point{}) {
          confirmed_[i] = now;
        } else if (streams_ready && !tf_failed &&
          std::chrono::duration<double>(now - confirmed_[i]).count() > timeout_seconds_) {
          setCost(cx, cy, getDefaultValue());
          confirmed_[i] = Clock::time_point{};
          *min_x = std::min(*min_x, wx - resolution); *min_y = std::min(*min_y, wy - resolution);
          *max_x = std::max(*max_x, wx + resolution); *max_y = std::max(*max_y, wy + resolution);
        }
      }
    }
  }

private:
  double timeout_seconds_{10.0};
  size_t expected_streams_{0};
  double origin_x_{0.0}, origin_y_{0.0};
  std::vector<std::chrono::steady_clock::time_point> confirmed_;
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> stream_seen_;
};
}  // namespace libot_range_layer

PLUGINLIB_EXPORT_CLASS(libot_range_layer::ExpiringRangeLayer, nav2_costmap_2d::Layer)
