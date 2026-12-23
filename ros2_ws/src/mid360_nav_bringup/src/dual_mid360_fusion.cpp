#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "mid360_nav_bringup/patchwork_ground_seg.hpp"
#include "mid360_nav_bringup/spherical_self_mask.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using LivoxFrame = livox_ros_driver2::msg::CustomMsg;
using LivoxPoint = livox_ros_driver2::msg::CustomPoint;
using ImuMsg = sensor_msgs::msg::Imu;
using PointCloud = sensor_msgs::msg::PointCloud2;
using Point = std::array<float, 4>;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000;
constexpr std::size_t kQueueDepth = 12;
constexpr std::size_t kMaxImuSamples = 600;  // ~3 seconds at 200 Hz
constexpr std::size_t kMotionSegments = 10;
// Extra wait past primary.last + max_pair_delta for secondary points covering a
// primary scan before /lidar/custom_fused is emitted without them.
constexpr std::int64_t kCustomPairSlackNs = 30000000;

struct Frame
{
  LivoxFrame::ConstSharedPtr message;
  std::int64_t first;
  std::int64_t last;
};

struct ImuSample
{
  std::int64_t stamp;
  tf2::Vector3 omega_base;
};

struct Sensor
{
  std::string frame_id;
  std::deque<Frame> pending;          // obstacle clouds; popped pair by pair
  std::deque<Frame> custom_pending;   // /lidar/custom_fused; popped once consumed
  std::int64_t newest_stamp = 0;
  std::int64_t last_arrival_ns = 0;
  rclcpp::Publisher<PointCloud>::SharedPtr output;
  rclcpp::Publisher<PointCloud>::SharedPtr clear_output;
  rclcpp::Subscription<LivoxFrame>::SharedPtr input;
  bool have_extrinsic = false;
  tf2::Transform base_from_sensor = tf2::Transform::getIdentity();
  mid360_nav_bringup::SphericalSelfMask self_mask;
};

struct MotionProfile
{
  // Segmented transforms T_{base(t_ref), sensor(t_k)} sampled uniformly across [first, last].
  std::array<tf2::Transform, kMotionSegments + 1> samples;
  tf2::Transform sensor_from_base;
  bool interpolate = false;
};

tf2::Transform ToTransform(const geometry_msgs::msg::TransformStamped & stamped)
{
  const auto & rotation = stamped.transform.rotation;
  const auto & translation = stamped.transform.translation;
  tf2::Quaternion q(rotation.x, rotation.y, rotation.z, rotation.w);
  if (q.length2() > 1e-12) {
    q.normalize();
  } else {
    q = tf2::Quaternion::getIdentity();
  }
  return tf2::Transform(q, tf2::Vector3(translation.x, translation.y, translation.z));
}

tf2::Quaternion DeltaQuaternionFromOmega(const tf2::Vector3 & omega, double dt)
{
  const double angle = omega.length() * dt;
  if (!std::isfinite(angle) || angle < 1e-9) {
    return tf2::Quaternion::getIdentity();
  }
  return tf2::Quaternion(omega.normalized(), angle);
}

PointCloud MakeCloud(
  const std::vector<Point> & points, const std::string & frame_id,
  const rclcpp::Time & stamp)
{
  PointCloud cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.is_dense = true;
  const std::uint16_t byte_order = 1;
  cloud.is_bigendian = *reinterpret_cast<const unsigned char *>(&byte_order) == 0;

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  constexpr auto kFloat = sensor_msgs::msg::PointField::FLOAT32;
  modifier.setPointCloud2Fields(
    4, "x", 1, kFloat, "y", 1, kFloat, "z", 1, kFloat, "intensity", 1, kFloat);
  modifier.resize(points.size());
  if (!points.empty()) {
    static_assert(sizeof(Point) == 4 * sizeof(float), "point must have no padding");
    std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  }
  return cloud;
}
}  // namespace

class DualMid360Fusion : public rclcpp::Node
{
public:
  DualMid360Fusion()
  : Node("dual_mid360_fusion"),
    buffer_(get_clock()),
    listener_(buffer_, this, false)
  {
    const auto primary_topic = declare_parameter<std::string>(
      "primary_topic", "/livox/lidar_192_168_1_182");
    const auto secondary_topic = declare_parameter<std::string>(
      "secondary_topic", "/livox/lidar_192_168_1_3");
    const auto imu_topic = declare_parameter<std::string>(
      "imu_topic", "/livox/imu_192_168_1_182");
    primary_.frame_id = declare_parameter<std::string>("primary_frame", "livox_frame");
    secondary_.frame_id = declare_parameter<std::string>(
      "secondary_frame", "livox_secondary_frame");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");

    const auto max_delta = declare_parameter<double>("max_pair_delta", 0.06);
    const auto max_age = declare_parameter<double>("max_age", 0.5);
    min_z_ = declare_parameter<double>("min_obstacle_z", 0.06);
    max_z_ = declare_parameter<double>("max_obstacle_z", 0.70);
    min_sensor_range_ = declare_parameter<double>("min_sensor_range", 0.22);
    max_range_ = declare_parameter<double>("max_range", 25.0);
    filter_livox_tag_ = declare_parameter<bool>("filter_livox_tag", true);
    max_tag_noise_level_ = declare_parameter<int>("max_tag_noise_level", 1);
    // Optional auto-calibrated sensor-frame spherical self-occlusion mask (eliminates box guessing!).
    const auto self_mask_file = declare_parameter<std::string>("self_mask_file", "");
    const bool loaded_p = primary_.self_mask.LoadSectionFromYaml(self_mask_file, "primary");
    const bool loaded_s = secondary_.self_mask.LoadSectionFromYaml(self_mask_file, "secondary");
    const bool have_spherical_mask = loaded_p || loaded_s;
    // When exact spherical self-mask is active, keep only the tight true chassis hull (+/-0.28 m)
    // as a core safety net; otherwise fall back to the wider measured grazing envelope.
    self_min_x_ = declare_parameter<double>("self_filter_min_x", have_spherical_mask ? -0.28 : -0.38);
    self_max_x_ = declare_parameter<double>("self_filter_max_x", have_spherical_mask ? 0.28 : 0.38);
    self_min_y_ = declare_parameter<double>("self_filter_min_y", have_spherical_mask ? -0.28 : -0.42);
    self_max_y_ = declare_parameter<double>("self_filter_max_y", have_spherical_mask ? 0.28 : 0.42);
    self_min_z_ = declare_parameter<double>("self_filter_min_z", -0.05);
    self_max_z_ = declare_parameter<double>("self_filter_max_z", 0.65);
    clearing_stride_ = declare_parameter<int>("clearing_stride", 3);
    allow_single_fallback_ = declare_parameter<bool>("allow_single_lidar_fallback", false);
    const auto fallback_timeout = declare_parameter<double>("secondary_fallback_timeout", 0.5);

    // Patchwork++-style ground segmentation for the obstacle clouds.
    use_ground_segmentation_ = declare_parameter<bool>("use_ground_segmentation", true);
    mid360_nav_bringup::PatchworkParams ground_params;
    ground_params.max_slope_deg = declare_parameter<double>("ground_max_slope_deg", 26.0);
    ground_params.th_dist = declare_parameter<double>("ground_dist_thresh", 0.06);
    ground_params.min_obstacle_height = declare_parameter<double>("ground_obstacle_min_h", 0.04);
    ground_params.max_obstacle_height = declare_parameter<double>("ground_obstacle_max_h", 0.85);
    // Roll/pitch from fixed_frame -> base_frame (gravity-aligned odometry) levels
    // the cloud, so slopes are judged against gravity on an inclined chassis.
    ground_gravity_leveling_ = declare_parameter<bool>("ground_gravity_leveling", true);

    // Time-aligned dual-LiDAR CustomMsg for FAST-LIO; needs only static TF.
    publish_custom_fused_ = declare_parameter<bool>("publish_custom_fused", true);
    const auto custom_fused_topic = declare_parameter<std::string>(
      "custom_fused_topic", "/lidar/custom_fused");
    const auto custom_min_range = declare_parameter<double>("custom_fused_min_range", 0.12);

    if (primary_topic.empty() || primary_topic == secondary_topic || secondary_topic.empty() ||
      primary_.frame_id.empty() || secondary_.frame_id.empty() ||
      primary_.frame_id == secondary_.frame_id || base_frame_.empty())
    {
      throw std::invalid_argument("Two distinct input topics and sensor frames are required");
    }
    if (!std::isfinite(max_delta) || !std::isfinite(max_age) ||
      max_delta < 0.0 || max_age <= 0.0 || max_delta > max_age ||
      !std::isfinite(min_z_) || !std::isfinite(max_z_) || min_z_ > max_z_ ||
      !std::isfinite(min_sensor_range_) || !std::isfinite(max_range_) ||
      min_sensor_range_ < 0.0 || max_range_ <= min_sensor_range_ ||
      clearing_stride_ <= 0 || max_tag_noise_level_ < 0 || max_tag_noise_level_ > 3 ||
      !std::isfinite(fallback_timeout) || fallback_timeout <= 0.0)
    {
      throw std::invalid_argument("Invalid point cloud filter, timing, or range bounds");
    }
    if (publish_custom_fused_ &&
      (custom_fused_topic.empty() || !std::isfinite(custom_min_range) || custom_min_range < 0.0))
    {
      throw std::invalid_argument("Invalid /lidar/custom_fused topic or minimum range");
    }
    custom_min_range_sq_ = custom_min_range * custom_min_range;
    if (use_ground_segmentation_) {
      // Throws std::invalid_argument on out-of-range slope/threshold/headroom values.
      segmenter_ = std::make_unique<mid360_nav_bringup::PatchworkGroundSegmenter>(ground_params);
    }
    max_delta_ = rclcpp::Duration::from_seconds(max_delta).nanoseconds();
    max_age_ = rclcpp::Duration::from_seconds(max_age).nanoseconds();
    fallback_timeout_ns_ = rclcpp::Duration::from_seconds(fallback_timeout).nanoseconds();
    min_sensor_range_sq_ = static_cast<float>(min_sensor_range_ * min_sensor_range_);
    max_range_sq_ = static_cast<float>(max_range_ * max_range_);

    const auto qos = rclcpp::SensorDataQoS();
    fused_ = create_publisher<PointCloud>("/lidar/points_fused", qos);
    primary_.output = create_publisher<PointCloud>("/lidar/points_primary", qos);
    secondary_.output = create_publisher<PointCloud>("/lidar/points_secondary", qos);
    primary_.clear_output = create_publisher<PointCloud>("/lidar/points_primary_clear", qos);
    secondary_.clear_output = create_publisher<PointCloud>("/lidar/points_secondary_clear", qos);
    if (use_ground_segmentation_) {
      ground_pub_ = create_publisher<PointCloud>("/perception/ground", qos);
      non_ground_pub_ = create_publisher<PointCloud>("/perception/non_ground", qos);
    }
    if (publish_custom_fused_) {
      custom_fused_pub_ = create_publisher<LivoxFrame>(custom_fused_topic, qos);
    }
    primary_.input = create_subscription<LivoxFrame>(
      primary_topic, qos,
      [this](LivoxFrame::ConstSharedPtr message) { QueueFrame(primary_, std::move(message)); });
    secondary_.input = create_subscription<LivoxFrame>(
      secondary_topic, qos,
      [this](LivoxFrame::ConstSharedPtr message) { QueueFrame(secondary_, std::move(message)); });
    if (!imu_topic.empty()) {
      imu_sub_ = create_subscription<ImuMsg>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(200),
        [this](ImuMsg::ConstSharedPtr message) { BufferImu(std::move(message)); });
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { PublishPair(); });
    RCLCPP_INFO(
      get_logger(),
      "Dual MID-360 fusion: ground_segmentation=%s (slope<=%.1f deg, dist=%.2f m, "
      "headroom=[%.2f, %.2f] m, gravity_leveling=%s), custom_fused=%s, "
      "spherical_self_mask=(primary=%zu, secondary=%zu bins)",
      use_ground_segmentation_ ? "on" : "off", ground_params.max_slope_deg,
      ground_params.th_dist, ground_params.min_obstacle_height,
      ground_params.max_obstacle_height,
      ground_gravity_leveling_ && !fixed_frame_.empty() ? "on" : "off",
      publish_custom_fused_ ? custom_fused_topic.c_str() : "off",
      primary_.self_mask.ActiveBins(), secondary_.self_mask.ActiveBins());
  }

private:
  bool IsValidPoint(const livox_ros_driver2::msg::CustomPoint & point) const
  {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      return false;
    }
    const float r2 = point.x * point.x + point.y * point.y + point.z * point.z;
    if (r2 < min_sensor_range_sq_ || r2 > max_range_sq_) {
      return false;
    }
    if (filter_livox_tag_) {
      const std::uint8_t return_seq = (point.tag >> 4) & 0x03U;
      const int spatial_noise = static_cast<int>((point.tag >> 2) & 0x03U);
      const int intensity_noise = static_cast<int>(point.tag & 0x03U);
      if (return_seq > 1U ||
        spatial_noise > max_tag_noise_level_ ||
        intensity_noise > max_tag_noise_level_)
      {
        return false;
      }
    }
    return true;
  }

  bool IsInsideSelfBody(const tf2::Vector3 & base_point) const
  {
    return base_point.x() >= self_min_x_ && base_point.x() <= self_max_x_ &&
           base_point.y() >= self_min_y_ && base_point.y() <= self_max_y_ &&
           base_point.z() >= self_min_z_ && base_point.z() <= self_max_z_;
  }

  std::int64_t Now()
  {
    const auto now = get_clock()->now().nanoseconds();
    if (now < last_now_) {
      for (auto * sensor : {&primary_, &secondary_}) {
        sensor->pending.clear();
        sensor->custom_pending.clear();
        sensor->newest_stamp = 0;
        sensor->last_arrival_ns = 0;
      }
      imu_buffer_.clear();
      last_reference_ = 0;
      last_fused_end_ns_ = 0;
    }
    last_now_ = now;
    return now;
  }

  void BufferImu(ImuMsg::ConstSharedPtr message)
  {
    const auto & stamp = message->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond) {
      return;
    }
    const auto & w = message->angular_velocity;
    if (!std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z)) {
      return;
    }
    if (!have_base_from_imu_rot_) {
      try {
        const auto tf = buffer_.lookupTransform(base_frame_, primary_.frame_id, tf2::TimePointZero);
        base_from_imu_rot_ = ToTransform(tf).getRotation();
        have_base_from_imu_rot_ = true;
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const std::int64_t stamp_ns = stamp.sec * kNanosecondsPerSecond + stamp.nanosec;
    if (!imu_buffer_.empty() && stamp_ns <= imu_buffer_.back().stamp) {
      if (imu_buffer_.back().stamp - stamp_ns > kNanosecondsPerSecond) {
        imu_buffer_.clear();
      } else {
        return;
      }
    }
    const tf2::Vector3 omega_base = tf2::quatRotate(
      base_from_imu_rot_, tf2::Vector3(w.x, w.y, w.z));
    imu_buffer_.push_back({stamp_ns, omega_base});
    while (imu_buffer_.size() > kMaxImuSamples) {
      imu_buffer_.pop_front();
    }
  }

  bool IntegrateImuRotation(
    std::int64_t t_from, std::int64_t t_to, tf2::Quaternion & delta_q) const
  {
    delta_q = tf2::Quaternion::getIdentity();
    if (t_from == t_to) {
      return true;
    }
    if (imu_buffer_.size() < 2) {
      return false;
    }
    const bool reverse = t_to < t_from;
    const std::int64_t start = reverse ? t_to : t_from;
    const std::int64_t end = reverse ? t_from : t_to;
    // Allow small boundary tolerance (~15 ms) at IMU buffer edges.
    constexpr std::int64_t kEdgeTolNs = 15000000;
    if (imu_buffer_.front().stamp > start + kEdgeTolNs ||
      imu_buffer_.back().stamp < end - kEdgeTolNs)
    {
      return false;
    }

    auto it = std::lower_bound(
      imu_buffer_.begin(), imu_buffer_.end(), start,
      [](const ImuSample & s, std::int64_t value) { return s.stamp < value; });
    if (it != imu_buffer_.begin()) {
      --it;
    }

    tf2::Quaternion q = tf2::Quaternion::getIdentity();
    std::int64_t cursor = start;
    constexpr std::int64_t kMaxImuGapNs = 50000000;  // 50 ms raw IMU sample gap guard
    // Check raw sample boundary gap before clamping so a wide dropout spanning `start` is never masked (Codex P1!).
    if (std::abs(start - it->stamp) > kMaxImuGapNs) {
      return false;
    }
    while (it != imu_buffer_.end() && cursor < end) {
      auto next = std::next(it);
      // Reject wide raw spacing between adjacent IMU samples (not merely the clamped sub-segment!).
      if (next != imu_buffer_.end() && (next->stamp - it->stamp) > kMaxImuGapNs) {
        return false;
      }
      const std::int64_t seg_end = next == imu_buffer_.end() ? end : std::min(end, next->stamp);
      if (seg_end > cursor) {
        if (seg_end - cursor > kMaxImuGapNs) {
          return false;
        }
        const double dt = static_cast<double>(seg_end - cursor) * 1e-9;
        const tf2::Vector3 omega = (next != imu_buffer_.end()) ?
          0.5 * (it->omega_base + next->omega_base) : it->omega_base;
        q = q * DeltaQuaternionFromOmega(omega, dt);
        cursor = seg_end;
      }
      if (next == imu_buffer_.end()) {
        break;
      }
      it = next;
    }
    q.normalize();
    delta_q = reverse ? q.inverse() : q;
    return true;
  }

  void QueueFrame(Sensor & sensor, LivoxFrame::ConstSharedPtr message)
  {
    const auto now = Now();
    const auto & stamp = message->header.stamp;
    const auto first = stamp.sec * kNanosecondsPerSecond + stamp.nanosec;
    if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond ||
      now - first > max_age_)
    {
      return;
    }
    if (first <= sensor.newest_stamp) {
      if (sensor.newest_stamp - first > kNanosecondsPerSecond) {
        sensor.pending.clear();
        sensor.custom_pending.clear();
        sensor.newest_stamp = 0;
        if (&sensor == &primary_) {
          last_fused_end_ns_ = 0;   // the sensor clock restarted; so does the fused stream
        }
      } else {
        return;
      }
    }
    std::uint32_t last_offset = 0;
    bool has_points = false;
    for (const auto & point : message->points) {
      if (IsValidPoint(point)) {
        has_points = true;
        last_offset = std::max(last_offset, point.offset_time);
      }
    }
    const auto last = first + last_offset;
    if (!has_points || last - now > max_age_) {
      return;
    }

    sensor.newest_stamp = first;
    sensor.last_arrival_ns = now;
    if (publish_custom_fused_) {
      sensor.custom_pending.push_back({message, first, last});
      if (sensor.custom_pending.size() > kQueueDepth) {
        sensor.custom_pending.pop_front();
      }
    }
    sensor.pending.push_back({std::move(message), first, last});
    if (sensor.pending.size() > kQueueDepth) {
      sensor.pending.pop_front();
    }
    // Emit FAST-LIO input as soon as a pair (or a primary-only fallback) is decidable.
    PublishCustomFused(now);
  }

  // Static base->sensor extrinsic from robot_state_publisher; never needs odom.
  // Each sensor is initialised on its own, so a missing secondary TF cannot
  // block the primary-only fallback.
  bool EnsureStaticExtrinsic(Sensor & sensor)
  {
    if (sensor.have_extrinsic) {
      return true;
    }
    try {
      sensor.base_from_sensor = ToTransform(
        buffer_.lookupTransform(base_frame_, sensor.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for static %s->%s TF: %s",
        base_frame_.c_str(), sensor.frame_id.c_str(), error.what());
      return false;
    }
    sensor.have_extrinsic = true;
    return true;
  }

  // Appends the points of `frame` measured within [window_start, window_end], in
  // the primary sensor frame, with offset_time relative to window_start.
  void AppendCustomPoints(
    const Frame & frame, const Sensor & sensor, std::int64_t window_start,
    std::int64_t window_end, std::vector<LivoxPoint> & output) const
  {
    const bool is_primary = &sensor == &primary_;
    const tf2::Transform primary_from_sensor = is_primary ? tf2::Transform::getIdentity() :
      primary_.base_from_sensor.inverse() * sensor.base_from_sensor;
    output.reserve(output.size() + frame.message->points.size());
    for (const auto & point : frame.message->points) {
      const std::int64_t stamp = frame.first + point.offset_time;
      const std::int64_t offset = stamp - window_start;
      if (offset < 0 || stamp > window_end ||
        offset > std::numeric_limits<std::uint32_t>::max() || !IsValidPoint(point))
      {
        continue;
      }
      if (sensor.self_mask.IsSelfHit(point.x, point.y, point.z)) {
        continue;
      }
      const tf2::Vector3 sensor_point(point.x, point.y, point.z);
      if (IsInsideSelfBody(sensor.base_from_sensor * sensor_point)) {
        continue;
      }
      const tf2::Vector3 primary_point = primary_from_sensor * sensor_point;
      if (primary_point.length2() < custom_min_range_sq_) {
        continue;
      }
      LivoxPoint out = point;
      out.x = static_cast<float>(primary_point.x());
      out.y = static_cast<float>(primary_point.y());
      out.z = static_cast<float>(primary_point.z());
      out.offset_time = static_cast<std::uint32_t>(offset);
      out.line = static_cast<std::uint8_t>(point.line % 4U);
      out.tag = static_cast<std::uint8_t>(point.tag & 0x30U);
      output.push_back(out);
    }
  }

  // The primary scan merged with every buffered secondary point measured within
  // [window_start, primary.last]: timebase = window_start, ascending offset_time.
  LivoxFrame BuildCustomFused(
    const Frame & primary, std::int64_t window_start, bool use_secondary) const
  {
    LivoxFrame fused;
    fused.header.stamp = rclcpp::Time(window_start, get_clock()->get_clock_type());
    fused.header.frame_id = primary_.frame_id;
    fused.timebase = static_cast<std::uint64_t>(window_start);
    fused.lidar_id = primary.message->lidar_id;

    const auto by_time = [](const LivoxPoint & a, const LivoxPoint & b) {
        return a.offset_time < b.offset_time;
      };
    const auto sort_by_time = [&by_time](std::vector<LivoxPoint> & points) {
        if (!std::is_sorted(points.begin(), points.end(), by_time)) {
          std::stable_sort(points.begin(), points.end(), by_time);
        }
      };
    std::vector<LivoxPoint> primary_points;
    AppendCustomPoints(primary, primary_, window_start, primary.last, primary_points);
    sort_by_time(primary_points);
    std::vector<LivoxPoint> secondary_points;
    if (use_secondary) {
      for (const auto & secondary : secondary_.custom_pending) {
        if (secondary.first <= primary.last && secondary.last >= window_start) {
          AppendCustomPoints(
            secondary, secondary_, window_start, primary.last, secondary_points);
        }
      }
      sort_by_time(secondary_points);
    }
    if (secondary_points.empty()) {
      fused.points = std::move(primary_points);
    } else {
      fused.points.reserve(primary_points.size() + secondary_points.size());
      std::merge(
        primary_points.begin(), primary_points.end(), secondary_points.begin(),
        secondary_points.end(), std::back_inserter(fused.points), by_time);
    }
    fused.point_num = static_cast<std::uint32_t>(fused.points.size());
    return fused;
  }

  // Publishes /lidar/custom_fused once per primary scan, in order, using only
  // static TF so FAST-LIO (which produces odom->base_link) can never deadlock
  // waiting on its own output. Consecutive messages cover disjoint, increasing
  // time windows ending at primary.last: secondary points measured later stay
  // buffered for the next scan, points before the previous end are dropped.
  void PublishCustomFused(std::int64_t now)
  {
    if (!publish_custom_fused_ || primary_.custom_pending.empty() ||
      !EnsureStaticExtrinsic(primary_))
    {
      return;
    }
    const bool secondary_absent = secondary_.last_arrival_ns == 0 ||
      now - secondary_.last_arrival_ns > fallback_timeout_ns_;
    const bool use_secondary = !secondary_.custom_pending.empty() &&
      EnsureStaticExtrinsic(secondary_);
    const bool may_wait = !secondary_absent &&
      (use_secondary || secondary_.custom_pending.empty());
    while (!primary_.custom_pending.empty()) {
      const Frame & primary = primary_.custom_pending.front();
      const std::int64_t window_start = std::max(primary.first, last_fused_end_ns_ + 1);
      if (window_start > primary.last) {
        primary_.custom_pending.pop_front();
        continue;
      }
      // Wait for a secondary scan that starts within max_pair_delta of this one;
      // a later one would add latency for a short tail of points only.
      const std::int64_t covered_until =
        secondary_.custom_pending.empty() ? 0 : secondary_.custom_pending.back().last;
      if (may_wait && covered_until < std::min(primary.last, primary.first + max_delta_) &&
        now <= primary.last + max_delta_ + kCustomPairSlackNs)
      {
        return;
      }
      auto fused = BuildCustomFused(primary, window_start, use_secondary);
      if (!use_secondary || covered_until < window_start) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Secondary MID-360 frame unavailable; /lidar/custom_fused is primary-only");
      }
      last_fused_end_ns_ = primary.last;
      primary_.custom_pending.pop_front();
      while (!secondary_.custom_pending.empty() &&
        secondary_.custom_pending.front().last <= last_fused_end_ns_)
      {
        secondary_.custom_pending.pop_front();
      }
      if (!fused.points.empty()) {
        custom_fused_pub_->publish(std::move(fused));
      }
    }
  }

  tf2::Transform Lookup(
    const std::string & target, const std::string & source, std::int64_t stamp)
  {
    const auto time = tf2::TimePoint(tf2::Duration(stamp));
    return ToTransform(buffer_.lookupTransform(target, source, time));
  }

  MotionProfile BuildMotionProfile(
    const Sensor & sensor, const Frame & frame, std::int64_t reference,
    const tf2::Transform & base_from_fixed, const tf2::Vector3 & linear_vel_base_at_ref,
    bool have_linear_vel)
  {
    MotionProfile profile;
    const auto base_from_sensor = ToTransform(
      buffer_.lookupTransform(base_frame_, sensor.frame_id, tf2::TimePointZero));
    profile.sensor_from_base = base_from_sensor.inverse();
    if (fixed_frame_.empty() || frame.last <= frame.first) {
      profile.samples.fill(base_from_sensor);
      profile.interpolate = false;
      return profile;
    }

    profile.interpolate = true;
    const auto duration = static_cast<double>(frame.last - frame.first);
    for (std::size_t idx = 0; idx <= kMotionSegments; ++idx) {
      const double fraction = static_cast<double>(idx) / static_cast<double>(kMotionSegments);
      const auto t_sample = frame.first + static_cast<std::int64_t>(std::llround(fraction * duration));

      tf2::Transform base_ref_from_base_sample = tf2::Transform::getIdentity();
      if (t_sample == reference) {
        base_ref_from_base_sample = tf2::Transform::getIdentity();
      } else if (t_sample < reference) {
        // Past or current time: TF covers this sample without waiting for future scans.
        try {
          const auto fixed_from_base_sample = Lookup(fixed_frame_, base_frame_, t_sample);
          base_ref_from_base_sample = base_from_fixed * fixed_from_base_sample;
        } catch (const tf2::TransformException &) {
          // If TF history starts after frame.first (e.g. startup), require valid IMU rotation
          // instead of silently keeping Identity during high-speed spin (Codex P1!).
          const double dt = static_cast<double>(t_sample - reference) * 1e-9;
          tf2::Quaternion dq;
          if (!IntegrateImuRotation(reference, t_sample, dq)) {
            if (std::abs(t_sample - reference) > 5000000) {
              throw tf2::ExtrapolationException("Neither TF nor IMU covers scan start");
            }
          } else {
            base_ref_from_base_sample.setRotation(dq);
          }
          if (have_linear_vel) {
            base_ref_from_base_sample.setOrigin(linear_vel_base_at_ref * dt);
          }
        }
        // Refine rotation with high-rate 200 Hz IMU when spinning rapidly, keeping translation from TF.
        tf2::Quaternion dq_imu;
        if (IntegrateImuRotation(reference, t_sample, dq_imu)) {
          base_ref_from_base_sample.setRotation(dq_imu);
        }
      } else {
        // Tail slightly ahead of reference (e.g., unsynchronized secondary scan by 1..60 ms):
        // prefer 200 Hz IMU rotation + linear velocity, fall back to exact TF, and never silently
        // publish Identity rotation over > 5 ms gaps when BOTH IMU and TF fail (Codex P1!).
        const double dt = static_cast<double>(t_sample - reference) * 1e-9;
        tf2::Quaternion dq_imu;
        if (IntegrateImuRotation(reference, t_sample, dq_imu)) {
          base_ref_from_base_sample.setRotation(dq_imu);
          if (have_linear_vel) {
            base_ref_from_base_sample.setOrigin(linear_vel_base_at_ref * dt);
          }
        } else {
          try {
            const auto fixed_from_base_sample = Lookup(fixed_frame_, base_frame_, t_sample);
            base_ref_from_base_sample = base_from_fixed * fixed_from_base_sample;
          } catch (const tf2::TransformException &) {
            if (std::abs(t_sample - reference) > 5000000) {
              throw tf2::ExtrapolationException("Neither IMU nor TF covers secondary scan tail");
            }
            if (have_linear_vel) {
              base_ref_from_base_sample.setOrigin(linear_vel_base_at_ref * dt);
            }
          }
        }
      }
      profile.samples[idx] = base_ref_from_base_sample * base_from_sensor;
    }
    return profile;
  }

  // `obstacles` (legacy fixed Z band) may be null when ground segmentation
  // produces the obstacle clouds from `combined` instead.
  void AppendPoints(
    const Frame & frame, const MotionProfile & profile,
    const mid360_nav_bringup::SphericalSelfMask & self_mask,
    std::vector<Point> & combined,
    std::vector<Point> * obstacles, std::vector<Point> * clear_points) const
  {
    const auto duration = static_cast<double>(frame.last - frame.first);
    const bool interpolate = profile.interpolate && duration > 0.0;
    std::size_t valid_counter = 0;
    for (const auto & point : frame.message->points) {
      if (!IsValidPoint(point) || self_mask.IsSelfHit(point.x, point.y, point.z)) {
        continue;
      }
      const tf2::Vector3 input(point.x, point.y, point.z);
      tf2::Vector3 base_point;
      if (!interpolate) {
        base_point = profile.samples[0] * input;
      } else {
        const double scaled = std::clamp(point.offset_time / duration, 0.0, 1.0) *
          static_cast<double>(kMotionSegments);
        const auto seg = std::min<std::size_t>(
          static_cast<std::size_t>(scaled), kMotionSegments - 1);
        const double local_f = scaled - static_cast<double>(seg);
        const auto & t0 = profile.samples[seg];
        const auto & t1 = profile.samples[seg + 1];
        const auto rotation = t0.getRotation().slerp(t1.getRotation(), local_f);
        const auto origin = t0.getOrigin().lerp(t1.getOrigin(), local_f);
        base_point = tf2::quatRotate(rotation, input) + origin;
      }

      if (IsInsideSelfBody(base_point)) {
        continue;
      }

      const float intensity = point.reflectivity;
      combined.push_back({
        static_cast<float>(base_point.x()), static_cast<float>(base_point.y()),
        static_cast<float>(base_point.z()), intensity});

      const bool in_obstacle_band = base_point.z() >= min_z_ && base_point.z() <= max_z_;
      if (obstacles != nullptr && in_obstacle_band) {
        const auto sensor_point = profile.sensor_from_base * base_point;
        obstacles->push_back({
          static_cast<float>(sensor_point.x()), static_cast<float>(sensor_point.y()),
          static_cast<float>(sensor_point.z()), intensity});
      }
      if (clear_points != nullptr && (valid_counter % static_cast<std::size_t>(clearing_stride_) == 0)) {
        const auto sensor_point = profile.sensor_from_base * base_point;
        clear_points->push_back({
          static_cast<float>(sensor_point.x()), static_cast<float>(sensor_point.y()),
          static_cast<float>(sensor_point.z()), intensity});
      }
      ++valid_counter;
    }
  }

  // Runs ground segmentation on the fused base-frame cloud, publishes
  // /perception/{ground,non_ground}, and re-expresses headroom obstacles in
  // their source sensor frame. combined[0, primary_count) came from primary;
  // `base_from_fixed` provides the chassis roll/pitch.
  void SegmentObstacles(
    const std::vector<Point> & combined, std::size_t primary_count,
    const MotionProfile & primary_profile, const MotionProfile * secondary_profile,
    std::vector<Point> & primary_obstacles, std::vector<Point> * secondary_obstacles,
    const tf2::Transform & base_from_fixed, const rclcpp::Time & stamp)
  {
    Eigen::Matrix3f fixed_from_base = Eigen::Matrix3f::Identity();
    if (ground_gravity_leveling_ && !fixed_frame_.empty()) {
      const tf2::Matrix3x3 rotation(base_from_fixed.getRotation().inverse());
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
          fixed_from_base(row, col) = static_cast<float>(rotation[row][col]);
        }
      }
    }
    segmenter_->Segment(combined, mid360_nav_bringup::GravityLevelingRotation(fixed_from_base));
    const bool want_ground = ground_pub_->get_subscription_count() > 0;
    const bool want_non_ground = non_ground_pub_->get_subscription_count() > 0;
    std::vector<Point> ground;
    std::vector<Point> non_ground;
    for (std::size_t i = 0; i < combined.size(); ++i) {
      const auto & point = combined[i];
      if (want_ground && segmenter_->IsGround(i)) {
        ground.push_back(point);
      } else if (want_non_ground && segmenter_->IsNonGround(i)) {
        non_ground.push_back(point);
      }
      if (!segmenter_->IsObstacle(i)) {
        continue;
      }
      const bool from_primary = i < primary_count;
      if (!from_primary && (secondary_profile == nullptr || secondary_obstacles == nullptr)) {
        continue;
      }
      const auto & profile = from_primary ? primary_profile : *secondary_profile;
      auto & output = from_primary ? primary_obstacles : *secondary_obstacles;
      const auto sensor_point =
        profile.sensor_from_base * tf2::Vector3(point[0], point[1], point[2]);
      output.push_back({
        static_cast<float>(sensor_point.x()), static_cast<float>(sensor_point.y()),
        static_cast<float>(sensor_point.z()), point[3]});
    }
    if (want_ground) {
      ground_pub_->publish(MakeCloud(ground, base_frame_, stamp));
    }
    if (want_non_ground) {
      non_ground_pub_->publish(MakeCloud(non_ground, base_frame_, stamp));
    }
    const auto & stats = segmenter_->stats();
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Ground segmentation: %zu pts -> %zu ground, %zu non-ground, %zu obstacles "
      "(bins ok=%zu upright=%zu elev=%zu flat=%zu sparse=%zu) in %.2f ms",
      stats.input, stats.ground, stats.non_ground, stats.obstacles, stats.bins_ground,
      stats.bins_rejected_upright, stats.bins_rejected_elevation, stats.bins_rejected_flatness,
      stats.bins_sparse, stats.elapsed_ms);
  }

  void PublishSinglePrimary(std::int64_t now)
  {
    if (primary_.pending.empty()) {
      return;
    }
    // Keep only the latest primary frame during fallback.
    while (primary_.pending.size() > 1) {
      primary_.pending.pop_front();
    }
    const auto & primary = primary_.pending.front();
    const auto reference = primary.last;
    if (reference <= last_reference_ || reference > now) {
      if (reference <= last_reference_) {
        primary_.pending.pop_front();
      }
      return;
    }

    tf2::Transform base_from_fixed = tf2::Transform::getIdentity();
    tf2::Vector3 vel_base(0.0, 0.0, 0.0);
    bool have_vel = false;
    MotionProfile primary_profile;
    try {
      if (!fixed_frame_.empty()) {
        base_from_fixed = Lookup(base_frame_, fixed_frame_, reference);
        if (primary.last > primary.first) {
          try {
            const auto prev_tf = Lookup(fixed_frame_, base_frame_, primary.first);
            const auto rel = base_from_fixed * prev_tf;
            const double dt = static_cast<double>(primary.last - primary.first) * 1e-9;
            if (dt > 1e-3) {
              vel_base = -rel.getOrigin() / dt;
              have_vel = true;
            }
          } catch (const tf2::TransformException &) {
          }
        }
      }
      primary_profile = BuildMotionProfile(
        primary_, primary, reference, base_from_fixed, vel_base, have_vel);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
      return;
    }

    std::vector<Point> combined;
    std::vector<Point> primary_obstacles;
    std::vector<Point> primary_clear;
    const bool need_clear = primary_.clear_output->get_subscription_count() > 0;
    combined.reserve(primary.message->points.size());
    primary_obstacles.reserve(primary.message->points.size());
    if (need_clear) {
      primary_clear.reserve(primary.message->points.size() / clearing_stride_ + 1);
    }
    AppendPoints(
      primary, primary_profile, primary_.self_mask, combined,
      segmenter_ ? nullptr : &primary_obstacles,
      need_clear ? &primary_clear : nullptr);
    primary_.pending.pop_front();

    const auto stamp = rclcpp::Time(reference, get_clock()->get_clock_type());
    if (segmenter_) {
      SegmentObstacles(
        combined, combined.size(), primary_profile, nullptr, primary_obstacles, nullptr,
        base_from_fixed, stamp);
    }
    fused_->publish(MakeCloud(combined, base_frame_, stamp));
    primary_.output->publish(MakeCloud(primary_obstacles, primary_.frame_id, stamp));
    if (need_clear) {
      primary_.clear_output->publish(MakeCloud(primary_clear, primary_.frame_id, stamp));
    }
    // Fixes Claude audit A3: publish empty stamped secondary clouds during single-LiDAR
    // fallback so Nav2 costmaps with expected_update_rate > 0 stay current!
    const std::string sec_frame = secondary_.frame_id.empty() ? primary_.frame_id : secondary_.frame_id;
    std::vector<Point> empty_sec;
    secondary_.output->publish(MakeCloud(empty_sec, sec_frame, stamp));
    if (secondary_.clear_output->get_subscription_count() > 0) {
      secondary_.clear_output->publish(MakeCloud(empty_sec, sec_frame, stamp));
    }
    last_reference_ = reference;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Secondary MID-360 unavailable; publishing primary-only fallback cloud");
  }

  void PublishPair()
  {
    const auto now = Now();
    for (auto * sensor : {&primary_, &secondary_}) {
      while (!sensor->pending.empty() && now - sensor->pending.front().first > max_age_) {
        sensor->pending.pop_front();
      }
    }
    // Must run before the obstacle path below, which may pop frames and which
    // waits for odom->base_link TF; /lidar/custom_fused never does.
    PublishCustomFused(now);

    if (allow_single_fallback_ && !secondary_.pending.empty() &&
      !EnsureStaticExtrinsic(secondary_))
    {
      // Without its extrinsic the secondary cannot contribute; do not starve the primary.
      secondary_.pending.clear();
      PublishSinglePrimary(now);
      return;
    }
    if (secondary_.pending.empty()) {
      if (allow_single_fallback_ && !primary_.pending.empty() &&
        (!secondary_.have_extrinsic || secondary_.last_arrival_ns == 0 ||
        now - secondary_.last_arrival_ns > fallback_timeout_ns_))
      {
        PublishSinglePrimary(now);
      }
      return;
    }

    while (!primary_.pending.empty() && !secondary_.pending.empty()) {
      const auto & primary = primary_.pending.front();
      const auto & secondary = secondary_.pending.front();
      const auto delta = primary.first - secondary.first;
      if (delta < -max_delta_) {
        primary_.pending.pop_front();
        continue;
      }
      if (delta > max_delta_) {
        secondary_.pending.pop_front();
        continue;
      }

      // Use primary.last as reference because FAST-LIO runs on primary and
      // publishes odom->base_link at primary.last. This avoids stalling +100 ms
      // waiting for future TF whenever secondary.last > primary.last.
      const auto reference = primary.last;
      if (reference <= last_reference_) {
        primary_.pending.pop_front();
        secondary_.pending.pop_front();
        continue;
      }
      if (reference > now) {
        return;
      }

      tf2::Transform base_from_fixed = tf2::Transform::getIdentity();
      tf2::Vector3 vel_base(0.0, 0.0, 0.0);
      bool have_vel = false;
      MotionProfile primary_profile;
      MotionProfile secondary_profile;
      try {
        if (!fixed_frame_.empty()) {
          base_from_fixed = Lookup(base_frame_, fixed_frame_, reference);
          if (primary.last > primary.first) {
            try {
              const auto prev_tf = Lookup(fixed_frame_, base_frame_, primary.first);
              const auto rel = base_from_fixed * prev_tf;
              const double dt = static_cast<double>(primary.last - primary.first) * 1e-9;
              if (dt > 1e-3) {
                vel_base = -rel.getOrigin() / dt;
                have_vel = true;
              }
            } catch (const tf2::TransformException &) {
            }
          }
        }
        primary_profile = BuildMotionProfile(
          primary_, primary, reference, base_from_fixed, vel_base, have_vel);
        secondary_profile = BuildMotionProfile(
          secondary_, secondary, reference, base_from_fixed, vel_base, have_vel);
      } catch (const tf2::TransformException & error) {
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
        return;
      }

      std::vector<Point> combined;
      std::vector<Point> primary_obstacles;
      std::vector<Point> secondary_obstacles;
      std::vector<Point> primary_clear;
      std::vector<Point> secondary_clear;
      const bool need_primary_clear = primary_.clear_output->get_subscription_count() > 0;
      const bool need_secondary_clear = secondary_.clear_output->get_subscription_count() > 0;
      combined.reserve(primary.message->points.size() + secondary.message->points.size());
      primary_obstacles.reserve(primary.message->points.size());
      secondary_obstacles.reserve(secondary.message->points.size());
      if (need_primary_clear) {
        primary_clear.reserve(primary.message->points.size() / clearing_stride_ + 1);
      }
      if (need_secondary_clear) {
        secondary_clear.reserve(secondary.message->points.size() / clearing_stride_ + 1);
      }

      const bool legacy_band = !segmenter_;
      AppendPoints(
        primary, primary_profile, primary_.self_mask, combined,
        legacy_band ? &primary_obstacles : nullptr,
        need_primary_clear ? &primary_clear : nullptr);
      const std::size_t primary_count = combined.size();
      AppendPoints(
        secondary, secondary_profile, secondary_.self_mask, combined,
        legacy_band ? &secondary_obstacles : nullptr,
        need_secondary_clear ? &secondary_clear : nullptr);
      primary_.pending.pop_front();
      secondary_.pending.pop_front();

      const auto stamp = rclcpp::Time(reference, get_clock()->get_clock_type());
      if (!legacy_band) {
        SegmentObstacles(
          combined, primary_count, primary_profile, &secondary_profile, primary_obstacles,
          &secondary_obstacles, base_from_fixed, stamp);
      }
      fused_->publish(MakeCloud(combined, base_frame_, stamp));
      primary_.output->publish(MakeCloud(primary_obstacles, primary_.frame_id, stamp));
      secondary_.output->publish(MakeCloud(secondary_obstacles, secondary_.frame_id, stamp));
      if (need_primary_clear) {
        primary_.clear_output->publish(MakeCloud(primary_clear, primary_.frame_id, stamp));
      }
      if (need_secondary_clear) {
        secondary_.clear_output->publish(MakeCloud(secondary_clear, secondary_.frame_id, stamp));
      }
      last_reference_ = reference;
      return;
    }
  }

  Sensor primary_;
  Sensor secondary_;
  std::string base_frame_;
  std::string fixed_frame_;
  std::int64_t max_delta_;
  std::int64_t max_age_;
  std::int64_t fallback_timeout_ns_;
  std::int64_t last_now_ = 0;
  std::int64_t last_reference_ = 0;
  double min_z_;
  double max_z_;
  double min_sensor_range_;
  double max_range_;
  float min_sensor_range_sq_;
  float max_range_sq_;
  bool filter_livox_tag_;
  int max_tag_noise_level_;
  double self_min_x_, self_max_x_, self_min_y_, self_max_y_, self_min_z_, self_max_z_;
  int clearing_stride_;
  bool allow_single_fallback_;
  bool use_ground_segmentation_ = true;
  bool ground_gravity_leveling_ = true;
  std::unique_ptr<mid360_nav_bringup::PatchworkGroundSegmenter> segmenter_;
  bool publish_custom_fused_ = true;
  double custom_min_range_sq_ = 0.0;
  std::int64_t last_fused_end_ns_ = 0;   // end of the last /lidar/custom_fused window
  bool have_base_from_imu_rot_ = false;
  tf2::Quaternion base_from_imu_rot_ = tf2::Quaternion::getIdentity();
  std::deque<ImuSample> imu_buffer_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<ImuMsg>::SharedPtr imu_sub_;
  rclcpp::Publisher<PointCloud>::SharedPtr fused_;
  rclcpp::Publisher<PointCloud>::SharedPtr ground_pub_;
  rclcpp::Publisher<PointCloud>::SharedPtr non_ground_pub_;
  rclcpp::Publisher<LivoxFrame>::SharedPtr custom_fused_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DualMid360Fusion>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dual_mid360_fusion"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
