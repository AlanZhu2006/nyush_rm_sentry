#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>
#include <sys/stat.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using PointCloud = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using Voxel = std::array<std::int32_t, 3>;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

struct VoxelHash
{
  std::size_t operator()(const Voxel & voxel) const noexcept
  {
    std::size_t hash = 0;
    for (const auto axis : voxel) {
      hash ^= std::hash<std::int32_t>{}(axis) + 0x9e3779b9U + (hash << 6) + (hash >> 2);
    }
    return hash;
  }
};

struct Centroid
{
  std::array<double, 4> sum{};
  std::uint64_t count = 0;
  // Free-space carving. Frames in which the voxel was hit, frames in which a LiDAR
  // ray passed through it, and pass-through frames since the last hit.
  std::uint32_t hit_frames = 0;
  std::uint32_t miss_frames = 0;
  std::uint32_t misses_since_hit = 0;
  std::uint64_t last_hit_frame = 0;
  std::uint64_t last_miss_frame = 0;

  void MarkHit(std::uint64_t frame)
  {
    if (last_hit_frame != frame) {
      last_hit_frame = frame;
      ++hit_frames;
      misses_since_hit = 0;
    }
  }

  void MarkMiss(std::uint64_t frame)
  {
    if (last_miss_frame != frame) {
      last_miss_frame = frame;
      ++miss_frames;
      ++misses_since_hit;
    }
  }

  void Add(const tf2::Vector3 & point, float intensity)
  {
    sum[0] += point.x();
    sum[1] += point.y();
    sum[2] += point.z();
    sum[3] += intensity;
    ++count;
  }
};

using VoxelMap = std::unordered_map<Voxel, Centroid, VoxelHash>;

// A voxel that LiDAR rays kept passing through after it was last hit held something
// that moved away (people walking around the robot while mapping). It is dropped on save.
// 40 pass-through frames (about 2 s with two LiDARs at 10 Hz) without a single hit, and 3x
// more pass-through frames than hit frames: the non-repetitive Mid-360 pattern leaves
// static edges unhit for a few frames, which a lower threshold erodes.
struct CarvePolicy
{
  bool enabled = true;
  std::uint32_t min_misses = 40;
  double miss_ratio = 3.0;

  bool Removed(const Centroid & voxel) const
  {
    return enabled && voxel.misses_since_hit >= min_misses &&
           voxel.miss_frames > miss_ratio * voxel.hit_frames;
  }
};

const PointField * FindFloatField(const PointCloud & cloud, const char * name)
{
  const auto field = std::find_if(
    cloud.fields.begin(), cloud.fields.end(),
    [name](const PointField & candidate) {return candidate.name == name;});
  if (field == cloud.fields.end()) {
    return nullptr;
  }
  if (field->datatype != PointField::FLOAT32 || field->count != 1 ||
    field->offset > cloud.point_step - sizeof(float))
  {
    throw std::invalid_argument(std::string("Invalid point field: ") + name);
  }
  return &*field;
}

float ReadFloat(const std::uint8_t * data, const PointField & field, bool reverse_bytes)
{
  std::array<std::uint8_t, sizeof(float)> bytes;
  std::memcpy(bytes.data(), data + field.offset, bytes.size());
  if (reverse_bytes) {
    std::reverse(bytes.begin(), bytes.end());
  }
  float value;
  std::memcpy(&value, bytes.data(), sizeof(value));
  return value;
}

bool BigEndian()
{
  const std::uint16_t one = 1;
  return *reinterpret_cast<const unsigned char *>(&one) == 0;
}

struct TemporaryDirectory
{
  std::string path;
  ~TemporaryDirectory()
  {
    std::error_code ignored;
    std::filesystem::remove_all(path, ignored);
  }
};

void WritePcd(
  const std::filesystem::path & path, const VoxelMap & voxels,
  std::uint64_t min_observations, const CarvePolicy & carve,
  std::size_t & written_count, std::size_t & carved_count)
{
  written_count = 0;
  carved_count = 0;
  for (const auto & entry : voxels) {
    if (entry.second.count >= min_observations) {
      if (carve.Removed(entry.second)) {
        ++carved_count;
      } else {
        ++written_count;
      }
    }
  }
  const std::uint64_t effective_min = written_count > 0 ? min_observations : 1;
  if (written_count == 0) {
    for (const auto & entry : voxels) {
      if (!carve.Removed(entry.second)) {
        ++written_count;
      }
    }
  }

  // A private directory keeps partial data inaccessible while letting the PCD
  // inherit the destination's default ACL or umask before the atomic rename.
  std::string directory = path.string() + ".tmp.XXXXXX";
  if (::mkdtemp(directory.data()) == nullptr) {
    throw std::system_error(errno, std::generic_category(), "Create temporary map directory");
  }
  TemporaryDirectory temporary{std::move(directory)};
  const auto filename = std::filesystem::path(temporary.path) / "map.pcd";
  auto * stream = std::fopen(filename.c_str(), "wb");
  if (stream == nullptr) {
    throw std::system_error(errno, std::generic_category(), "Open temporary PCD");
  }
  std::unique_ptr<std::FILE, decltype(&std::fclose)> file(stream, &std::fclose);
  if (std::fprintf(
      file.get(),
      "# .PCD v0.7 - Point Cloud Data file format\n"
      "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
      "COUNT 1 1 1 1\nWIDTH %zu\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      "POINTS %zu\nDATA binary\n",
      written_count, written_count) < 0)
  {
    throw std::runtime_error("Could not write PCD header");
  }

  const bool reverse_bytes = BigEndian();
  for (const auto & entry : voxels) {
    const auto & voxel = entry.second;
    if (voxel.count < effective_min || carve.Removed(voxel)) {
      continue;
    }
    std::array<std::array<std::uint8_t, sizeof(float)>, 4> bytes;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
      const auto value = static_cast<float>(voxel.sum[i] / voxel.count);
      std::memcpy(bytes[i].data(), &value, sizeof(value));
      if (reverse_bytes) {
        std::reverse(bytes[i].begin(), bytes[i].end());
      }
    }
    if (std::fwrite(bytes.data(), sizeof(float), bytes.size(), file.get()) != bytes.size()) {
      throw std::runtime_error("Could not write PCD points");
    }
  }
  if (std::fflush(file.get()) != 0 || ::fsync(::fileno(file.get())) != 0) {
    throw std::system_error(errno, std::generic_category(), "Flush PCD");
  }
  ::fchmod(::fileno(file.get()), 0664);
  if (std::fclose(file.release()) != 0) {
    throw std::system_error(errno, std::generic_category(), "Close PCD");
  }
  std::filesystem::rename(filename, path);
}
}  // namespace

class DualMid360Map : public rclcpp::Node
{
public:
  DualMid360Map()
  : Node("dual_mid360_map"), buffer_(get_clock()), listener_(buffer_)
  {
    path_ = declare_parameter<std::string>("map_file_path", "");
    frame_ = declare_parameter<std::string>("fixed_frame", "odom");
    resolution_ = declare_parameter<double>("voxel_resolution", 0.05);
    const auto max_voxels = declare_parameter<std::int64_t>("max_voxels", 1000000);
    min_range_ = declare_parameter<double>("min_range", 0.40);
    max_range_ = declare_parameter<double>("max_range", 25.0);
    min_z_ = declare_parameter<double>("min_z", -1.0);
    max_z_ = declare_parameter<double>("max_z", 3.5);
    const auto min_obs = declare_parameter<std::int64_t>("min_voxel_observations", 2);
    if (path_.empty() || path_.filename().empty() || frame_.empty() ||
      !std::isfinite(resolution_) || resolution_ <= 0.0 || max_voxels <= 0 ||
      !std::isfinite(min_range_) || !std::isfinite(max_range_) ||
      min_range_ < 0.0 || max_range_ <= min_range_ ||
      !std::isfinite(min_z_) || !std::isfinite(max_z_) || min_z_ >= max_z_ ||
      min_obs <= 0)
    {
      throw std::invalid_argument("Set map_file_path, fixed_frame and positive voxel/range bounds");
    }
    max_voxels_ = static_cast<std::size_t>(max_voxels);

    carve_.enabled = declare_parameter<bool>("free_space_carving", true);
    const auto carve_topics = declare_parameter<std::vector<std::string>>(
      "carving_cloud_topics",
      std::vector<std::string>{"/lidar/points_primary", "/lidar/points_secondary"});
    const auto carve_stride = declare_parameter<std::int64_t>("carving_ray_stride", 8);
    carve_max_range_ = declare_parameter<double>("carving_max_range", 8.0);
    carve_start_ = declare_parameter<double>("carving_start_distance", 0.40);
    carve_end_margin_ = declare_parameter<double>("carving_end_margin", 0.15);
    // Fixed-frame z (camera_init: LiDAR start height = 0, floor near -0.37 m). Rays and
    // voxels below it are never carved, so the floor stays intact for ICP.
    carve_min_z_ = declare_parameter<double>("carving_min_z", -0.15);
    const auto carve_min_misses = declare_parameter<std::int64_t>("carving_min_misses", 40);
    carve_.miss_ratio = declare_parameter<double>("carving_miss_ratio", 3.0);
    if (carve_stride <= 0 || carve_min_misses <= 0 || !std::isfinite(carve_max_range_) ||
      !std::isfinite(carve_start_) || !std::isfinite(carve_end_margin_) ||
      !std::isfinite(carve_min_z_) || !std::isfinite(carve_.miss_ratio) ||
      carve_start_ < 0.0 || carve_end_margin_ < 0.0 || carve_.miss_ratio < 0.0)
    {
      throw std::invalid_argument("Invalid free-space carving parameters");
    }
    carve_stride_ = static_cast<std::size_t>(carve_stride);
    carve_.min_misses = static_cast<std::uint32_t>(carve_min_misses);
    min_voxel_observations_ = static_cast<std::uint64_t>(min_obs);
    min_range_sq_ = min_range_ * min_range_;
    max_range_sq_ = max_range_ * max_range_;

    cloud_ = create_subscription<PointCloud>(
      "/lidar/points_fused", rclcpp::SensorDataQoS(),
      [this](PointCloud::ConstSharedPtr message) {Accumulate(*message);});
    if (carve_.enabled) {
      for (const auto & topic : carve_topics) {
        carve_subscriptions_.push_back(create_subscription<PointCloud>(
          topic, rclcpp::SensorDataQoS(),
          [this](PointCloud::ConstSharedPtr message) {Carve(*message);}));
      }
    }
    save_ = create_service<std_srvs::srv::Trigger>(
      "/dual_map_save", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {Save(*response);});
  }

private:
  void Accumulate(const PointCloud & cloud)
  {
    if (!accumulation_error_.empty() || cloud.width == 0 || cloud.height == 0) {
      return;
    }
    const auto & stamp = cloud.header.stamp;
    if (cloud.point_step < sizeof(float) || cloud.header.frame_id.empty() ||
      stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
      (stamp.sec == 0 && stamp.nanosec == 0) ||
      static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid fused cloud layout or stamp");
      return;
    }
    const std::uint64_t frame = ++frame_counter_;
    try {
      const auto * x = FindFloatField(cloud, "x");
      const auto * y = FindFloatField(cloud, "y");
      const auto * z = FindFloatField(cloud, "z");
      const auto * intensity_field = FindFloatField(cloud, "intensity");
      if (x == nullptr || y == nullptr || z == nullptr) {
        throw std::invalid_argument("Fused point cloud must contain x, y and z");
      }

      // Zero stamps were rejected above so TF never substitutes the latest pose.
      const auto pose = buffer_.lookupTransform(
        frame_, cloud.header.frame_id, rclcpp::Time(stamp),
        rclcpp::Duration::from_seconds(0.05));
      const auto & rotation = pose.transform.rotation;
      const auto & translation = pose.transform.translation;
      const tf2::Transform transform(
        tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
        tf2::Vector3(translation.x, translation.y, translation.z));
      const bool reverse_bytes = cloud.is_bigendian != BigEndian();
      for (std::uint32_t row = 0; row < cloud.height; ++row) {
        const auto * data = cloud.data.data() + static_cast<std::size_t>(row) * cloud.row_step;
        for (std::uint32_t column = 0; column < cloud.width; ++column, data += cloud.point_step) {
          const auto px = ReadFloat(data, *x, reverse_bytes);
          const auto py = ReadFloat(data, *y, reverse_bytes);
          const auto pz = ReadFloat(data, *z, reverse_bytes);
          if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
            continue;
          }
          const double r2 = static_cast<double>(px) * px + static_cast<double>(py) * py +
            static_cast<double>(pz) * pz;
          if (r2 < min_range_sq_ || r2 > max_range_sq_) {
            continue;
          }
          const tf2::Vector3 world_pt = transform * tf2::Vector3(px, py, pz);
          if (world_pt.z() < min_z_ || world_pt.z() > max_z_) {
            continue;
          }
          const auto intensity = intensity_field ?
            ReadFloat(data, *intensity_field, reverse_bytes) : 0.0F;
          AddPoint(world_pt, std::isfinite(intensity) ? intensity : 0.0F, frame);
        }
      }
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Skipping fused cloud without stamped TF: %s", error.what());
    } catch (const std::exception & error) {
      accumulation_error_ = error.what();
      RCLCPP_ERROR(get_logger(), "Dual map is incomplete and will not be saved: %s", error.what());
    }
  }

  // Rays from each LiDAR to its returns pass through free space: count a miss for every
  // stored voxel along the way. Uses the per-sensor clouds, whose TF frame is the ray origin.
  void Carve(const PointCloud & cloud)
  {
    if (!accumulation_error_.empty() || voxels_.empty() || cloud.width == 0 || cloud.height == 0) {
      return;
    }
    const auto & stamp = cloud.header.stamp;
    if (cloud.point_step < sizeof(float) || cloud.header.frame_id.empty() ||
      stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
      (stamp.sec == 0 && stamp.nanosec == 0) ||
      static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
    {
      return;
    }
    try {
      const auto * x = FindFloatField(cloud, "x");
      const auto * y = FindFloatField(cloud, "y");
      const auto * z = FindFloatField(cloud, "z");
      if (x == nullptr || y == nullptr || z == nullptr) {
        return;
      }
      const auto pose = buffer_.lookupTransform(
        frame_, cloud.header.frame_id, rclcpp::Time(stamp),
        rclcpp::Duration::from_seconds(0.05));
      const auto & rotation = pose.transform.rotation;
      const auto & translation = pose.transform.translation;
      const tf2::Transform transform(
        tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
        tf2::Vector3(translation.x, translation.y, translation.z));
      const tf2::Vector3 origin = transform.getOrigin();
      if (origin.z() < carve_min_z_) {
        return;
      }
      const std::uint64_t frame = ++frame_counter_;
      const bool reverse_bytes = cloud.is_bigendian != BigEndian();
      std::size_t index = 0;
      for (std::uint32_t row = 0; row < cloud.height; ++row) {
        const auto * data = cloud.data.data() + static_cast<std::size_t>(row) * cloud.row_step;
        for (std::uint32_t column = 0; column < cloud.width; ++column, data += cloud.point_step) {
          if (index++ % carve_stride_ != 0) {
            continue;
          }
          const auto px = ReadFloat(data, *x, reverse_bytes);
          const auto py = ReadFloat(data, *y, reverse_bytes);
          const auto pz = ReadFloat(data, *z, reverse_bytes);
          if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
            continue;
          }
          const double range = std::sqrt(
            static_cast<double>(px) * px + static_cast<double>(py) * py +
            static_cast<double>(pz) * pz);
          if (range < carve_start_ + carve_end_margin_ || range > carve_max_range_) {
            continue;
          }
          const tf2::Vector3 end = transform * tf2::Vector3(px, py, pz);
          // Both ends above carving_min_z keep the whole segment above it.
          if (end.z() < carve_min_z_) {
            continue;
          }
          TraceFree(origin, (end - origin) / range, range - carve_end_margin_, frame);
        }
      }
    } catch (const tf2::TransformException &) {
      // Same stamped-TF requirement as Accumulate; a skipped frame only delays carving.
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Carving skipped: %s", error.what());
    }
  }

  void TraceFree(
    const tf2::Vector3 & origin, const tf2::Vector3 & direction, double length,
    std::uint64_t frame)
  {
    Voxel previous{
      std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::min(),
      std::numeric_limits<std::int32_t>::min()};
    for (double t = carve_start_; t <= length; t += resolution_) {
      const tf2::Vector3 point = origin + direction * t;
      const Voxel voxel{
        static_cast<std::int32_t>(std::floor(point.x() / resolution_)),
        static_cast<std::int32_t>(std::floor(point.y() / resolution_)),
        static_cast<std::int32_t>(std::floor(point.z() / resolution_))};
      if (voxel == previous) {
        continue;
      }
      previous = voxel;
      const auto entry = voxels_.find(voxel);
      if (entry != voxels_.end()) {
        entry->second.MarkMiss(frame);
      }
    }
  }

  void AddPoint(const tf2::Vector3 & point, float intensity, std::uint64_t frame)
  {
    Voxel voxel;
    for (std::size_t axis = 0; axis < voxel.size(); ++axis) {
      const double cell = std::floor(point[axis] / resolution_);
      if (!std::isfinite(cell) || cell < std::numeric_limits<std::int32_t>::min() ||
        cell > std::numeric_limits<std::int32_t>::max())
      {
        throw std::runtime_error("Fused point exceeds the supported voxel coordinate range");
      }
      voxel[axis] = static_cast<std::int32_t>(cell);
    }
    auto entry = voxels_.find(voxel);
    if (entry == voxels_.end()) {
      if (voxels_.size() >= max_voxels_) {
        voxel_cap_reached_ = true;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Dual map reached max_voxels=%zu; keeping existing voxels and ignoring new cells",
          max_voxels_);
        return;
      }
      entry = voxels_.try_emplace(voxel).first;
    }
    entry->second.Add(point, intensity);
    entry->second.MarkHit(frame);
  }

  void Save(std_srvs::srv::Trigger::Response & result)
  {
    if (!accumulation_error_.empty()) {
      result.message = "Incomplete map: " + accumulation_error_;
      return;
    }
    if (voxels_.empty()) {
      result.message = "No transformed fused points have been collected";
      return;
    }
    try {
      std::size_t written = 0;
      std::size_t carved = 0;
      WritePcd(path_, voxels_, min_voxel_observations_, carve_, written, carved);
      result.message = "Saved " + std::to_string(written) + "/" + std::to_string(voxels_.size()) +
        " voxels to " + path_.string() +
        (carve_.enabled ? " (" + std::to_string(carved) + " moved-object voxels removed)" : "") +
        (voxel_cap_reached_ ? " (max_voxels cap reached)" : "");
      result.success = true;
    } catch (const std::exception & error) {
      result.message = error.what();
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::filesystem::path path_;
  std::string frame_;
  double resolution_;
  double min_range_;
  double max_range_;
  double min_range_sq_;
  double max_range_sq_;
  double min_z_;
  double max_z_;
  std::size_t max_voxels_;
  std::uint64_t min_voxel_observations_;
  CarvePolicy carve_;
  std::size_t carve_stride_ = 8;
  double carve_max_range_ = 8.0;
  double carve_start_ = 0.40;
  double carve_end_margin_ = 0.15;
  double carve_min_z_ = -0.15;
  std::uint64_t frame_counter_ = 0;
  std::vector<rclcpp::Subscription<PointCloud>::SharedPtr> carve_subscriptions_;
  bool voxel_cap_reached_ = false;
  VoxelMap voxels_;
  std::string accumulation_error_;
  rclcpp::Subscription<PointCloud>::SharedPtr cloud_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DualMid360Map>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dual_mid360_map"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
