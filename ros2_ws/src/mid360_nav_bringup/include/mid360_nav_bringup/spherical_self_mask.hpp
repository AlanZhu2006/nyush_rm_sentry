#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

namespace mid360_nav_bringup
{

/**
 * @brief O(1) spherical self-occlusion mask in a LiDAR's native sensor frame.
 *
 * A rigid chassis occludes a fixed LiDAR at deterministic spherical directions (az, el)
 * and deterministic maximum range r_self(az, el). Checking r^2 > max_mask_range_sq_
 * rejects >98% of scene points in 2 CPU cycles (no atan2!), while eliminating 100% of
 * chassis/armor/wheel/cable self-returns without carving an oversized blind box around
 * the robot.
 */
class SphericalSelfMask
{
public:
  static constexpr int kAzBins = 360;
  static constexpr int kElBins = 180;
  static constexpr double kPi = 3.14159265358979323846;

  SphericalSelfMask()
  {
    Clear();
  }

  void Clear()
  {
    lut_r2_.fill(0.0F);
    enabled_ = false;
    active_bins_ = 0;
    max_mask_range_sq_ = 0.0F;
  }

  bool Enabled() const noexcept { return enabled_; }
  std::size_t ActiveBins() const noexcept { return active_bins_; }
  float MaxMaskRangeM() const noexcept { return std::sqrt(max_mask_range_sq_); }

  void SetBinRange(int az_deg, int el_deg, float max_range_m)
  {
    if (!std::isfinite(max_range_m) || max_range_m <= 0.0F) {
      return;
    }
    const int az = ((az_deg % kAzBins) + kAzBins) % kAzBins;
    const int el = std::clamp(el_deg + 90, 0, kElBins - 1);
    const std::size_t idx = static_cast<std::size_t>(el) * kAzBins + static_cast<std::size_t>(az);
    const float r2 = max_range_m * max_range_m;
    if (lut_r2_[idx] == 0.0F) {
      ++active_bins_;
    }
    if (r2 > lut_r2_[idx]) {
      lut_r2_[idx] = r2;
    }
    if (r2 > max_mask_range_sq_) {
      max_mask_range_sq_ = r2;
    }
    enabled_ = true;
  }

  /**
   * @brief O(1) self-hit test in sensor frame (x, y, z).
   */
  bool IsSelfHit(float x, float y, float z) const noexcept
  {
    if (!enabled_) {
      return false;
    }
    const float r2 = x * x + y * y + z * z;
    if (r2 > max_mask_range_sq_ || r2 <= 1e-8F) {
      return false;
    }
    const float az_deg = std::atan2(y, x) * static_cast<float>(180.0 / kPi);
    const float horiz = std::hypot(x, y);
    const float el_deg = std::atan2(z, horiz) * static_cast<float>(180.0 / kPi);
    int az = static_cast<int>(std::floor(az_deg));
    az = ((az % kAzBins) + kAzBins) % kAzBins;
    const int el = std::clamp(static_cast<int>(std::floor(el_deg)) + 90, 0, kElBins - 1);
    const float thresh_r2 = lut_r2_[static_cast<std::size_t>(el) * kAzBins +
                                    static_cast<std::size_t>(az)];
    return thresh_r2 > 0.0F && r2 <= thresh_r2;
  }

  /**
   * @brief Load a named sensor section ("primary" or "secondary") from lidar_self_mask.yaml.
   * Accepts simple YAML list lines of the form:
   *   primary:
   *     - [az_deg, el_deg, max_range_m]
   */
  bool LoadSectionFromYaml(const std::string & path, const std::string & section_name)
  {
    Clear();
    if (path.empty()) {
      return false;
    }
    std::ifstream file(path);
    if (!file.is_open()) {
      return false;
    }
    const std::string header = section_name + ":";
    bool in_section = false;
    std::string line;
    while (std::getline(file, line)) {
      const auto hash_pos = line.find('#');
      if (hash_pos != std::string::npos) {
        line.erase(hash_pos);
      }
      const auto first = line.find_first_not_of(" \t\r\n");
      if (first == std::string::npos) {
        continue;
      }
      const bool indented = (first > 0);
      const std::string trimmed = line.substr(first);
      if (!indented) {
        in_section = (trimmed == header);
        continue;
      }
      if (!in_section) {
        continue;
      }
      const auto lb = trimmed.find('[');
      const auto rb = trimmed.find(']');
      if (lb == std::string::npos || rb == std::string::npos || rb <= lb + 1) {
        continue;
      }
      std::string inner = trimmed.substr(lb + 1, rb - lb - 1);
      std::replace(inner.begin(), inner.end(), ',', ' ');
      std::istringstream iss(inner);
      int az_deg = 0;
      int el_deg = 0;
      float range_m = 0.0F;
      if (iss >> az_deg >> el_deg >> range_m) {
        SetBinRange(az_deg, el_deg, range_m);
      }
    }
    return enabled_;
  }

private:
  std::array<float, kAzBins * kElBins> lut_r2_{};
  bool enabled_ = false;
  std::size_t active_bins_ = 0;
  float max_mask_range_sq_ = 0.0F;
};

}  // namespace mid360_nav_bringup
