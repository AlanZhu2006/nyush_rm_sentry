#include "sentry_control/control_inputs.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <stdexcept>

namespace sentry_control
{
namespace
{
using Json = nlohmann::json;

double number(const Json & item, const char * key)
{
  const auto & field = item.at(key);
  if (!field.is_number() || !std::isfinite(field.get<double>())) {
    throw std::invalid_argument(key);
  }
  return field.get<double>();
}

Point position(const Json & item)
{
  return {number(item, "x"), number(item, "y")};
}
}  // namespace

SpinProfile parseSpin(const std::string & data)
{
  const auto doc = Json::parse(data);
  SpinProfile spin;
  const auto mode = doc.at("mode").get<std::string>();
  if (mode == "CRUISE") {
    spin.mode = SpinMode::CRUISE;
  } else if (mode == "MODULATED" || mode == "EVADE" || mode == "COMBAT_IRREGULAR") {
    spin.mode = SpinMode::MODULATED;
  } else if (mode != "OFF") {
    throw std::invalid_argument("Unknown spin mode");
  }
  spin.base_wz_rad_s = number(doc, "base_wz_rad_s");
  spin.amp_wz_rad_s = number(doc, "amp_wz_rad_s");
  spin.freq_hz = number(doc, "freq_hz");
  spin.max_speed_m_s = number(doc, "max_speed_m_s");
  const double direction = number(doc, "direction");
  if (std::abs(direction) != 1 || spin.freq_hz < 0 || spin.freq_hz >= 25 ||
    spin.base_wz_rad_s < 0 || spin.amp_wz_rad_s < 0 || spin.max_speed_m_s < 0)
  {
    throw std::invalid_argument("Invalid spin parameters");
  }
  spin.direction = static_cast<int>(direction);
  spin.power_boost = doc.at("power_boost").get<bool>();
  spin.spin_priority = doc.at("spin_priority").get<bool>();
  return spin;
}

ObstacleSnapshot parseObstacles(const std::string & data)
{
  const auto doc = Json::parse(data);
  ObstacleSnapshot snapshot;
  snapshot.frame = doc.at("frame_id").get<std::string>();
  snapshot.stamp_s = number(doc, "stamp_s");
  const auto & items = doc.at("obstacles");
  if (snapshot.frame.empty() || snapshot.stamp_s < 0 || !items.is_array() || items.size() > 256) {
    throw std::invalid_argument("Invalid dynamic obstacle frame");
  }
  for (const auto & item : items) {
    DynamicObstacle obstacle;
    obstacle.position = position(item);
    obstacle.velocity = {number(item, "vx"), number(item, "vy")};
    obstacle.radius = number(item, "radius");
    obstacle.confidence = number(item, "confidence");
    if (obstacle.radius < 0 || obstacle.confidence < 0 || obstacle.confidence > 1) {
      throw std::invalid_argument("Invalid obstacle dimensions or confidence");
    }
    if (item.contains("predictions")) {
      const auto & samples = item.at("predictions");
      if (!samples.is_array() || samples.size() > 64) {
        throw std::invalid_argument("Invalid predictions");
      }
      double previous = 0;
      for (const auto & sample : samples) {
        const double t = number(sample, "dt");
        if (t <= previous) {
          throw std::invalid_argument("Unordered predictions");
        }
        obstacle.predictions.push_back({t, position(sample)});
        previous = t;
      }
    }
    snapshot.obstacles.push_back(std::move(obstacle));
  }
  return snapshot;
}
}  // namespace sentry_control
