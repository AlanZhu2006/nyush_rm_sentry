#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/QR>
#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace {

struct Options {
  std::filesystem::path input;
  std::filesystem::path output_base;
  double resolution = 0.05;
  double min_z = -0.20;
  double max_z = 1.50;
  double min_x = -std::numeric_limits<double>::infinity();
  double max_x = std::numeric_limits<double>::infinity();
  double min_y = -std::numeric_limits<double>::infinity();
  double max_y = std::numeric_limits<double>::infinity();
  double padding = 1.0;
  int dilation_cells = 1;
  bool mark_unreachable_unknown = false;
  double seed_x = 0.0;
  double seed_y = 0.0;
  bool min_z_set = false;
  bool max_z_set = false;

  // 2.5D elevation + headroom traversability mode (opt-in).
  bool traversability_mode = false;
  double max_slope_deg = 24.0;
  double max_step_m = 0.08;
  double robot_height_m = 0.55;
  int min_ground_points = 1;
  double min_obstacle_height_m = 0.08;
  double ground_cluster_m = 0.15;
  double ground_percentile = 0.15;
  double max_ground_rise_m = 1.20;
  double ground_fill_radius_m = 0.45;
  double max_ground_gap_m = 0.78;
  int slope_window_cells = 0;  // 0: auto (~0.15 m radius)
  bool unknown_as_free = false;
  bool reason_map = false;
};

void PrintUsage(const char *program) {
  std::cerr
      << "Usage: " << program
      << " --input MAP.pcd --output MAP_BASE [--resolution 0.05]"
         " [--min-z -0.25] [--max-z 1.50] [--padding 1.0]"
         " [--min-x X] [--max-x X] [--min-y Y] [--max-y Y]"
         " [--dilation-cells 1] [--mark-unreachable-unknown]"
         " [--seed-x 0.0] [--seed-y 0.0]\n"
         "  2.5D traversability mode: --traversability-mode [--max-slope-deg 24.0]"
         " [--max-step-m 0.08] [--robot-height-m 0.55] [--min-ground-points 1]"
         " [--min-obstacle-height-m 0.08] [--ground-cluster-m 0.15]"
         " [--max-ground-rise-m 1.20] [--ground-fill-radius-m 0.45]"
         " [--max-ground-gap-m 0.78] [--slope-window-cells 0]"
         " [--unknown-as-free] [--reason-map]\n"
         "  (in traversability mode --min-z/--max-z apply only when given)\n";
}

Options ParseArguments(int argc, char **argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      PrintUsage(argv[0]);
      std::exit(0);
    }
    if (argument == "--mark-unreachable-unknown") {
      options.mark_unreachable_unknown = true;
      continue;
    }
    if (argument == "--traversability-mode") {
      options.traversability_mode = true;
      continue;
    }
    if (argument == "--unknown-as-free") {
      options.unknown_as_free = true;
      continue;
    }
    if (argument == "--reason-map") {
      options.reason_map = true;
      continue;
    }
    if (index + 1 >= argc) {
      throw std::invalid_argument("Missing value for " + argument);
    }
    const std::string value = argv[++index];
    if (argument == "--input") {
      options.input = value;
    } else if (argument == "--output") {
      options.output_base = value;
    } else if (argument == "--resolution") {
      options.resolution = std::stod(value);
    } else if (argument == "--min-z") {
      options.min_z = std::stod(value);
      options.min_z_set = true;
    } else if (argument == "--max-z") {
      options.max_z = std::stod(value);
      options.max_z_set = true;
    } else if (argument == "--min-x") {
      options.min_x = std::stod(value);
    } else if (argument == "--max-x") {
      options.max_x = std::stod(value);
    } else if (argument == "--min-y") {
      options.min_y = std::stod(value);
    } else if (argument == "--max-y") {
      options.max_y = std::stod(value);
    } else if (argument == "--padding") {
      options.padding = std::stod(value);
    } else if (argument == "--dilation-cells") {
      options.dilation_cells = std::stoi(value);
    } else if (argument == "--seed-x") {
      options.seed_x = std::stod(value);
    } else if (argument == "--seed-y") {
      options.seed_y = std::stod(value);
    } else if (argument == "--max-slope-deg") {
      options.max_slope_deg = std::stod(value);
    } else if (argument == "--max-step-m") {
      options.max_step_m = std::stod(value);
    } else if (argument == "--robot-height-m") {
      options.robot_height_m = std::stod(value);
    } else if (argument == "--min-ground-points") {
      options.min_ground_points = std::stoi(value);
    } else if (argument == "--min-obstacle-height-m") {
      options.min_obstacle_height_m = std::stod(value);
    } else if (argument == "--ground-cluster-m") {
      options.ground_cluster_m = std::stod(value);
    } else if (argument == "--max-ground-rise-m") {
      options.max_ground_rise_m = std::stod(value);
    } else if (argument == "--ground-fill-radius-m") {
      options.ground_fill_radius_m = std::stod(value);
    } else if (argument == "--max-ground-gap-m") {
      options.max_ground_gap_m = std::stod(value);
    } else if (argument == "--slope-window-cells") {
      options.slope_window_cells = std::stoi(value);
    } else {
      throw std::invalid_argument("Unknown argument: " + argument);
    }
  }

  if (options.input.empty() || options.output_base.empty()) {
    throw std::invalid_argument("--input and --output are required");
  }
  if (options.resolution <= 0.0 || options.min_z > options.max_z ||
      options.min_x > options.max_x || options.min_y > options.max_y ||
      options.padding < 0.0 || options.dilation_cells < 0) {
    throw std::invalid_argument("Invalid map conversion parameters");
  }
  if (options.traversability_mode &&
      (!(options.max_slope_deg > 0.0) || options.max_slope_deg >= 89.0 ||
       !(options.max_step_m > 0.0) || !(options.robot_height_m > 0.0) ||
       options.min_ground_points < 1 || !(options.min_obstacle_height_m > 0.0) ||
       options.min_obstacle_height_m >= options.robot_height_m ||
       !(options.ground_cluster_m > 0.0) || !(options.max_ground_rise_m > 0.0) ||
       options.ground_fill_radius_m < 0.0 || options.ground_fill_radius_m > 2.0 ||
       !(options.max_ground_gap_m > 0.0) || options.max_ground_gap_m > 4.0 ||
       options.slope_window_cells < 0 || options.slope_window_cells > 20)) {
    throw std::invalid_argument("Invalid traversability parameters");
  }
  return options;
}

// ---------------------------------------------------------------------------
// 2.5D elevation + headroom traversability grid (--traversability-mode).
//
// Per cell: the lowest Z cluster (within ground_cluster_m, >= min_ground_points)
// gives z_ground (ground_percentile of that cluster). Ground is 3x3 median
// smoothed. Holes of a sparse (voxelized) map are interpolated from the observed
// ground around them (FillGroundHoles); pits, map edges and any hole that fits a
// disc of diameter max_ground_gap_m stay without ground. Then a cell is
//   OCCUPIED (0)   if any point lies in (z_g + min_obstacle_h, z_g + robot_h]
//                  (z_g of nearby ground where the cell itself has none),
//                  or the local plane slope > max_slope, or any 8-neighbour
//                  ground step > max_step, or it is a hole between two ground
//                  levels no traversable slope can join;
//   FREE (254)     with valid ground, gentle slope, small steps, clear headroom;
//   UNKNOWN (205)  without ground, or with fewer than 6 ground cells to verify
//                  its slope (free with --unknown-as-free).
// Points above z_g + robot_h (bridges, ceilings) never mark a cell occupied.
// ---------------------------------------------------------------------------
using Point = pcl::PointXYZI;

constexpr std::uint8_t kCellNoGround = 0;
constexpr std::uint8_t kCellObserved = 1;
constexpr std::uint8_t kCellFilled = 2;

void WriteMapFiles(const Options &options, const std::vector<std::uint8_t> &pixels,
                   std::size_t width, std::size_t height, double origin_x,
                   double origin_y) {
  std::filesystem::path base = options.output_base;
  if (base.extension() == ".pgm" || base.extension() == ".yaml") {
    base.replace_extension();
  }
  const std::filesystem::path pgm_path(base.string() + ".pgm");
  const std::filesystem::path yaml_path(base.string() + ".yaml");
  if (!pgm_path.parent_path().empty()) {
    std::filesystem::create_directories(pgm_path.parent_path());
  }
  std::ofstream pgm(pgm_path, std::ios::binary);
  if (!pgm) {
    throw std::runtime_error("Failed to create " + pgm_path.string());
  }
  pgm << "P5\n" << width << " " << height << "\n255\n";
  for (std::size_t image_row = 0; image_row < height; ++image_row) {
    const std::size_t grid_row = height - 1 - image_row;
    pgm.write(reinterpret_cast<const char *>(&pixels[grid_row * width]),
              static_cast<std::streamsize>(width));
  }
  pgm.close();
  std::ofstream yaml(yaml_path);
  if (!yaml) {
    throw std::runtime_error("Failed to create " + yaml_path.string());
  }
  yaml << "image: " << pgm_path.filename().string() << "\n"
       << "mode: trinary\n"
       << "resolution: " << std::fixed << std::setprecision(6)
       << options.resolution << "\n"
       << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n"
       << "negate: 0\n"
       << "occupied_thresh: 0.65\n"
       << "free_thresh: 0.25\n";
  std::cout << "Wrote: " << pgm_path << "\n"
            << "Wrote: " << yaml_path << "\n";
}

// Marks cells covered by a disc of `radius_cells` holding no observed ground.
// Sampling gaps of a mapped floor are smaller; pits, drop-offs, occlusions and
// everything beyond the map edge are not, and must not be interpolated.
std::vector<std::uint8_t> FindGroundVoids(const std::vector<std::uint8_t> &state,
                                          std::size_t width, std::size_t height,
                                          double radius_cells) {
  const int reach = static_cast<int>(std::ceil(radius_cells));
  std::vector<std::pair<int, int>> disc;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      if (std::hypot(dx, dy) < radius_cells - 1e-6) {
        disc.emplace_back(dx, dy);
      }
    }
  }
  const long w = static_cast<long>(width);
  const long h = static_cast<long>(height);
  std::vector<std::uint8_t> is_void(state.size(), 0);
  std::vector<std::size_t> covered;
  // Disc centres may lie outside the grid.
  for (long row = -reach; row < h + reach; ++row) {
    for (long col = -reach; col < w + reach; ++col) {
      covered.clear();
      bool empty = true;
      for (const auto &[dx, dy] : disc) {
        const long nx = col + dx;
        const long ny = row + dy;
        if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
          continue;
        }
        const auto n = static_cast<std::size_t>(ny * w + nx);
        if (state[n] == kCellObserved) {
          empty = false;
          break;
        }
        covered.push_back(n);
      }
      if (empty) {
        for (const std::size_t n : covered) {
          is_void[n] = 1;
        }
      }
    }
  }
  return is_void;
}

// Interpolates `z` in cells without ground that are surrounded by observed ground
// (no void, see FindGroundVoids): a plane through the nearest observed cell of
// each 45 deg sector, which all have to lie within max_step_m of it. Where
// opposite sides differ by more than a traversable slope explains, the hole hides
// a step or drop-off: it stays without ground, and `gap_blocked` is set when both
// levels adjoin the cell. Returns the number of filled cells.
std::size_t FillGroundHoles(const Options &options, std::size_t width,
                            std::size_t height, std::vector<float> &z,
                            std::vector<std::uint8_t> &state,
                            std::vector<std::uint8_t> &gap_blocked) {
  constexpr double kPi = 3.14159265358979323846;
  const double res = options.resolution;
  const double search_radius_m =
      std::max(options.ground_fill_radius_m, options.max_ground_gap_m);
  const int reach =
      static_cast<int>(std::floor(search_radius_m / res + 1e-6));
  if (reach <= 0) {
    return 0;
  }
  const double tan_max_slope = std::tan(options.max_slope_deg * kPi / 180.0);
  // Ignore isolated floating specks (e.g., stray chassis returns inside a self-filter
  // blind spot) when computing ground-void masks and hole-fill support planes.
  std::vector<std::uint8_t> support_state(state.size(), kCellNoGround);
  for (std::size_t row = 0; row < height; ++row) {
    for (std::size_t col = 0; col < width; ++col) {
      const std::size_t c = row * width + col;
      if (state[c] != kCellObserved) {
        continue;
      }
      int compatible = 0;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const long nx = static_cast<long>(col) + dx;
          const long ny = static_cast<long>(row) + dy;
          if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
              ny >= static_cast<long>(height)) {
            continue;
          }
          const std::size_t n = static_cast<std::size_t>(ny) * width +
                                static_cast<std::size_t>(nx);
          if (state[n] != kCellObserved) {
            continue;
          }
          const double dist = std::hypot(dx, dy) * res;
          if (std::abs(z[n] - z[c]) <= options.max_step_m + tan_max_slope * dist) {
            ++compatible;
          }
        }
      }
      if (compatible >= 3) {
        support_state[c] = kCellObserved;
      }
    }
  }
  struct Offset {
    int dx;
    int dy;
    std::size_t sector;
    double distance;
  };
  std::vector<Offset> offsets;   // nearest first
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const int d2 = dx * dx + dy * dy;
      if (d2 == 0 || d2 > reach * reach) {
        continue;
      }
      const long sector = std::lround(std::atan2(dy, dx) / (kPi / 4.0));
      offsets.push_back({dx, dy, static_cast<std::size_t>((sector + 8) % 8),
                         std::sqrt(static_cast<double>(d2)) * res});
    }
  }
  std::stable_sort(offsets.begin(), offsets.end(),
                   [](const Offset &a, const Offset &b) {
                     return a.distance < b.distance;
                   });
  const std::vector<std::uint8_t> is_void = FindGroundVoids(
      support_state, width, height, 0.5 * options.max_ground_gap_m / res);

  std::vector<std::size_t> filled;
  for (std::size_t row = 0; row < height; ++row) {
    for (std::size_t col = 0; col < width; ++col) {
      const std::size_t c = row * width + col;
      if (state[c] != kCellNoGround || is_void[c]) {
        continue;
      }
      // Keep cells directly on the outer map border unfilled; allow valid interior
      // floor cells near walls to interpolate when well-supported across opposite sides.
      const bool on_border =
          row == 0 || col == 0 || row + 1 == height || col + 1 == width;
      if (on_border) {
        continue;
      }
      std::array<const Offset *, 8> side{};
      std::array<double, 8> side_z{};
      int supported_sectors = 0;
      for (const auto &offset : offsets) {
        const long nx = static_cast<long>(col) + offset.dx;
        const long ny = static_cast<long>(row) + offset.dy;
        if (side[offset.sector] != nullptr || nx < 0 || ny < 0 ||
            nx >= static_cast<long>(width) || ny >= static_cast<long>(height)) {
          continue;
        }
        const std::size_t n = static_cast<std::size_t>(ny) * width +
                              static_cast<std::size_t>(nx);
        if (support_state[n] == kCellObserved) {
          side[offset.sector] = &offset;
          side_z[offset.sector] = z[n];
          ++supported_sectors;
        }
      }
      int opposite_pairs = 0;
      bool discontinuous = false;
      for (std::size_t s = 0; s < 4; ++s) {
        if (side[s] == nullptr || side[s + 4] == nullptr) {
          continue;
        }
        const double gap = side[s]->distance + side[s + 4]->distance;
        if (gap > options.max_ground_gap_m + 1e-9) {
          continue;
        }
        ++opposite_pairs;
        if (std::abs(side_z[s + 4] - side_z[s]) >
            std::min(2.0 * options.max_step_m,
                     options.max_step_m + tan_max_slope * gap)) {
          discontinuous = true;
          // Both levels touch this cell: the step is here. In a wider hole its
          // position is unknown, and so is the ground.
          if (gap < 3.0 * res) {
            gap_blocked[c] = 1;
          }
        }
      }
      if (discontinuous || supported_sectors < 4 || opposite_pairs < 1) {
        continue;
      }
      // Distance-weighted plane z = a x + b y + d through the sector cells.
      // Distant sectors (> ground_fill_radius_m) that are not part of a valid
      // opposite pair may belong to an unrelated wall/table; exclude such
      // far non-opposite sectors before solving so they cannot poison a valid
      // flat-floor gap fill while keeping all nearby sectors strictly checked.
      std::array<bool, 8> use_sector{};
      for (std::size_t s = 0; s < 4; ++s) {
        if (side[s] != nullptr && side[s + 4] != nullptr &&
            side[s]->distance + side[s + 4]->distance <=
                options.max_ground_gap_m + 1e-9) {
          use_sector[s] = true;
          use_sector[s + 4] = true;
        }
      }
      int active_sectors = 0;
      for (std::size_t s = 0; s < 8; ++s) {
        if (side[s] != nullptr &&
            (use_sector[s] ||
             side[s]->distance <= options.ground_fill_radius_m + 1e-9)) {
          use_sector[s] = true;
          ++active_sectors;
        }
      }
      if (active_sectors < 4) {
        for (std::size_t s = 0; s < 8; ++s) {
          if (side[s] != nullptr && !use_sector[s]) {
            use_sector[s] = true;
            ++active_sectors;
          }
        }
      }
      Eigen::Matrix3d normal_matrix = Eigen::Matrix3d::Zero();
      Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
      for (std::size_t s = 0; s < side.size(); ++s) {
        if (use_sector[s] && side[s] != nullptr) {
          const Eigen::Vector3d x(side[s]->dx * res, side[s]->dy * res, 1.0);
          const double weight = 1.0 / (side[s]->distance * side[s]->distance);
          normal_matrix += weight * x * x.transpose();
          rhs += weight * side_z[s] * x;
        }
      }
      const Eigen::ColPivHouseholderQR<Eigen::Matrix3d> qr(normal_matrix);
      if (qr.rank() < 3) {
        continue;
      }
      const Eigen::Vector3d plane = qr.solve(rhs);
      bool consistent = true;
      for (std::size_t s = 0; s < side.size(); ++s) {
        if (use_sector[s] && side[s] != nullptr) {
          const Eigen::Vector3d x(side[s]->dx * res, side[s]->dy * res, 1.0);
          consistent = consistent &&
                       std::abs(plane.dot(x) - side_z[s]) <= options.max_step_m;
        }
      }
      if (consistent) {
        z[c] = static_cast<float>(plane.z());
        filled.push_back(c);
      }
    }
  }
  for (const std::size_t c : filled) {
    state[c] = kCellFilled;
  }
  return filled.size();
}

// Mean observed ground height within `reach` cells of (col, row), nearer cells
// weighing more; NaN without any. Good enough to recognise obstacles seen without
// the floor beneath them, never evidence that a cell can be driven on.
float NearbyGroundHeight(const std::vector<float> &z,
                         const std::vector<std::uint8_t> &state,
                         std::size_t width, std::size_t height, long col,
                         long row, int reach) {
  double weight_sum = 0.0;
  double z_sum = 0.0;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const long nx = col + dx;
      const long ny = row + dy;
      const int d2 = dx * dx + dy * dy;
      if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
          ny >= static_cast<long>(height) || d2 > reach * reach) {
        continue;
      }
      const auto n = static_cast<std::size_t>(ny) * width +
                     static_cast<std::size_t>(nx);
      if (state[n] != kCellNoGround) {
        const double weight = std::exp(-2.0 * d2 / (reach * reach));
        weight_sum += weight;
        z_sum += weight * z[n];
      }
    }
  }
  return weight_sum > 0.0 ? static_cast<float>(z_sum / weight_sum)
                          : std::numeric_limits<float>::quiet_NaN();
}

int RunTraversability(const Options &options,
                      const pcl::PointCloud<Point> &cloud) {
  const double min_z = options.min_z_set
                           ? options.min_z
                           : -std::numeric_limits<double>::infinity();
  const double max_z = options.max_z_set
                           ? options.max_z
                           : std::numeric_limits<double>::infinity();
  std::vector<const Point *> points;
  points.reserve(cloud.size());
  for (const auto &point : cloud) {
    if (!pcl::isFinite(point) || point.z < min_z || point.z > max_z ||
        point.x < options.min_x || point.x > options.max_x ||
        point.y < options.min_y || point.y > options.max_y) {
      continue;
    }
    points.push_back(&point);
  }
  if (points.empty()) {
    throw std::runtime_error("No points remain for traversability analysis");
  }

  // Robust global floor (3rd percentile) bounds what may count as ground.
  std::vector<float> all_z;
  all_z.reserve(points.size());
  for (const Point *p : points) {
    all_z.push_back(p->z);
  }
  const std::size_t floor_idx = std::min(
      all_z.size() - 1, static_cast<std::size_t>(all_z.size() * 0.03));
  std::nth_element(all_z.begin(),
                   all_z.begin() + static_cast<std::ptrdiff_t>(floor_idx),
                   all_z.end());
  const double floor_z = all_z[floor_idx];
  const double ground_ceiling = floor_z + options.max_ground_rise_m;

  // Points above the highest possible ground plus robot height can be neither
  // ground nor headroom obstacles; dropping them keeps far-away ceiling
  // returns from inflating the map extent.
  const double relevant_top = ground_ceiling + options.robot_height_m;
  std::size_t above_relevant = 0;
  points.erase(std::remove_if(points.begin(), points.end(),
                              [&](const Point *p) {
                                const bool drop = p->z > relevant_top;
                                above_relevant += drop ? 1U : 0U;
                                return drop;
                              }),
               points.end());
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const Point *p : points) {
    min_x = std::min(min_x, static_cast<double>(p->x));
    min_y = std::min(min_y, static_cast<double>(p->y));
    max_x = std::max(max_x, static_cast<double>(p->x));
    max_y = std::max(max_y, static_cast<double>(p->y));
  }
  const double res = options.resolution;
  const double origin_x = std::floor((min_x - options.padding) / res) * res;
  const double origin_y = std::floor((min_y - options.padding) / res) * res;
  const auto width = static_cast<std::size_t>(
      std::ceil((max_x + options.padding - origin_x) / res) + 1.0);
  const auto height = static_cast<std::size_t>(
      std::ceil((max_y + options.padding - origin_y) / res) + 1.0);
  if (width == 0 || height == 0 || width > 32768 || height > 32768 ||
      width > std::numeric_limits<std::size_t>::max() / height) {
    throw std::runtime_error("Generated map dimensions are invalid");
  }
  const std::size_t cells = width * height;

  // Bucket Z values per cell (CSR).
  std::vector<std::uint32_t> offsets(cells + 1, 0);
  std::vector<std::uint32_t> point_cell(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto col = static_cast<std::size_t>(
        std::floor((points[i]->x - origin_x) / res));
    const auto row = static_cast<std::size_t>(
        std::floor((points[i]->y - origin_y) / res));
    point_cell[i] = static_cast<std::uint32_t>(row * width + col);
    ++offsets[point_cell[i] + 1];
  }
  for (std::size_t c = 0; c < cells; ++c) {
    offsets[c + 1] += offsets[c];
  }
  std::vector<float> cell_z(points.size());
  {
    std::vector<std::uint32_t> cursor(offsets.begin(), offsets.end() - 1);
    for (std::size_t i = 0; i < points.size(); ++i) {
      cell_z[cursor[point_cell[i]]++] = points[i]->z;
    }
  }

  // Lowest surface cluster per cell.
  const auto min_pts = static_cast<std::size_t>(options.min_ground_points);
  std::vector<float> ground(cells, 0.0F);
  std::vector<std::uint8_t> state(cells, kCellNoGround);
  std::vector<float> scratch;
  for (std::size_t c = 0; c < cells; ++c) {
    const std::uint32_t begin = offsets[c];
    const std::uint32_t end = offsets[c + 1];
    if (end - begin < min_pts) {
      continue;
    }
    std::sort(cell_z.begin() + begin, cell_z.begin() + end);
    std::size_t start = end;
    for (std::size_t k = begin; k + min_pts <= end; ++k) {
      if (cell_z[k] > ground_ceiling) {
        break;
      }
      if (cell_z[k + min_pts - 1] - cell_z[k] <= options.ground_cluster_m) {
        start = k;
        break;
      }
    }
    if (start == end) {
      continue;
    }
    std::size_t stop = start;
    while (stop < end &&
           cell_z[stop] <= cell_z[start] + options.ground_cluster_m) {
      ++stop;
    }
    const auto pick = start + static_cast<std::size_t>(std::floor(
                                  options.ground_percentile *
                                  static_cast<double>(stop - start - 1)));
    ground[c] = cell_z[pick];
    state[c] = kCellObserved;
  }

  // 3x3 median over observed cells (edge preserving) for robust slopes/steps.
  std::vector<float> smooth(ground);
  for (std::size_t row = 0; row < height; ++row) {
    for (std::size_t col = 0; col < width; ++col) {
      const std::size_t c = row * width + col;
      if (state[c] != kCellObserved) {
        continue;
      }
      scratch.clear();
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const long nx = static_cast<long>(col) + dx;
          const long ny = static_cast<long>(row) + dy;
          if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
              ny >= static_cast<long>(height)) {
            continue;
          }
          const std::size_t n = static_cast<std::size_t>(ny) * width +
                                static_cast<std::size_t>(nx);
          if (state[n] == kCellObserved) {
            scratch.push_back(ground[n]);
          }
        }
      }
      std::nth_element(scratch.begin(),
                       scratch.begin() + static_cast<std::ptrdiff_t>(scratch.size() / 2),
                       scratch.end());
      smooth[c] = scratch[scratch.size() / 2];
    }
  }

  std::vector<std::uint8_t> gap_blocked(cells, 0);
  const std::size_t filled_cells =
      FillGroundHoles(options, width, height, smooth, state, gap_blocked);

  // Headroom: any point strictly inside the robot body band blocks the cell.
  std::vector<std::uint8_t> headroom_blocked(cells, 0);
  std::size_t bridge_cleared_points = 0;
  std::size_t ungrounded_points = 0;
  for (std::size_t c = 0; c < cells; ++c) {
    if (offsets[c] == offsets[c + 1]) {
      continue;
    }
    float cell_ground = smooth[c];
    if (state[c] == kCellNoGround) {
      cell_ground = NearbyGroundHeight(
          smooth, state, width, height, static_cast<long>(c % width),
          static_cast<long>(c / width),
          std::max(1, static_cast<int>(options.ground_fill_radius_m / res + 1e-6)));
      if (std::isnan(cell_ground)) {
        // Fallback for wall faces seen > ground_fill_radius_m from observed floor:
        // only used for obstacle headroom detection, never to mark a cell free.
        cell_ground = NearbyGroundHeight(
            smooth, state, width, height, static_cast<long>(c % width),
            static_cast<long>(c / width),
            std::max(1, static_cast<int>(1.0 / res + 1e-6)));
      }
      if (std::isnan(cell_ground)) {
        ungrounded_points += offsets[c + 1] - offsets[c];
        continue;
      }
    }
    const double lo = cell_ground + options.min_obstacle_height_m;
    const double hi = cell_ground + options.robot_height_m;
    for (std::uint32_t k = offsets[c]; k < offsets[c + 1]; ++k) {
      if (cell_z[k] > hi) {
        ++bridge_cleared_points;
      } else if (cell_z[k] > lo) {
        headroom_blocked[c] = 1;
      }
    }
  }

  // Local slope (least-squares plane) and 8-neighbour ground steps.
  const int window =
      options.slope_window_cells > 0
          ? options.slope_window_cells
          : std::max(1, static_cast<int>(std::lround(0.15 / res)));
  const double tan_max_slope = std::tan(options.max_slope_deg * 3.14159265358979323846 / 180.0);
  std::vector<std::uint8_t> slope_blocked(cells, 0);
  std::vector<std::uint8_t> step_blocked(cells, 0);
  std::vector<std::uint8_t> unsupported(cells, 0);
  for (std::size_t row = 0; row < height; ++row) {
    for (std::size_t col = 0; col < width; ++col) {
      const std::size_t c = row * width + col;
      if (state[c] == kCellNoGround) {
        continue;
      }
      double sxx = 0.0, sxy = 0.0, syy = 0.0, sxz = 0.0, syz = 0.0;
      double sx = 0.0, sy = 0.0, sz = 0.0;
      int n = 0;
      float max_step = 0.0F;
      bool elevated_over_floor = false;
      for (int dy = -window; dy <= window; ++dy) {
        for (int dx = -window; dx <= window; ++dx) {
          const long nx = static_cast<long>(col) + dx;
          const long ny = static_cast<long>(row) + dy;
          if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
              ny >= static_cast<long>(height)) {
            continue;
          }
          const std::size_t nb = static_cast<std::size_t>(ny) * width +
                                 static_cast<std::size_t>(nx);
          if (state[nb] == kCellNoGround) {
            continue;
          }
          const double x = dx * res;
          const double y = dy * res;
          const double z = smooth[nb] - smooth[c];
          if (std::abs(dx) <= 1 && std::abs(dy) <= 1) {
            max_step = std::max(max_step, static_cast<float>(std::abs(z)));
          }
          // Slope uses only cells reachable without a step; cliffs and drop-offs
          // are the step check's job and would otherwise skew the plane.
          const double step_limit =
              options.max_step_m + tan_max_slope * std::hypot(x, y);
          if (std::abs(z) > step_limit) {
            if (z < -step_limit && state[c] == kCellObserved) {
              elevated_over_floor = true;
              if (std::abs(dx) <= 2 && std::abs(dy) <= 2) {
                step_blocked[c] = 1;
              }
            }
            continue;
          }
          sx += x;
          sy += y;
          sz += z;
          sxx += x * x;
          sxy += x * y;
          syy += y * y;
          sxz += x * z;
          syz += y * z;
          ++n;
        }
      }
      if (max_step > options.max_step_m) {
        step_blocked[c] = 1;
      }
      if (n < 6) {
        if (elevated_over_floor) {
          step_blocked[c] = 1;
        } else {
          unsupported[c] = 1;   // too little ground around to verify the slope
        }
        continue;
      }
      // Centered normal equations for z = a x + b y + c0.
      const double mx = sx / n, my = sy / n, mz = sz / n;
      const double cxx = sxx / n - mx * mx;
      const double cxy = sxy / n - mx * my;
      const double cyy = syy / n - my * my;
      const double cxz = sxz / n - mx * mz;
      const double cyz = syz / n - my * mz;
      const double det = cxx * cyy - cxy * cxy;
      if (det <= 1e-12) {
        if (elevated_over_floor) {
          step_blocked[c] = 1;
        } else {
          unsupported[c] = 1;
        }
        continue;
      }
      const double a = (cxz * cyy - cyz * cxy) / det;
      const double b = (cyz * cxx - cxz * cxy) / det;
      if (std::hypot(a, b) > tan_max_slope) {
        slope_blocked[c] = 1;
      }
    }
  }

  if (options.reason_map) {
    // Diagnostic layer before dilation/BFS: 0 headroom, 64 slope, 128 step,
    // 205 no or unsupported ground, 254 free.
    std::vector<std::uint8_t> reasons(cells, 205);
    for (std::size_t c = 0; c < cells; ++c) {
      if (state[c] == kCellNoGround) {
        reasons[c] = headroom_blocked[c] ? 0 : gap_blocked[c] ? 128 : 205;
        continue;
      }
      reasons[c] = headroom_blocked[c] ? 0 : slope_blocked[c] ? 64
                 : step_blocked[c]   ? 128 : unsupported[c] ? 205 : 254;
    }
    Options reason_options = options;
    reason_options.output_base = options.output_base.string() + "_reasons";
    WriteMapFiles(reason_options, reasons, width, height, origin_x, origin_y);
  }

  // Classify, dilate obstacles, optional reachability.
  constexpr std::uint8_t kFree = 254;
  constexpr std::uint8_t kOccupied = 0;
  constexpr std::uint8_t kUnknown = 205;
  std::vector<std::uint8_t> pixels(cells, kUnknown);
  std::size_t headroom_cells = 0, slope_cells = 0, step_cells = 0;
  std::size_t unsupported_cells = 0;
  std::size_t free_cells = 0, unknown_cells = 0, observed_cells = 0;
  for (std::size_t c = 0; c < cells; ++c) {
    observed_cells += state[c] == kCellObserved ? 1 : 0;
    if (headroom_blocked[c]) {
      pixels[c] = kOccupied;
      ++headroom_cells;
    } else if (gap_blocked[c]) {
      pixels[c] = kOccupied;
      ++step_cells;
    } else if (state[c] == kCellNoGround) {
      pixels[c] = options.unknown_as_free ? kFree : kUnknown;
    } else if (slope_blocked[c]) {
      pixels[c] = kOccupied;
      ++slope_cells;
    } else if (step_blocked[c]) {
      pixels[c] = kOccupied;
      ++step_cells;
    } else if (unsupported[c] && !options.unknown_as_free) {
      pixels[c] = kUnknown;
      ++unsupported_cells;
    } else {
      pixels[c] = kFree;
    }
  }
  std::size_t dilated_cells = 0;
  if (options.dilation_cells > 0) {
    std::vector<std::uint8_t> source(pixels);
    for (std::size_t row = 0; row < height; ++row) {
      for (std::size_t col = 0; col < width; ++col) {
        if (source[row * width + col] != kOccupied) {
          continue;
        }
        for (int dy = -options.dilation_cells; dy <= options.dilation_cells; ++dy) {
          for (int dx = -options.dilation_cells; dx <= options.dilation_cells; ++dx) {
            const long nx = static_cast<long>(col) + dx;
            const long ny = static_cast<long>(row) + dy;
            if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
                ny >= static_cast<long>(height)) {
              continue;
            }
            auto &pixel = pixels[static_cast<std::size_t>(ny) * width +
                                 static_cast<std::size_t>(nx)];
            if (pixel != kOccupied) {
              pixel = kOccupied;
              ++dilated_cells;
            }
          }
        }
      }
    }
  }
  std::size_t unreachable_cells = 0;
  if (options.mark_unreachable_unknown) {
    std::vector<std::uint8_t> reachable(cells, 0);
    const long seed_col =
        static_cast<long>(std::floor((options.seed_x - origin_x) / res));
    const long seed_row =
        static_cast<long>(std::floor((options.seed_y - origin_y) / res));
    // The robot's own footprint is usually self-filtered out of the map, so
    // seed from the nearest free cell within 1 m of the requested seed.
    const long search = std::max(1L, static_cast<long>(std::lround(1.0 / res)));
    long best_d2 = std::numeric_limits<long>::max();
    std::size_t start = cells;
    for (long dy = -search; dy <= search; ++dy) {
      for (long dx = -search; dx <= search; ++dx) {
        const long nx = seed_col + dx;
        const long ny = seed_row + dy;
        const long d2 = dx * dx + dy * dy;
        if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
            ny >= static_cast<long>(height) || d2 > search * search ||
            d2 >= best_d2) {
          continue;
        }
        const auto n = static_cast<std::size_t>(ny) * width +
                       static_cast<std::size_t>(nx);
        if (pixels[n] == kFree) {
          best_d2 = d2;
          start = n;
        }
      }
    }
    if (start < cells) {
      std::queue<std::size_t> bfs;
      reachable[start] = 1;
      bfs.push(start);
      static constexpr int kDx[4] = {1, -1, 0, 0};
      static constexpr int kDy[4] = {0, 0, 1, -1};
      while (!bfs.empty()) {
        const std::size_t c = bfs.front();
        bfs.pop();
        const long cx = static_cast<long>(c % width);
        const long cy = static_cast<long>(c / width);
        for (int dir = 0; dir < 4; ++dir) {
          const long nx = cx + kDx[dir];
          const long ny = cy + kDy[dir];
          if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
              ny >= static_cast<long>(height)) {
            continue;
          }
          const auto n = static_cast<std::size_t>(ny) * width +
                         static_cast<std::size_t>(nx);
          if (pixels[n] == kFree && !reachable[n]) {
            reachable[n] = 1;
            bfs.push(n);
          }
        }
      }
    }
    for (std::size_t c = 0; c < cells; ++c) {
      if (pixels[c] == kFree && !reachable[c]) {
        pixels[c] = kUnknown;
        ++unreachable_cells;
      }
    }
  }
  std::size_t occupied_cells = 0;
  free_cells = 0;
  unknown_cells = 0;
  for (const auto pixel : pixels) {
    occupied_cells += pixel == kOccupied ? 1 : 0;
    free_cells += pixel == kFree ? 1 : 0;
    unknown_cells += pixel == kUnknown ? 1 : 0;
  }

  WriteMapFiles(options, pixels, width, height, origin_x, origin_y);
  std::cout << "Mode: traversability (2.5D elevation + headroom)\n"
            << "PCD points: " << cloud.size() << "\n"
            << "Used points: " << points.size() << " (above " << relevant_top
            << " m dropped: " << above_relevant << ")\n"
            << "Floor estimate z: " << floor_z << " m (ground <= "
            << ground_ceiling << " m)\n"
            << "Limits: slope<=" << options.max_slope_deg
            << " deg, step<=" << options.max_step_m
            << " m, headroom=(" << options.min_obstacle_height_m << ", "
            << options.robot_height_m << "] m, slope window="
            << (2 * window + 1) << "x" << (2 * window + 1) << "\n"
            << "Map: " << width << " x " << height << " @ " << res
            << " m/cell\n"
            << "Origin: [" << origin_x << ", " << origin_y << "]\n"
            << "Ground cells: observed=" << observed_cells
            << " filled=" << filled_cells << "\n"
            << "Free cells: " << free_cells << "\n"
            << "Occupied cells: " << occupied_cells
            << " (headroom=" << headroom_cells << " slope=" << slope_cells
            << " step=" << step_cells << " dilated=" << dilated_cells << ")\n"
            << "Unknown cells: " << unknown_cells
            << " (unreachable=" << unreachable_cells
            << " unsupported=" << unsupported_cells << ")\n"
            << "Bridge/ceiling-cleared points: " << bridge_cleared_points
            << "\n"
            << "Points without ground: " << ungrounded_points << "\n";
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Options options = ParseArguments(argc, argv);
    using Point = pcl::PointXYZI;
    pcl::PointCloud<Point> cloud;
    if (pcl::io::loadPCDFile<Point>(options.input.string(), cloud) != 0) {
      throw std::runtime_error("Failed to load " + options.input.string());
    }
    if (options.traversability_mode) {
      return RunTraversability(options, cloud);
    }

    std::vector<const Point *> projected_points;
    projected_points.reserve(cloud.size());
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto &point : cloud) {
      if (!pcl::isFinite(point) || point.z < options.min_z ||
          point.z > options.max_z || point.x < options.min_x ||
          point.x > options.max_x || point.y < options.min_y ||
          point.y > options.max_y) {
        continue;
      }
      projected_points.push_back(&point);
      min_x = std::min(min_x, static_cast<double>(point.x));
      min_y = std::min(min_y, static_cast<double>(point.y));
      max_x = std::max(max_x, static_cast<double>(point.x));
      max_y = std::max(max_y, static_cast<double>(point.y));
    }
    if (projected_points.empty()) {
      throw std::runtime_error("No points remain in the requested z band");
    }

    const double origin_x =
        std::floor((min_x - options.padding) / options.resolution) *
        options.resolution;
    const double origin_y =
        std::floor((min_y - options.padding) / options.resolution) *
        options.resolution;
    const auto width = static_cast<std::size_t>(
        std::ceil((max_x + options.padding - origin_x) /
                  options.resolution) +
        1.0);
    const auto height = static_cast<std::size_t>(
        std::ceil((max_y + options.padding - origin_y) /
                  options.resolution) +
        1.0);
    if (width == 0 || height == 0 || width > 32768 || height > 32768 ||
        width > std::numeric_limits<std::size_t>::max() / height) {
      throw std::runtime_error("Generated map dimensions are invalid");
    }

    std::vector<std::uint8_t> occupied(width * height, 0);
    for (const Point *point : projected_points) {
      const auto column = static_cast<long>(
          std::floor((point->x - origin_x) / options.resolution));
      const auto row = static_cast<long>(
          std::floor((point->y - origin_y) / options.resolution));
      for (int dy = -options.dilation_cells;
           dy <= options.dilation_cells; ++dy) {
        for (int dx = -options.dilation_cells;
             dx <= options.dilation_cells; ++dx) {
          const long candidate_x = column + dx;
          const long candidate_y = row + dy;
          if (candidate_x >= 0 && candidate_y >= 0 &&
              candidate_x < static_cast<long>(width) &&
              candidate_y < static_cast<long>(height)) {
            occupied[static_cast<std::size_t>(candidate_y) * width +
                     static_cast<std::size_t>(candidate_x)] = 1;
          }
        }
      }
    }

    std::filesystem::path pgm_path = options.output_base;
    pgm_path.replace_extension(".pgm");
    std::filesystem::path yaml_path = options.output_base;
    yaml_path.replace_extension(".yaml");
    if (!pgm_path.parent_path().empty()) {
      std::filesystem::create_directories(pgm_path.parent_path());
    }

    std::vector<std::uint8_t> reachable;
    if (options.mark_unreachable_unknown) {
      reachable.assign(width * height, 0);
      const long seed_col = static_cast<long>(
          std::floor((options.seed_x - origin_x) / options.resolution));
      const long seed_row = static_cast<long>(
          std::floor((options.seed_y - origin_y) / options.resolution));
      if (seed_col >= 0 && seed_row >= 0 &&
          seed_col < static_cast<long>(width) &&
          seed_row < static_cast<long>(height)) {
        std::queue<std::pair<std::size_t, std::size_t>> bfs;
        const auto start_idx =
            static_cast<std::size_t>(seed_row) * width +
            static_cast<std::size_t>(seed_col);
        if (!occupied[start_idx]) {
          reachable[start_idx] = 1;
          bfs.push({static_cast<std::size_t>(seed_col),
                    static_cast<std::size_t>(seed_row)});
        }
        static constexpr int kDx[4] = {1, -1, 0, 0};
        static constexpr int kDy[4] = {0, 0, 1, -1};
        while (!bfs.empty()) {
          const auto [cx, cy] = bfs.front();
          bfs.pop();
          for (int dir = 0; dir < 4; ++dir) {
            const long nx = static_cast<long>(cx) + kDx[dir];
            const long ny = static_cast<long>(cy) + kDy[dir];
            if (nx < 0 || ny < 0 || nx >= static_cast<long>(width) ||
                ny >= static_cast<long>(height)) {
              continue;
            }
            const auto nidx =
                static_cast<std::size_t>(ny) * width +
                static_cast<std::size_t>(nx);
            if (!occupied[nidx] && !reachable[nidx]) {
              reachable[nidx] = 1;
              bfs.push({static_cast<std::size_t>(nx),
                        static_cast<std::size_t>(ny)});
            }
          }
        }
      }
    }

    std::ofstream pgm(pgm_path, std::ios::binary);
    if (!pgm) {
      throw std::runtime_error("Failed to create " + pgm_path.string());
    }
    pgm << "P5\n" << width << " " << height << "\n255\n";
    for (std::size_t image_row = 0; image_row < height; ++image_row) {
      const std::size_t grid_row = height - 1 - image_row;
      for (std::size_t column = 0; column < width; ++column) {
        const std::size_t idx = grid_row * width + column;
        std::uint8_t pixel = 254;
        if (occupied[idx]) {
          pixel = 0;
        } else if (options.mark_unreachable_unknown && !reachable[idx]) {
          pixel = 205;
        }
        pgm.write(reinterpret_cast<const char *>(&pixel), 1);
      }
    }
    pgm.close();

    std::ofstream yaml(yaml_path);
    if (!yaml) {
      throw std::runtime_error("Failed to create " + yaml_path.string());
    }
    yaml << "image: " << pgm_path.filename().string() << "\n"
         << "mode: trinary\n"
         << "resolution: " << std::fixed << std::setprecision(6)
         << options.resolution << "\n"
         << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.25\n";

    std::cout << "PCD points: " << cloud.size() << "\n"
              << "Projected points: " << projected_points.size() << "\n"
              << "Z band: " << options.min_z << " .. " << options.max_z
              << " m\n"
              << "Map: " << width << " x " << height << " @ "
              << options.resolution << " m/cell\n"
              << "Origin: [" << origin_x << ", " << origin_y << "]\n"
              << "Wrote: " << pgm_path << "\n"
              << "Wrote: " << yaml_path << "\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "pcd_to_pgm: " << error.what() << "\n";
    PrintUsage(argv[0]);
    return 1;
  }
}
