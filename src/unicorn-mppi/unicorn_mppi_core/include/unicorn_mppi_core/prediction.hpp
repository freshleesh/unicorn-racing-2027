// Inputs the critics need but perception does not provide directly: the opponent
// over the horizon (GP prediction, or a fallback), and a filtered list of static
// obstacles.
#pragma once
#include <vector>
#include "unicorn_mppi_core/track.hpp"
#include "unicorn_mppi_core/types.hpp"

namespace unicorn_mppi
{

struct TrackedOpponent
{
  bool valid{false};
  float s{0.0f}, d{0.0f}, vs{0.0f};
  float age{0.0f};
};

struct GpPrediction
{
  bool valid{false};
  std::vector<float> s, d;
  float dt{0.02f};
  float age{0.0f};
};

struct PredictionConfig
{
  float max_gp_age{0.3f};          ///< [s] older GP output is ignored
  float max_gp_jump{1.5f};         ///< [m] GP start must be this close to the track
  /// [s] a lost opponent is remembered this long (OpponentMemory): the tracker
  /// drops it for a moment right beside the car
  float max_track_age{1.0f};
  float memory_speed_gain{0.15f};  ///< per frame: low-pass on the tracked speed
  float memory_max_jump{2.0f};     ///< [m] further from the expectation: another car
  /// [s] observation age that starts growing the ellipse; also how long something
  /// slower than duplicate_min_speed is remembered
  float stale_after{0.1f};
  float half_length{0.65f}, half_width{0.32f};
  float length_growth{0.1f}, width_growth{0.05f};  ///< [m/s] uncertainty growth
  float fallback_growth_scale{2.0f};
  float fallback_d_tau{3.0f};      ///< [s] fallback: the offset decays to the line
  float duplicate_radius{0.5f};    ///< [m] static obstacle this close = the opponent ...
  float duplicate_min_speed{0.5f}; ///< [m/s] ... only if the opponent really moves
};

class OpponentMemory
{
public:
  explicit OpponentMemory(const PredictionConfig & config = PredictionConfig{})
  : config_(config) {}
  /// One tracked frame stamped `stamp` [s]; frames older than the last are ignored.
  void observe(double stamp, float s, float d, float vs, const Track & track);
  TrackedOpponent at(double time) const;

private:
  PredictionConfig config_;
  bool seen_{false};
  double stamp_{0.0};
  float s_{0.0f}, d_{0.0f}, vs_{0.0f};
};

enum class PredictionSource {kNone, kGp, kFallback};

PredictionSource predictOpponent(
  const PredictionConfig & config, const Track & track, int horizon, float dt,
  const TrackedOpponent & tracked, const GpPrediction & gp, OpponentPrediction & out);

void removeOpponentDuplicates(
  const PredictionConfig & config, const Track & track, const TrackedOpponent & tracked,
  const OpponentPrediction & opponent, std::vector<CircleObstacle> & obstacles);

struct DetectedObstacle
{
  float x{0.0f}, y{0.0f}, size{0.2f};
};

struct FilterConfig
{
  float wall_margin{0.10f};     ///< [m] centre must be this far inside the bounds
  float match_radius{0.40f};    ///< [m]
  int confirm_hits{5};
  float confirm_window{1.0f};   ///< ... within this time [s]
  float time_to_live{3.0f};     ///< [s] kept after the last detection
  float inflate{0.05f};         ///< [m] added to size / 2
  float min_size{0.10f}, max_size{0.45f};
};

class StaticObstacleFilter
{
public:
  explicit StaticObstacleFilter(const FilterConfig & config = FilterConfig{})
  : config_(config) {}
  /// One perception frame at time `t` [s]. `track_hint` is not needed: each
  /// detection is projected globally.
  void update(double t, const std::vector<DetectedObstacle> & detections, const Track & track);
  std::vector<CircleObstacle> confirmed(double t) const;
  void clear() {items_.clear();}

private:
  struct Item
  {
    float x, y, size;
    std::vector<double> hits;
    double last_seen{0.0};
    bool confirmed{false};
  };
  FilterConfig config_;
  std::vector<Item> items_;
};

}  // namespace unicorn_mppi
