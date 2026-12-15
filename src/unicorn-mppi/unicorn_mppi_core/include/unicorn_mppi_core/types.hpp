#pragma once
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace unicorn_mppi
{

struct Command
{
  float steer{0.0f};  ///< [rad], + left
  float speed{0.0f};  ///< [m/s]
};

struct CircleObstacle
{
  float x{0.0f}, y{0.0f}, radius{0.2f};
};

struct OpponentPrediction
{
  bool valid{false};
  std::vector<float> s, d, half_length, half_width;
};

struct Environment
{
  std::vector<CircleObstacle> obstacles;
  OpponentPrediction opponent;
};

struct Footprint
{
  float front{0.284f};
  float rear{-0.296f};
  float half_width{0.1216f};
  float circle_offsets[3]{-0.191f, -0.006f, 0.179f};
  float circle_radius{0.14f};
};

struct Weights
{
  float progress{10.0f};
  float terminal_speed{5.0f};     ///< per (m/s)^2 above the reference speed at the end
  float boundary{2000.0f};
  float boundary_margin{0.10f};   ///< [m] soft margin between a corner and the bound
  float collision_tolerance{0.02f};  ///< [m] beyond the start's own violation
  float collision{1000.0f};
  float collision_step{100.0f};
  float collision_depth{0.05f};   ///< [m]
  float obstacle{2.0f};
  float obstacle_decay{0.15f};
  float obstacle_range{0.5f};     ///< [m] no soft cost beyond this clearance
  float lane_margin{0.10f};       ///< [m] room beside an obstacle in the lane reference
  float lane_lead{4.0f};
  float lane_hold{1.0f};
  /// The same lane for an opponent ahead that is slower than pass_speed_ratio times
  /// the profile there: without it the car follows for ever.
  float pass_speed_ratio{0.85f};
  float pass_range{6.0f};         ///< [m] gap ahead from which the lane moves
  float pass_clear{1.2f};
  float pass_tail{2.0f};          ///< [m] the lane stays this far past the prediction
  float heading{5.0f};
  float heading_free{0.35f};      ///< [rad] racing and avoidance stay below this
  float opponent{2.0f};
  float line{2.0f};
  float overspeed{0.5f};          ///< per (m/s)^2 above the reference speed, per step
  float steer_rate{0.01f};        ///< per (rad/s)^2 of the steering command, per step
  float speed_rate{0.0002f};      ///< per (m/s^2)^2 of the speed command, per step
  float slip{500.0f};             ///< per rad^2 of |beta| above slip_limit, per step
  float slip_limit{0.15f};        ///< [rad]
};

struct Config
{
  int batch{1000};
  int horizon{40};
  float dt{0.04f};
  int substeps{4};
  int threads{2};
  float sigma_steer{0.05f};
  float sigma_speed{0.8f};
  float sigma_low_speed{2.0f};
  float sigma_low_speed_max{3.0f};
  float noise_correlation{0.8f};
  float lambda{5.0f};
  bool adapt_lambda{true};
  float lambda_min{0.5f}, lambda_max{50.0f};
  float ess_low{0.02f}, ess_high{0.08f};
  float gamma{0.015f};
  float speed_min{0.0f}, speed_max{10.0f};
  float steer_limit{0.4189f};
  int retry_limit{1};
  int fail_steps{15};
  /// A retried or failed cycle keeps the plan; false is the old behaviour (reset to half speed, then zero).
  bool keep_plan{true};
  float retry_noise{2.0f};        ///< noise scale of a retry
  float hold_time{0.25f};         ///< [s] a failed cycle follows the last plan this long
  float fail_decel{2.0f};         ///< [m/s^2] speed command ramp after hold_time
  float speed_slew_up{3.0f};      ///< [m/s^2] limit on how fast the speed command may rise (CAR accel_limit); 0 = off
  float speed_slew_down{6.0f};    ///< [m/s^2] ... and fall, below the car's own brake limit; 0 = off
  float reference_speed_scale{1.0f};
  uint64_t seed{1};
  Weights weights;
  Footprint footprint;
};

enum class Status : uint8_t {kOk, kHold, kDecel};

struct Solution
{
  Command command;
  bool valid{false};           ///< false: no command to drive on
  bool fresh{false};           ///< the command is this cycle's solution (false: hold or decel)
  Status status{Status::kOk};
  float held{0.0f};            ///< [s] since the first failed cycle
  int failures{0};             ///< consecutive failed cycles
  float ess_ratio{0.0f};
  float lambda{0.0f};
  float collided_ratio{0.0f};
  int retries{0};
  float best_cost{0.0f};
  std::vector<std::pair<std::string, float>> term_costs;
  /// rollout of the chosen command sequence (CoG), one point per horizon step
  std::vector<float> x, y, yaw, speed, beta;
};

}  // namespace unicorn_mppi
