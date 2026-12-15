#pragma once
#include <array>
#include <memory>
#include <random>
#include <vector>
#include "unicorn_mppi_core/critics.hpp"
#include "unicorn_mppi_core/nav2_derived.hpp"
#include "unicorn_mppi_core/track.hpp"
#include "unicorn_mppi_core/types.hpp"
#include "vehicle_dynamics/rollout.hpp"

namespace unicorn_mppi
{

void shiftSequence(std::vector<float> & sequence, float steps);

class Mppi
{
public:
  Mppi(
    const Config & config, const vehicle_dynamics::RolloutParamsF & params,
    std::shared_ptr<const Track> track);

  void setTrack(std::shared_ptr<const Track> track) {track_ = std::move(track);}
  void setParams(const vehicle_dynamics::RolloutParamsF & params) {params_ = params;}
  Config & config() {return config_;}
  const Config & config() const {return config_;}

  void reset(float speed);
  void shift(float elapsed);

  int delaySubsteps() const;
  float substep() const {return config_.dt / config_.substeps;}

  Solution solve(
    const vehicle_dynamics::RolloutStateF & start, int track_index,
    const std::vector<float> & steer_history, const Command & previous,
    const Environment & environment);

  const std::vector<float> & nominalSteer() const {return steer_;}
  const std::vector<float> & nominalSpeed() const {return speed_;}
  const Rollouts & rollouts() const {return rollouts_;}
  const std::vector<float> & weights() const {return weights_;}
  const std::vector<float> & costs() const {return cost_;}

private:
  void sample();
  Solution failedCycle(const vehicle_dynamics::RolloutStateF & start, const Command & previous, Solution out);
  void evaluate(
    const vehicle_dynamics::RolloutStateF & start, int track_index,
    const std::vector<float> & steer_history, const Command & previous,
    const Environment & environment);
  void rolloutBlock(
    const vehicle_dynamics::RolloutStateF & start, int track_index,
    const std::vector<float> & steer_history, int begin, int end);
  void describeSolution(
    const vehicle_dynamics::RolloutStateF & start,
    const std::vector<float> & steer_history, Solution & out) const;

  Config config_;
  vehicle_dynamics::RolloutParamsF params_;
  std::shared_ptr<const Track> track_;
  std::vector<std::unique_ptr<Critic>> critics_;

  std::vector<float> steer_, speed_;           // nominal sequence [horizon]
  std::array<float, 4> steer_past_{}, speed_past_{};
  Rollouts rollouts_;
  int opponent_side_{0};
  float steer_sigma_{0.0f};  ///< this cycle's steering noise [rad]
  float speed_sigma_{0.0f};  ///< this cycle's speed noise [m/s]
  int failures_{0};
  float held_{0.0f}, last_elapsed_{0.02f};
  std::vector<float> cost_, weights_, term_costs_, lane_;
  std::vector<int32_t> first_hit_;
  std::vector<float> noise_pool_;
  std::mt19937_64 rng_;
  nav2_derived::Fallback fallback_;
  float lambda_;
};

}  // namespace unicorn_mppi
