#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "unicorn_mppi_core/track.hpp"
#include "unicorn_mppi_core/types.hpp"

namespace unicorn_mppi
{

struct Rollouts
{
  int batch{0}, horizon{0};
  std::vector<float> x, y, yaw, vx, vy;
  std::vector<float> s, d, epsi;
  std::vector<float> progress;
  std::vector<int32_t> index;
  std::vector<float> steer_cmd, speed_cmd;
  void resize(int batch_size, int steps);
  size_t at(int j, int k) const {return static_cast<size_t>(j) * batch + k;}
};

struct CriticData
{
  const Config & config;
  const Rollouts & rollouts;
  const Track & track;
  const Environment & environment;
  Command previous;
  float start_x{0.0f}, start_y{0.0f}, start_yaw{0.0f};
  Frenet start{};
  const float * lane;
  float * cost;             ///< [batch], add to it
  int32_t * first_hit;      ///< [batch], first step with a collision, else horizon
};

void buildLaneReference(
  const Config & config, const Track & track, const Environment & environment,
  const Frenet & start, std::vector<float> & lane, int * opponent_side = nullptr);

class Critic
{
public:
  virtual ~Critic() = default;
  virtual const char * name() const = 0;
  virtual void score(CriticData & data, int begin, int end) const = 0;
};

std::unique_ptr<Critic> makeProgressCritic();
std::unique_ptr<Critic> makeBoundaryCritic();
std::unique_ptr<Critic> makeObstacleCritic();
std::unique_ptr<Critic> makeOpponentCritic();
std::unique_ptr<Critic> makeLineCritic();
std::unique_ptr<Critic> makeControlRateCritic();
std::unique_ptr<Critic> makeSlipCritic();
std::vector<std::unique_ptr<Critic>> makeDefaultCritics();

}  // namespace unicorn_mppi
