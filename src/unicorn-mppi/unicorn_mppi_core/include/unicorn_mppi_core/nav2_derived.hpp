// The parts of this package derived from Nav2's nav2_mppi_controller.
//
// Source: https://github.com/ros-navigation/navigation2, tag 1.3.11, commit
// 6e0958affab9bc6c2367aa68c3bead164c2bc697, files
// nav2_mppi_controller/src/optimizer.cpp (Optimizer::updateControlSequence,
// Optimizer::fallback) and include/nav2_mppi_controller/tools/utils.hpp
// (savitskyGolayFilter).
//
// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
// Copyright (c) 2023 Open Navigation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License"); you may not use
// this file except in compliance with the License. You may obtain a copy of the
// License at http://www.apache.org/licenses/LICENSE-2.0 (LICENSE.Apache-2.0 here).
// (The package-level LICENSE.md of nav2_mppi_controller says MIT; the source
// files carry the Apache-2.0 header, which is followed here.)
//
// CHANGES from the originals: rewritten without xtensor on plain float arrays;
// two control channels (steering angle, speed) instead of (vx, vy, wz); the
// information-theoretic term and the softmax weighting are separate functions and
// the effective sample size is returned; the Savitzky-Golay filter works on one
// channel with its own 4-sample history; the fallback is a small counter without
// exceptions.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace unicorn_mppi
{
namespace nav2_derived
{

inline void addInformationCost(
  float gamma, float sigma, const std::vector<float> & nominal,
  const std::vector<float> & samples, std::vector<float> & cost)
{
  const int batch = static_cast<int>(cost.size());
  const int horizon = static_cast<int>(nominal.size());
  const float scale = gamma / (sigma * sigma);
  for (int j = 0; j < horizon; ++j) {
    const float u = nominal[j];
    const float * v = &samples[static_cast<size_t>(j) * batch];
    for (int k = 0; k < batch; ++k) {cost[k] += scale * u * (v[k] - u);}
  }
}

inline float softmaxWeights(
  const std::vector<float> & cost, float lambda, std::vector<float> & weights)
{
  const float lowest = *std::min_element(cost.begin(), cost.end());
  weights.resize(cost.size());
  double sum = 0.0;
  for (size_t k = 0; k < cost.size(); ++k) {
    weights[k] = std::exp(-(cost[k] - lowest) / lambda);
    sum += weights[k];
  }
  double squares = 0.0;
  for (float & w : weights) {
    w = static_cast<float>(w / sum);
    squares += static_cast<double>(w) * w;
  }
  return static_cast<float>(1.0 / squares);
}

inline void savitzkyGolay(std::vector<float> & sequence, const std::array<float, 4> & history)
{
  static constexpr float kCoefficients[9] = {-21, 14, 39, 54, 59, 54, 39, 14, -21};
  const int last = static_cast<int>(sequence.size()) - 1;
  if (last < 20) {return;}
  const std::vector<float> input = sequence;
  auto at = [&](int i) {return i < 0 ? history[static_cast<size_t>(4 + i)] : input[std::min(i, last)];};
  for (int i = 0; i < last; ++i) {
    float value = 0.0f;
    for (int c = 0; c < 9; ++c) {value += kCoefficients[c] * at(i + c - 4);}
    sequence[i] = value / 231.0f;
  }
}

class Fallback
{
public:
  bool retry(bool failed, int limit)
  {
    if (!failed) {count_ = 0; return false;}
    if (++count_ > limit) {count_ = 0; return false;}
    return true;
  }

private:
  int count_{0};
};

}  // namespace nav2_derived
}  // namespace unicorn_mppi
