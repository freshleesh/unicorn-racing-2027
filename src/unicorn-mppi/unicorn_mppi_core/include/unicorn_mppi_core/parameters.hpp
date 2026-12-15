#pragma once
#include <string>
#include "unicorn_mppi_core/prediction.hpp"
#include "unicorn_mppi_core/types.hpp"

namespace unicorn_mppi
{

template<class ConfigT, class F>
void forEachParameter(ConfigT & c, F f)
{
  f("batch", c.batch); f("horizon", c.horizon); f("dt", c.dt); f("substeps", c.substeps);
  f("threads", c.threads); f("sigma_steer", c.sigma_steer); f("sigma_speed", c.sigma_speed); f("sigma_low_speed", c.sigma_low_speed);
  f("sigma_low_speed_max", c.sigma_low_speed_max);
  f("noise_correlation", c.noise_correlation); f("lambda", c.lambda);
  f("adapt_lambda", c.adapt_lambda); f("lambda_min", c.lambda_min);
  f("lambda_max", c.lambda_max); f("ess_low", c.ess_low); f("ess_high", c.ess_high);
  f("gamma", c.gamma); f("speed_min", c.speed_min); f("speed_max", c.speed_max);
  f("steer_limit", c.steer_limit); f("retry_limit", c.retry_limit);
  f("fail_steps", c.fail_steps); f("keep_plan", c.keep_plan); f("retry_noise", c.retry_noise);
  f("hold_time", c.hold_time); f("fail_decel", c.fail_decel);
  f("speed_slew_up", c.speed_slew_up); f("speed_slew_down", c.speed_slew_down); f("reference_speed_scale", c.reference_speed_scale);
  f("seed", c.seed);
  auto & w = c.weights;
  f("progress", w.progress); f("terminal_speed", w.terminal_speed); f("boundary", w.boundary);
  f("boundary_margin", w.boundary_margin); f("collision_tolerance", w.collision_tolerance);
  f("collision", w.collision); f("collision_step", w.collision_step); f("collision_depth", w.collision_depth);
  f("obstacle", w.obstacle); f("obstacle_decay", w.obstacle_decay);
  f("obstacle_range", w.obstacle_range); f("opponent", w.opponent); f("line", w.line); f("pass_speed_ratio", w.pass_speed_ratio); f("pass_range", w.pass_range);
  f("pass_tail", w.pass_tail); f("pass_clear", w.pass_clear); f("heading", w.heading);
  f("heading_free", w.heading_free); f("lane_margin", w.lane_margin);
  f("lane_lead", w.lane_lead); f("lane_hold", w.lane_hold);
  f("overspeed", w.overspeed); f("steer_rate", w.steer_rate); f("speed_rate", w.speed_rate);
  f("slip", w.slip); f("slip_limit", w.slip_limit);
  f("circle_radius", c.footprint.circle_radius);
}

template<class PredictionT, class F>
void forEachPredictionParameter(PredictionT & p, F f)
{
  f("max_gp_age", p.max_gp_age); f("max_gp_jump", p.max_gp_jump);
  f("max_track_age", p.max_track_age); f("opponent_half_length", p.half_length);
  f("opponent_half_width", p.half_width); f("length_growth", p.length_growth);
  f("width_growth", p.width_growth); f("fallback_growth_scale", p.fallback_growth_scale);
  f("fallback_d_tau", p.fallback_d_tau); f("duplicate_radius", p.duplicate_radius);
  f("duplicate_min_speed", p.duplicate_min_speed);
  f("memory_speed_gain", p.memory_speed_gain); f("memory_max_jump", p.memory_max_jump);
  f("stale_after", p.stale_after);
}

template<class FilterT, class F>
void forEachFilterParameter(FilterT & c, F f)
{
  f("wall_margin", c.wall_margin); f("match_radius", c.match_radius);
  f("confirm_hits", c.confirm_hits); f("confirm_window", c.confirm_window);
  f("time_to_live", c.time_to_live); f("inflate", c.inflate);
  f("min_size", c.min_size); f("max_size", c.max_size);
}

inline bool setParameter(Config & config, const std::string & name, double value)
{
  bool found = false;
  forEachParameter(
    config, [&](const char * key, auto & member) {
      if (name == key) {member = static_cast<std::decay_t<decltype(member)>>(value); found = true;}
    });
  return found;
}

inline bool setParameter(PredictionConfig & config, const std::string & name, double value)
{
  bool found = false;
  forEachPredictionParameter(
    config, [&](const char * key, auto & member) {
      if (name == key) {member = static_cast<std::decay_t<decltype(member)>>(value); found = true;}
    });
  return found;
}

}  // namespace unicorn_mppi
