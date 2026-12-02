#pragma once
#include <deque>
#include "unicorn_state_estimation/filter.hpp"

namespace unicorn_se
{

struct HistoryStats
{
  uint64_t received{0};
  uint64_t late{0};
  uint64_t too_old{0};
  uint64_t replayed{0};     ///< steps run again because of late ones
  int max_depth{0};
  uint64_t pose_accepted{0}, pose_rejected{0}, relocalisations{0};
};

class Estimator
{
public:
  explicit Estimator(const Settings & settings) : settings_(settings) {}

  bool add(const Measurement & z);

  const Snapshot & latest() const;
  /// The newest snapshot predicted to `t` (not stored). t <= latest().t returns latest.
  Snapshot at(double t) const;

  bool initialised() const {return !entries_.empty() && latest().initialised;}
  bool deadReckoning(double t) const;

  const Settings & settings() const {return settings_;}
  Settings & settings() {return settings_;}
  HistoryStats stats() const {return statsNow();}
  size_t size() const {return entries_.size();}
  void setInitialBiases(double gyro, double ax, double ay);

private:
  struct Entry
  {
    Measurement z;
    Snapshot after;
    PoseResult pose{PoseResult::kNone};
  };
  Snapshot start() const;
  void count(PoseResult r);
  HistoryStats statsNow() const;

  Settings settings_;
  std::deque<Entry> entries_;
  Snapshot empty_;
  double bg0_{0.0}, bax0_{0.0}, bay0_{0.0};
  HistoryStats stats_;
};

}  // namespace unicorn_se
