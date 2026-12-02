#include "unicorn_state_estimation/history.hpp"

#include <algorithm>

namespace unicorn_se
{

Snapshot Estimator::start() const
{
  Snapshot s;
  s.x[kBg] = bg0_;
  s.x[kBax] = bax0_;
  s.x[kBay] = bay0_;
  s.t = -1e18;
  return s;
}

void Estimator::setInitialBiases(double gyro, double ax, double ay)
{
  bg0_ = gyro;
  bax0_ = ax;
  bay0_ = ay;
}

const Snapshot & Estimator::latest() const
{
  return entries_.empty() ? empty_ : entries_.back().after;
}

Snapshot Estimator::at(double t) const
{
  Snapshot s = latest();
  if (s.initialised && t > s.t) {predict(settings_, s, t);}
  return s;
}

bool Estimator::deadReckoning(double t) const
{
  return initialised() && t - latest().last_pose_accepted > settings_.dropout_time;
}

void Estimator::count(PoseResult r)
{
  if (r == PoseResult::kAccepted) {++stats_.pose_accepted;}
  if (r == PoseResult::kRejected) {++stats_.pose_rejected;}
  if (r == PoseResult::kRelocalised) {++stats_.relocalisations;}
}

bool Estimator::add(const Measurement & z)
{
  ++stats_.received;
  auto where = std::upper_bound(
    entries_.begin(), entries_.end(), z.t,
    [](double t, const Entry & e) {return t < e.z.t;});
  if (!entries_.empty() && where == entries_.begin()) {
    ++stats_.too_old;
    return false;
  }
  const bool late = where != entries_.end();
  size_t i = static_cast<size_t>(where - entries_.begin());
  entries_.insert(where, Entry{z, Snapshot{}, PoseResult::kNone});
  if (late) {
    ++stats_.late;
    const int depth = static_cast<int>(entries_.size() - 1 - i);
    stats_.replayed += depth;
    stats_.max_depth = std::max(stats_.max_depth, depth);
  }
  Snapshot snap = i == 0 ? start() : entries_[i - 1].after;
  for (; i < entries_.size(); ++i) {
    entries_[i].pose = step(settings_, snap, entries_[i].z).pose;
    entries_[i].after = snap;
  }
  while (entries_.size() > 2 && entries_[1].z.t < entries_.back().z.t - settings_.history) {
    count(entries_.front().pose);
    entries_.pop_front();
  }
  return true;
}

HistoryStats Estimator::statsNow() const
{
  HistoryStats s = stats_;
  for (const Entry & e : entries_) {
    if (e.pose == PoseResult::kAccepted) {++s.pose_accepted;}
    if (e.pose == PoseResult::kRejected) {++s.pose_rejected;}
    if (e.pose == PoseResult::kRelocalised) {++s.relocalisations;}
  }
  return s;
}

}  // namespace unicorn_se
