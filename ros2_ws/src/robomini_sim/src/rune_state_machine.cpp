#include "robomini_sim/rune_state_machine.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "robomini_sim/json_codec.hpp"

namespace robomini_sim
{
namespace
{
constexpr int kRuneTargets = 5;
constexpr int kOverQuotaPenalty = 20;

int mode_index(const std::string & mode)
{
  if (mode == kFixed) {return 0;}
  if (mode == kRandomFixed) {return 1;}
  if (mode == kSmall) {return 2;}
  if (mode == kBig) {return 3;}
  throw std::runtime_error("invalid rune mode: " + mode);
}

bool valid_mode(const std::string & mode)
{
  return mode == kFixed || mode == kRandomFixed || mode == kSmall || mode == kBig;
}
}  // namespace

RuneStateMachine::RuneStateMachine(
  std::array<double, 5> target_base_angles,
  std::string mode_control,
  std::string mode_ammo,
  int quota,
  bool auto_advance_value,
  double switch_interval_value,
  std::optional<double> big_a,
  std::optional<double> big_omega)
: control_mode(std::move(mode_control)),
  ammo_mode(std::move(mode_ammo)),
  ammo_quota(quota),
  auto_advance(auto_advance_value),
  switch_interval(switch_interval_value),
  base_angles_(target_base_angles),
  fixed_big_a_(big_a),
  fixed_big_omega_(big_omega)
{
  if (control_mode != "auto" && control_mode != "manual") {
    throw std::runtime_error("control_mode must be auto or manual");
  }
  if (ammo_mode != "unlimited" && ammo_mode != "counting") {
    throw std::runtime_error("ammo_mode must be unlimited or counting");
  }
  reset(0.0);
}

int RuneStateMachine::score() const
{
  return points - penalty;
}

void RuneStateMachine::reset(double now)
{
  now_ = now;
  mode = kFixed;
  round = 0;
  target_states.fill(kTargetOff);
  stage_hits = 0;
  points = 0;
  penalty = 0;
  mode_hits.fill(0);
  balls_fired = 0;
  hub_angle = 0.0;
  speed = 0.0;
  a.reset();
  omega.reset();
  stage_completed = false;
  finished = false;
  mode_started_at = now;
  pending.reset();
  pick_pending(now);
}

void RuneStateMachine::pick_pending(double now, std::optional<int> exclude)
{
  std::vector<int> candidates;
  for (int i = 0; i < kRuneTargets; ++i) {
    if (target_states[i] == kTargetOff && (!exclude || i != *exclude)) {
      candidates.push_back(i);
    }
  }
  if (candidates.empty()) {
    pending.reset();
    return;
  }
  std::uniform_int_distribution<std::size_t> pick(0, candidates.size() - 1);
  const int chosen = candidates[pick(rng_)];
  target_states[chosen] = kTargetPending;
  pending = chosen;
  pending_since_ = now;
}

TickResult RuneStateMachine::tick(double now)
{
  now_ = now;
  TickResult result;
  const bool switching =
    (mode == kRandomFixed || mode == kSmall || mode == kBig) &&
    pending && !stage_completed && now - pending_since_ >= switch_interval;
  if (!switching) {
    return result;
  }
  result.old_pending = pending;
  target_states[*pending] = kTargetOff;
  pending.reset();
  pick_pending(now, result.old_pending);
  result.new_pending = pending;
  result.switched = true;
  return result;
}

ShotResult RuneStateMachine::on_shot(double now)
{
  now_ = now;
  ++balls_fired;
  ShotResult result;
  result.shots_fired = balls_fired;
  result.legal = !(ammo_mode == "counting" && balls_fired > ammo_quota);
  if (!result.legal) {
    result.over_quota = true;
    result.penalty_added = kOverQuotaPenalty;
    penalty += kOverQuotaPenalty;
  }
  return result;
}

int RuneStateMachine::points_per_hit() const
{
  static const std::array<std::pair<int, int>, 4> table{{
    {15, 30}, {20, 40}, {25, 50}, {30, 60}}};
  const auto & value = table[static_cast<std::size_t>(mode_index(mode))];
  return control_mode == "manual" ? value.first : value.second;
}

HitResult RuneStateMachine::on_hit(int target, double now)
{
  now_ = now;
  HitResult result;
  result.target = target;
  const bool in_range = target >= 0 && target < kRuneTargets;
  result.was_pending = in_range && pending && *pending == target &&
    target_states[target] == kTargetPending;
  if (!in_range) {
    result.reason = "out_of_range";
  } else if (!pending) {
    result.reason = "not_accepting";
  } else if (!result.was_pending) {
    result.reason = target_states[target] == kTargetActive ? "already_active" : "not_pending";
  } else {
    result.valid = true;
    result.reason = "valid";
    result.score = points_per_hit();
    target_states[target] = kTargetActive;
    points += result.score;
    ++mode_hits[static_cast<std::size_t>(mode_index(mode))];
    ++stage_hits;
    pending.reset();
  }
  if (!result.valid) {
    return result;
  }

  result.stage_completed = stage_hits >= kRuneTargets;
  if (result.stage_completed) {
    stage_completed = true;
    if (auto_advance) {
      if (mode == kBig) {
        finished = true;
        pending.reset();
      } else {
        advance(std::nullopt, std::nullopt, std::nullopt, now_, "auto");
        result.advanced = true;
      }
    }
  } else {
    pick_pending(now_);
  }
  return result;
}

double RuneStateMachine::resolve_big_a(std::optional<double> value)
{
  if (value && *value > 0.0) {
    if (*value < 0.780 || *value > 1.045) {
      throw std::runtime_error("big a outside [0.780, 1.045]");
    }
    return *value;
  }
  if (fixed_big_a_) {
    return *fixed_big_a_;
  }
  return std::uniform_real_distribution<double>(0.780, 1.045)(rng_);
}

double RuneStateMachine::resolve_big_omega(std::optional<double> value)
{
  if (value && *value > 0.0) {
    if (*value < 1.884 || *value > 2.000) {
      throw std::runtime_error("big omega outside [1.884, 2.000]");
    }
    return *value;
  }
  if (fixed_big_omega_) {
    return *fixed_big_omega_;
  }
  return std::uniform_real_distribution<double>(1.884, 2.000)(rng_);
}

AdvanceResult RuneStateMachine::advance(
  std::optional<std::string> requested_mode,
  std::optional<double> next_a,
  std::optional<double> next_omega,
  double now,
  const std::string & reason)
{
  if (now < 0.0) {
    now = now_;
  }
  AdvanceResult result;
  result.prev_mode = mode;
  result.reason = reason;
  if (!requested_mode && mode == kBig) {
    finished = true;
    pending.reset();
    result.new_mode = kBig;
    result.round = round;
    result.a = a;
    result.omega = omega;
    result.t0 = mode_started_at;
    result.reason = "finished";
    return result;
  }
  std::string next_mode;
  if (requested_mode) {
    next_mode = *requested_mode;
  } else if (mode == kFixed) {
    next_mode = kRandomFixed;
  } else if (mode == kRandomFixed) {
    next_mode = kSmall;
  } else if (mode == kSmall) {
    next_mode = kBig;
  } else {
    next_mode = kSmall;
  }
  if (!valid_mode(next_mode)) {
    throw std::runtime_error("invalid rune mode: " + next_mode);
  }

  std::optional<double> generated_a;
  std::optional<double> generated_omega;
  if (next_mode == kBig) {
    generated_a = resolve_big_a(next_a);
    generated_omega = resolve_big_omega(next_omega);
  }
  round = (next_mode == kSmall || next_mode == kBig) ? round + 1 : 0;
  mode = next_mode;
  finished = false;
  a = generated_a;
  omega = generated_omega;
  target_states.fill(kTargetOff);
  stage_hits = 0;
  stage_completed = false;
  mode_started_at = now;
  now_ = now;
  pending.reset();
  pick_pending(now);

  result.new_mode = mode;
  result.round = round;
  result.a = a;
  result.omega = omega;
  result.t0 = mode_started_at;
  return result;
}

AdvanceResult RuneStateMachine::set_mode(
  const std::string & requested_mode,
  std::optional<double> next_a,
  std::optional<double> next_omega,
  double now)
{
  return advance(requested_mode, next_a, next_omega, now, "set_mode");
}

}  // namespace robomini_sim
