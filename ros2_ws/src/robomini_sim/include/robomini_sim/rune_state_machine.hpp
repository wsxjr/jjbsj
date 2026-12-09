#ifndef ROBOMINI_SIM__RUNE_STATE_MACHINE_HPP_
#define ROBOMINI_SIM__RUNE_STATE_MACHINE_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <random>
#include <string>

namespace robomini_sim
{

constexpr const char * kFixed = "fixed";
constexpr const char * kRandomFixed = "random_fixed";
constexpr const char * kSmall = "small";
constexpr const char * kBig = "big";

struct HitResult
{
  int target{-1};
  bool valid{};
  int score{};
  bool was_pending{};
  std::string reason;
  bool stage_completed{};
  bool advanced{};
};

struct ShotResult
{
  bool legal{};
  bool over_quota{};
  int shots_fired{};
  int penalty_added{};
};

struct TickResult
{
  bool switched{};
  std::optional<int> old_pending;
  std::optional<int> new_pending;
};

struct AdvanceResult
{
  std::string prev_mode;
  std::string new_mode;
  int round{};
  std::optional<double> a;
  std::optional<double> omega;
  double t0{};
  std::string reason;
};

class RuneStateMachine
{
public:
  RuneStateMachine(
    std::array<double, 5> target_base_angles,
    std::string control_mode = "auto",
    std::string ammo_mode = "unlimited",
    int ammo_quota = 10,
    bool auto_advance = true,
    double switch_interval = 3.0,
    std::optional<double> big_a = std::nullopt,
    std::optional<double> big_omega = std::nullopt);

  void reset(double now = 0.0);
  TickResult tick(double now);
  HitResult on_hit(int target, double now);
  ShotResult on_shot(double now);
  AdvanceResult advance(
    std::optional<std::string> mode = std::nullopt,
    std::optional<double> a = std::nullopt,
    std::optional<double> omega = std::nullopt,
    double now = -1.0,
    const std::string & reason = "service");
  AdvanceResult set_mode(
    const std::string & mode,
    std::optional<double> a = std::nullopt,
    std::optional<double> omega = std::nullopt,
    double now = -1.0);

  std::string mode{kFixed};
  std::string control_mode;
  std::string ammo_mode;
  int ammo_quota{10};
  bool auto_advance{true};
  double switch_interval{3.0};
  std::array<int, 5> target_states{};
  int stage_hits{};
  int points{};
  int penalty{};
  std::array<int, 4> mode_hits{};
  int balls_fired{};
  double hub_angle{};
  double speed{};
  std::optional<double> a;
  std::optional<double> omega;
  int round{};
  bool stage_completed{};
  bool finished{};
  std::optional<int> pending;
  double mode_started_at{};

private:
  std::array<double, 5> base_angles_;
  std::mt19937 rng_{0};
  std::optional<double> fixed_big_a_;
  std::optional<double> fixed_big_omega_;
  double pending_since_{};
  double now_{};

  int score() const;
  int points_per_hit() const;
  void pick_pending(double now, std::optional<int> exclude = std::nullopt);
  double resolve_big_a(std::optional<double> value);
  double resolve_big_omega(std::optional<double> value);
};

}  // namespace robomini_sim

#endif
