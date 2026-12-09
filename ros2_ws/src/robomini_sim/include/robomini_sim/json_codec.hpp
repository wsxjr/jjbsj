#ifndef ROBOMINI_SIM__JSON_CODEC_HPP_
#define ROBOMINI_SIM__JSON_CODEC_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace robomini_sim
{

constexpr std::size_t kTargetCount = 5;
constexpr int kTargetOff = 0;
constexpr int kTargetPending = 1;
constexpr int kTargetActive = 2;

struct RuneHitEvent
{
  int target{};
  std::string ball;
  double speed{};
  bool direct{true};
  double stamp{};
};

struct RunePluginState
{
  double hub_angle{};
  double speed{};
  std::string mode{"fixed"};
  std::array<std::string, kTargetCount> targets;
  bool valid{true};
};

struct GimbalStateEvent
{
  double yaw{};
  double pitch{};
  std::array<double, 3> muzzle{};
  std::uint64_t balls_fired{};
  bool ready{};
  double yaw_vel{};
  double pitch_vel{};
};

std::string target_state_name(int state);

std::string encode_mode(
  const std::string & mode,
  std::optional<double> a = std::nullopt,
  std::optional<double> omega = std::nullopt,
  std::optional<double> t0 = std::nullopt);

std::string encode_lights(const std::array<int, kTargetCount> & states);

std::string encode_gimbal(
  double yaw,
  double pitch,
  double yaw_vel = 0.0,
  double yaw_acc = 0.0,
  double pitch_vel = 0.0,
  double pitch_acc = 0.0);

std::string encode_fire(double speed);

RuneHitEvent decode_hit(const std::string & payload);
RunePluginState decode_rune_state(const std::string & payload);
GimbalStateEvent decode_gimbal_state(const std::string & payload);

}  // namespace robomini_sim

#endif
