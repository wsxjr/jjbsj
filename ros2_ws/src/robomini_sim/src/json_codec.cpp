#include "robomini_sim/json_codec.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

#include <json/json.h>

namespace robomini_sim
{
namespace
{
Json::Value parse_object(const std::string & payload)
{
  Json::CharReaderBuilder builder;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value root;
  std::string errors;
  std::istringstream stream(payload);
  if (!Json::parseFromStream(builder, stream, &root, &errors) ||
    !root.isObject())
  {
    throw std::runtime_error("invalid JSON object: " + errors);
  }
  return root;
}

std::string write_json(const Json::Value & value)
{
  Json::StreamWriterBuilder builder;
  builder["indentation"] = "";
  return Json::writeString(builder, value);
}

double number(const Json::Value & root, const char * key)
{
  if (!root[key].isNumeric()) {
    throw std::runtime_error(std::string("missing numeric JSON field: ") + key);
  }
  const double value = root[key].asDouble();
  if (!std::isfinite(value)) {
    throw std::runtime_error(std::string("non-finite JSON field: ") + key);
  }
  return value;
}

int integer(const Json::Value & root, const char * key)
{
  if (!root[key].isInt()) {
    throw std::runtime_error(std::string("missing integer JSON field: ") + key);
  }
  return root[key].asInt();
}

}  // namespace

std::string target_state_name(int state)
{
  static const std::array<const char *, 3> names{"off", "pending", "active"};
  if (state < 0 || state >= static_cast<int>(names.size())) {
    throw std::runtime_error("target state outside 0..2");
  }
  return names[state];
}

std::string encode_mode(
  const std::string & mode,
  std::optional<double> a,
  std::optional<double> omega,
  std::optional<double> t0)
{
  Json::Value root;
  root["mode"] = mode;
  if (mode == "big") {
    if (!a || !omega) {
      throw std::runtime_error("big mode requires a and omega");
    }
    root["a"] = *a;
    root["omega"] = *omega;
  }
  if (t0) {
    root["t0"] = *t0;
  }
  return write_json(root);
}

std::string encode_lights(const std::array<int, kTargetCount> & states)
{
  Json::Value root;
  root["targets"] = Json::arrayValue;
  for (const int state : states) {
    root["targets"].append(target_state_name(state));
  }
  return write_json(root);
}

std::string encode_gimbal(
  double yaw,
  double pitch,
  double yaw_vel,
  double yaw_acc,
  double pitch_vel,
  double pitch_acc)
{
  for (const double value : {yaw, pitch, yaw_vel, yaw_acc, pitch_vel, pitch_acc}) {
    if (!std::isfinite(value)) {
      throw std::runtime_error("gimbal JSON requires finite values");
    }
  }
  Json::Value root;
  root["yaw"] = yaw;
  root["pitch"] = pitch;
  root["yaw_vel"] = yaw_vel;
  root["yaw_acc"] = yaw_acc;
  root["pitch_vel"] = pitch_vel;
  root["pitch_acc"] = pitch_acc;
  return write_json(root);
}

std::string encode_fire(double speed)
{
  Json::Value root;
  root["speed"] = speed;
  return write_json(root);
}

RuneHitEvent decode_hit(const std::string & payload)
{
  const Json::Value root = parse_object(payload);
  RuneHitEvent event;
  event.target = integer(root, "target");
  if (event.target < 0 || event.target >= static_cast<int>(kTargetCount)) {
    throw std::runtime_error("hit target outside 0..4");
  }
  event.ball = root["ball"].isString() ? root["ball"].asString() : "";
  event.speed = root["speed"].isNumeric() ? root["speed"].asDouble() : 0.0;
  event.direct = root["direct"].isBool() ? root["direct"].asBool() : true;
  event.stamp = root["stamp"].isNumeric() ? root["stamp"].asDouble() : 0.0;
  return event;
}

RunePluginState decode_rune_state(const std::string & payload)
{
  const Json::Value root = parse_object(payload);
  RunePluginState state;
  state.hub_angle = number(root, "hub_angle");
  state.speed = number(root, "speed");
  state.mode = root["mode"].isString() ? root["mode"].asString() : "fixed";
  if (!root["targets"].isArray() ||
    root["targets"].size() != static_cast<Json::ArrayIndex>(kTargetCount))
  {
    throw std::runtime_error("rune state targets must have 5 strings");
  }
  for (std::size_t i = 0; i < kTargetCount; ++i) {
    state.targets[i] = root["targets"][static_cast<Json::ArrayIndex>(i)].asString();
  }
  state.valid = root["valid"].isBool() ? root["valid"].asBool() : true;
  return state;
}

GimbalStateEvent decode_gimbal_state(const std::string & payload)
{
  const Json::Value root = parse_object(payload);
  GimbalStateEvent state;
  state.yaw = number(root, "yaw");
  state.pitch = number(root, "pitch");
  if (!root["muzzle"].isArray() || root["muzzle"].size() != 3) {
    throw std::runtime_error("gimbal state muzzle must have 3 values");
  }
  for (std::size_t i = 0; i < 3; ++i) {
    state.muzzle[i] = root["muzzle"][static_cast<Json::ArrayIndex>(i)].asDouble();
  }
  state.balls_fired = static_cast<std::uint64_t>(integer(root, "balls_fired"));
  state.ready = root["ready"].isBool() ? root["ready"].asBool() : false;
  state.yaw_vel = root["yaw_vel"].isNumeric() ? root["yaw_vel"].asDouble() : 0.0;
  state.pitch_vel = root["pitch_vel"].isNumeric() ? root["pitch_vel"].asDouble() : 0.0;
  return state;
}

}  // namespace robomini_sim
