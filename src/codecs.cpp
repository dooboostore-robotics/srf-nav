// Wire codecs of the nav2 types: the navigate / compute-path actions (the map services are in srf-map).
// Byte layout and names are those the codecs had in srf-engine, so peers on either side of the move still talk.

#include "srf_nav/codecs.hpp"

#include <algorithm>
#include <any>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "srf_nav/msgs.hpp"
#include "srf_map/codecs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/net/topic_codec.hpp"

#include "codec_util.hpp"  // srf-engine's codec field helpers (header, pose, …), shared so the bytes stay the same

namespace srf_nav {

namespace {

using namespace srf_engine::msgs::codec;

void encode_path(RpcWriter& w, const srf_engine::msgs::Path& path) {
  encode_header(w, path.header);
  w.u32(static_cast<std::uint32_t>(path.poses.size()));
  for (const auto& pose : path.poses) {
    encode_pose_stamped(w, pose);
  }
}

srf_engine::msgs::Path decode_path(RpcReader& r) {
  srf_engine::msgs::Path path;
  path.header = decode_header(r);
  const std::uint32_t count = r.u32();
  if (count > 1000000) {
    r.skip(r.remaining());
    return path;
  }
  path.poses.reserve(count);
  for (std::uint32_t i = 0; i < count; ++i) {
    path.poses.push_back(decode_pose_stamped(r));
  }
  return path;
}

void encode_poses(RpcWriter& w, const std::vector<srf_engine::msgs::PoseStamped>& poses) {
  w.u32(static_cast<std::uint32_t>(poses.size()));
  for (const auto& pose : poses) {
    encode_pose_stamped(w, pose);
  }
}

std::vector<srf_engine::msgs::PoseStamped> decode_poses(RpcReader& r) {
  const std::uint32_t count = r.u32();
  if (count > 1000000) {
    r.skip(r.remaining());
    return {};
  }
  std::vector<srf_engine::msgs::PoseStamped> poses;
  poses.reserve(count);
  for (std::uint32_t i = 0; i < count; ++i) {
    poses.push_back(decode_pose_stamped(r));
  }
  return poses;
}

// An action of behavior_server: numbers in the goal and the feedback, an error code and its text in the result
template <class Message>
std::vector<std::uint8_t> encode_numbers(const std::any& value, const std::vector<double Message::*>& fields) {
  const auto* message = std::any_cast<Message>(&value);
  if (message == nullptr) return {};
  RpcWriter w;
  for (const auto field : fields) w.f64(message->*field);
  return std::move(w.data);
}

template <class Message>
std::any decode_numbers(const std::uint8_t* data, std::size_t size, const std::vector<double Message::*>& fields) {
  RpcReader r(data, size);
  Message message;
  for (const auto field : fields) message.*field = r.f64();
  const bool finite = std::all_of(fields.begin(), fields.end(), [&message](const auto field) { return std::isfinite(message.*field); });
  return r.ok() && finite ? std::any(message) : std::any();  // a goal of NaN would never end: refused
}

template <class Goal, class Feedback, class Result>
srf_engine::net::ActionCodec behavior_codec(const char* name, std::vector<double Goal::*> goal, std::vector<double Feedback::*> feedback) {
  srf_engine::net::ActionCodec codec;
  codec.name = name;
  codec.encode_goal = [goal](const std::any& value) { return encode_numbers<Goal>(value, goal); };
  codec.decode_goal = [goal](const std::uint8_t* data, std::size_t size) { return decode_numbers<Goal>(data, size, goal); };
  codec.encode_feedback = [feedback](const std::any& value) { return encode_numbers<Feedback>(value, feedback); };
  codec.decode_feedback = [feedback](const std::uint8_t* data, std::size_t size) { return decode_numbers<Feedback>(data, size, feedback); };
  codec.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<Result>(&value);
    if (result == nullptr) return {};
    RpcWriter w;
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    return std::move(w.data);
  };
  codec.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    Result result;
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    return r.ok() ? std::any(std::move(result)) : std::any();
  };
  return codec;
}

void register_action_codecs() {
  using srf_engine::net::ActionCodec;
  using srf_engine::net::RpcReader;
  using srf_engine::net::RpcWriter;

  ActionCodec navigate_to_pose;
  navigate_to_pose.name = srf_nav::NAVIGATE_TO_POSE_ACTION;
  navigate_to_pose.encode_goal = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* goal = std::any_cast<srf_nav::NavigateToPoseGoal>(&value);
    if (goal == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_pose_stamped(w, goal->pose);
    w.str(goal->behavior_tree);
    return std::move(w.data);
  };
  navigate_to_pose.decode_goal = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateToPoseGoal goal;
    goal.pose = decode_pose_stamped(r);
    goal.behavior_tree = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(goal));
  };
  navigate_to_pose.encode_feedback = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* feedback = std::any_cast<srf_nav::NavigateToPoseFeedback>(&value);
    if (feedback == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_pose_stamped(w, feedback->current_pose);
    w.f64(feedback->navigation_time);
    w.f64(feedback->distance_remaining);
    w.u32(static_cast<std::uint32_t>(feedback->number_of_recoveries));
    return std::move(w.data);
  };
  navigate_to_pose.decode_feedback = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateToPoseFeedback feedback;
    feedback.current_pose = decode_pose_stamped(r);
    feedback.navigation_time = r.f64();
    feedback.distance_remaining = r.f64();
    feedback.number_of_recoveries = static_cast<int>(r.u32());
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(feedback));
  };
  navigate_to_pose.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<srf_nav::NavigateToPoseResult>(&value);
    if (result == nullptr) {
      return {};
    }
    RpcWriter w;
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    return std::move(w.data);
  };
  navigate_to_pose.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateToPoseResult result;
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(result));
  };
  srf_engine::net::register_action_codec(std::move(navigate_to_pose));

  ActionCodec compute_path_to_pose;
  compute_path_to_pose.name = srf_nav::COMPUTE_PATH_TO_POSE_ACTION;
  compute_path_to_pose.encode_goal = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* goal = std::any_cast<srf_nav::ComputePathToPoseGoal>(&value);
    if (goal == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_pose_stamped(w, goal->goal);
    encode_pose_stamped(w, goal->start);
    w.str(goal->planner_id);
    w.u8(goal->use_start ? 1U : 0U);
    return std::move(w.data);
  };
  compute_path_to_pose.decode_goal = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::ComputePathToPoseGoal goal;
    goal.goal = decode_pose_stamped(r);
    goal.start = decode_pose_stamped(r);
    goal.planner_id = r.str();
    goal.use_start = r.u8() != 0;
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(goal));
  };
  compute_path_to_pose.encode_feedback = [](const std::any&) -> std::vector<std::uint8_t> {
    return {};
  };
  compute_path_to_pose.decode_feedback = [](const std::uint8_t*, std::size_t) -> std::any {
    return std::any(srf_nav::ComputePathToPoseFeedback{});
  };
  compute_path_to_pose.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<srf_nav::ComputePathToPoseResult>(&value);
    if (result == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_path(w, result->path);
    w.f64(result->planning_time);
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    return std::move(w.data);
  };
  compute_path_to_pose.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::ComputePathToPoseResult result;
    result.path = decode_path(r);
    result.planning_time = r.f64();
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(result));
  };
  srf_engine::net::register_action_codec(std::move(compute_path_to_pose));

  ActionCodec compute_path_through_poses;
  compute_path_through_poses.name = srf_nav::COMPUTE_PATH_THROUGH_POSES_ACTION;
  compute_path_through_poses.encode_goal = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* goal = std::any_cast<srf_nav::ComputePathThroughPosesGoal>(&value);
    if (goal == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_poses(w, goal->goals);
    encode_pose_stamped(w, goal->start);
    w.str(goal->planner_id);
    w.u8(goal->use_start ? 1U : 0U);
    return std::move(w.data);
  };
  compute_path_through_poses.decode_goal = [](const std::uint8_t* data,
                                              std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::ComputePathThroughPosesGoal goal;
    goal.goals = decode_poses(r);
    goal.start = decode_pose_stamped(r);
    goal.planner_id = r.str();
    goal.use_start = r.u8() != 0;
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(goal));
  };
  compute_path_through_poses.encode_feedback = [](const std::any&) -> std::vector<std::uint8_t> {
    return {};
  };
  compute_path_through_poses.decode_feedback = [](const std::uint8_t*, std::size_t) -> std::any {
    return std::any(srf_nav::ComputePathThroughPosesFeedback{});
  };
  compute_path_through_poses.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<srf_nav::ComputePathThroughPosesResult>(&value);
    if (result == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_path(w, result->path);
    w.f64(result->planning_time);
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    return std::move(w.data);
  };
  compute_path_through_poses.decode_result = [](const std::uint8_t* data,
                                                std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::ComputePathThroughPosesResult result;
    result.path = decode_path(r);
    result.planning_time = r.f64();
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(result));
  };
  srf_engine::net::register_action_codec(std::move(compute_path_through_poses));

  ActionCodec navigate_through_poses;
  navigate_through_poses.name = srf_nav::NAVIGATE_THROUGH_POSES_ACTION;
  navigate_through_poses.encode_goal = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* goal = std::any_cast<srf_nav::NavigateThroughPosesGoal>(&value);
    if (goal == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_poses(w, goal->poses);
    w.str(goal->behavior_tree);
    return std::move(w.data);
  };
  navigate_through_poses.decode_goal = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateThroughPosesGoal goal;
    goal.poses = decode_poses(r);
    goal.behavior_tree = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(goal));
  };
  navigate_through_poses.encode_feedback = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* feedback = std::any_cast<srf_nav::NavigateThroughPosesFeedback>(&value);
    if (feedback == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_pose_stamped(w, feedback->current_pose);
    w.f64(feedback->navigation_time);
    w.f64(feedback->distance_remaining);
    w.u32(static_cast<std::uint32_t>(feedback->number_of_recoveries));
    w.u32(feedback->current_waypoint);
    return std::move(w.data);
  };
  navigate_through_poses.decode_feedback = [](const std::uint8_t* data,
                                              std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateThroughPosesFeedback feedback;
    feedback.current_pose = decode_pose_stamped(r);
    feedback.navigation_time = r.f64();
    feedback.distance_remaining = r.f64();
    feedback.number_of_recoveries = static_cast<int>(r.u32());
    feedback.current_waypoint = r.u32();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(feedback));
  };
  navigate_through_poses.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<srf_nav::NavigateThroughPosesResult>(&value);
    if (result == nullptr) {
      return {};
    }
    RpcWriter w;
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    return std::move(w.data);
  };
  navigate_through_poses.decode_result = [](const std::uint8_t* data,
                                            std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_nav::NavigateThroughPosesResult result;
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(result));
  };
  srf_engine::net::register_action_codec(std::move(navigate_through_poses));

  srf_engine::net::register_action_codec(behavior_codec<srf_nav::BackUpGoal, srf_nav::BackUpFeedback, srf_nav::BackUpResult>(
      srf_nav::BACKUP_ACTION, {&srf_nav::BackUpGoal::backup_dist, &srf_nav::BackUpGoal::backup_speed, &srf_nav::BackUpGoal::time_allowance},
      {&srf_nav::BackUpFeedback::distance_traveled, &srf_nav::BackUpFeedback::total_elapsed_time}));
  srf_engine::net::register_action_codec(behavior_codec<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>(
      srf_nav::SPIN_ACTION, {&srf_nav::SpinGoal::target_yaw, &srf_nav::SpinGoal::time_allowance}, {&srf_nav::SpinFeedback::angular_distance_traveled, &srf_nav::SpinFeedback::total_elapsed_time}));
}

// A control room limits the speed of a robot from another App
void register_speed_limit() {
  constexpr std::uint8_t kKind = 63;  // the last of the kinds the engine leaves to srf (1–63)
  srf_engine::net::register_topic_type<SpeedLimit>(
      kKind,
      [](RpcWriter& w, const SpeedLimit& limit) {
        encode_header(w, limit.header);
        w.u8(limit.percentage ? 1 : 0);
        w.f64(limit.speed_limit);
      },
      [](RpcReader& r, SpeedLimit& limit) {
        limit.header = decode_header(r);
        limit.percentage = r.u8() != 0;
        limit.speed_limit = r.f64();
        return std::isfinite(limit.speed_limit);
      },
      [](std::string& out, const SpeedLimit& limit) { out += std::string("{\"percentage\":") + (limit.percentage ? "true" : "false") + ",\"speed_limit\":" + std::to_string(limit.speed_limit) + "}"; });
}

// 혼자 지도 만들기 (FrontierExplorerNode): goal · feedback · result 가 모두 String 의 JSON
void register_explore() {
  const auto encode = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* text = std::any_cast<srf_engine::msgs::String>(&value);
    if (text == nullptr) return {};
    RpcWriter w;
    w.str(text->data);
    return std::move(w.data);
  };
  const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    srf_engine::msgs::String text{r.str()};
    return r.ok() ? std::any(std::move(text)) : std::any{};
  };
  srf_engine::net::register_action_codec({"explore", encode, decode, encode, decode, encode, decode});
}

}  // namespace

void register_codecs() {
  static std::once_flag once;
  std::call_once(once, [] {
    register_action_codecs();
    register_speed_limit();
    register_explore();
    srf_map::register_codecs();  // the map services moved to srf-map; nav viewers and clients still get them here
  });
}

}  // namespace srf_nav
