// Wire codecs of the nav2 types: the navigate / compute-path actions (the map services are in srf-map).
// Byte layout and names are those the codecs had in srf-engine, so peers on either side of the move still talk.

#include "srf_nav/codecs.hpp"

#include <any>
#include <cstdint>
#include <mutex>
#include <vector>

#include "srf_nav/msgs.hpp"
#include "srf_map/codecs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"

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
}

}  // namespace

void register_codecs() {
  static std::once_flag once;
  std::call_once(once, [] {
    register_action_codecs();
    srf_map::register_codecs();  // the map services moved to srf-map; nav viewers and clients still get them here
  });
}

}  // namespace srf_nav
