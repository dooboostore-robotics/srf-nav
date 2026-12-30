// Wire codecs of the nav2 actions and map services (srf_nav::register_codecs): the bytes must not change
// without a peer protocol version bump, and goals / results survive a trip between two peers.

#include <cmath>
#include <any>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <typeindex>
#include <typeinfo>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/util/hash.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

namespace {

srf_engine::msgs::PoseStamped sample_pose(double x) {
  srf_engine::msgs::PoseStamped pose;
  pose.header = srf_engine::msgs::Header{12.5, "map"};
  pose.pose.position = {x, -2.0, 0.25};
  pose.pose.orientation = {0.0, 0.0, 0.6, 0.8};
  return pose;
}

void append(std::vector<std::uint8_t>& out, const std::vector<std::uint8_t>& bytes) {
  out.push_back(static_cast<std::uint8_t>(bytes.size()));  // keeps the payload boundaries in the digest
  out.insert(out.end(), bytes.begin(), bytes.end());
}

template <class T>
void append_value(std::vector<std::uint8_t>& out, const T& value) {
  CHECK(srf_engine::net::rpc_type_registered(typeid(T)));
  append(out, srf_engine::net::encode_rpc_value(typeid(T), &value));
}

void append_action(std::vector<std::uint8_t>& out, const char* action, const std::any& goal, const std::any& feedback,
                   const std::any& result) {
  const srf_engine::net::ActionCodec* codec = srf_engine::net::find_action_codec(action);
  CHECK(codec != nullptr);
  if (codec == nullptr) return;
  append(out, codec->encode_goal(goal));
  append(out, codec->encode_feedback(feedback));
  append(out, codec->encode_result(result));
}

// Every nav2 codec on fixed sample values.
std::vector<std::uint8_t> encode_samples() {
  std::vector<std::uint8_t> out;
  srf_engine::msgs::Path path;
  path.header = srf_engine::msgs::Header{3.0, "map"};
  path.poses = {sample_pose(1.0), sample_pose(2.0)};

  append_action(out, srf_nav::NAVIGATE_TO_POSE_ACTION, srf_nav::NavigateToPoseGoal{sample_pose(1.0), "bt.xml"},
                srf_nav::NavigateToPoseFeedback{sample_pose(0.5), 4.0, 1.5, 2},
                srf_nav::NavigateToPoseResult{srf_nav::NavigateToPoseResult::TIMEOUT, "late"});
  append_action(out, srf_nav::NAVIGATE_THROUGH_POSES_ACTION,
                srf_nav::NavigateThroughPosesGoal{{sample_pose(1.0), sample_pose(3.0)}, ""},
                srf_nav::NavigateThroughPosesFeedback{sample_pose(2.0), 5.0, 0.75, 1, 1},
                srf_nav::NavigateThroughPosesResult{srf_nav::NavigateThroughPosesResult::NONE, ""});
  append_action(out, srf_nav::COMPUTE_PATH_TO_POSE_ACTION,
                srf_nav::ComputePathToPoseGoal{sample_pose(4.0), sample_pose(0.0), "GridBased", true},
                srf_nav::ComputePathToPoseFeedback{},
                srf_nav::ComputePathToPoseResult{path, 0.02, srf_nav::ComputePathToPoseResult::NONE, ""});
  append_action(out, srf_nav::COMPUTE_PATH_THROUGH_POSES_ACTION,
                srf_nav::ComputePathThroughPosesGoal{{sample_pose(4.0), sample_pose(5.0)}, sample_pose(0.0), "", false},
                srf_nav::ComputePathThroughPosesFeedback{},
                srf_nav::ComputePathThroughPosesResult{path, 0.03, srf_nav::ComputePathThroughPosesResult::NO_VALID_PATH,
                                                    "blocked"});

  append_value(out, srf_map::LoadMapRequest{"office/map.yaml"});
  append_value(out, srf_map::LoadMapResponse{srf_map::LoadMapResponse::RESULT_MAP_DOES_NOT_EXIST});
  srf_map::SaveMapRequest save;
  save.map_url = "office";
  save.free_thresh = 0.25;
  save.occupied_thresh = 0.65;
  append_value(out, save);
  append_value(out, srf_map::SaveMapResponse{true, "no splats"});
  append_value(out, srf_map::DeleteMapRequest{"old"});
  append_value(out, srf_map::DeleteMapResponse{false, "in use"});
  return out;
}

}  // namespace

// The digest was taken from the codecs as they were in srf-engine, before they moved here; peer protocol v15 added SaveMapResponse::message.
SRF_TEST(nav_codecs_wire_format_is_unchanged) {
  srf_nav::register_codecs();
  srf_nav::register_codecs();  // idempotent
  const std::vector<std::uint8_t> bytes = encode_samples();
  const std::string digest = srf_engine::hash::hex(srf_engine::hash::sha256(
      std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size())));
  CHECK_EQ(std::string("669d1cc089d868baeccd694199cea05b52e41b9489389658a2de2ef29e4ba350"), digest);
}

SRF_TEST(nav_codecs_actions_roundtrip_between_peers) {
  srf_nav::register_codecs();
  srf_engine::Context::Options server_options;
  server_options.network.security = false;
  server_options.network.name = "nav2_action_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf_engine::Context server(server_options);

  using NavigateServer = srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                                           srf_nav::NavigateToPoseResult>;
  NavigateServer navigate_server(
      server, srf_nav::NAVIGATE_TO_POSE_ACTION,
      [](srf_engine::ServerGoalHandle<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback>& handle) {
        srf_nav::NavigateToPoseFeedback feedback;
        feedback.current_pose = handle.goal().pose;
        feedback.distance_remaining = 1.5;
        handle.publish_feedback(feedback);
        srf_nav::NavigateToPoseResult result;
        result.error_code = srf_nav::NavigateToPoseResult::NONE;
        return result;
      });
  using ThroughServer = srf_engine::ActionServer<srf_nav::NavigateThroughPosesGoal, srf_nav::NavigateThroughPosesFeedback,
                                          srf_nav::NavigateThroughPosesResult>;
  ThroughServer through_server(
      server, srf_nav::NAVIGATE_THROUGH_POSES_ACTION,
      [](srf_engine::ServerGoalHandle<srf_nav::NavigateThroughPosesGoal, srf_nav::NavigateThroughPosesFeedback>& handle) {
        srf_nav::NavigateThroughPosesFeedback feedback;
        feedback.current_waypoint = static_cast<std::uint32_t>(handle.goal().poses.size() - 1);
        handle.publish_feedback(feedback);
        srf_nav::NavigateThroughPosesResult result;
        result.error_code = srf_nav::NavigateThroughPosesResult::NONE;
        return result;
      });

  srf_engine::Context::Options client_options;
  client_options.network.security = false;
  client_options.network.name = "nav2_action_client";
  client_options.network.rpc_timeout_sec = 1.0;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context client(client_options);
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>
      navigate_client(client, srf_nav::NAVIGATE_TO_POSE_ACTION);
  srf_engine::ActionClient<srf_nav::NavigateThroughPosesGoal, srf_nav::NavigateThroughPosesFeedback,
                    srf_nav::NavigateThroughPosesResult>
      through_client(client, srf_nav::NAVIGATE_THROUGH_POSES_ACTION);

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  srf_nav::NavigateToPoseGoal goal;
  goal.pose.header = srf_engine::msgs::Header{1.0, "map"};
  goal.pose.pose.position = {1.0, 2.0, 0.0};
  std::atomic<double> feedback_distance{0.0};
  auto navigate = navigate_client.send_goal(goal, [&](const srf_nav::NavigateToPoseFeedback& feedback) {
    feedback_distance.store(feedback.distance_remaining);
    cv.notify_all();
  });
  const auto navigate_result = navigate->result(3.0);
  CHECK(navigate_result.status == srf_engine::GoalStatus::Succeeded);
  CHECK_EQ(1.5, feedback_distance.load());

  srf_nav::NavigateThroughPosesGoal through_goal;
  through_goal.poses.push_back(goal.pose);
  srf_engine::msgs::PoseStamped second;
  second.header = goal.pose.header;
  second.pose.position = {3.0, 4.0, 0.0};
  through_goal.poses.push_back(second);
  std::atomic<int> current_waypoint{-1};
  auto through = through_client.send_goal(through_goal, [&](const srf_nav::NavigateThroughPosesFeedback& feedback) {
    current_waypoint.store(static_cast<int>(feedback.current_waypoint));
    cv.notify_all();
  });
  const auto through_result = through->result(3.0);
  CHECK(through_result.status == srf_engine::GoalStatus::Succeeded);
  CHECK_EQ(1, current_waypoint.load());

  lock.unlock();
  navigate_client.shutdown();
  through_client.shutdown();
  navigate_server.shutdown();
  through_server.shutdown();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(speed_limit_goes_to_another_app) {
  srf_nav::register_codecs();
  const auto* type = srf_engine::net::find_topic_type(std::type_index(typeid(srf_nav::SpeedLimit)));
  CHECK(type != nullptr);
  if (type == nullptr) return;
  const srf_nav::SpeedLimit sent{sample_pose(0.0).header, true, 40.0};
  srf_engine::net::RpcWriter writer;
  type->encode(writer, &sent);
  const auto bytes = writer.data;
  const auto got = std::static_pointer_cast<const srf_nav::SpeedLimit>(type->decode(bytes.data(), bytes.size()));
  CHECK(got && got->percentage && got->speed_limit == 40.0 && got->header.frame_id == "map");
  CHECK(type->decode(bytes.data(), bytes.size() - 4) == nullptr);  // cut off
}

SRF_TEST(backup_and_spin_go_to_another_app) {
  srf_nav::register_codecs();
  const auto *backup = srf_engine::net::find_action_codec(srf_nav::BACKUP_ACTION), *spin = srf_engine::net::find_action_codec(srf_nav::SPIN_ACTION);
  CHECK(backup != nullptr && spin != nullptr);
  if (backup == nullptr || spin == nullptr) return;
  const auto back = backup->encode_goal(srf_nav::BackUpGoal{0.12, 0.08, 5.0}), turn = spin->encode_goal(srf_nav::SpinGoal{-1.5, 9.0});
  const auto back_got = backup->decode_goal(back.data(), back.size()), turn_got = spin->decode_goal(turn.data(), turn.size());
  const auto* a = std::any_cast<srf_nav::BackUpGoal>(&back_got);
  const auto* b = std::any_cast<srf_nav::SpinGoal>(&turn_got);
  CHECK(a != nullptr && a->backup_dist == 0.12 && a->backup_speed == 0.08 && a->time_allowance == 5.0);
  CHECK(b != nullptr && b->target_yaw == -1.5 && b->time_allowance == 9.0);
  CHECK(!spin->decode_goal(turn.data(), turn.size() - 4).has_value());  // cut off
  const auto endless = spin->encode_goal(srf_nav::SpinGoal{std::nan(""), std::nan("")});
  CHECK(!spin->decode_goal(endless.data(), endless.size()).has_value());
  srf_nav::SpinResult failed;
  failed.error_code = srf_nav::SpinResult::COLLISION_AHEAD, failed.error_msg = "a wall";
  const auto told = spin->encode_result(failed);
  const auto told_got = spin->decode_result(told.data(), told.size());
  const auto* c = std::any_cast<srf_nav::SpinResult>(&told_got);
  CHECK(c != nullptr && c->error_code == srf_nav::SpinResult::COLLISION_AHEAD && c->error_msg == "a wall");
}
