#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

// nav2_msgs/action 흉내: 플래너/컨트롤러/BT가 액션으로 주고받는 Goal/Feedback/Result.
namespace srf_nav {

// nav2_msgs/SpeedLimit: speed_filter가 내고 controller_server가 따른다. speed_limit 0 = 제한 없음.
struct SpeedLimit {
  srf_engine::msgs::Header header;
  bool percentage = false;  // true면 speed_limit은 최대 속도 대비 %
  double speed_limit = 0.0;
};

struct ComputePathToPoseGoal {
  srf_engine::msgs::PoseStamped goal;
  srf_engine::msgs::PoseStamped start;
  std::string planner_id;
  bool use_start = false;
};
struct ComputePathToPoseFeedback {};
struct ComputePathToPoseResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 200;
  static constexpr int INVALID_PLANNER = 201;
  static constexpr int TF_ERROR = 202;
  static constexpr int START_OUTSIDE_MAP = 203;
  static constexpr int GOAL_OUTSIDE_MAP = 204;
  static constexpr int START_OCCUPIED = 205;
  static constexpr int GOAL_OCCUPIED = 206;
  static constexpr int TIMEOUT = 207;
  static constexpr int NO_VALID_PATH = 208;

  srf_engine::msgs::Path path;
  double planning_time = 0.0;
  int error_code = NONE;
  std::string error_msg;
};

struct FollowPathGoal {
  srf_engine::msgs::Path path;
  std::string controller_id;
  std::string goal_checker_id;
};
struct FollowPathFeedback {
  double distance_to_goal = 0.0;
  double speed = 0.0;
};
struct FollowPathResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 100;
  static constexpr int INVALID_CONTROLLER = 101;
  static constexpr int TF_ERROR = 102;
  static constexpr int INVALID_PATH = 103;
  static constexpr int PATIENCE_EXCEEDED = 104;
  static constexpr int FAILED_TO_MAKE_PROGRESS = 105;
  static constexpr int NO_VALID_CONTROL = 106;

  int error_code = NONE;
  std::string error_msg;
};

// nav2_msgs/action/ComputePathThroughPoses: 웨이포인트들을 잇는 경로 미리보기.
struct ComputePathThroughPosesGoal {
  std::vector<srf_engine::msgs::PoseStamped> goals;
  srf_engine::msgs::PoseStamped start;
  std::string planner_id;
  bool use_start = false;
};
struct ComputePathThroughPosesFeedback {};
struct ComputePathThroughPosesResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 200;
  static constexpr int INVALID_PLANNER = 201;
  static constexpr int TF_ERROR = 202;
  static constexpr int START_OUTSIDE_MAP = 203;
  static constexpr int GOAL_OUTSIDE_MAP = 204;
  static constexpr int START_OCCUPIED = 205;
  static constexpr int GOAL_OCCUPIED = 206;
  static constexpr int TIMEOUT = 207;
  static constexpr int NO_VALID_PATH = 208;

  srf_engine::msgs::Path path;
  double planning_time = 0.0;
  int error_code = NONE;
  std::string error_msg;
};

// nav2_msgs/srv/IsPathValid: 로봇에서 가까운 자리부터 경로 끝까지 지금 global costmap 에서 갈 수 있나.
// shortcut: 같은 프로세스 안에서만 부른다 (codec 없음), 다른 프로세스가 물을 일이 생기면 codecs.cpp 에 더한다
struct IsPathValidRequest {
  srf_engine::msgs::Path path;
  std::vector<srf_engine::msgs::PoseStamped> waypoints;  // 우리 것 (nav2 에 없다): 가운데 목표들. 벽 옆이어도 계획이 받아 준 자리라, 그 0.3 m 안의 팽창 띠는 막힌 것이 아니다
};
struct IsPathValidResponse {
  bool is_valid = true;
  std::vector<std::int32_t> invalid_pose_indices;
};

// nav2_msgs/action/NavigateThroughPoses: 웨이포인트를 순서대로 주행.
struct NavigateThroughPosesGoal {
  std::vector<srf_engine::msgs::PoseStamped> poses;
  std::string behavior_tree;
};
struct NavigateThroughPosesFeedback {
  srf_engine::msgs::PoseStamped current_pose;
  double navigation_time = 0.0;
  double distance_remaining = 0.0;
  int number_of_recoveries = 0;
  std::uint32_t current_waypoint = 0;
};
struct NavigateThroughPosesResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 9000;
  static constexpr int FAILED_TO_LOAD_BEHAVIOR_TREE = 9001;
  static constexpr int TF_ERROR = 9002;
  static constexpr int TIMEOUT = 9003;

  int error_code = NONE;
  std::string error_msg;
};

struct NavigateToPoseGoal {
  srf_engine::msgs::PoseStamped pose;
  std::string behavior_tree;
};
struct NavigateToPoseFeedback {
  srf_engine::msgs::PoseStamped current_pose;
  double navigation_time = 0.0;
  double distance_remaining = 0.0;
  int number_of_recoveries = 0;
};
struct NavigateToPoseResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 9000;
  static constexpr int FAILED_TO_LOAD_BEHAVIOR_TREE = 9001;
  static constexpr int TF_ERROR = 9002;
  static constexpr int TIMEOUT = 9003;

  int error_code = NONE;
  std::string error_msg;
};

struct SpinGoal {
  double target_yaw = 3.141592653589793;
  double time_allowance = 10.0;
};
struct SpinFeedback {
  double angular_distance_traveled = 0.0;
  double total_elapsed_time = 0.0;
};
struct SpinResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 400;
  static constexpr int TF_ERROR = 401;
  static constexpr int TIMEOUT = 402;
  static constexpr int COLLISION_AHEAD = 403;

  int error_code = NONE;
  std::string error_msg;
};

struct BackUpGoal {
  double backup_dist = 0.3;
  double backup_speed = 0.1;
  double time_allowance = 10.0;
};
struct BackUpFeedback {
  double distance_traveled = 0.0;
  double total_elapsed_time = 0.0;
};
struct BackUpResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 410;
  static constexpr int TF_ERROR = 411;
  static constexpr int TIMEOUT = 412;
  static constexpr int COLLISION = 413;

  int error_code = NONE;
  std::string error_msg;
};

struct WaitGoal {
  double wait_duration = 1.0;
};
struct WaitFeedback {
  double time_left = 0.0;
};
struct WaitResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 420;

  int error_code = NONE;
  std::string error_msg;
};

inline constexpr const char* COMPUTE_PATH_TO_POSE_ACTION = "compute_path_to_pose";
inline constexpr const char* COMPUTE_PATH_THROUGH_POSES_ACTION = "compute_path_through_poses";
inline constexpr const char* IS_PATH_VALID_SERVICE = "is_path_valid";
inline constexpr const char* FOLLOW_PATH_ACTION = "follow_path";
inline constexpr const char* NAVIGATE_TO_POSE_ACTION = "navigate_to_pose";
inline constexpr const char* NAVIGATE_THROUGH_POSES_ACTION = "navigate_through_poses";
inline constexpr const char* SPIN_ACTION = "spin";
inline constexpr const char* BACKUP_ACTION = "backup";
inline constexpr const char* WAIT_ACTION = "wait";

}  // namespace srf_nav

SRF_MESSAGE_NAME(srf_nav::SpeedLimit, "nav2_msgs/SpeedLimit")
