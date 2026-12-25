#pragma once
// 지금 앱에 적용된 SLAM 구성: 도는 노드 · 플러그인 · 켜진 기능 · 받는 값 · 내는 값 (Hz) · 저장할 때의 채우기. 웹 · Qt · 터미널이 같이 쓴다.
//   모두 그 App 에게 묻는다 (srf/apps/<id> 의 endpoints, 노드의 list_plugins · 파라미터 서비스, diagnostics) — 노드 이름 · 토픽 목록을 화면에 박지 않는다.
//   어느 노드가 SLAM 인가: odom · slam_status · map_surface 를 내는 노드 (slam_config.cpp 의 kRoles).
//   아직 시작하지 않은 앱은 서비스 planned_nodes (Empty → String, srf/apps 와 같은 endpoints · services) 로 띄울 노드들을 알린다.
//   값 하나를 두고 할 말은 노드나 앱이 진단 "<노드>: <토픽>" 으로 한다 (예: "icp_odometry: imu/data" = "각도 찾는 중")
#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/topic.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_nav::viz {

struct SlamConfig {
  struct Topic {
    std::string name, type;
    std::optional<double> hz;  // nullopt = 모른다 (그 App 안에 받는 쪽이 없거나 처음 읽었다)
    bool on = true;            // 내는 값: 스위치 (enable_*) 가 켜져 있나
    bool minor = false;        // 센서 · 지도 값이 아니다 (tf · 상태 글 …): 접어 보인다
    std::string note;          // 노드나 앱이 이 값을 두고 한 말
    bool attention = false;
  };
  struct Plugin {
    std::string slot, name, description;
  };
  struct Node {
    std::string name, role;
    std::vector<Plugin> plugins;
    std::vector<std::string> features;  // 켜진 bool 파라미터 (토픽 스위치는 빼고)
    std::vector<std::string> notes;     // 진단 가운데 주의 · 실패
    std::vector<Topic> inputs, outputs;
  };
  struct SaveFill {  // 지도를 저장할 때의 채우기 (cartographer 의 fill_holes_3d · fill_holes_2d)
    std::string node, fill_3d, initial_3d, fill_2d, initial_2d;
    bool faces = false;  // 저장할 때 3D 면을 만든다 (map_mesh_memory_mb > 0)
  };
  bool started = false;  // 아니면 nodes 는 앞으로 띄울 것
  std::vector<Node> nodes;  // 비면 이 앱에는 SLAM 이 없다
  std::optional<SaveFill> save;
  [[nodiscard]] srf_engine::Json json() const;
  // Qt · 터미널이 그릴 줄들 (웹은 slam_config.js)
  struct Row {
    enum class Kind { Title, Node, Item, Note } kind = Kind::Item;
    std::string left, right;
    bool attention = false;
  };
  [[nodiscard]] std::vector<Row> rows() const;
};

// 저장할 때의 2D 채우기로 고를 것 {값, 글}: none · surface · (지금이나 설정이 지름이면) 그 지름
[[nodiscard]] std::vector<std::pair<std::string, std::string>> fill_2d_choices(const SlamConfig::SaveFill& save);
inline constexpr const char* kFill3dHelp = srf_engine::i18n::tr_later("Fills the holes of the 3D faces made when the map is saved (surface.ply). The faces on the screen now stay (\"Fill holes\" of the 3D map is for those). The settings file stays as it is");
inline constexpr const char* kFill2dHelp = srf_engine::i18n::tr_later("What to do in the saved 2D map with cells nobody saw. A map drawn from the 3D faces is for looking at: do not let the robot plan on it. The settings file stays as it is");

// 노드 파라미터 하나 (글) 를 그 App 들에 차례로. 막힌다: 작업 스레드에서. 돌려주는 것 = 거절 · 실패한 까닭 ("" = 다 됐다)
std::string set_text_parameter(srf_engine::Context& context, const std::vector<srf_engine::net::AppFilter>& to, const std::string& node, const std::string& name, const std::string& value);

class SlamConfigReader {
 public:
  explicit SlamConfigReader(srf_engine::Context& context);
  ~SlamConfigReader();
  SlamConfigReader(const SlamConfigReader&) = delete;
  SlamConfigReader& operator=(const SlamConfigReader&) = delete;
  // app: "이름#id" · "이름" · "" (SLAM 이 있는 아무 App). 막힌다: 작업 스레드에서. 1 초 안에 다시 물으면 앞의 답, fresh = 파라미터를 바꾼 뒤라 새로 읽는다
  [[nodiscard]] SlamConfig read(const std::string& app, bool fresh = false);

 private:
  using Clock = std::chrono::steady_clock;
  struct Parameters {
    std::vector<SlamConfig::Plugin> plugins;
    std::vector<std::string> on;
    std::optional<SlamConfig::SaveFill> save;
  };
  struct App {
    SlamConfig config;
    Clock::time_point read_at{}, counted_at{}, asked_at{};
    std::map<std::string, double> counts, rates;  // "노드|토픽" 의 받은 수 · Hz ("|토픽" = 그 App 에서 가장 많이 받은 구독)
    std::map<std::string, Parameters> parameters;
  };
  struct Said {
    int level = 0;
    std::string text;
    Clock::time_point at;
  };
  SlamConfig read_app(std::uint64_t id, App& app, bool fresh);
  Parameters ask(const std::string& node, bool plugins, const srf_engine::net::AppFilter& to) const;

  srf_engine::Context& context_;
  std::mutex mutex_;  // read 하나씩
  std::map<std::uint64_t, App> apps_;
  std::mutex said_mutex_;
  std::map<std::uint64_t, std::map<std::string, Said>> said_;  // App → 진단 이름 → 마지막 말
  srf_engine::Subscription<srf_engine::msgs::DiagnosticArray> diagnostics_;
};

}  // namespace srf_nav::viz
