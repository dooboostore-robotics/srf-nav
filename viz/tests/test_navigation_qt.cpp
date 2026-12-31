// Qt 이동 패널 (offscreen, 진짜 연결 건너의 두 App): 기준 ★ 이 답하지 않아도 창이 멎지 않는다 — 그 사이 다른 로봇의 E-STOP 이 늦게 나간다. 닫을 때도 기다리지 않는다
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTimer>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_types.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav_qt_plugins.hpp"
#include "srf_viz/qt/map_view.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "support/check.hpp"

namespace {
namespace msgs = srf_engine::msgs;
namespace rcl = msgs::rcl_interfaces;
using Clock = std::chrono::steady_clock;

double ms_since(Clock::time_point begin) { return std::chrono::duration<double, std::milli>(Clock::now() - begin).count(); }

srf_engine::Context::Options options(const char* name) {
  srf_engine::Context::Options o;
  o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
  return o;
}

struct Robot {
  explicit Robot(const char* name) : context(options(name)) {
    for (const std::string server : {"planner_server", "controller_server"}) {
      node.create_service<msgs::String, msgs::String>(server + "/list_plugins", [this, name = std::string(name)](const msgs::String&) {
        wait();
        return msgs::String{R"({"current":"of )" + name + R"(","loaded":[{"id":"of )" + name + R"(","type":"a/B","description":""}],"available":[]})"};
      });
    }
    for (const std::string costmap : {"global_costmap", "local_costmap"}) {
      node.create_service<rcl::GetParametersRequest, rcl::GetParametersResponse>(costmap + "/get_parameters", [this](const rcl::GetParametersRequest&) {
        wait();
        return rcl::GetParametersResponse{{srf_engine::parameter_value_message(0.77)}};
      });
    }
    node.create_service<srf_engine::SendGoalRequest, srf_engine::SendGoalResponse>("navigate_to_pose/send_goal", [this](const srf_engine::SendGoalRequest&) {
      ++goals;
      wait();
      return srf_engine::SendGoalResponse{true, 0};
    });
    node.create_service<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>("navigate_to_pose/cancel_goal", [this](const srf_engine::CancelGoalRequest& request) {
      ++(request.goal_id.empty() ? all_canceled : canceled);
      wait();
      return srf_engine::CancelGoalResponse{true};
    });
    node.create_timer(0.1, [this] {
      node.publish("odom", msgs::Odometry{}), node.publish("slam_status", msgs::String{"localization"});
      if (const char* text = goal_status) node.publish("goal_status", msgs::String{text}, srf_engine::QOS_LATCHED);
    });
  }
  ~Robot() { silent = false; }
  void wait() {
    for (++asked; silent;) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::atomic<bool> silent{false};
  std::atomic<const char*> goal_status{nullptr};
  std::atomic<int> asked{0}, goals{0}, canceled{0}, all_canceled{0};  // canceled: 받은 목표 하나만, all_canceled: 그 로봇의 목표 모두
  srf_engine::Context context;
  srf_engine::Node node{context, "arm"};
};

struct Fixture {
  Robot live{"live"}, hung{"hung"};
  srf_engine::Context viz;
  std::unique_ptr<srf_viz::qt::VizWindow> window;
  double worst = 0.0;  // 창 스레드가 한 번에 가장 오래 기다린 시간 (ms). 답을 기다리면 5000 이다. ★ 를 바꾸면 설정 파일을 한 번 써서, 바쁜 디스크에서는 100 쯤 나온다
  explicit Fixture(const std::string& plugin = "navigation", bool fresh = true) : viz([this] {
    auto o = options("viz");
    for (auto* robot : {&live, &hung}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
    return o;
  }()), window((fresh ? QSettings("srf", "viz").clear() : void(), std::make_unique<srf_viz::qt::VizWindow>(viz))) {  // fresh: 앞 시험이 고른 ★ 을 되살리지 않는다
    hung.silent = true;
    srf_viz::qt::VizPluginRegistry registry;
    srf_nav::viz::register_qt_plugins(registry, {plugin});
    window->load_plugins(registry, {plugin});
    window->show();
    CHECK(until([&] { return window->model().robots().size() == 2; }));
  }
  template <class Pred>
  bool until(Pred pred, int ms = 8000) {
    for (const auto begin = Clock::now(); ms_since(begin) < ms; std::this_thread::sleep_for(std::chrono::milliseconds(5))) {
      const srf_viz::testing::Waited turn;
      QApplication::processEvents();
      worst = std::max(worst, turn.ms());
      if (pred()) return true;
    }
    return false;
  }
  void look_at(const std::string& app) {
    for (const auto& name : window->model().robots()) if (name.starts_with(app)) window->model().set_focus_robot(name);
  }
  void click(const char* text) {
    for (auto* button : window->findChildren<QPushButton*>()) {
      if (button->text() != text) continue;
      const srf_viz::testing::Waited pressed;
      button->click();
      worst = std::max(worst, pressed.ms());
      return;
    }
    CHECK(false);
  }
  bool says(const char* text) {
    for (auto* label : window->findChildren<QLabel*>()) if (label->text().contains(text)) return true;
    return false;
  }
  bool shows(const char* plugin) {
    for (const char* name : {"planner_server", "controller_server"})
      if (const auto* box = window->findChild<QComboBox*>(name); !box->isEnabled() || box->currentData().toString() != plugin) return false;
    return true;
  }
};
}  // namespace

TEST(qt_navigation_a_silent_reference_does_not_hold_up_the_window) {
  Fixture f;
  f.look_at("live");
  CHECK(f.until([&] { return f.shows("of live"); }));
  f.worst = 0.0;
  f.look_at("hung");
  CHECK(f.until([&] { return f.hung.asked > 0; }));
  CHECK(!f.until([&] { return f.shows("of hung"); }, 1500));
  f.look_at("live");  // 앞의 답을 기다리지 않고 새 ★ 에게 묻는다
  CHECK(f.until([&] { return f.shows("of live"); }, 2000));
  std::printf("worst %.1f ms\n", f.worst);
  CHECK(f.worst < 500.0);
  f.hung.silent = false;
  CHECK(!f.until([&] { return !f.shows("of live"); }, 1000));  // 늦게 온 앞 ★ 의 답은 버린다
}

TEST(qt_navigation_closes_while_a_call_waits) {
  Fixture f;
  f.look_at("hung");
  CHECK(f.until([&] { return f.hung.asked > 0; }));
  const auto begin = Clock::now();
  f.window.reset();
  std::printf("closed in %.1f ms\n", ms_since(begin));
  CHECK(ms_since(begin) < 1000.0);
  f.hung.silent = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  QApplication::processEvents();  // 늦은 답이 없어진 창을 만지지 않는다
}

TEST(qt_navigation_buttons_do_not_hold_up_the_window) {
  Fixture f;
  const auto put = [&] { f.window->scene().set_goal(srf_viz::qt::SceneView::GoalMarker{1.0, 2.0, 0.0, 0.0, true}); };
  const auto placed = [&] { return f.window->scene().goal() && f.window->scene().goal()->draft; };
  f.look_at("live");
  CHECK(f.until([&] { return f.shows("of live"); }));
  put();
  f.worst = 0.0;
  f.click("Go");
  CHECK(f.until([&] { return f.live.goals == 1 && !placed(); }));  // 받아들여지면 도착 표식이 된다

  f.window->model().select_all_targets();
  f.click("Cancel / stop");
  CHECK(f.until([&] { return f.live.all_canceled == 1; }, 1000));  // 답 없는 로봇이 다른 로봇의 취소를 늦추지 않는다

  f.look_at("hung");
  CHECK(f.until([&] { return !f.shows("of live"); }));  // the panel saw it (it looks every 300 ms): only then is a new goal not dropped
  put();
  f.click("Go");
  CHECK(!f.until([&] { return !placed(); }, 500));
  f.click("Cancel / stop");  // 보내는 중에 취소: 늦게 받아들여진 목표도 취소한다
  std::printf("worst %.1f ms\n", f.worst);
  CHECK(f.worst < 500.0);
  f.hung.silent = false;
  CHECK(f.until([&] { return f.hung.goals == 1 && f.hung.canceled == 1; }));
  CHECK(!f.until([&] { return f.says("Going to"); }, 500));
}

// 취소됐다는 goal_status 가 취소의 답보다 먼저 와도, 늦은 답이 그것을 덮지 않는다
TEST(qt_navigation_a_late_answer_does_not_cover_the_goal_status) {
  Fixture f;
  f.look_at("live");
  f.live.goal_status = "driving there";
  CHECK(f.until([&] { return f.says("driving there"); }));
  f.click("Cancel / stop");
  CHECK(f.until([&] { return f.says("cancel requested"); }));  // 아무 말도 없으면 답을 적는다
  f.live.silent = true;
  f.click("Cancel / stop");
  CHECK(f.until([&] { return f.live.all_canceled == 2; }));
  f.live.goal_status = "canceled there";
  CHECK(f.until([&] { return f.says("canceled there"); }));
  f.live.silent = false;
  CHECK(!f.until([&] { return !f.says("canceled there"); }, 700));
}

// 정지했거나 다른 로봇을 고르면 앞에 고르던 것 (모드 · 경유점 · 놓아 둔 목표) 이 남지 않는다: 남으면 그 다음 누르기가 로봇을 움직인다
TEST(qt_navigation_stop_and_another_robot_drop_what_was_chosen) {
  Fixture f;
  f.hung.silent = false;
  auto& scene = f.window->scene();
  const auto put = [&] { scene.set_goal(srf_viz::qt::SceneView::GoalMarker{1.0, 2.0, 0.0, 0.0, true}); };
  const auto press = [&] { emit f.window->map_view().tool_pose(1.0, 2.0, 0.0); };
  const auto quiet = [&] { CHECK(!f.until([] { return false; }, 700)); };
  f.look_at("live");
  CHECK(f.until([&] { return f.shows("of live"); }));

  f.click("Go");
  f.click("Cancel / stop");
  press();
  quiet();
  CHECK(f.live.goals == 0);

  put();
  f.click("Go");
  CHECK(f.until([&] { return f.live.goals == 1 && !scene.goal()->draft; }));
  f.click("Go");  // 두 번 누르기의 두 번째
  press();
  quiet();
  CHECK(f.live.goals == 1);

  f.click("Go");
  f.look_at("hung");
  press();  // 300 ms 마다 보는 것보다 먼저
  f.look_at("live");
  CHECK(!f.until([] { return false; }, 400));
  put();
  f.look_at("hung");
  f.click("Go");
  quiet();
  CHECK(f.hung.goals == 0 && f.live.goals == 1);
}

TEST(qt_navigation_the_chosen_robot_stays_when_the_remembered_one_connects) {
  {
    QSettings saved("srf", "viz");
    saved.setValue("target_reference", "hung"), saved.setValue("targets", "hung");
  }
  Fixture f("navigation", false);
  f.look_at("live");
  CHECK(!f.until([&] { return !f.window->model().focus_robot().starts_with("live"); }, 2500));
}

// 지도 편집기: 조각으로 열고 그대로 저장한다. 답을 기다리는 동안은 탭을 잠그고, 저장하는 중에 창을 닫아도 끝까지 보낸다 (반쯤 쓴 지도를 남기지 않는다)
TEST(qt_map_editor_opens_and_saves_the_whole_map) {
  Fixture f("mapeditor");
  using srf_engine::Json;
  const std::string head = "P5\n300 200\n255\n";
  std::vector<std::uint8_t> map(head.begin(), head.end()), saved;  // 60 kB: 세 조각
  for (int i = 0; i < 300 * 200; ++i) map.push_back(static_cast<std::uint8_t>(i % 251));
  std::mutex mutex;
  std::string yaml;
  std::atomic<int> puts{0};
  f.live.node.create_service<msgs::String, msgs::String>("map_catalog/get_map_image", [&](const msgs::String& message) {
    const auto request = *Json::parse(message.data);
    const auto at = static_cast<std::size_t>(request["offset"].as_int());
    Json reply = Json::object();
    reply["ok"] = true, reply["total"] = static_cast<std::int64_t>(map.size()), reply["yaml"] = std::string("resolution: 0.05\norigin: [0, 0, 0]\n");
    reply["pgm"] = srf_engine::base64::encode(map.data() + at, std::min(map.size() - at, static_cast<std::size_t>(request["length"].as_int())));
    return msgs::String{reply.dump()};
  });
  f.live.node.create_service<msgs::String, msgs::String>("map_catalog/put_map_image", [&](const msgs::String& message) {
    ++puts;
    f.live.wait();
    const auto request = *Json::parse(message.data);
    const auto part = *srf_engine::base64::decode(request["pgm"].as_string());
    std::lock_guard<std::mutex> lock(mutex);
    if (request["offset"].as_int() == 0) saved.clear();
    saved.insert(saved.end(), part.begin(), part.end());
    yaml = request["yaml"].as_string();
    return msgs::String{R"({"ok":true,"message":"saved"})"};
  });
  f.live.node.create_timer(0.1, [&] { f.live.node.publish("map_list", msgs::String{R"([{"name":"hall"}])"}, srf_engine::QOS_LATCHED); });  // 이 스레드에서 내면 ★ 에게만 간다
  f.look_at("live");
  auto* text = f.window->findChild<QPlainTextEdit*>();
  CHECK(text != nullptr);
  const auto press = [&](const char* name) {
    for (auto* button : f.window->findChildren<QPushButton*>()) if (button->text() == name) return button->click();
    CHECK(false);
  };
  const auto press_yes = [&](const char* name) {
    QTimer::singleShot(200, [] { if (auto* asks = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) asks->button(QMessageBox::Yes)->click(); });
    press(name);
  };
  const auto save = [&] { press_yes("Save (overwrite)"); };
  CHECK(f.until([&] {
    for (auto* box : f.window->findChildren<QComboBox*>()) if (box->currentText() == "hall") return true;
    return false;
  }));
  press("Open");
  CHECK(f.until([&] { return f.says("hall 300×200"); }));
  text->setPlainText("resolution: 0.1\norigin: [0, 0, 0]\n");
  f.live.silent = true;
  save();
  f.worst = 0.0;
  CHECK(f.until([&] { return puts == 1; }));
  CHECK(!f.until([&] { return text->isEnabled(); }, 300));
  CHECK(f.worst < 500.0);
  f.live.silent = false;
  CHECK(f.until([&] { return f.says("hall: saved") && text->isEnabled(); }));
  CHECK(puts == 3);
  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(saved == map);
    CHECK(yaml == "resolution: 0.1\norigin: [0, 0, 0]\n");
    saved.clear();
  }

  f.live.node.create_service<srf_map::DeleteMapRequest, srf_map::DeleteMapResponse>("map_catalog/delete_map", [](const srf_map::DeleteMapRequest& request) {
    return srf_map::DeleteMapResponse{false, "not " + request.map_url};
  });
  CHECK(!f.until([] { return false; }, 500));  // until the viewer knows it
  press_yes("Delete the map");
  CHECK(f.until([&] { return f.says("not deleted: not hall"); }));  // 거절되면 연 지도를 그대로 둔다

  f.live.silent = true;
  save();
  CHECK(f.until([&] { return puts == 4; }));
  std::thread answers([&] { std::this_thread::sleep_for(std::chrono::milliseconds(300)), f.live.silent = false; });
  f.window.reset();
  answers.join();
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(saved == map);
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_nav_viz_qt_tests_config", 1);  // 사용자의 설정 (~/.config/srf/viz.conf) 을 안 쓴다
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
