#include "tui/slam_page.hpp"

#include <utility>

#include "core/slam_model.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/toggle_item.hpp"

namespace srf_nav::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;

SlamPage::SlamPage(tui::App& app, SlamModel& model, const core::DeviceStatus& loop)
    : Menu("SLAM"), app_(app), model_(model), loop_(loop), reader_(std::make_shared<SlamConfigReader>(app.bus().node().context())) {
  add<tui::ToggleItem>("t", srf_viz::i18n::tr_later("srf-nav.slam.slam_makes_a_map"), [this] { return model_.mapping(); }, [this](bool on) {
    done(on ? srf_viz::tr("srf-nav.slam.start_slam") : srf_viz::tr("srf-nav.slam.stop_slam"), model_.set_mapping(on), on ? srf_viz::tr("srf-nav.slam.slam_is_on") : srf_viz::tr("srf-nav.slam.slam_is_off"));
  });
}

void SlamPage::tick() {
  const std::string robot = app_.bus().robots().label(app_.bus().robots().focus());
  if (robot != std::exchange(robot_, robot)) config_ = {}, next_ = {};
  if (std::chrono::steady_clock::now() >= next_) read_config();
}

void SlamPage::read_config() {
  next_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  app_.bus().run([reader = reader_, robot = robot_] { return reader->read(robot); }).then(lifetime_.guard(), [this, turn = ++turn_](const core::Result<SlamConfig>& config) {
    if (turn == turn_ && config) config_ = config.value();
  });
}

tui::Lines SlamPage::center_lines() {
  const auto value = [](const std::string& s) { return s.empty() ? std::string("-") : s; };
  tui::Lines lines;
  lines.push_back({.text = "SLAM", .bold = true, .value = model_.slam_status()});
  if (model_.mapping()) lines.back().figure = core::Flow{};  // 끄기 전까지 끝이 없는 일
  if (const auto loop = loop_.current()) {  // 물결 = 진단마다 새로 생긴 수
    const auto count = [&](const char* label, const char* key, std::string note) {
      lines.push_back({.text = label, .figure = core::Wave{core::steps(loop_.history(key))}, .value = core::DeviceStatus::value(*loop, key), .note = std::move(note)});
    };
    count("keyframe", "keyframes", "");
    count("loop", "loop_closures", srf_viz::i18n::text("srf-nav.slam.tried", core::DeviceStatus::value(*loop, "loop_attempts").c_str()));
  }
  lines.push_back({.text = srf_viz::tr("srf-nav.slam.collision_monitor"), .value = value(model_.collision_status())});
  if (!robot_.empty()) {
    using Kind = SlamConfig::Row::Kind;
    for (const auto& row : config_.rows()) {
      if (row.kind == Kind::Node) lines.push_back({""});
      const auto tone = row.attention ? core::Tone::Warn : row.kind == Kind::Note ? core::Tone::Dim : core::Tone::Normal;
      lines.push_back({.text = row.left, .tone = tone, .bold = row.kind == Kind::Title || row.kind == Kind::Node, .value = row.right});
    }
  }
  return lines;
}

void SlamPage::done(const std::string& label, core::Task<core::Unit> task, std::string ok_text) {
  app_.ui().run(label, task, lifetime_.guard(), [this, ok_text = std::move(ok_text)](const core::Unit&) { app_.ui().toast(ok_text); });
}

}  // namespace srf_nav::viz
