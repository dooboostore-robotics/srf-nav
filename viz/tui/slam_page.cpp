#include "tui/slam_page.hpp"

#include <utility>

#include "core/map_catalog_model.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/fill_ask.hpp"
#include "srf_viz/tui/menus/action_item.hpp"
#include "srf_viz/tui/menus/info_item.hpp"
#include "srf_viz/tui/menus/toggle_item.hpp"

namespace srf_nav::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;

SlamPage::SlamPage(tui::App& app, MapCatalogModel& model, const core::DeviceStatus& loop)
    : Menu("SLAM · 지도"), app_(app), model_(model), loop_(loop), reader_(std::make_shared<SlamConfigReader>(app.bus().node().context())) {
  rebuild();
}

void SlamPage::tick() {
  if (model_.maps() != shown_maps_) rebuild();
  const std::string robot = app_.bus().robots().label(app_.bus().robots().focus());
  if (robot != std::exchange(robot_, robot)) config_ = {}, next_ = {};
  if (std::chrono::steady_clock::now() >= next_) read_config(false);
}

void SlamPage::read_config(bool fresh) {
  next_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  app_.bus().run([reader = reader_, robot = robot_, fresh] { return reader->read(robot, fresh); }).then(lifetime_.guard(), [this, turn = ++turn_](const core::Result<SlamConfig>& config) {
    if (turn == turn_ && config) config_ = config.value();
  });
}

void SlamPage::set_fill(const std::string& name, const std::string& value) {
  auto filters = app_.bus().robots().target_filters();
  auto task = app_.bus().run([&context = app_.bus().node().context(), filters, node = config_.save->node, name, value] { return set_text_parameter(context, filters, node, name, value); });
  app_.ui().run("채우기", task, lifetime_.guard(), [this](const std::string& failure) {
    app_.ui().toast(failure.empty() ? "저장할 때 채우기를 바꿨습니다" : "채우기 실패: " + failure, failure.empty() ? core::Tone::Info : core::Tone::Error);
    read_config(true);
  });
}

void SlamPage::rebuild() {
  clear_items();
  add<tui::ToggleItem>("t", "SLAM (지도 만들기)", [this] { return model_.mapping(); }, [this](bool on) {
    done(on ? "SLAM 켜기" : "SLAM 끄기", model_.set_mapping(on), on ? "SLAM 을 켰습니다" : "SLAM 을 껐습니다");
  });
  add<tui::ActionItem>("s", "지금 지도 저장", [this] { save(); });
  const auto fills = [this] { return config_.save && config_.save->faces; };
  add<tui::ActionItem>("f", tui::LabelFn([this] { return "저장할 때 3D 면 채우기: " + tui::fill_label(config_.save ? config_.save->fill_3d : ""); }), [this] {
    core::FillChoice fill;
    fill.read(config_.save->fill_3d, config_.save->initial_3d);
    tui::ask_fill(app_.ui(), "저장할 때 3D 면 채우기", fill, [this](const std::string& value) { set_fill("fill_holes_3d", value); });
  }, tui::PredicateFn{}, fills);
  add<tui::ActionItem>("g", tui::LabelFn([this] { return std::string("저장할 때 2D 지도: ") + (config_.save && config_.save->fill_2d == "surface" ? "3D 면으로 (짐작)" : config_.save && config_.save->fill_2d == "none" ? "본 것만" : "작은 모름만"); }), [this] {
    const auto choices = fill_2d_choices(*config_.save);
    std::vector<std::string> labels;
    std::size_t now = 0;
    for (std::size_t i = 0; i < choices.size(); ++i) {
      labels.push_back(choices[i].second + (choices[i].first == "surface" ? " — 안 본 곳을 짐작으로" : ""));
      if (choices[i].first == config_.save->fill_2d) now = i;
    }
    app_.ui().select("저장할 때 2D 지도", labels, [this, choices](std::optional<std::size_t> picked) {
      if (picked) set_fill("fill_holes_2d", choices[*picked].first);
    }, now);
  }, tui::PredicateFn{}, fills);
  add<tui::ActionItem>("u", "지도 내려놓기 (unload)", [this] { done("내려놓기", model_.unload(), "지도를 내려놓았습니다"); });
  shown_maps_ = model_.maps();
  if (shown_maps_.empty()) add<tui::InfoItem>("저장된 지도가 없습니다 (map_list)");
  for (std::size_t i = 0; i < shown_maps_.size(); ++i) {
    const std::string name = shown_maps_[i].name;  // 글 = 이름 · origin/id (web · Qt 와 같다)
    add<tui::ActionItem>(i < 9 ? std::to_string(i + 1) : std::string(), name + map_id_text(shown_maps_, name, false), [this, name] { open_map(name); });
  }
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
    count("loop", "loop_closures", "찾아봄 " + core::DeviceStatus::value(*loop, "loop_attempts"));
  }
  lines.push_back({.text = "불러온 지도", .value = value(model_.loaded_map())});
  lines.push_back({.text = "지도 상태", .value = value(model_.map_status())});
  lines.push_back({.text = "충돌 감시", .value = value(model_.collision_status())});
  lines.push_back({""});
  lines.push_back({"지도 " + std::to_string(shown_maps_.size()) + "개 — 고르면 불러오기 · 지우기", core::Tone::Dim});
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

void SlamPage::open_map(const std::string& name) {
  app_.ui().select(name, {"불러오기", "지우기"}, [this, name](std::optional<std::size_t> picked) {
    if (!picked) return;
    if (*picked == 0) {
      done("불러오기", model_.load(name), name + " 을(를) 불러오는 중");
      return;
    }
    core::ConfirmSpec spec;
    spec.title = "지도 지우기";
    spec.body = {"로봇에 저장된 지도 \"" + name + "\" 을(를) 지웁니다. 되돌릴 수 없습니다."};
    spec.question = "지울까요?";
    spec.danger = true;
    app_.ui().confirm(spec, [this, name](bool yes) {
      if (yes) done("지우기", model_.remove(name), name + " 을(를) 지웠습니다");
    });
  });
}

void SlamPage::save() {
  core::InputSpec spec;
  spec.title = "지도 저장";
  spec.body = {"비워 두면 로봇이 이름을 붙입니다."};
  spec.prompt = "이름";
  app_.ui().input(spec, [this](std::optional<std::string> name) {
    if (name) done("저장", model_.save(*name), "저장했습니다" + (name->empty() ? std::string() : ": " + *name));
  });
}

void SlamPage::done(const std::string& label, core::Task<core::Unit> task, std::string ok_text) {
  app_.ui().run(label, task, lifetime_.guard(), [this, ok_text = std::move(ok_text)](const core::Unit&) { app_.ui().toast(ok_text); });
}

}  // namespace srf_nav::viz
