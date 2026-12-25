#include "tui/slam_page.hpp"

#include <utility>

#include "core/map_catalog_model.hpp"
#include "srf_viz/core/i18n.hpp"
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
    : Menu(srf_viz::tr("SLAM · maps")), app_(app), model_(model), loop_(loop), reader_(std::make_shared<SlamConfigReader>(app.bus().node().context())) {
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
  app_.ui().run(srf_viz::tr("Fill"), task, lifetime_.guard(), [this](const std::string& failure) {
    app_.ui().toast(failure.empty() ? std::string(srf_viz::tr("Filling for saves changed")) : srf_viz::i18n::text("Filling not changed: %s", failure.c_str()), failure.empty() ? core::Tone::Info : core::Tone::Error);
    read_config(true);
  });
}

void SlamPage::rebuild() {
  clear_items();
  add<tui::ToggleItem>("t", srf_viz::tr("SLAM (makes a map)"), [this] { return model_.mapping(); }, [this](bool on) {
    done(on ? srf_viz::tr("Start SLAM") : srf_viz::tr("Stop SLAM"), model_.set_mapping(on), on ? srf_viz::tr("SLAM is on") : srf_viz::tr("SLAM is off"));
  });
  add<tui::ActionItem>("s", srf_viz::tr("Save the current map"), [this] { save(); });
  const auto fills = [this] { return config_.save && config_.save->faces; };
  add<tui::ActionItem>("f", tui::LabelFn([this] { return std::string(srf_viz::tr("Fill 3D on save")) + ": " + tui::fill_label(config_.save ? config_.save->fill_3d : ""); }), [this] {
    core::FillChoice fill;
    fill.read(config_.save->fill_3d, config_.save->initial_3d);
    tui::ask_fill(app_.ui(), srf_viz::tr("Fill 3D on save"), fill, [this](const std::string& value) { set_fill("fill_holes_3d", value); });
  }, tui::PredicateFn{}, fills);
  add<tui::ActionItem>("g", tui::LabelFn([this] { return std::string(srf_viz::tr("2D on save")) + ": " + (config_.save && config_.save->fill_2d == "surface" ? srf_viz::tr("from the 3D faces") : config_.save && config_.save->fill_2d == "none" ? srf_viz::tr("Seen only") : srf_viz::tr("small gaps")); }), [this] {
    const auto choices = fill_2d_choices(*config_.save);
    std::vector<std::string> labels;
    std::size_t now = 0;
    for (std::size_t i = 0; i < choices.size(); ++i) {
      labels.push_back(choices[i].second + (choices[i].first == "surface" ? std::string(" · ") + srf_viz::tr("only faces the camera saw") : ""));
      if (choices[i].first == config_.save->fill_2d) now = i;
    }
    app_.ui().select(srf_viz::tr("2D on save"), labels, [this, choices](std::optional<std::size_t> picked) {
      if (picked) set_fill("fill_holes_2d", choices[*picked].first);
    }, now);
  }, tui::PredicateFn{}, fills);
  add<tui::ActionItem>("u", srf_viz::tr("Unload the map"), [this] { done(srf_viz::tr("Unload"), model_.unload(), srf_viz::tr("The map is unloaded")); });
  shown_maps_ = model_.maps();
  if (shown_maps_.empty()) add<tui::InfoItem>(srf_viz::tr("No saved maps (map_list)"));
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
    count("loop", "loop_closures", srf_viz::i18n::text("tried %s", core::DeviceStatus::value(*loop, "loop_attempts").c_str()));
  }
  lines.push_back({.text = srf_viz::tr("Loaded map"), .value = value(model_.loaded_map())});
  lines.push_back({.text = srf_viz::tr("Map state"), .value = value(model_.map_status())});
  lines.push_back({.text = srf_viz::tr("Collision monitor"), .value = value(model_.collision_status())});
  lines.push_back({""});
  lines.push_back({srf_viz::i18n::text("%zu maps. Choose one to load or delete it", shown_maps_.size()), core::Tone::Dim});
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
  app_.ui().select(name, {srf_viz::tr("Load"), srf_viz::tr("Delete")}, [this, name](std::optional<std::size_t> picked) {
    if (!picked) return;
    if (*picked == 0) {
      done(srf_viz::tr("Load"), model_.load(name), srf_viz::i18n::text("loading %s", name.c_str()));
      return;
    }
    core::ConfirmSpec spec;
    spec.title = srf_viz::tr("Delete the map");
    spec.body = {srf_viz::i18n::text("Deletes the map saved on the robot: %s. This cannot be undone.", name.c_str())};
    spec.question = srf_viz::tr("Delete it?");
    spec.danger = true;
    app_.ui().confirm(spec, [this, name](bool yes) {
      if (yes) done(srf_viz::tr("Delete"), model_.remove(name), srf_viz::i18n::text("Deleted: %s", name.c_str()));
    });
  });
}

void SlamPage::save() {
  core::InputSpec spec;
  spec.title = srf_viz::tr("Save the map");
  spec.body = {srf_viz::tr("Empty: the robot names it.")};
  spec.prompt = srf_viz::tr("Name");
  app_.ui().input(spec, [this](std::optional<std::string> name) {
    if (name) done(srf_viz::tr("Save"), model_.save(*name), srf_viz::tr("Saved") + (name->empty() ? std::string() : ": " + *name));
  });
}

void SlamPage::done(const std::string& label, core::Task<core::Unit> task, std::string ok_text) {
  app_.ui().run(label, task, lifetime_.guard(), [this, ok_text = std::move(ok_text)](const core::Unit&) { app_.ui().toast(ok_text); });
}

}  // namespace srf_nav::viz
