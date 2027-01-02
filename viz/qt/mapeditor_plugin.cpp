#include "mapeditor_plugin.hpp"

#include <QComboBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

#include "core/map_text.hpp"  // srf-map
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "srf_viz/qt/translator.hpp"

namespace srf_nav::viz {

using namespace srf_viz::qt;

namespace {
constexpr int kChunk = 30000;  // 원본 바이트 (base64 로 40000자 < 서비스 문자열 한도 64KB)
constexpr std::size_t kUndoLimit = 30;
}  // namespace

// 지도 그림판: 왼쪽 드래그 = 칠하기 (한 획이 undo 한 단계) 또는 출발 위치 (클릭 = 위치, 끌기 = 방향),
// 휠 = 커서 자리 확대·축소, 가운데·오른쪽 드래그 = 이동.
class MapCanvas final : public QWidget {
 public:
  enum class Tool { Occupied, Free, Unknown, Start };
  struct Start { double x = 0, y = 0, yaw = 0; };

  explicit MapCanvas(QWidget* parent) : QWidget(parent) {
    setMinimumSize(320, 240);
    setCursor(Qt::CrossCursor);
    setMouseTracking(false);
  }

  void load(Pgm pgm, MapGeo geo, std::optional<Start> start) {
    pgm_ = std::move(pgm);
    geo_ = geo;
    start_ = start;
    start_changed_ = dirty_ = false;
    undo_.clear();
    rebuild();
    fit();
  }
  void clear() { pgm_.reset(); start_.reset(); dirty_ = start_changed_ = false; update(); }
  void set_geo(MapGeo geo) { geo_ = geo; update(); }
  void set_tool(Tool tool) { tool_ = tool; }
  void set_brush(int radius) { brush_ = radius; }
  [[nodiscard]] bool has_map() const { return pgm_.has_value(); }
  [[nodiscard]] bool dirty() const { return dirty_; }
  void mark_saved() { dirty_ = start_changed_ = false; }
  [[nodiscard]] const Pgm& pgm() const { return *pgm_; }
  [[nodiscard]] const std::optional<Start>& start() const { return start_; }
  [[nodiscard]] bool start_changed() const { return start_changed_; }
  void undo() {
    if (!pgm_ || undo_.empty()) return;
    pgm_->data = std::move(undo_.back());
    undo_.pop_back();
    dirty_ = true;
    rebuild();
  }
  void zoom_by(double factor, QPointF at) {
    if (!pgm_) return;
    const double next = std::clamp(zoom_ * factor, 0.5, 32.0);
    const QPointF image_point = (at - pan_) / zoom_;
    zoom_ = next;
    pan_ = at - image_point * zoom_;
    update();
  }
  void fit() {
    if (!pgm_) return;
    zoom_ = std::clamp(std::min(width() / double(pgm_->width), height() / double(pgm_->height)), 0.5, 32.0);
    pan_ = {(width() - pgm_->width * zoom_) / 2, (height() - pgm_->height * zoom_) / 2};
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.fillRect(rect(), QColor(0x88, 0x88, 0x88));
    if (!pgm_) return;
    p.translate(pan_);
    p.scale(zoom_, zoom_);
    p.drawImage(0, 0, image_);
    if (start_) {  // 출발 위치: 점 + 방향 화살표
      double px = 0, py = 0;
      geo_.to_pixel(pgm_->height, start_->x, start_->y, px, py);
      px += 0.5; py += 0.5;
      const double len = 0.25 / geo_.res;
      p.setPen(QPen(QColor(0x2e, 0xe6, 0xa6), std::max(1.0, 2 / zoom_)));
      p.setBrush(QColor(0x2e, 0xe6, 0xa6));
      p.drawEllipse(QPointF(px, py), std::max(1.5, 5 / zoom_), std::max(1.5, 5 / zoom_));
      p.drawLine(QPointF(px, py), QPointF(px + std::cos(start_->yaw) * len, py - std::sin(start_->yaw) * len));
    }
  }
  void mousePressEvent(QMouseEvent* e) override {
    if (!pgm_) return;
    if (e->button() != Qt::LeftButton) { pan_from_ = e->position() - pan_; panning_ = true; return; }
    painting_ = true;
    last_.reset();
    if (tool_ == Tool::Start) { place_start(e->position(), true); return; }
    undo_.push_back(pgm_->data);
    if (undo_.size() > kUndoLimit) undo_.erase(undo_.begin());
    paint_at(e->position());
  }
  void mouseMoveEvent(QMouseEvent* e) override {
    if (panning_) { pan_ = e->position() - pan_from_; update(); return; }
    if (!painting_) return;
    if (tool_ == Tool::Start) place_start(e->position(), false); else paint_at(e->position());
  }
  void mouseReleaseEvent(QMouseEvent*) override { painting_ = panning_ = false; }
  void wheelEvent(QWheelEvent* e) override { zoom_by(e->angleDelta().y() > 0 ? 1.25 : 0.8, e->position()); }

 private:
  [[nodiscard]] QPoint to_cell(const QPointF& screen) const {
    const QPointF p = (screen - pan_) / zoom_;
    return {static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y()))};
  }
  void rebuild() {
    image_ = QImage(pgm_->width, pgm_->height, QImage::Format_Grayscale8);
    for (int y = 0; y < pgm_->height; ++y) {
      std::copy_n(pgm_->data.begin() + static_cast<std::ptrdiff_t>(y) * pgm_->width, pgm_->width, image_.scanLine(y));
    }
    update();
  }
  void place_start(const QPointF& screen, bool first) {
    const QPoint c = to_cell(screen);
    double x = 0, y = 0;
    geo_.to_world(pgm_->height, c.x(), c.y(), x, y);
    if (first) start_ = Start{x, y, start_ ? start_->yaw : 0.0};
    else start_->yaw = std::atan2(y - start_->y, x - start_->x);
    start_changed_ = dirty_ = true;
    update();
  }
  void paint_at(const QPointF& screen) {
    const QPoint c = to_cell(screen);
    const std::uint8_t value = tool_ == Tool::Occupied ? kPgmOccupied : tool_ == Tool::Free ? kPgmFree : kPgmUnknown;
    const QPoint from = last_.value_or(c);  // 이전 점과 이어 칠한다 (빠르게 끌어도 끊기지 않게)
    const int steps = std::max({std::abs(c.x() - from.x()), std::abs(c.y() - from.y()), 1});
    const int r = brush_ - 1;
    for (int s = 0; s <= steps; ++s) {
      const int cx = static_cast<int>(std::lround(from.x() + double(c.x() - from.x()) * s / steps));
      const int cy = static_cast<int>(std::lround(from.y() + double(c.y() - from.y()) * s / steps));
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int x = cx + dx, y = cy + dy;
          if (dx * dx + dy * dy <= r * r + r && x >= 0 && y >= 0 && x < pgm_->width && y < pgm_->height) {
            pgm_->data[static_cast<std::size_t>(y) * pgm_->width + x] = value;
          }
        }
      }
    }
    last_ = c;
    dirty_ = true;
    rebuild();
  }

  std::optional<Pgm> pgm_;
  MapGeo geo_;
  std::optional<Start> start_;
  QImage image_;
  std::vector<std::vector<std::uint8_t>> undo_;
  std::optional<QPoint> last_;
  QPointF pan_{0, 0}, pan_from_;
  double zoom_ = 4;
  int brush_ = 3;
  Tool tool_ = Tool::Occupied;
  bool painting_ = false, panning_ = false, dirty_ = false, start_changed_ = false;
};

MapEditorPlugin::MapEditorPlugin() : VizPlugin({"mapeditor", "srf-nav.common.map_editor", "1.0", {"map_list"}}) {}
MapEditorPlugin::~MapEditorPlugin() { shutdown(); }

void MapEditorPlugin::set_status(const QString& text) { status_->setText(text); }

void MapEditorPlugin::initialize(VizHost& host) {
  host.add_lang(SRF_NAV_LANG);
  if (active_) return;
  host_ = &host;
  register_codecs();  // map_catalog calls go to a robot over the peer network
  tab_ = new QWidget();
  auto* layout = new QVBoxLayout(tab_);
  auto* bar = new QHBoxLayout();
  layout->addLayout(bar);

  map_combo_ = new QComboBox(tab_);
  map_combo_->setMinimumWidth(180);
  bar->addWidget(srf_viz::qt::say(new QLabel(tab_), "srf-nav.mapeditor.map"));
  bar->addWidget(map_combo_);
  auto button = [&](const char* text, auto&& on_click) {
    auto* b = srf_viz::qt::say(new QPushButton(tab_), text);
    connect(b, &QPushButton::clicked, this, on_click);
    bar->addWidget(b);
    return b;
  };
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.open"), [this] { open_map(); });

  canvas_ = new MapCanvas(tab_);
  auto* tool = new QComboBox(tab_);
  for (const char* name : {srf_viz::i18n::tr_later("srf-nav.mapeditor.obstacle_black"), srf_viz::i18n::tr_later("srf-nav.mapeditor.free_white"), srf_viz::i18n::tr_later("srf-nav.mapeditor.unknown_gray"), srf_viz::i18n::tr_later("srf-nav.mapeditor.start_of_the_robot_click")}) {
    const int index = tool->count();
    tool->addItem(QString());
    srf_viz::qt::on_language(tool, [tool, index, name] { tool->setItemText(index, QObject::tr(name)); });
  }
  connect(tool, &QComboBox::currentIndexChanged, this, [this](int i) { canvas_->set_tool(static_cast<MapCanvas::Tool>(i)); });
  auto* brush = new QSpinBox(tab_);
  brush->setRange(1, 15);
  brush->setValue(3);
  srf_viz::qt::on_language(brush, [brush] { brush->setPrefix(QObject::tr("srf-nav.mapeditor.brush") + " "); });
  connect(brush, &QSpinBox::valueChanged, this, [this](int v) { canvas_->set_brush(v); });
  bar->addWidget(tool);
  bar->addWidget(brush);
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.undo"), [this] { canvas_->undo(); });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.zoom_in"), [this] { canvas_->zoom_by(1.5, QPointF(canvas_->width() / 2.0, canvas_->height() / 2.0)); });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.zoom_out"), [this] { canvas_->zoom_by(1 / 1.5, QPointF(canvas_->width() / 2.0, canvas_->height() / 2.0)); });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.fit"), [this] { canvas_->fit(); });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.save_overwrite"), [this] {
    if (!canvas_->has_map()) { set_status(QObject::tr("srf-nav.mapeditor.open_a_map_first")); return; }
    if (QMessageBox::question(tab_, QObject::tr("srf-nav.mapeditor.save"), QObject::tr("srf-nav.mapeditor.overwrite_the_original_stays_in").arg(QString::fromStdString(name_))) == QMessageBox::Yes) {
      save(name_, true);
    }
  });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.save_as"), [this] { save_as(); });
  button(srf_viz::i18n::tr_later("srf-nav.mapeditor.delete_the_map"), [this] { delete_map(); });
  bar->addStretch();

  yaml_ = new QPlainTextEdit(tab_);
  srf_viz::qt::say(yaml_, "srf-nav.mapeditor.map_yaml_resolution_origin_thresholds", "placeholderText");
  yaml_->setMaximumHeight(130);
  yaml_->setFont(QFont("monospace"));
  connect(yaml_, &QPlainTextEdit::textChanged, this, [this] {
    yaml_dirty_ = true;
    canvas_->set_geo(MapGeo::from_yaml(yaml_->toPlainText().toStdString()));
  });
  status_ = srf_viz::qt::say(new QLabel(tab_), "srf-nav.mapeditor.choose_a_map");
  layout->addWidget(canvas_, 1);
  layout->addWidget(yaml_);
  layout->addWidget(status_);

  host.add_tab(tab_, srf_viz::i18n::english("srf-nav.common.map_editor"));
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &MapEditorPlugin::refresh_list);
  timer_->start(1000);
  active_ = true;
  refresh_list();
}

void MapEditorPlugin::shutdown() {
  if (!active_) return;
  active_ = false;
  if (timer_ != nullptr) timer_->stop();
  if (tab_ != nullptr) { tab_->deleteLater(); tab_ = nullptr; }
}

void MapEditorPlugin::refresh_list() {
  const auto list = host_->model().map_list();
  const std::string text = list ? list->data : std::string();
  if (text == list_text_) return;
  list_text_ = text;
  const QString keep = map_combo_->currentText();
  QSignalBlocker blocker(map_combo_);
  map_combo_->clear();
  for (const auto& map : srf_map::viz::map_entries(text)) map_combo_->addItem(QString::fromStdString(map.name));
  const int index = map_combo_->findText(keep);
  if (index >= 0) map_combo_->setCurrentIndex(index);
}

// 로봇에게 부르는 동안 탭을 잠근다: 그 사이 고친 것이 저장한 것 · 연 것과 섞이지 않게
template <class Work, class Done>
void MapEditorPlugin::call(Work work, Done done) {
  tab_->setEnabled(false);
  srf_viz::qt::run_in_background(tab_, std::move(work), [this, done = std::move(done)](auto result, const std::string& error) {
    if (!active_) return;
    tab_->setEnabled(true);
    done(std::move(result), error);
  });
}

void MapEditorPlugin::open_map() {
  const QString name = map_combo_->currentText();
  if (name.isEmpty()) return;
  if ((canvas_->dirty() || yaml_dirty_) &&
      QMessageBox::question(tab_, QObject::tr("srf-nav.mapeditor.open"), QObject::tr("srf-nav.mapeditor.there_are_changes_that_are")) != QMessageBox::Yes) {
    return;
  }
  struct Loaded {
    srf_engine::Json first;
    Pgm pgm;
  };
  call([&node = host_->model().node(), name = name.toStdString()] {
    // 서비스 문자열이 64KB 까지라 조각으로 받는다
    std::vector<std::uint8_t> all;
    srf_engine::Json first;
    for (std::int64_t total = -1; total < 0 || static_cast<std::int64_t>(all.size()) < total;) {
      srf_engine::Json request = srf_engine::Json::object();
      request["name"] = name;
      request["offset"] = static_cast<std::int64_t>(all.size());
      request["length"] = kChunk;
      const auto reply = srf_engine::Json::parse(
          node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(
              "map_catalog/get_map_image", srf_engine::msgs::String{request.dump()}).data).value_or(srf_engine::Json::object());
      if (!reply["ok"].as_bool()) throw std::runtime_error(reply["message"].as_string(srf_viz::tr("srf-nav.mapeditor.no_answer")));
      if (total < 0) { first = reply; total = reply["total"].as_int(); }
      const auto part = srf_engine::base64::decode(reply["pgm"].as_string());
      if (!part || part->empty()) throw std::runtime_error(srf_viz::tr("srf-nav.mapeditor.the_map_was_cut_off"));
      all.insert(all.end(), part->begin(), part->end());
    }
    auto pgm = parse_pgm(all);
    if (!pgm) throw std::runtime_error(srf_viz::tr("srf-nav.mapeditor.not_a_p5_pgm"));
    return Loaded{std::move(first), std::move(*pgm)};
  }, [this, name](std::optional<Loaded> loaded, const std::string& error) {
    if (!loaded) {
      set_status(QObject::tr("srf-nav.mapeditor.cannot_open").arg(QString::fromStdString(error)));
      return;
    }
    const auto& first = loaded->first;
    std::optional<MapCanvas::Start> start;
    if (first.contains("start") && first["start"].is_object()) {
      start = MapCanvas::Start{first["start"]["x"].as_double(), first["start"]["y"].as_double(), first["start"]["yaw"].as_double()};
    }
    const std::string yaml = first["yaml"].as_string();
    QSignalBlocker blocker(yaml_);
    yaml_->setPlainText(QString::fromStdString(yaml));
    yaml_dirty_ = false;
    name_ = name.toStdString();
    const int w = loaded->pgm.width, h = loaded->pgm.height;
    canvas_->load(std::move(loaded->pgm), MapGeo::from_yaml(yaml), start);
    set_status(QString("%1 %2×%3").arg(name).arg(w).arg(h));
  });
}

void MapEditorPlugin::save(const std::string& name, bool overwrite) {
  if (!canvas_->has_map()) { set_status(QObject::tr("srf-nav.mapeditor.open_a_map_first")); return; }
  set_status(QObject::tr("srf-nav.mapeditor.saving").arg(QString::fromStdString(name)));
  srf_engine::Json request = srf_engine::Json::object();
  request["name"] = name;
  request["from"] = overwrite ? std::string() : name_;
  request["yaml"] = yaml_->toPlainText().toStdString();
  if (canvas_->start_changed() && canvas_->start()) {
    srf_engine::Json start = srf_engine::Json::object();
    start["x"] = canvas_->start()->x;
    start["y"] = canvas_->start()->y;
    start["yaw"] = canvas_->start()->yaw;
    request["start"] = start;
  }
  call([&node = host_->model().node(), request = std::move(request), bytes = pgm_bytes(canvas_->pgm())]() mutable {
    srf_engine::net::detail::call_stop() = nullptr;  // 창을 닫아도 저장은 끝까지 보낸다
    srf_engine::Json reply = srf_engine::Json::object();
    request["total"] = static_cast<std::int64_t>(bytes.size());
    for (std::size_t at = 0; at < bytes.size(); at += kChunk) {
      request["offset"] = static_cast<std::int64_t>(at);
      request["pgm"] = srf_engine::base64::encode(bytes.data() + at, std::min<std::size_t>(kChunk, bytes.size() - at));
      reply = srf_engine::Json::parse(
          node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(
              "map_catalog/put_map_image", srf_engine::msgs::String{request.dump()}).data).value_or(srf_engine::Json::object());
      if (!reply["ok"].as_bool()) break;
    }
    return reply;
  }, [this, name, overwrite](std::optional<srf_engine::Json> reply, const std::string& error) {
    if (!reply) {
      set_status(QObject::tr("srf-nav.mapeditor.not_saved").arg(QString::fromStdString(error)));
      return;
    }
    const bool ok = (*reply)["ok"].as_bool();
    set_status((ok ? QString::fromStdString(name) + ": %1" : QObject::tr("srf-nav.mapeditor.not_saved")).arg(QString::fromStdString((*reply)["message"].as_string())));
    if (ok) {
      canvas_->mark_saved();
      yaml_dirty_ = false;
      if (!overwrite) name_ = name;
    }
  });
}

void MapEditorPlugin::save_as() {
  if (!canvas_->has_map()) { set_status(QObject::tr("srf-nav.mapeditor.open_a_map_first")); return; }
  bool ok = false;
  const QString name = QInputDialog::getText(tab_, QObject::tr("srf-nav.mapeditor.save_as"), QObject::tr("srf-nav.mapeditor.name_of_the_new_map"), QLineEdit::Normal,
                                             QString::fromStdString(name_ + "_edit"), &ok).trimmed();
  if (!ok || name.isEmpty()) return;
  // 이미 있는 이름이면 새로 만드는 것이 아니라 그 지도를 덮어쓰는 것이니 그렇게 알린다 (원본은 .bak 에 남는다)
  const bool exists = map_combo_->findText(name) >= 0;
  const QString question = exists ? QObject::tr("srf-nav.mapeditor.the_map_is_already_there").arg(name)
                                  : QObject::tr("srf-nav.mapeditor.save_it_as_a_new").arg(name);
  if (QMessageBox::question(tab_, "save as", question) == QMessageBox::Yes) save(name.toStdString(), false);
}

void MapEditorPlugin::delete_map() {
  const QString name = map_combo_->currentText();
  if (name.isEmpty() ||
      QMessageBox::question(tab_, QObject::tr("srf-nav.mapeditor.delete_the_map"), QObject::tr("srf-nav.mapeditor.delete_the_whole_folder_of").arg(name)) != QMessageBox::Yes) {
    return;
  }
  call([&node = host_->model().node(), name = name.toStdString()] {
    return node.call_service<srf_map::DeleteMapRequest, srf_map::DeleteMapResponse>("map_catalog/delete_map", srf_map::DeleteMapRequest{name});
  }, [this, name](std::optional<srf_map::DeleteMapResponse> response, const std::string& error) {
    const bool deleted = response && response->result;
    set_status(deleted ? QObject::tr("srf-nav.mapeditor.deleted").arg(name) : QObject::tr("srf-nav.mapeditor.not_deleted").arg(QString::fromStdString(response ? response->message : error)));
    if (deleted && name_ == name.toStdString()) { canvas_->clear(); yaml_->clear(); name_.clear(); yaml_dirty_ = false; }
  });
}

}  // namespace srf_nav::viz
