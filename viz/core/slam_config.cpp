#include "core/slam_config.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <set>
#include <utility>

#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_viz/core/i18n.hpp"

namespace srf_nav::viz {

namespace {
using srf_engine::Json;
namespace msgs = srf_engine::msgs;
namespace rcl = srf_engine::msgs::rcl_interfaces;

constexpr const char* kAppService = "srf/apps/";
constexpr const char* kPlannedService = "planned_nodes";
constexpr auto kReuse = std::chrono::milliseconds(900);
constexpr auto kParameters = std::chrono::seconds(5);  // 다른 화면이 바꾼 것
constexpr auto kSaid = std::chrono::seconds(3);        // 진단은 1 초마다 온다

// SLAM 노드 = 이 토픽들을 내는 노드 (보이는 차례)
constexpr std::array<std::pair<const char*, const char*>, 3> kRoles{{{"odom", srf_viz::i18n::tr_later("Localization")}, {"slam_status", "SLAM"}, {"map_surface", srf_viz::i18n::tr_later("3D map")}}};

std::vector<std::pair<std::string, std::string>> slam_nodes(const Json& endpoints) {  // {노드, 하는 일}
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& [topic, role] : kRoles)
    for (const auto& e : endpoints.as_array()) {
      const std::string node = e["node"].as_string();
      if (!e["publisher"].as_bool() || e["topic"].as_string() != topic || node.empty()) continue;
      if (std::none_of(out.begin(), out.end(), [&](const auto& seen) { return seen.first == node; })) out.emplace_back(node, role);
    }
  return out;
}

bool publishes_status(const Json& endpoints) {
  return std::any_of(endpoints.as_array().begin(), endpoints.as_array().end(), [](const Json& e) { return e["publisher"].as_bool() && e["topic"].as_string() == "slam_status"; });
}

bool has(const Json& names, const std::string& name) {
  return std::any_of(names.as_array().begin(), names.as_array().end(), [&](const Json& one) { return one.as_string() == name; });
}

bool is_minor(const std::string& type) {
  for (const char* package : {"sensor_msgs/", "nav_msgs/", "nvblox_msgs/"})
    if (type.rfind(package, 0) == 0) return false;
  return true;
}
bool every_node(const std::string& topic) { return topic == "parameter_events" || topic == "rosout" || topic == srf_engine::DIAGNOSTICS_TOPIC_NAME; }  // 노드라면 다 낸다: 구성이 아니다
}  // namespace

SlamConfigReader::SlamConfigReader(srf_engine::Context& context) : context_(context) {
  diagnostics_ = context_.topics().subscribe<msgs::DiagnosticArray>(srf_engine::DIAGNOSTICS_TOPIC_NAME, [this](const msgs::DiagnosticArray& array) {
    const std::uint64_t app = srf_engine::net::message_origin().id;
    std::lock_guard<std::mutex> lock(said_mutex_);
    for (const auto& status : array.status) said_[app][status.name] = {status.level, status.message, Clock::now()};
  }, srf_engine::QoS{50});
}

SlamConfigReader::~SlamConfigReader() { diagnostics_.cancel(); }

SlamConfig SlamConfigReader::read(const std::string& app, bool fresh) {
  const auto wanted = app.empty() ? srf_engine::net::AppFilter{} : srf_engine::net::parse_app(app);
  std::lock_guard<std::mutex> lock(mutex_);
  std::set<std::uint64_t> here;
  if (const auto* network = context_.peer_network())
    for (const auto& service : network->remote_services())
      if (service.rfind(kAppService, 0) == 0) here.insert(std::strtoull(service.c_str() + std::char_traits<char>::length(kAppService), nullptr, 16));
  std::erase_if(apps_, [&](const auto& entry) { return here.count(entry.first) == 0; });
  {
    std::lock_guard<std::mutex> said_lock(said_mutex_);
    std::erase_if(said_, [&](const auto& entry) { return here.count(entry.first) == 0; });
  }
  for (const std::uint64_t id : here) {
    if (id == context_.id() || !wanted.matches(id)) continue;
    App& known = apps_[id];
    if (fresh || Clock::now() - known.read_at >= kReuse) known.config = read_app(id, known, fresh), known.read_at = Clock::now();
    if (!known.config.nodes.empty()) return known.config;
  }
  return {};
}

SlamConfigReader::Parameters SlamConfigReader::ask(const std::string& node, bool plugins, const srf_engine::net::AppFilter& to) const {
  Parameters out;
  auto& services = context_.services();
  if (plugins) {  // 실행 중에 갈아 끼운 것까지: {자리: {current: 이름 | [이름 …], available: [{name, description}]}}
    const auto slots = Json::parse(services.call<msgs::String, msgs::String>(node + "/list_plugins", {}, to).data).value_or(Json::object());
    for (const auto& [slot, value] : slots.as_object()) {
      const auto add = [&](const std::string& name) {
        SlamConfig::Plugin plugin{slot, name, {}};
        for (const auto& one : value["available"].as_array())
          if (one["name"].as_string() == name) plugin.description = one["description"].as_string();
        out.plugins.push_back(std::move(plugin));
      };
      if (value["current"].is_array()) for (const auto& name : value["current"].as_array()) add(name.as_string());
      else add(value["current"].as_string());
    }
  }
  const auto names = services.call<rcl::ListParametersRequest, rcl::ListParametersResponse>(node + "/list_parameters", {}, to).result;
  const auto values = services.call<rcl::GetParametersRequest, rcl::GetParametersResponse>(node + "/get_parameters", {names}, to).values;
  std::map<std::string, rcl::ParameterValue> all;
  for (std::size_t i = 0; i < names.size() && i < values.size(); ++i) {
    if (values[i].bool_value) out.on.push_back(names[i]);
    all[names[i]] = values[i];
  }
  if (all.count("fill_holes_3d") != 0)
    out.save = SlamConfig::SaveFill{node, all["fill_holes_3d"].string_value, all["fill_holes_3d_initial"].string_value, all["fill_holes_2d"].string_value, all["fill_holes_2d_initial"].string_value,
                                    all["map_mesh_memory_mb"].double_value > 0.0};
  return out;
}

SlamConfig SlamConfigReader::read_app(std::uint64_t id, App& app, bool fresh) {
  const auto to = srf_engine::net::app_id(id);
  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(id));
  const auto call = [&](const std::string& service) { return Json::parse(context_.services().call<msgs::Empty, msgs::String>(service, {}, to).data).value_or(Json::object()); };
  const Json info = call(kAppService + std::string(hex));
  SlamConfig config;
  config.started = publishes_status(info["endpoints"]);
  const Json plan = !config.started && has(info["services"], kPlannedService) ? call(kPlannedService) : info;
  if (!publishes_status(plan["endpoints"])) return config;  // odom 만 내는 앱: SLAM 이 아니다

  const auto now = Clock::now();
  if (now - app.counted_at >= kReuse) {
    std::map<std::string, double> counts;
    for (const auto& e : info["endpoints"].as_array()) {
      if (e["publisher"].as_bool()) continue;
      const double count = e["received"].as_double() + e["dropped"].as_double() + e["expired"].as_double();
      for (const auto& key : {e["node"].as_string() + "|" + e["topic"].as_string(), "|" + e["topic"].as_string()}) counts[key] = std::max(counts[key], count);
    }
    const double seconds = std::chrono::duration<double>(now - app.counted_at).count();
    app.rates.clear();
    for (const auto& [key, count] : counts)
      if (const auto before = app.counts.find(key); before != app.counts.end() && seconds < 60.0) app.rates[key] = std::max(0.0, count - before->second) / seconds;
    app.counts = std::move(counts), app.counted_at = now;
  }
  const auto nodes = slam_nodes(plan["endpoints"]);
  if (fresh || now - app.asked_at >= kParameters || std::any_of(nodes.begin(), nodes.end(), [&](const auto& node) { return app.parameters.count(node.first) == 0; })) {
    app.asked_at = now;
    for (const auto& [node, role] : nodes) try {
        app.parameters[node] = ask(node, has(plan["services"], node + "/list_plugins"), to);
      } catch (const std::exception&) {  // 파라미터 서비스가 없는 노드 (또는 막 사라졌다): 토픽만 보인다
        app.parameters[node];
      }
  }
  std::map<std::string, Said> said;
  {
    std::lock_guard<std::mutex> lock(said_mutex_);
    if (const auto found = said_.find(id); found != said_.end()) said = found->second;
  }
  std::erase_if(said, [&](const auto& entry) { return now - entry.second.at > kSaid; });

  for (const auto& [name, role] : nodes) {
    const Parameters& parameters = app.parameters[name];
    SlamConfig::Node node{name, role, parameters.plugins, {}, {}, {}, {}};
    std::set<std::string> switches;
    for (const auto& e : plan["endpoints"].as_array()) {
      if (e["node"].as_string() != name) continue;
      SlamConfig::Topic topic{e["topic"].as_string(), e["type"].as_string(), std::nullopt, e["on"].as_bool(true), false, {}, false};
      if (every_node(topic.name)) continue;
      const bool output = e["publisher"].as_bool();
      if (output) switches.insert(e["parameter"].as_string());
      auto& list = output ? node.outputs : node.inputs;
      if (std::any_of(list.begin(), list.end(), [&](const auto& one) { return one.name == topic.name; })) continue;
      topic.minor = is_minor(topic.type);
      for (const auto& key : {output ? std::string() : name + "|" + topic.name, "|" + topic.name})
        if (const auto rate = app.rates.find(key); !topic.hz && (config.started || !output) && rate != app.rates.end()) topic.hz = rate->second;
      if (const auto word = said.find(name + ": " + topic.name); word != said.end()) topic.note = word->second.text, topic.attention = word->second.level > 0, topic.minor = false, said.erase(word);
      list.push_back(std::move(topic));
    }
    for (const auto& [title, word] : said)
      if (title.rfind(name + ": ", 0) == 0 && word.level > 0) node.notes.push_back(title.substr(name.size() + 2) + ": " + word.text);
    std::copy_if(parameters.on.begin(), parameters.on.end(), std::back_inserter(node.features), [&](const std::string& feature) { return switches.count(feature) == 0 && feature != "enable_diagnostics" && feature != "enable_rosout" && feature != "enable_parameter_events"; });  // 셋은 노드라면 다 있다
    if (parameters.save) config.save = parameters.save;
    config.nodes.push_back(std::move(node));
  }
  return config;
}

Json SlamConfig::json() const {
  const auto texts = [](const std::vector<std::string>& list) {
    Json out = Json::array();
    for (const auto& one : list) out.push(one);
    return out;
  };
  const auto topics = [](const std::vector<Topic>& list) {
    Json out = Json::array();
    for (const auto& topic : list) {
      Json one = Json::object();
      one["topic"] = topic.name, one["type"] = topic.type, one["on"] = topic.on, one["minor"] = topic.minor, one["note"] = topic.note, one["attention"] = topic.attention;
      if (topic.hz) one["hz"] = *topic.hz;
      out.push(std::move(one));
    }
    return out;
  };
  Json out = Json::object();
  out["started"] = started;
  Json list = Json::array();
  for (const auto& node : nodes) {
    Json one = Json::object();
    one["name"] = node.name, one["role"] = node.role;
    Json plugins = Json::array();
    for (const auto& plugin : node.plugins) {
      Json entry = Json::object();
      entry["slot"] = plugin.slot, entry["name"] = plugin.name, entry["description"] = plugin.description;
      plugins.push(std::move(entry));
    }
    one["plugins"] = std::move(plugins);
    one["features"] = texts(node.features), one["notes"] = texts(node.notes);
    one["inputs"] = topics(node.inputs), one["outputs"] = topics(node.outputs);
    list.push(std::move(one));
  }
  out["nodes"] = std::move(list);
  if (save) {
    Json one = Json::object();
    one["node"] = save->node, one["fill_3d"] = save->fill_3d, one["initial_3d"] = save->initial_3d, one["fill_2d"] = save->fill_2d, one["initial_2d"] = save->initial_2d, one["faces"] = save->faces;
    out["save"] = std::move(one);
  }
  return out;
}

std::vector<SlamConfig::Row> SlamConfig::rows() const {
  using Kind = Row::Kind;
  if (nodes.empty()) return {{Kind::Title, srf_viz::tr("This app has no SLAM node"), {}, false}};
  std::vector<Row> out{{Kind::Title, srf_viz::tr("Setup in use"), started ? "" : srf_viz::tr("not started"), !started}};
  const auto list = [&](const char* head, const std::vector<Topic>& topics) {
    std::string rest;
    if (!topics.empty()) out.push_back({Kind::Note, head, {}, false});
    for (const auto& topic : topics) {
      if (topic.minor) {
        rest += (rest.empty() ? std::string(srf_viz::tr("others")) + ": " : " · ") + topic.name;
        continue;
      }
      char hz[32] = "";
      if (topic.hz) std::snprintf(hz, sizeof(hz), *topic.hz < 9.95 && *topic.hz > 0.0 ? "%.1f Hz" : "%.0f Hz", *topic.hz);
      out.push_back({Kind::Item, topic.name, !topic.on ? srf_viz::tr("off") : topic.hz ? hz : started ? "– Hz" : "", false});
      if (!topic.note.empty()) out.push_back({Kind::Note, topic.note, {}, topic.attention});
    }
    if (!rest.empty()) out.push_back({Kind::Note, rest, {}, false});
  };
  for (const auto& node : nodes) {
    out.push_back({Kind::Node, srf_viz::tr(node.role.c_str()), node.name, false});
    for (const auto& plugin : node.plugins) out.push_back({Kind::Item, plugin.slot, plugin.name.empty() ? std::string(srf_viz::tr("none")) : plugin.name.substr(plugin.name.rfind(':') + 1), false});
    std::string on;
    for (const auto& feature : node.features) on += (on.empty() ? std::string(srf_viz::tr("on")) + ": " : " · ") + feature;
    if (!on.empty()) out.push_back({Kind::Note, on, {}, false});
    for (const auto& note : node.notes) out.push_back({Kind::Note, note, {}, true});
    list(srf_viz::tr("Receives"), node.inputs), list(srf_viz::tr("Publishes"), node.outputs);
  }
  return out;
}

std::vector<std::pair<std::string, std::string>> fill_2d_choices(const SlamConfig::SaveFill& save) {
  std::vector<std::pair<std::string, std::string>> out{{"none", srf_viz::tr("Seen only")}, {"surface", srf_viz::tr("Drawn from the 3D faces")}};
  for (const auto& value : {save.initial_2d, save.fill_2d})
    if (!value.empty() && std::none_of(out.begin(), out.end(), [&](const auto& one) { return one.first == value; })) out.emplace_back(value, srf_viz::i18n::text("Clears small unknown spots only (%s m)", value.c_str()));
  for (auto& [value, label] : out)
    if (value == save.initial_2d) label = srf_viz::i18n::text("%s (from the settings file)", label.c_str());
  return out;
}

std::string set_text_parameter(srf_engine::Context& context, const std::vector<srf_engine::net::AppFilter>& to, const std::string& node, const std::string& name, const std::string& value) {
  std::string failures;
  rcl::SetParametersRequest request;
  request.parameters.push_back({name, srf_engine::parameter_value_message(value)});
  for (const auto& app : to) {
    std::string why;
    try {
      const auto results = context.services().call<rcl::SetParametersRequest, rcl::SetParametersResponse>(node + "/set_parameters", request, app).results;
      if (results.empty()) why = srf_viz::tr("no answer");
      else if (!results.front().successful) why = results.front().reason;
    } catch (const std::exception& error) {
      why = srf_engine::i18n::local_message(error);
    }
    if (!why.empty()) failures += (failures.empty() ? "" : " · ") + (app.any() ? "" : srf_engine::net::to_string(app) + ": ") + why;
  }
  return failures;
}

}  // namespace srf_nav::viz
