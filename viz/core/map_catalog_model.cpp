#include "core/map_catalog_model.hpp"

#include <stdexcept>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/core/store.hpp"

namespace srf_nav::viz {

using srf_viz::core::Task;
using srf_viz::core::Unit;
namespace msgs = srf_engine::msgs;

namespace {
std::string text_of(const srf_viz::core::TopicSlot<msgs::String>& slot) {
  const auto message = slot.latest();
  return message ? message->data : std::string();
}

// 보는 로봇의 서비스를 작업 스레드에서 부르고, 응답을 check 가 본다 (실패면 던져서 Task 의 오류로)
template <class Req, class Res, class Check>
Task<Unit> call(srf_viz::core::Bus& bus, std::string service, Req request, Check check) {
  return bus.run([&context = bus.node().context(), service = std::move(service), request = std::move(request), check,
                  to = bus.robots().target()] { check(context.services().call<Req, Res>(service, request, to)); });
}

void fail_if(bool failed, const std::string& why) {
  if (failed) throw std::runtime_error(why);
}
}  // namespace

MapCatalogModel::MapCatalogModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store)
    : bus_(bus),
      slam_(store.topic<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      map_name_(store.topic<msgs::String>("map_name", srf_engine::QOS_LATCHED)),
      map_status_(store.topic<msgs::String>("map_status", srf_engine::QOS_LATCHED)),
      collision_(store.topic<msgs::String>("collision_status", srf_engine::QOS_LATCHED)),
      map_list_(store.topic<msgs::String>("map_list", srf_engine::QOS_LATCHED)) {
  register_codecs();  // map_catalog 서비스가 peer 너머 로봇으로 간다
}

std::string MapCatalogModel::slam_status() const {
  const auto s = text_of(slam_);
  return s.empty() ? std::string("idle") : s;
}
std::string MapCatalogModel::loaded_map() const { return text_of(map_name_); }
std::string MapCatalogModel::map_status() const { return text_of(map_status_); }
std::string MapCatalogModel::collision_status() const { return text_of(collision_); }

std::vector<MapEntry> MapCatalogModel::maps() const { return map_entries(text_of(map_list_)); }

Task<Unit> MapCatalogModel::set_mapping(bool on) {
  const std::string target = on ? "mapping" : "idle";
  return call<msgs::String, msgs::Bool>(bus_, "map_catalog/set_slam_mode", msgs::String{target},
                                        [target](const msgs::Bool& r) { fail_if(!r.data, srf_viz::i18n::text("The robot did not switch to %s", target.c_str())); });
}

Task<Unit> MapCatalogModel::load(std::string name) {
  return call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>(
      bus_, "map_catalog/load_map", srf_map::LoadMapRequest{name}, [name](const srf_map::LoadMapResponse& r) {
        fail_if(r.result != srf_map::LoadMapResponse::RESULT_SUCCESS, srf_viz::i18n::text("Could not load %s (code %d)", name.c_str(), static_cast<int>(r.result)));
      });
}

Task<Unit> MapCatalogModel::unload() {
  return call<msgs::Empty, msgs::Empty>(bus_, "map_catalog/unload_map", msgs::Empty{}, [](const msgs::Empty&) {});
}

Task<Unit> MapCatalogModel::save(std::string name) {
  srf_map::SaveMapRequest request;
  request.map_url = std::move(name);
  return call<srf_map::SaveMapRequest, srf_map::SaveMapResponse>(bus_, "map_catalog/save_map", request,
                                                                 [](const srf_map::SaveMapResponse& r) { fail_if(!r.result, srf_viz::tr("The robot could not save it")); });
}

Task<Unit> MapCatalogModel::remove(std::string name) {
  return call<srf_map::DeleteMapRequest, srf_map::DeleteMapResponse>(
      bus_, "map_catalog/delete_map", srf_map::DeleteMapRequest{name},
      [](const srf_map::DeleteMapResponse& r) { fail_if(!r.result, r.message.empty() ? std::string(srf_viz::tr("not deleted")) : r.message); });
}

}  // namespace srf_nav::viz
