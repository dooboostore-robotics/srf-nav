#include "core/map_copy.hpp"

#include <stdexcept>
#include <utility>

#include "srf_engine/context.hpp"
#include "srf_map/map_srv.hpp"

namespace srf_nav::viz {

void copy_map_files(srf_engine::Context& context, const srf_engine::net::AppFilter& from, const srf_engine::net::AppFilter& to, const std::string& name, const std::string& as) {
  for (const std::string file : {"map.yaml", "map.pgm", "map.id", "markers.yaml", "surface.ply", "splats.ply", "slam_state.bin"}) {
    auto got = context.services().call<srf_map::GetMapFileRequest, srf_map::GetMapFileResponse>("map_catalog/get_map_file", {name, file}, from);
    if (!got.result) {
      if (file == "map.yaml" || file == "map.pgm") throw std::runtime_error(file + " 를 읽지 못했다: " + got.message);
      continue;
    }
    const auto put = context.services().call<srf_map::PutMapFileRequest, srf_map::PutMapFileResponse>("map_catalog/put_map_file", {as, file, std::move(got.data)}, to);
    if (!put.result) throw std::runtime_error(file + " 를 쓰지 못했다: " + put.message);
  }
}

}  // namespace srf_nav::viz
