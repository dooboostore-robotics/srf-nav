#pragma once
#include <string>

#include "srf_engine/net/origin.hpp"

namespace srf_engine {
class Context;
}

namespace srf_nav::viz {

// 지도를 다른 로봇으로 복사한다 (web · Qt): 원본 로봇 (from) 에서 파일을 읽어 (get_map_file) to 에 쓴다 (put_map_file) — 로봇끼리는 이어져 있지 않아 이 PC 가 중개한다.
//   지도 = map.yaml · map.pgm (꼭) + map.id · markers.yaml · surface.ply · splats.ply · slam_state.bin (있으면). 실패하면 까닭을 던진다. 작업 스레드에서 부른다
void copy_map_files(srf_engine::Context& context, const srf_engine::net::AppFilter& from, const srf_engine::net::AppFilter& to, const std::string& name, const std::string& as);

}  // namespace srf_nav::viz
