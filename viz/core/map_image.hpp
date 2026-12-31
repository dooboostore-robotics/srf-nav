#pragma once

// 지도 편집기의 Qt 와 상관없는 부분: map.pgm (P5) 파싱 · 헤더, map.yaml 의 resolution/origin, 화소 <-> map 좌표.
// web 의 EditedMap.ts 와 같은 규칙이다 (PGM 첫 행이 위쪽 = 가장 큰 y).
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

namespace srf_nav::viz {

constexpr std::uint8_t kPgmOccupied = 0, kPgmFree = 254, kPgmUnknown = 205;

struct Pgm {
  int width = 0, height = 0;
  std::string header;               // 저장할 때 그대로 다시 쓴다
  std::vector<std::uint8_t> data;   // width * height
};

// 주석 (#...) 을 건너뛰고 P5 헤더를 읽는다. 크기가 모자라면 nullopt.
inline std::optional<Pgm> parse_pgm(const std::vector<std::uint8_t>& bytes) {
  std::size_t pos = 0;
  const auto token = [&] {
    for (;;) {
      while (pos < bytes.size() && std::isspace(bytes[pos])) ++pos;
      if (pos >= bytes.size() || bytes[pos] != '#') break;
      while (pos < bytes.size() && bytes[pos] != '\n') ++pos;
    }
    std::string text;
    while (pos < bytes.size() && !std::isspace(bytes[pos])) text += static_cast<char>(bytes[pos++]);
    return text;
  };
  if (token() != "P5") return std::nullopt;
  const int width = std::atoi(token().c_str()), height = std::atoi(token().c_str());
  token();  // maxval
  ++pos;    // 헤더 끝 공백 한 칸
  if (width <= 0 || height <= 0 || pos + static_cast<std::size_t>(width) * height > bytes.size()) return std::nullopt;
  Pgm pgm;
  pgm.width = width;
  pgm.height = height;
  pgm.header.assign(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(pos));
  pgm.data.assign(bytes.begin() + static_cast<std::ptrdiff_t>(pos), bytes.begin() + static_cast<std::ptrdiff_t>(pos + static_cast<std::size_t>(width) * height));
  return pgm;
}

inline std::vector<std::uint8_t> pgm_bytes(const Pgm& pgm) {
  std::vector<std::uint8_t> out(pgm.header.begin(), pgm.header.end());
  out.insert(out.end(), pgm.data.begin(), pgm.data.end());
  return out;
}

struct MapGeo {
  double res = 0.05, ox = 0.0, oy = 0.0;

  // map.yaml 한 줄씩: "resolution: 0.05", "origin: [x, y, yaw]". 없으면 기본값 (web 과 같다).
  static MapGeo from_yaml(const std::string& yaml) {
    MapGeo geo;
    std::size_t at = 0;
    while (at < yaml.size()) {
      const std::size_t end = std::min(yaml.find('\n', at), yaml.size());
      const std::string line = yaml.substr(at, end - at);
      at = end + 1;
      if (line.rfind("resolution:", 0) == 0) {
        const double value = std::atof(line.c_str() + 11);
        if (value > 0) geo.res = value;
      } else if (line.rfind("origin:", 0) == 0) {
        const std::size_t open = line.find('[');
        if (open == std::string::npos) continue;
        char* next = nullptr;
        geo.ox = std::strtod(line.c_str() + open + 1, &next);
        if (next != nullptr && *next == ',') geo.oy = std::strtod(next + 1, nullptr);
      }
    }
    return geo;
  }

  void to_world(int height, double px, double py, double& x, double& y) const {
    x = ox + (px + 0.5) * res;
    y = oy + (height - py - 0.5) * res;
  }
  void to_pixel(int height, double x, double y, double& px, double& py) const {
    px = (x - ox) / res - 0.5;
    py = height - (y - oy) / res - 0.5;
  }
};

}  // namespace srf_nav::viz
