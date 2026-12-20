// gzip 展開済みの公式 SSL_LOG_FILE v1 を読み、記録された追跡元を照合する。
#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <string>

#include "ssl_vision_wrapper_tracked.pb.h"

namespace
{
uint32_t u32(const unsigned char * p)
{
  return (uint32_t{p[0]} << 24) | (uint32_t{p[1]} << 16) | (uint32_t{p[2]} << 8) | p[3];
}
struct Counts
{
  std::set<std::string> uuids;
  size_t packets = 0;
  size_t blue7 = 0;
};
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2 && argc != 3) return 2;
  const std::string mode = argv[1];
  std::set<std::string> expected;
  if (mode == "duck" || mode == "both") expected.insert("duck-crane");
  if (mode == "erforce" || mode == "both") expected.insert("ER-FORCE");
  if (expected.empty()) return 2;

  std::array<unsigned char, 16> header{};
  auto read_header = [&]() {
    return static_cast<bool>(std::cin.read(reinterpret_cast<char *>(header.data()), header.size()));
  };
  if (
    !read_header() || std::string(reinterpret_cast<char *>(header.data()), 12) != "SSL_LOG_FILE" ||
    u32(header.data() + 12) != 1)
    return 1;
  std::map<std::string, Counts> tracked;
  while (read_header()) {
    const uint32_t type = u32(header.data() + 8);
    const uint32_t size = u32(header.data() + 12);
    if (size > 64u * 1024u * 1024u) return 1;
    std::string bytes(size, '\0');
    if (size && !std::cin.read(bytes.data(), size)) return 1;
    if (type != 5) continue;  // MESSAGE_SSL_VISION_TRACKER_2020
    robocup_ssl::TrackerWrapperPacket p;
    if (!p.ParseFromString(bytes) || p.uuid().empty() || !expected.count(p.source_name())) {
      std::cerr << "unexpected official-log tracker: " << p.source_name() << '\n';
      return 1;
    }
    auto & entry = tracked[p.source_name()];
    ++entry.packets;
    entry.uuids.insert(p.uuid());
    for (const auto & r : p.tracked_frame().robots()) {
      if (r.robot_id().team() == robocup_ssl::BLUE && r.robot_id().id() == 7) {
        if (argc == 3 && entry.blue7 == 0) {
          std::ofstream sample(
            std::string(argv[2]) + "/" + p.source_name() + ".packet", std::ios::binary);
          if (!sample.write(bytes.data(), bytes.size())) return 1;
        }
        ++entry.blue7;
        break;
      }
    }
  }
  if (!std::cin.eof() || std::cin.gcount() != 0 || tracked.size() != expected.size()) return 1;
  std::set<std::string> sources;
  for (const auto & [name, entry] : tracked) {
    if (entry.uuids.size() != 1 || entry.blue7 < 10) return 1;
    const auto & uuid = *entry.uuids.begin();
    sources.insert(uuid);
    std::cout << mode << " SSL_LOG_FILE v1 type=5: " << name << " uuid=" << uuid
              << " packets=" << entry.packets << " blue7_frames=" << entry.blue7 << '\n';
  }
  return sources.size() == expected.size() ? 0 : 1;
}
