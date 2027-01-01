// 比較試験のための切り替え（マージしない）
#ifndef CRANE_ROBOT_SKILLS__BENCH_ENV_HPP_
#define CRANE_ROBOT_SKILLS__BENCH_ENV_HPP_
#include <cstdlib>
#include <map>
#include <sstream>
#include <string>
namespace crane::skills
{
inline auto benchValue(const std::string & key, double fallback) -> double
{
  static const auto values = [] {
    std::map<std::string, double> m;
    const char * e = std::getenv("BENCH_ORBIT");
    std::stringstream ss(e ? e : "");
    for (std::string item; std::getline(ss, item, ',');) {
      if (const auto p = item.find('='); p != std::string::npos) {
        m[item.substr(0, p)] = std::stod(item.substr(p + 1));
      }
    }
    return m;
  }();
  const auto it = values.find(key);
  return it == values.end() ? fallback : it->second;
}
}  // namespace crane::skills
#endif  // CRANE_ROBOT_SKILLS__BENCH_ENV_HPP_
