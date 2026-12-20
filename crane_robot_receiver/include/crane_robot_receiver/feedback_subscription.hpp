// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_ROBOT_RECEIVER__FEEDBACK_SUBSCRIPTION_HPP_
#define CRANE_ROBOT_RECEIVER__FEEDBACK_SUBSCRIPTION_HPP_

#include <array>
#include <crane_robot_receiver/robot_feedback_protocol.hpp>
#include <cstddef>
#include <cstdint>

// feedback 購読パケット（6B）。配置と意味は
// https://github.com/ibis-ssl/specs/blob/main/common/feedback_subscription.md が正本。
// CM4 は購読パケットの送信元 ip:port へ feedback を unicast で返す。
namespace crane::robot_receiver::feedback_subscription
{
constexpr size_t PACKET_SIZE = 6;
constexpr uint8_t SYNC0 = 0xAB;
constexpr uint8_t SYNC1 = 0x5B;
constexpr uint8_t VERSION = 1;
constexpr uint8_t MAX_TTL_S = 60;
constexpr int DEFAULT_PORT = 12360;

// ttl_s は MAX_TTL_S 以下に丸める。0 は購読解除。
inline auto encode(uint8_t ttl_s) -> std::array<char, PACKET_SIZE>
{
  if (ttl_s > MAX_TTL_S) ttl_s = MAX_TTL_S;
  std::array<char, PACKET_SIZE> p{};
  p[0] = static_cast<char>(SYNC0);
  p[1] = static_cast<char>(SYNC1);
  p[3] = static_cast<char>(VERSION);
  p[4] = static_cast<char>(ttl_s);
  p[5] = 0;
  p[2] = static_cast<char>(protocol::crc8(p, 3, PACKET_SIZE));
  return p;
}
}  // namespace crane::robot_receiver::feedback_subscription

#endif  // CRANE_ROBOT_RECEIVER__FEEDBACK_SUBSCRIPTION_HPP_
