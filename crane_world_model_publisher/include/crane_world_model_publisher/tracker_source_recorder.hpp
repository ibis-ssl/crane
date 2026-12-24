// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef CRANE_WORLD_MODEL_PUBLISHER__TRACKER_SOURCE_RECORDER_HPP_
#define CRANE_WORLD_MODEL_PUBLISHER__TRACKER_SOURCE_RECORDER_HPP_

// トラッカーのフレームの送信元・時刻・機体の状態を、記録用のメッセージにまとめる。
// 採用していない送信元も、同じ走行で比べるために残す。
// 制御には使わない。world_model は受信処理の時刻だけを持つので、フレームが表す時刻や
// 送信元は、ここで残さないと bag から分からない。

#include <robocup_ssl_msgs/ssl_vision_wrapper_tracked.pb.h>

#include <algorithm>
#include <chrono>
#include <crane_msgs/msg/tracker_source_status.hpp>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace crane
{
class TrackerSourceRecorder
{
public:
  using Status = crane_msgs::msg::TrackerSourceStatus;

  void record(
    const robocup_ssl::TrackerWrapperPacket & packet, bool selected,
    std::chrono::system_clock::time_point received)
  {
    auto it = std::ranges::find(pending_, packet.uuid(), &Status::uuid);
    if (it == pending_.end()) {
      // 採用していない送信元が次々に現れても、記録とメモリを増やし続けない
      if (!selected && std::ssize(pending_) >= MAX_UNSELECTED) return;
      it = pending_.emplace(pending_.end());
      it->uuid = packet.uuid();
    }
    // source_name は毎パケット必須ではないので、省略されたら分かっている名前を使う
    if (names_.size() > MAX_NAMES) names_.clear();
    if (!packet.source_name().empty()) names_[packet.uuid()] = packet.source_name();
    it->source_name = names_[packet.uuid()];
    // 1 周期の間に採用が切り替わったら、採用した側として残す
    it->selected = it->selected || selected;
    ++it->received_frames;

    const auto & frame = packet.tracked_frame();
    const int64_t received_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(received.time_since_epoch()).count();
    it->frame_number = frame.frame_number();
    it->frame_timestamp = frame.timestamp();
    it->received_stamp.sec = static_cast<int32_t>(received_ns / 1'000'000'000);
    it->received_stamp.nanosec = static_cast<uint32_t>(received_ns % 1'000'000'000);
    it->frame_age_ms =
      static_cast<float>((static_cast<double>(received_ns) * 1e-9 - frame.timestamp()) * 1e3);

    it->robots.clear();
    for (const auto & robot : frame.robots()) {
      constexpr double UNKNOWN = std::numeric_limits<double>::quiet_NaN();
      auto & state = it->robots.emplace_back();
      state.is_yellow = robot.robot_id().team() == robocup_ssl::YELLOW;
      state.id = static_cast<uint8_t>(robot.robot_id().id());
      state.pose.x = robot.pos().x();
      state.pose.y = robot.pos().y();
      state.pose.theta = robot.orientation();
      state.velocity.x = robot.has_vel() ? robot.vel().x() : UNKNOWN;
      state.velocity.y = robot.has_vel() ? robot.vel().y() : UNKNOWN;
      state.velocity.theta = robot.has_vel_angular() ? robot.vel_angular() : UNKNOWN;
      state.visibility = static_cast<float>(robot.has_visibility() ? robot.visibility() : UNKNOWN);
    }
  }

  // 前回の呼び出しの後に届いた送信元を返し、空に戻す
  [[nodiscard]] auto take() -> std::vector<Status> { return std::exchange(pending_, {}); }

private:
  static constexpr std::ptrdiff_t MAX_UNSELECTED = 4;
  static constexpr std::size_t MAX_NAMES = 16;

  std::vector<Status> pending_;
  std::map<std::string, std::string> names_;  // UUID → 名前
};
}  // namespace crane

#endif  // CRANE_WORLD_MODEL_PUBLISHER__TRACKER_SOURCE_RECORDER_HPP_
