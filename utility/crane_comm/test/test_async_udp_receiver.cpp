// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <chrono>
#include <crane_comm/unicast.hpp>
#include <future>
#include <vector>

namespace crane
{
// 審判のメッセージは、反則が重なると 2048 バイトを超える。
// 既定のバッファで、UDP の上限までの大きさを欠けずに受け取れること。
TEST(AsyncUdpReceiverTest, ReceivesLargeDatagramWithoutTruncation)
{
  // 空いているポートを OS に選ばせる
  asio::io_context sender_context;
  asio::ip::udp::socket sender(sender_context, asio::ip::udp::v4());
  const auto loopback = asio::ip::address_v4::loopback();
  int port = 0;
  {
    asio::ip::udp::socket probe(sender_context, asio::ip::udp::endpoint(loopback, 0));
    port = probe.local_endpoint().port();
  }

  for (const size_t size : {100, 2048, 2049, 5000, 65507}) {
    std::vector<char> payload(size);
    for (size_t i = 0; i < size; ++i) {
      payload[i] = static_cast<char>(i % 251);
    }

    std::promise<std::vector<char>> received;
    auto future = received.get_future();
    AsioContext context;
    AsyncUdpReceiver receiver(context.io_context, "127.0.0.1", port);
    bool done = false;
    receiver.startReceive([&](const std::vector<char> & buffer, size_t bytes) {
      if (!done) {
        done = true;
        received.set_value({buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(bytes)});
      }
    });
    context.start();

    sender.send_to(asio::buffer(payload), asio::ip::udp::endpoint(loopback, port));
    ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready) << size;
    EXPECT_EQ(future.get(), payload) << size;

    // 受信スレッドを止めてから receiver を破棄する
    context.work_guard.reset();
    context.io_context.stop();
    context.thread.join();
  }
}
}  // namespace crane
