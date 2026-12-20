// 本物の2つのトラッカーに共有Visionを送り、Duck公開ポートと審判内部ポートを照合する。
#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "ssl_vision_wrapper.pb.h"
#include "ssl_vision_wrapper_tracked.pb.h"

namespace
{
using namespace std::chrono_literals;
constexpr char group[] = "224.5.23.2";

int checked(int n, const char * operation)
{
  if (n < 0) {
    std::perror(operation);
    std::exit(2);
  }
  return n;
}

sockaddr_in address(int port, in_addr_t ip)
{
  sockaddr_in dest{};
  dest.sin_family = AF_INET;
  dest.sin_port = htons(port);
  dest.sin_addr.s_addr = ip;
  return dest;
}

int receiver(int port)
{
  const int fd = checked(socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0), "socket");
  const int one = 1;
  checked(setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)), "reuse");
  const auto addr = address(port, htonl(INADDR_ANY));
  checked(bind(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)), "bind");
  ip_mreqn join{};
  join.imr_multiaddr.s_addr = inet_addr(group);
  join.imr_ifindex = static_cast<int>(if_nametoindex("eth0"));
  checked(setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &join, sizeof(join)), "membership");
  return fd;
}

robocup_ssl::SSL_WrapperPacket geometry()
{
  robocup_ssl::SSL_WrapperPacket p;
  auto * geo = p.mutable_geometry();
  auto * field = geo->mutable_field();
  field->set_field_length(9000);
  field->set_field_width(6000);
  field->set_goal_width(1000);
  field->set_goal_depth(180);
  field->set_boundary_width(300);
  auto * cam = geo->add_calib();
  cam->set_camera_id(0);
  cam->set_focal_length(1200);
  cam->set_principal_point_x(640);
  cam->set_principal_point_y(480);
  cam->set_distortion(0);
  cam->set_q0(0);
  cam->set_q1(1);
  cam->set_q2(0);
  cam->set_q3(0);
  cam->set_tx(0);
  cam->set_ty(0);
  cam->set_tz(4000);
  cam->set_derived_camera_world_tx(0);
  cam->set_derived_camera_world_ty(0);
  cam->set_derived_camera_world_tz(4000);
  return p;
}

robocup_ssl::SSL_WrapperPacket detection(unsigned seq)
{
  robocup_ssl::SSL_WrapperPacket p;
  auto * frame = p.mutable_detection();
  const double t =
    std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  frame->set_frame_number(seq);
  frame->set_t_capture(t);
  frame->set_t_sent(t);
  frame->set_camera_id(0);
  auto * robot = frame->add_robots_blue();
  robot->set_robot_id(7);
  robot->set_confidence(1);
  robot->set_x(1000);
  robot->set_y(500);
  robot->set_orientation(0);
  robot->set_pixel_x(940);
  robot->set_pixel_y(330);
  robot->set_height(150);
  return p;
}

void send_frame(int fd, const sockaddr_in & dest, const robocup_ssl::SSL_WrapperPacket & p)
{
  const auto bytes = p.SerializeAsString();
  checked(
    sendto(
      fd, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&dest), sizeof(dest)),
    "send Vision");
}

struct Stream
{
  int fd;
  const char * expected;
  int matching = 0;
  int robot_frames = 0;

  bool read_available()
  {
    std::array<char, 65536> buf{};
    for (;;) {
      const auto n = recv(fd, buf.data(), buf.size(), 0);
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return true;
      checked(n, "receive tracked");
      robocup_ssl::TrackerWrapperPacket p;
      if (!p.ParseFromArray(buf.data(), static_cast<int>(n)) || p.source_name() != expected) {
        std::cerr << "unexpected source on " << expected << " port: " << p.source_name() << '\n';
        return false;
      }
      ++matching;
      for (const auto & r : p.tracked_frame().robots()) {
        if (r.robot_id().id() == 7 && r.robot_id().team() == robocup_ssl::BLUE) {
          ++robot_frames;
          break;
        }
      }
    }
  }
};
}  // namespace

int main()
{
  const int tx = checked(socket(AF_INET, SOCK_DGRAM, 0), "sender");
  const auto dest = address(10020, inet_addr(group));
  const auto geo = geometry();
  std::array<Stream, 2> streams{{{receiver(11010), "duck-crane"}, {receiver(11019), "ER-FORCE"}}};
  for (unsigned i = 0; i < 1800; ++i) {
    if (i % 25 == 0) send_frame(tx, dest, geo);
    send_frame(tx, dest, detection(i));
    std::this_thread::sleep_for(20ms);
    for (auto & stream : streams)
      if (!stream.read_available()) return 1;
    if (i >= 200 && streams[0].robot_frames >= 10 && streams[1].robot_frames >= 10) break;
  }
  bool ok = true;
  for (const auto & stream : streams) {
    std::cout << stream.expected << ": packets=" << stream.matching
              << " blue7_frames=" << stream.robot_frames << '\n';
    ok = ok && stream.robot_frames >= 10;
  }
  return ok ? 0 : 1;
}
