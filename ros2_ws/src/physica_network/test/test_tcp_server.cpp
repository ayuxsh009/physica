// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
// Real loopback sockets.
#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#include "physica_network/frame_codec.hpp"
#include "physica_network/tcp_server.hpp"

using namespace physica_network;
using namespace std::chrono_literals;

namespace {
int Connect(std::uint16_t port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  timeval tv{2, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}
template <typename F>
bool WaitFor(F pred, std::chrono::milliseconds t = 2000ms) {
  auto end = std::chrono::steady_clock::now() + t;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return false;
}
}  // namespace

TEST(TcpServer, EchoesThroughCallbacks) {
  std::atomic<int> connects{0}, disconnects{0};
  TcpServer* srv_ptr = nullptr;
  TcpServer::Config cfg;
  cfg.port = 0;
  TcpServer srv(
      cfg, [&](int, const std::string& ip) { ++connects; EXPECT_EQ(ip, "127.0.0.1"); },
      [&](int id, const std::uint8_t* d, std::size_t n) { srv_ptr->Send(id, std::vector<std::uint8_t>(d, d + n)); },
      [&](int) { ++disconnects; });
  srv_ptr = &srv;
  ASSERT_TRUE(srv.Start()) << srv.error();
  ASSERT_GT(srv.port(), 0);
  int fd = Connect(srv.port());
  ASSERT_GE(fd, 0);
  ASSERT_TRUE(WaitFor([&] { return connects == 1; }));
  Frame f;
  f.type = MsgType::kEcho;
  f.seq = 5;
  auto b = EncodeFrame(f);
  ASSERT_EQ(send(fd, b.data(), b.size(), 0), static_cast<ssize_t>(b.size()));
  std::vector<std::uint8_t> rx(b.size());
  std::size_t got = 0;
  while (got < rx.size()) {
    ssize_t n = recv(fd, rx.data() + got, rx.size() - got, 0);
    ASSERT_GT(n, 0);
    got += static_cast<std::size_t>(n);
  }
  EXPECT_EQ(rx, b);
  close(fd);
  EXPECT_TRUE(WaitFor([&] { return disconnects == 1; }));
  EXPECT_EQ(srv.client_count(), 0u);
  srv.Stop();
}

TEST(TcpServer, MaxClientsEnforced) {
  TcpServer::Config cfg;
  cfg.port = 0;
  cfg.max_clients = 1;
  std::atomic<int> connects{0};
  TcpServer srv(cfg, [&](int, const std::string&) { ++connects; }, nullptr, nullptr);
  ASSERT_TRUE(srv.Start());
  int a = Connect(srv.port());
  ASSERT_TRUE(WaitFor([&] { return connects == 1; }));
  int b = Connect(srv.port());
  char c;
  // Second connection is accepted by the kernel then closed by the server: recv returns 0.
  EXPECT_EQ(recv(b, &c, 1, 0), 0);
  EXPECT_EQ(connects.load(), 1);
  close(a);
  close(b);
}

TEST(TcpServer, ServerSideCloseAndSendToUnknownClient) {
  TcpServer::Config cfg;
  cfg.port = 0;
  std::atomic<int> id{-1};
  TcpServer srv(cfg, [&](int i, const std::string&) { id = i; }, nullptr, nullptr);
  ASSERT_TRUE(srv.Start());
  int fd = Connect(srv.port());
  ASSERT_TRUE(WaitFor([&] { return id >= 0; }));
  EXPECT_FALSE(srv.Send(9999, {1}));
  srv.Close(id);
  char c;
  EXPECT_EQ(recv(fd, &c, 1, 0), 0);
  close(fd);
}

TEST(TcpServer, BindFailureReported) {
  TcpServer::Config cfg;
  cfg.bind_address = "not-an-ip";
  TcpServer srv(cfg, nullptr, nullptr, nullptr);
  EXPECT_FALSE(srv.Start());
  EXPECT_FALSE(srv.error().empty());
}

TEST(UdpSender, SendsDatagram) {
  int rx = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  ASSERT_EQ(bind(rx, reinterpret_cast<sockaddr*>(&a), sizeof(a)), 0);
  socklen_t len = sizeof(a);
  getsockname(rx, reinterpret_cast<sockaddr*>(&a), &len);
  UdpSender s;
  ASSERT_TRUE(s.SendTo("127.0.0.1", ntohs(a.sin_port), {1, 2, 3}));
  timeval tv{2, 0};
  setsockopt(rx, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  std::uint8_t buf[8];
  EXPECT_EQ(recv(rx, buf, sizeof(buf), 0), 3);
  EXPECT_FALSE(s.SendTo("bad ip", 1, {1}));
  close(rx);
}
