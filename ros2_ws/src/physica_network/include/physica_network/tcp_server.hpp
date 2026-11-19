// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace physica_network {

// Single-threaded, poll(2)-based TCP server. All callbacks run on the server thread.
// Send()/Close() are thread-safe: they queue work and wake the poll loop via a pipe.
class TcpServer {
 public:
  struct Config {
    std::string bind_address = "127.0.0.1";
    std::uint16_t port = 7400;  // 0 = ephemeral (tests)
    std::size_t max_clients = 8;
    std::size_t max_outbox_bytes = 1 << 20;  // per client; exceeded -> disconnect (slow reader)
  };
  using ConnectFn = std::function<void(int id, const std::string& peer_ip)>;
  using DataFn = std::function<void(int id, const std::uint8_t* data, std::size_t len)>;
  using DisconnectFn = std::function<void(int id)>;

  TcpServer(Config cfg, ConnectFn on_connect, DataFn on_data, DisconnectFn on_disconnect);
  ~TcpServer();
  TcpServer(const TcpServer&) = delete;
  TcpServer& operator=(const TcpServer&) = delete;

  // Binds and starts the thread. Returns false with error() set on failure.
  bool Start();
  void Stop();
  bool Send(int id, std::vector<std::uint8_t> bytes);
  void Close(int id);
  std::uint16_t port() const { return bound_port_; }
  const std::string& error() const { return error_; }
  std::size_t client_count() const;

 private:
  struct Client {
    int fd;
    std::vector<std::uint8_t> outbox;
    bool closing = false;
  };
  void Run();
  void Wake();
  void DropClient(int id);

  Config cfg_;
  ConnectFn on_connect_;
  DataFn on_data_;
  DisconnectFn on_disconnect_;
  int listen_fd_ = -1;
  int wake_pipe_[2] = {-1, -1};
  std::uint16_t bound_port_ = 0;
  std::string error_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  mutable std::mutex mutex_;  // guards clients_' outboxes / closing flags
  std::map<int, Client> clients_;
  int next_id_ = 1;
};

class UdpSender {
 public:
  UdpSender();
  ~UdpSender();
  bool SendTo(const std::string& ip, std::uint16_t port, const std::vector<std::uint8_t>& bytes);
  std::uint64_t sent() const { return sent_; }
  std::uint64_t errors() const { return errors_; }

 private:
  int fd_ = -1;
  std::uint64_t sent_ = 0, errors_ = 0;
};

}  // namespace physica_network
