// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_network/tcp_server.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace physica_network {
namespace {
void SetNonBlocking(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK); }
}  // namespace

TcpServer::TcpServer(Config cfg, ConnectFn on_connect, DataFn on_data, DisconnectFn on_disconnect)
    : cfg_(std::move(cfg)),
      on_connect_(std::move(on_connect)),
      on_data_(std::move(on_data)),
      on_disconnect_(std::move(on_disconnect)) {}

TcpServer::~TcpServer() { Stop(); }

bool TcpServer::Start() {
  if (running_) return true;
  listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    error_ = std::string("socket: ") + strerror(errno);
    return false;
  }
  int one = 1;
  setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(cfg_.port);
  if (inet_pton(AF_INET, cfg_.bind_address.c_str(), &addr.sin_addr) != 1) {
    error_ = "invalid bind address " + cfg_.bind_address;
    close(listen_fd_);
    return false;
  }
  if (bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || listen(listen_fd_, 16) < 0) {
    error_ = std::string("bind/listen: ") + strerror(errno);
    close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  socklen_t len = sizeof(addr);
  getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len);
  bound_port_ = ntohs(addr.sin_port);
  SetNonBlocking(listen_fd_);
  if (pipe(wake_pipe_) < 0) {
    error_ = "pipe failed";
    return false;
  }
  SetNonBlocking(wake_pipe_[0]);
  SetNonBlocking(wake_pipe_[1]);
  running_ = true;
  thread_ = std::thread(&TcpServer::Run, this);
  return true;
}

void TcpServer::Stop() {
  if (!running_.exchange(false)) return;
  Wake();
  if (thread_.joinable()) thread_.join();
  for (auto& [id, c] : clients_) close(c.fd);
  clients_.clear();
  if (listen_fd_ >= 0) close(listen_fd_);
  for (int& fd : wake_pipe_) {
    if (fd >= 0) close(fd);
    fd = -1;
  }
  listen_fd_ = -1;
}

void TcpServer::Wake() {
  if (wake_pipe_[1] >= 0) {
    const char b = 1;
    [[maybe_unused]] auto r = write(wake_pipe_[1], &b, 1);
  }
}

bool TcpServer::Send(int id, std::vector<std::uint8_t> bytes) {
  {
    std::lock_guard<std::mutex> lk(mutex_);
    auto it = clients_.find(id);
    if (it == clients_.end() || it->second.closing) return false;
    auto& ob = it->second.outbox;
    if (ob.size() + bytes.size() > cfg_.max_outbox_bytes) {
      it->second.closing = true;  // slow consumer: drop it rather than buffer forever
    } else {
      ob.insert(ob.end(), bytes.begin(), bytes.end());
    }
  }
  Wake();
  return true;
}

void TcpServer::Close(int id) {
  {
    std::lock_guard<std::mutex> lk(mutex_);
    auto it = clients_.find(id);
    if (it != clients_.end()) it->second.closing = true;
  }
  Wake();
}

std::size_t TcpServer::client_count() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return clients_.size();
}

void TcpServer::DropClient(int id) {
  int fd = -1;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    auto it = clients_.find(id);
    if (it == clients_.end()) return;
    fd = it->second.fd;
    clients_.erase(it);
  }
  close(fd);
  if (on_disconnect_) on_disconnect_(id);
}

void TcpServer::Run() {
  std::vector<std::uint8_t> rx(8192);
  while (running_) {
    std::vector<pollfd> fds;
    std::vector<int> ids;
    fds.push_back({listen_fd_, POLLIN, 0});
    fds.push_back({wake_pipe_[0], POLLIN, 0});
    std::vector<int> to_close;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      for (auto& [id, c] : clients_) {
        if (c.closing && c.outbox.empty()) {
          to_close.push_back(id);
          continue;
        }
        short ev = POLLIN;
        if (!c.outbox.empty()) ev |= POLLOUT;
        fds.push_back({c.fd, ev, 0});
        ids.push_back(id);
      }
    }
    for (int id : to_close) DropClient(id);
    if (poll(fds.data(), fds.size(), 200) < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (fds[1].revents & POLLIN) {
      char buf[64];
      while (read(wake_pipe_[0], buf, sizeof(buf)) > 0) {
      }
    }
    if (fds[0].revents & POLLIN) {
      while (true) {
        sockaddr_in peer{};
        socklen_t plen = sizeof(peer);
        int fd = accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &plen);
        if (fd < 0) break;
        if (client_count() >= cfg_.max_clients) {
          close(fd);
          continue;
        }
        SetNonBlocking(fd);
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));  // latency over throughput
        char ip[INET_ADDRSTRLEN] = {0};
        inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));
        int id;
        {
          std::lock_guard<std::mutex> lk(mutex_);
          id = next_id_++;
          clients_[id] = Client{fd, {}, false};
        }
        if (on_connect_) on_connect_(id, ip);
      }
    }
    for (std::size_t i = 2; i < fds.size(); ++i) {
      const int id = ids[i - 2];
      const short re = fds[i].revents;
      if (re & (POLLERR | POLLNVAL)) {
        DropClient(id);
        continue;
      }
      if (re & POLLOUT) {
        std::lock_guard<std::mutex> lk(mutex_);
        auto it = clients_.find(id);
        if (it != clients_.end() && !it->second.outbox.empty()) {
          ssize_t n = send(fds[i].fd, it->second.outbox.data(), it->second.outbox.size(), MSG_NOSIGNAL);
          if (n > 0) it->second.outbox.erase(it->second.outbox.begin(), it->second.outbox.begin() + n);
          else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) it->second.closing = true;
        }
      }
      if (re & (POLLIN | POLLHUP)) {
        bool closed = false;
        while (true) {
          ssize_t n = recv(fds[i].fd, rx.data(), rx.size(), 0);
          if (n > 0) {
            if (on_data_) on_data_(id, rx.data(), static_cast<std::size_t>(n));
            continue;
          }
          if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) closed = true;
          break;
        }
        if (closed) DropClient(id);
      }
    }
  }
}

UdpSender::UdpSender() : fd_(socket(AF_INET, SOCK_DGRAM, 0)) {}
UdpSender::~UdpSender() {
  if (fd_ >= 0) close(fd_);
}

bool UdpSender::SendTo(const std::string& ip, std::uint16_t port, const std::vector<std::uint8_t>& bytes) {
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (fd_ < 0 || inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
    ++errors_;
    return false;
  }
  const ssize_t n = sendto(fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
  if (n != static_cast<ssize_t>(bytes.size())) {
    ++errors_;
    return false;
  }
  ++sent_;
  return true;
}

}  // namespace physica_network
