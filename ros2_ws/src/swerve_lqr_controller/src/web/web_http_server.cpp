#include "swerve_web.hpp"

// ============================================================================
// Module: web_http_server.cpp
// Purpose: Embedded POSIX TCP listener, worker thread lifecycle & reaping,
//          clean Ctrl+C socket shutdown, and Server-Sent Events (SSE) push.
// ============================================================================

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace swerve_lqr_web
{

  void SwerveWebNode::startHttpServer()
  {
    std::signal(SIGPIPE, SIG_IGN);

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0)
    {
      throw std::runtime_error("Failed to create TCP socket for swerve_web_node");
    }

    int opt = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<std::uint16_t>(port_));
    if (host_.empty() || host_ == "0.0.0.0" || host_ == "*")
    {
      addr.sin_addr.s_addr = htonl(INADDR_ANY);
    }
    else if (host_ == "localhost")
    {
      addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    else if (::inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) != 1)
    {
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::invalid_argument("Invalid IPv4 bind address '" + host_ + "'");
    }

    if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
    {
      const std::string msg = std::strerror(errno);
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::runtime_error(
          "Failed to bind swerve_web_node HTTP server on " + host_ + ":" +
          std::to_string(port_) + " (" + msg + ")");
    }

    if (::listen(listen_fd_, 32) < 0)
    {
      ::close(listen_fd_);
      listen_fd_ = -1;
      throw std::runtime_error("Failed to listen on swerve_web_node HTTP socket");
    }

    server_running_.store(true);
    accept_thread_ = std::thread([this]()
                                 { acceptLoop(); });
  }

  void SwerveWebNode::stopHttpServer()
  {
    if (!server_running_.exchange(false))
    {
      return;
    }

    if (listen_fd_ >= 0)
    {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
      listen_fd_ = -1;
    }

    if (accept_thread_.joinable())
    {
      accept_thread_.join();
    }

    {
      std::lock_guard<std::mutex> lock(sse_mutex_);
      for (int fd : sse_clients_)
      {
        ::shutdown(fd, SHUT_RDWR);
        ::close(fd);
      }
      sse_clients_.clear();
    }

    std::vector<std::shared_ptr<HttpWorkerSlot>> slots_to_join;
    {
      std::lock_guard<std::mutex> lock(workers_mutex_);
      for (auto &slot : worker_slots_)
      {
        if (slot->fd >= 0)
        {
          ::shutdown(slot->fd, SHUT_RDWR);
        }
      }
      slots_to_join.swap(worker_slots_);
    }
    for (auto &slot : slots_to_join)
    {
      if (slot->thread.joinable())
      {
        slot->thread.join();
      }
    }
  }

  void SwerveWebNode::acceptLoop()
  {
    while (server_running_.load())
    {
      pollfd pfd{};
      pfd.fd = listen_fd_;
      pfd.events = POLLIN;
      const int pr = ::poll(&pfd, 1, 200);
      if (pr <= 0 || (pfd.revents & POLLIN) == 0)
      {
        continue;
      }

      sockaddr_in cli_addr{};
      socklen_t cli_len = sizeof(cli_addr);
      const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&cli_addr), &cli_len);
      if (cfd < 0)
      {
        continue;
      }
      if (!server_running_.load())
      {
        ::close(cfd);
        break;
      }

      auto slot = std::make_shared<HttpWorkerSlot>();
      slot->fd = cfd;
      {
        std::lock_guard<std::mutex> lock(workers_mutex_);
        // Reap finished worker threads so long sessions never accumulate dead threads
        auto it = worker_slots_.begin();
        while (it != worker_slots_.end())
        {
          if ((*it)->finished.load())
          {
            if ((*it)->thread.joinable())
            {
              (*it)->thread.join();
            }
            it = worker_slots_.erase(it);
          }
          else
          {
            ++it;
          }
        }
        slot->thread = std::thread([this, slot]()
                                   {
          handleClientConnection(slot->fd);
          slot->finished.store(true); });
        worker_slots_.push_back(slot);
      }
    }
  }

  void SwerveWebNode::broadcastSse(const std::string &json_payload)
  {
    std::lock_guard<std::mutex> lock(sse_mutex_);
    if (sse_clients_.empty())
    {
      return;
    }

    const std::string frame = "data: " + json_payload + "\n\n";
    auto it = sse_clients_.begin();
    while (it != sse_clients_.end())
    {
      const int fd = *it;
      const ssize_t n = ::send(fd, frame.data(), frame.size(), MSG_NOSIGNAL);
      if (n < 0 || static_cast<std::size_t>(n) != frame.size())
      {
        ::close(fd);
        it = sse_clients_.erase(it);
      }
      else
      {
        ++it;
      }
    }
  }

} // namespace swerve_lqr_web
