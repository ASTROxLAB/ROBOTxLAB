#include "swerve_web.hpp"

// ============================================================================
// Module: web_http_client.cpp
// Purpose: Persistent HTTP/1.1 keep-alive connection parser, /api/stream SSE
//          upgrade, directory-traversal-safe static file serving (HTML, CSS,
//          ES6 JS modules), and REST API route dispatcher.
// ============================================================================

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace swerve_lqr_web
{

  namespace
  {
    std::string toLowerAscii(std::string s)
    {
      std::transform(s.begin(), s.end(), s.begin(),
                     [](unsigned char c)
                     { return static_cast<char>(std::tolower(c)); });
      return s;
    }

    std::string trimHttp(const std::string &s)
    {
      std::size_t a = 0;
      while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n'))
      {
        ++a;
      }
      std::size_t b = s.size();
      while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n'))
      {
        --b;
      }
      return s.substr(a, b - a);
    }

    bool sendAll(int fd, const char *data, std::size_t len)
    {
      std::size_t sent = 0;
      while (sent < len)
      {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0)
        {
          if (n < 0 && errno == EINTR)
          {
            continue;
          }
          return false;
        }
        sent += static_cast<std::size_t>(n);
      }
      return true;
    }

    std::string mimeForExtension(const std::string &ext)
    {
      if (ext == ".html")
        return "text/html; charset=utf-8";
      if (ext == ".css")
        return "text/css; charset=utf-8";
      if (ext == ".js" || ext == ".mjs")
        return "application/javascript; charset=utf-8";
      if (ext == ".json")
        return "application/json; charset=utf-8";
      if (ext == ".svg")
        return "image/svg+xml";
      if (ext == ".ico")
        return "image/x-icon";
      return "application/octet-stream";
    }
  } // namespace

  void SwerveWebNode::handleClientConnection(int client_fd)
  {
    int nodelay = 1;
    ::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    std::string recv_buf;
    recv_buf.reserve(4096);

    auto waitAndRead = [&](int timeout_ms) -> bool
    {
      int waited = 0;
      while (server_running_.load() && waited < timeout_ms)
      {
        pollfd pfd{};
        pfd.fd = client_fd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, std::min(150, timeout_ms - waited));
        if (pr < 0)
        {
          if (errno == EINTR)
          {
            continue;
          }
          return false;
        }
        if (pr == 0)
        {
          waited += 150;
          continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (pfd.revents & POLLIN) == 0)
        {
          return false;
        }
        char chunk[4096];
        const ssize_t n = ::recv(client_fd, chunk, sizeof(chunk), 0);
        if (n <= 0)
        {
          return false;
        }
        recv_buf.append(chunk, static_cast<std::size_t>(n));
        return true;
      }
      return false;
    };

    bool keep_alive = true;
    while (server_running_.load() && keep_alive)
    {
      std::size_t hdr_end = recv_buf.find("\r\n\r\n");
      while (hdr_end == std::string::npos)
      {
        if (recv_buf.size() > 16384 || !waitAndRead(5000))
        {
          ::close(client_fd);
          return;
        }
        hdr_end = recv_buf.find("\r\n\r\n");
      }

      const std::string header_block = recv_buf.substr(0, hdr_end);
      recv_buf.erase(0, hdr_end + 4);

      std::istringstream hss(header_block);
      std::string req_line;
      if (!std::getline(hss, req_line))
      {
        break;
      }
      req_line = trimHttp(req_line);
      std::istringstream rl_ss(req_line);
      std::string method, raw_target, http_ver;
      if (!(rl_ss >> method >> raw_target >> http_ver))
      {
        break;
      }

      std::size_t content_len = 0;
      std::string conn_hdr;
      std::string hline;
      while (std::getline(hss, hline))
      {
        hline = trimHttp(hline);
        const auto colon = hline.find(':');
        if (colon == std::string::npos)
        {
          continue;
        }
        const std::string hkey = toLowerAscii(trimHttp(hline.substr(0, colon)));
        const std::string hval = trimHttp(hline.substr(colon + 1));
        if (hkey == "content-length")
        {
          try
          {
            content_len = static_cast<std::size_t>(std::stoul(hval));
          }
          catch (const std::exception &)
          {
            content_len = 0;
          }
        }
        else if (hkey == "connection")
        {
          conn_hdr = toLowerAscii(hval);
        }
      }

      if (content_len > 262144)
      {
        break;
      }
      while (recv_buf.size() < content_len)
      {
        if (!waitAndRead(5000))
        {
          ::close(client_fd);
          return;
        }
      }

      const std::string body = recv_buf.substr(0, content_len);
      recv_buf.erase(0, content_len);

      std::string path = raw_target;
      const auto qpos = path.find('?');
      if (qpos != std::string::npos)
      {
        path = path.substr(0, qpos);
      }

      // Upgrade GET /api/stream to real-time Server-Sent Events (SSE)
      if (method == "GET" && path == "/api/stream")
      {
        const std::string sse_hdr =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/event-stream; charset=utf-8\r\n"
            "Cache-Control: no-cache, no-transform\r\n"
            "Connection: keep-alive\r\n"
            "X-Accel-Buffering: no\r\n"
            "Access-Control-Allow-Origin: *\r\n\r\n";
        const std::string init_frame = "data: " + buildStateJson() + "\n\n";
        if (!sendAll(client_fd, sse_hdr.data(), sse_hdr.size()) ||
            !sendAll(client_fd, init_frame.data(), init_frame.size()))
        {
          ::close(client_fd);
          return;
        }

        const int flags = ::fcntl(client_fd, F_GETFL, 0);
        if (flags >= 0)
        {
          ::fcntl(client_fd, F_SETFL, flags | O_NONBLOCK);
        }
        {
          std::lock_guard<std::mutex> lock(workers_mutex_);
          for (auto &slot : worker_slots_)
          {
            if (slot->fd == client_fd)
            {
              slot->fd = -1; // Ownership transferred to sse_clients_
              break;
            }
          }
        }
        {
          std::lock_guard<std::mutex> lock(sse_mutex_);
          if (server_running_.load())
          {
            sse_clients_.push_back(client_fd);
          }
          else
          {
            ::close(client_fd);
          }
        }
        return;
      }

      if (conn_hdr == "close" || http_ver == "HTTP/1.0")
      {
        keep_alive = false;
      }

      HttpResponse resp;
      if (method == "OPTIONS")
      {
        resp.status = 204;
        resp.status_text = "No Content";
        resp.content_type = "text/plain; charset=utf-8";
      }
      else
      {
        resp = routeHttpRequest(method, path, body);
      }

      std::ostringstream oss;
      oss << "HTTP/1.1 " << resp.status << " " << resp.status_text << "\r\n"
          << "Content-Type: " << resp.content_type << "\r\n"
          << "Content-Length: " << resp.body.size() << "\r\n"
          << "Cache-Control: no-store\r\n"
          << "Access-Control-Allow-Origin: *\r\n"
          << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
          << "Access-Control-Allow-Headers: Content-Type\r\n"
          << "Connection: " << (keep_alive ? "keep-alive" : "close") << "\r\n"
          << resp.extra_headers << "\r\n";

      const std::string resp_hdr = oss.str();
      if (!sendAll(client_fd, resp_hdr.data(), resp_hdr.size()) ||
          (!resp.body.empty() && !sendAll(client_fd, resp.body.data(), resp.body.size())))
      {
        break;
      }
    }

    ::close(client_fd);
  }

  HttpResponse SwerveWebNode::serveStaticAsset(const std::string &url_path)
  {
    HttpResponse resp;
    std::string rel = (url_path == "/" || url_path.empty()) ? "index.html" : url_path;
    while (!rel.empty() && rel.front() == '/')
    {
      rel.erase(rel.begin());
    }

    if (rel.empty() || rel.find("..") != std::string::npos ||
        rel.find('\\') != std::string::npos || rel.find('\0') != std::string::npos)
    {
      resp.status = 403;
      resp.status_text = "Forbidden";
      resp.body = R"({"ok":false,"error":"Invalid path"})";
      return resp;
    }

    const std::filesystem::path full = std::filesystem::path(web_root_) / rel;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(full, ec))
    {
      resp.status = 404;
      resp.status_text = "Not Found";
      resp.body = R"({"ok":false,"error":"Asset not found"})";
      return resp;
    }

    std::ifstream ifs(full, std::ios::binary);
    if (!ifs)
    {
      resp.status = 404;
      resp.status_text = "Not Found";
      resp.body = R"({"ok":false,"error":"Failed to read asset"})";
      return resp;
    }

    std::ostringstream ss;
    ss << ifs.rdbuf();
    resp.status = 200;
    resp.status_text = "OK";
    resp.content_type = mimeForExtension(toLowerAscii(full.extension().string()));
    resp.body = ss.str();
    return resp;
  }

  HttpResponse SwerveWebNode::routeHttpRequest(
      const std::string &method,
      const std::string &path,
      const std::string &body)
  {
    if (method == "GET")
    {
      if (path == "/api/state")
      {
        HttpResponse r;
        r.body = buildStateJson();
        return r;
      }
      if (path == "/api/scene")
      {
        HttpResponse r;
        r.body = buildSceneJson();
        return r;
      }
      if (path == "/api/export_yaml")
      {
        return handleExportYaml();
      }
      if (path.rfind("/api/", 0) != 0)
      {
        return serveStaticAsset(path);
      }
    }
    else if (method == "POST")
    {
      if (path == "/api/action")
      {
        return handleActionJson(body);
      }
      if (path == "/api/import_yaml")
      {
        return handleImportYaml(body);
      }
    }

    HttpResponse not_found;
    not_found.status = 404;
    not_found.status_text = "Not Found";
    not_found.body = R"({"ok":false,"error":"Route not found"})";
    return not_found;
  }

} // namespace swerve_lqr_web
