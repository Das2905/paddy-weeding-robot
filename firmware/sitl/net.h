// POSIX networking for the SITL build: a small HTTP server (static files of the phone app) with WebSocket
// (RFC 6455) on /ws. On the ESP32 the same role is played by the Arduino WebServer + WebSockets libraries.
#pragma once
#include <functional>
#include <string>
#include <vector>

namespace weeder {

std::string sha1_base64(const std::string& s);

class WebServer {
 public:
  using OnText = std::function<void(int client, const std::string& text)>;
  bool listen(int port, const std::string& docroot);
  // add the server's fds to the poll set (fds, events) and handle what is ready
  void fill_poll(std::vector<int>& fds) const;
  void handle_ready(const std::vector<int>& ready_fds, const OnText& on_text);
  void send_text(int client, const std::string& text);
  void broadcast(const std::string& text);
  int clients() const;

 private:
  struct Client { int fd; std::string in; bool ws = false; };
  void accept_one();
  bool read_client(Client& c, const OnText& on_text);
  void http(Client& c, const std::string& req);
  void close_client(int fd);
  int lfd_ = -1;
  std::string root_;
  std::vector<Client> cl_;
};

}  // namespace weeder
