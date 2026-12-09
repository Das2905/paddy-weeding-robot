#include "net.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>

namespace weeder {

// ------------------------------------------------------------------------------------------- SHA-1 + base64
std::string sha1_base64(const std::string& msg) {
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
  std::string m = msg;
  uint64_t bits = (uint64_t)msg.size() * 8;
  m += (char)0x80;
  while (m.size() % 64 != 56) m += (char)0;
  for (int i = 7; i >= 0; --i) m += (char)((bits >> (i * 8)) & 0xff);
  auto rol = [](uint32_t x, int n) { return (x << n) | (x >> (32 - n)); };
  for (size_t off = 0; off < m.size(); off += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i)
      w[i] = (uint32_t)(uint8_t)m[off + 4 * i] << 24 | (uint32_t)(uint8_t)m[off + 4 * i + 1] << 16 |
             (uint32_t)(uint8_t)m[off + 4 * i + 2] << 8 | (uint32_t)(uint8_t)m[off + 4 * i + 3];
    for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      uint32_t f, k;
      if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
      else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
      else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
      else { f = b ^ c ^ d; k = 0xCA62C1D6; }
      uint32_t t = rol(a, 5) + f + e + k + w[i];
      e = d; d = c; c = rol(b, 30); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }
  unsigned char dig[20];
  for (int i = 0; i < 5; ++i)
    for (int j = 0; j < 4; ++j) dig[i * 4 + j] = (h[i] >> (24 - 8 * j)) & 0xff;
  static const char* B = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  for (int i = 0; i < 20; i += 3) {
    uint32_t v = (uint32_t)dig[i] << 16 | (i + 1 < 20 ? (uint32_t)dig[i + 1] << 8 : 0) | (i + 2 < 20 ? dig[i + 2] : 0);
    out += B[(v >> 18) & 63];
    out += B[(v >> 12) & 63];
    out += i + 1 < 20 ? B[(v >> 6) & 63] : '=';
    out += i + 2 < 20 ? B[v & 63] : '=';
  }
  return out;
}

// ------------------------------------------------------------------------------------------- server
bool WebServer::listen(int port, const std::string& docroot) {
  root_ = docroot;
  lfd_ = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(lfd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(lfd_, (sockaddr*)&a, sizeof a) < 0 || ::listen(lfd_, 8) < 0) return false;
  fcntl(lfd_, F_SETFL, O_NONBLOCK);
  return true;
}

void WebServer::fill_poll(std::vector<int>& fds) const {
  fds.push_back(lfd_);
  for (auto& c : cl_) fds.push_back(c.fd);
}

int WebServer::clients() const {
  return (int)std::count_if(cl_.begin(), cl_.end(), [](const Client& c) { return c.ws; });
}

void WebServer::accept_one() {
  int fd = accept(lfd_, nullptr, nullptr);
  if (fd < 0) return;
  fcntl(fd, F_SETFL, O_NONBLOCK);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
#ifdef SO_NOSIGPIPE
  setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
  cl_.push_back({fd, "", false});
}

void WebServer::close_client(int fd) {
  close(fd);
  cl_.erase(std::remove_if(cl_.begin(), cl_.end(), [fd](const Client& c) { return c.fd == fd; }), cl_.end());
}

void WebServer::handle_ready(const std::vector<int>& ready, const OnText& on_text) {
  for (int fd : ready) {
    if (fd == lfd_) { accept_one(); continue; }
    auto it = std::find_if(cl_.begin(), cl_.end(), [fd](const Client& c) { return c.fd == fd; });
    if (it == cl_.end()) continue;
    if (!read_client(*it, on_text)) close_client(fd);
  }
}

static void send_all(int fd, const char* p, size_t n) {
  int spins = 0;
  while (n) {
    ssize_t k = send(fd, p, n, 0);
    if (k <= 0) {
      if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++spins < 20000) { usleep(100); continue; }
      return;
    }
    p += k;
    n -= (size_t)k;
  }
}

static const char* mime(const std::string& p) {
  auto ends = [&](const char* e) { size_t n = std::strlen(e); return p.size() >= n && p.compare(p.size() - n, n, e) == 0; };
  if (ends(".html")) return "text/html; charset=utf-8";
  if (ends(".js") || ends(".mjs")) return "application/javascript";
  if (ends(".css")) return "text/css";
  if (ends(".wasm")) return "application/wasm";
  if (ends(".json")) return "application/json";
  if (ends(".png")) return "image/png";
  if (ends(".svg")) return "image/svg+xml";
  return "application/octet-stream";
}

void WebServer::http(Client& c, const std::string& req) {
  std::istringstream is(req);
  std::string method, path;
  is >> method >> path;
  auto header = [&](const char* name) {
    std::string low = req, n = name;
    std::transform(low.begin(), low.end(), low.begin(), ::tolower);
    std::transform(n.begin(), n.end(), n.begin(), ::tolower);
    size_t p = low.find("\r\n" + n + ":");
    if (p == std::string::npos) return std::string();
    size_t s = p + 3 + n.size(), e = req.find("\r\n", s);
    std::string v = req.substr(s, e - s);
    v.erase(0, v.find_first_not_of(' '));
    return v;
  };
  if (path == "/ws") {
    std::string key = header("Sec-WebSocket-Key");
    std::string acc = sha1_base64(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
    std::string r = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + acc + "\r\n\r\n";
    send_all(c.fd, r.data(), r.size());
    c.ws = true;
    return;
  }
  if (path == "/") path = "/index.html";
  size_t q = path.find('?');
  if (q != std::string::npos) path = path.substr(0, q);
  std::string body, status = "200 OK";
  if (path.find("..") != std::string::npos) {
    status = "403 Forbidden";
  } else {
    std::ifstream f(root_ + path, std::ios::binary);
    if (f) { std::ostringstream ss; ss << f.rdbuf(); body = ss.str(); }
    else status = "404 Not Found";
  }
  std::string h = "HTTP/1.1 " + status + "\r\nContent-Type: " + mime(path) + "\r\nContent-Length: " + std::to_string(body.size()) +
                  "\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n";
  send_all(c.fd, h.data(), h.size());
  send_all(c.fd, body.data(), body.size());
}

bool WebServer::read_client(Client& c, const OnText& on_text) {
  char buf[65536];
  ssize_t n = recv(c.fd, buf, sizeof buf, 0);
  if (n == 0) return false;
  if (n < 0) return errno == EAGAIN || errno == EWOULDBLOCK;
  c.in.append(buf, (size_t)n);
  if (!c.ws) {
    size_t e = c.in.find("\r\n\r\n");
    if (e == std::string::npos) return c.in.size() < 16384;
    std::string req = c.in.substr(0, e + 4);
    c.in.erase(0, e + 4);
    http(c, req);
    if (!c.ws) return false;   // plain HTTP: close after the response
  }
  // WebSocket frames (client frames are masked)
  while (c.in.size() >= 2) {
    const unsigned char* p = (const unsigned char*)c.in.data();
    int op = p[0] & 0x0f;
    bool masked = p[1] & 0x80;
    uint64_t len = p[1] & 0x7f;
    size_t hdr = 2;
    if (len == 126) {
      if (c.in.size() < 4) return true;
      len = (uint64_t)p[2] << 8 | p[3];
      hdr = 4;
    } else if (len == 127) {
      if (c.in.size() < 10) return true;
      len = 0;
      for (int i = 0; i < 8; ++i) len = len << 8 | p[2 + i];
      hdr = 10;
    }
    if (len > (1u << 22)) return false;
    size_t need = hdr + (masked ? 4 : 0) + (size_t)len;
    if (c.in.size() < need) return true;
    std::string payload = c.in.substr(hdr + (masked ? 4 : 0), (size_t)len);
    if (masked)
      for (size_t i = 0; i < payload.size(); ++i) payload[i] ^= p[hdr + (i & 3)];
    c.in.erase(0, need);
    if (op == 0x8) return false;   // close
    if (op == 0x9) {               // ping -> pong
      std::string f;
      f += (char)0x8A;
      f += (char)payload.size();
      f += payload;
      send_all(c.fd, f.data(), f.size());
    } else if (op == 0x1) {
      on_text(c.fd, payload);
    }
  }
  return true;
}

void WebServer::send_text(int fd, const std::string& t) {
  std::string f;
  f += (char)0x81;
  if (t.size() < 126) {
    f += (char)t.size();
  } else if (t.size() < 65536) {
    f += (char)126;
    f += (char)(t.size() >> 8);
    f += (char)(t.size() & 0xff);
  } else {
    f += (char)127;
    for (int i = 7; i >= 0; --i) f += (char)((uint64_t)t.size() >> (8 * i) & 0xff);
  }
  f += t;
  send_all(fd, f.data(), f.size());
}

void WebServer::broadcast(const std::string& t) {
  for (auto& c : cl_)
    if (c.ws) send_text(c.fd, t);
}

}  // namespace weeder
