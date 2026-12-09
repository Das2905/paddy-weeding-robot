// Software-in-the-loop build of the firmware: the control core runs unchanged; the hardware is the simulator.
//   weeder_sitl --app app [--http 8080] [--fw-port 9100] [--sim-port 9101]
// Each sensor packet (10 ms of simulated time) runs one control step and is answered with an actuator packet
// (lockstep). The phone app connects to ws://<host>:8080/ws exactly as it would to the robot's ESP32.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "../core/robot.h"
#include "net.h"

using namespace weeder;
static volatile sig_atomic_t running = 1;
static void on_signal(int) { running = 0; }

int main(int argc, char** argv) {
  std::string app = "app";
  int http_port = 8080, fw_port = 9100, sim_port = 9101;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string a = argv[i];
    if (a == "--app") app = argv[i + 1];
    else if (a == "--http") http_port = std::atoi(argv[i + 1]);
    else if (a == "--fw-port") fw_port = std::atoi(argv[i + 1]);
    else if (a == "--sim-port") sim_port = std::atoi(argv[i + 1]);
  }
  signal(SIGPIPE, SIG_IGN);
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  int udp = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in me{}, sim{};
  me.sin_family = AF_INET; me.sin_port = htons(fw_port); me.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  sim.sin_family = AF_INET; sim.sin_port = htons(sim_port); sim.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(udp, (sockaddr*)&me, sizeof me) < 0) { std::perror("bind udp"); return 1; }
  WebServer web;
  if (!web.listen(http_port, app)) { std::perror("listen http"); return 1; }
  std::printf("[weeder_sitl] app http://localhost:%d  ws /ws  | sim udp %d <-> %d\n", http_port, fw_port, sim_port);
  std::fflush(stdout);

  Robot robot;
  unsigned long long steps = 0;
  std::string last_ev;
  while (running) {
    std::vector<int> fds{udp};
    web.fill_poll(fds);
    std::vector<pollfd> pf;
    for (int fd : fds) pf.push_back({fd, POLLIN, 0});
    if (poll(pf.data(), pf.size(), 50) < 0) continue;
    std::vector<int> ready;
    for (auto& p : pf)
      if (p.revents & (POLLIN | POLLHUP | POLLERR)) ready.push_back(p.fd);
    for (int fd : ready) {
      if (fd != udp) continue;
      WireSensors s;
      ssize_t n = recv(udp, &s, sizeof s, 0);
      if (n != (ssize_t)sizeof s || std::memcmp(s.magic, "WSEN", 4)) continue;
      HalInputs in;
      in.t_us = s.t_us;
      for (int i = 0; i < 4; ++i) { in.enc[i] = s.enc[i]; in.as5600[i] = s.as5600[i]; }
      for (int i = 0; i < 3; ++i) { in.acc[i] = s.acc[i]; in.gyro[i] = s.gyro[i]; }
      in.vbat = s.vbat;
      HalOutputs out;
      robot.step(in, out);
      WireActuators a;
      std::memcpy(a.magic, "WACT", 4);
      a.seq = s.seq;
      auto q = [](float d) { return (int16_t)(d > 1 ? 1000 : d < -1 ? -1000 : d * 1000); };
      for (int i = 0; i < 4; ++i) { a.wheel[i] = q(out.wheel_duty[i]); a.arm[i] = q(out.arm_duty[i]); }
      a.servo_us[0] = out.roll_us;
      a.servo_us[1] = out.grip_us;
      sendto(udp, &a, sizeof a, 0, (sockaddr*)&sim, sizeof sim);
      ++steps;
      if (robot.telemetry_due()) {
        std::string tel = robot.telemetry();
        web.broadcast(tel);
        size_t p = tel.find("\"event\":\"");
        std::string ev = p == std::string::npos ? "" : tel.substr(p + 9, tel.find('"', p + 9) - p - 9);
        if (ev != last_ev) { std::printf("[weeder_sitl] t=%.2f %s\n", robot.now(), ev.c_str()); std::fflush(stdout); last_ev = ev; }
      }
    }
    web.handle_ready(ready, [&](int client, const std::string& text) {
      std::vector<std::string> replies;
      robot.on_message(text, replies);
      for (auto& r : replies) web.send_text(client, r);
    });
  }
  std::printf("[weeder_sitl] stopped after %llu control steps\n", steps);
  return 0;
}
