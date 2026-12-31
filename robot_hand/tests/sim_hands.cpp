// Pretend hands for trying the control page and for the tests. Each runs the real hand_core.h.
// Usage: sim_hands COUNT KEY [HUB_PORT] [FIRST_PORT]
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>
#include <chrono>
#include <random>
#include <vector>
#include "../firmware/robot_hand/hand_core.h"

int main(int argc, char **argv) {
  if (argc < 3) { puts("Usage: sim_hands COUNT KEY [HUB_PORT] [FIRST_PORT]"); return 1; }
  int count = atoi(argv[1]), hub = argc > 3 ? atoi(argv[3]) : 4711, first = argc > 4 ? atoi(argv[4]) : 20000;
  struct Sim { HandCore c; int s; uint32_t sent = 0; };
  std::vector<Sim> hands(count); std::mt19937 rnd{std::random_device{}()};
  for (int i = 0; i < count; i++) {
    auto &h = hands[i]; snprintf(h.c.id, 13, "5100000000%02x", i & 255); snprintf(h.c.name, 21, "Hand %d", i + 1);
    snprintf(h.c.boot, 9, "%08x", (unsigned)rnd()); strncpy(h.c.key, argv[2], 64);
    h.s = socket(AF_INET, SOCK_DGRAM, 0); fcntl(h.s, F_SETFL, O_NONBLOCK);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(first + i); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(h.s, (sockaddr *)&a, sizeof a)) { perror("bind"); return 1; }
  }
  sockaddr_in to{}; to.sin_family = AF_INET; to.sin_port = htons(hub); to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  auto t0 = std::chrono::steady_clock::now();
  for (;;) {
    uint32_t now = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count() + 1000;
    for (auto &h : hands) {
      char b[512]; ssize_t n;
      while ((n = recv(h.s, b, sizeof b, 0)) > 0) h.c.receive(b, n, now);
      h.c.step(now);
      if (now - h.sent >= (h.c.moving() ? 200u : 500u)) {
        h.sent = now; int k = h.c.report(b, sizeof b, -50 - (int)(rnd() % 15)); sendto(h.s, b, k, 0, (sockaddr *)&to, sizeof to);
      }
    }
    usleep(5000);
  }
}
