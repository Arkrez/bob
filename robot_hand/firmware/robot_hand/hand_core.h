// The hand's brain, with no hardware in it, so the tests run this same code on a computer.
//
// Radio messages are short text lines that end in a signature made with the fleet's key:
//   hub  -> hand   B1,<hand id>,<boot code>,<counter>,<command>[,...],<signature>
//   hand -> hub    A1,<hand id>,<boot code>,<counter seen>,<state>,<6 angles>,<6 trims>,<6 reversed>,<signal>,<name>,<signature>
// Angles are tenths of a degree at the joint. The boot code and rising counter stop old messages being replayed.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sha256.h"

enum Joint { INDEX, MIDDLE, RING, PINKY, SWING, CURL, JOINTS };

// Limits come from the 3D model. Change them only if the printed hand is changed.
//                                  index middle ring  pinky swing curl
static const float JOINT_MIN[JOINTS]  = {0,  0,  0,  0,  0, -66};
static const float JOINT_MAX[JOINTS]  = {88, 88, 88, 88, 82, -30};
static const float JOINT_MID[JOINTS]  = {44, 44, 44, 44, 41, -48};   // the joint's angle with its servo centred
static const float SERVO_PER[JOINTS]  = {0.955f, 0.955f, 0.955f, 0.955f, 1, 1};
static const float START_POSE[JOINTS] = {10, 10, 10, 10, 20, -45};

static const float MAX_SPEED = 300, ACCEL = 1500;        // degrees/s, degrees/s2
static const float TRIM_MAX = 20;                        // degrees
static const uint32_t LINK_LOST_MS = 700;                // freeze where it is
static const uint32_t LINK_GONE_MS = 10000;              // then let the servos go limp
static const uint32_t GRIP_MAX_MS = 60000;               // no new pose for this long: go limp, so a stalled servo can't cook
static const uint32_t STAGGER_MS = 30;                   // joints start one after another, to keep the current down

// R resting (limp), W awake, S stopped by the operator, L link lost (frozen)
class HandCore {
 public:
  char id[13] = "000000000000", name[21] = "New hand", key[65] = "", boot[9] = "00000000";
  float pos[JOINTS], target[JOINTS], vel[JOINTS], trim[JOINTS], speed = 180;
  bool reversed[JOINTS];
  char state = 'R';
  bool saveNeeded = false, identify = false;
  uint64_t counter = 0;

  HandCore() { for (int j = 0; j < JOINTS; j++) { pos[j] = target[j] = START_POSE[j]; vel[j] = trim[j] = 0; reversed[j] = false; startAt[j] = 0; } }

  static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

  bool limp() const { return state == 'R'; }

  // Pulse for one servo, in microseconds. 1500 is centred, and about 10.6 us turns an MG90S by a degree.
  float pulse(int j) const {
    float d = (pos[j] - JOINT_MID[j] + trim[j]) * SERVO_PER[j];
    return clampf(1500 + (reversed[j] ? -d : d) * 10.6f, 700, 2300);
  }

  // Returns true if the message was genuine, new and meant for this hand.
  bool receive(const char *msg, size_t len, uint32_t now) {
    if (len < 24 || len > 240 || !key[0]) return false;
    char b[241]; memcpy(b, msg, len); b[len] = 0;
    char *cut = strrchr(b, ','); if (!cut || strlen(cut + 1) != 16) return false;
    char want[17]; signature(key, b, cut - b, want);
    uint8_t diff = 0; for (int i = 0; i < 16; i++) diff |= want[i] ^ cut[1 + i];
    if (diff) return false;
    *cut = 0;
    char *f[16]; int n = 0; for (char *p = b; p && n < 16;) { f[n++] = p; p = strchr(p, ','); if (p) *p++ = 0; }
    if (n < 5 || strcmp(f[0], "B1") || strcmp(f[1], id) || strcmp(f[2], boot)) return false;
    uint64_t c = strtoull(f[3], nullptr, 10); if (c <= counter) return false;
    char cmd = f[4][0]; if (!cmd || f[4][1]) return false;
    // Check a message's parts before anything changes
    float v[JOINTS]; float s = 0;
    if (cmd == 'M') {
      if (n != 12) return false;
      char *e; s = strtol(f[5], &e, 10); if (*e || e == f[5]) return false;
      for (int j = 0; j < JOINTS; j++) { v[j] = strtol(f[6 + j], &e, 10) / 10.0f; if (*e || e == f[6 + j]) return false; }
    } else if (cmd == 'T') { if (n != 8) return false; }
    else if (cmd == 'N') { if (n != 6) return false; }
    else if (!strchr("KWRSI", cmd) || n != 5) return false;

    counter = c; lastHeard = now;
    if (state == 'L') state = 'W';
    switch (cmd) {
      case 'M':
        if (state != 'W') break;                 // a stopped or resting hand ignores poses until it is woken
        speed = clampf(s, 10, MAX_SPEED);
        setTargets(v, now);
        break;
      case 'W': if (state != 'W') { state = 'W'; freeze(); lastPose = now; } break;
      case 'R': state = 'R'; freeze(); break;
      case 'S': if (state != 'R') state = 'S'; freeze(); break;
      case 'I': identify = true; break;
      case 'N': {
        int k = 0; for (char *p = f[5]; *p && k < 20; p++)
          if ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') || *p == ' ' || *p == '-' || *p == '_') name[k++] = *p;
        name[k] = 0; if (!k) strcpy(name, "Hand"); saveNeeded = true; break;
      }
      case 'T': {
        int j = atoi(f[5]); if (j < 0 || j >= JOINTS) break;
        trim[j] = clampf(atoi(f[6]) / 10.0f, -TRIM_MAX, TRIM_MAX); 
        bool r = f[7][0] == '1';
        if (r != reversed[j] && state != 'R') { state = 'R'; freeze(); }   // turning a servo round would make it jump
        reversed[j] = r; saveNeeded = true; break;
      }
    }
    return true;
  }

  // Call often, with the time in milliseconds.
  void step(uint32_t now) {
    float dt = clampf((now - lastStep) / 1000.0f, 0, 0.05f); lastStep = now;
    uint32_t quiet = now - lastHeard;
    if (state == 'W' && quiet > LINK_LOST_MS) { state = 'L'; freeze(); }
    if ((state == 'L' || state == 'S') && quiet > LINK_GONE_MS) { state = 'R'; freeze(); }
    if ((state == 'W' || state == 'S') && now - lastPose > GRIP_MAX_MS) { state = 'R'; freeze(); }
    if (state != 'W') return;
    for (int j = 0; j < JOINTS; j++) {
      if ((int32_t)(now - startAt[j]) < 0) continue;
      float d = target[j] - pos[j], a = fabsf(d);
      if (a < 0.05f) { pos[j] = target[j]; vel[j] = 0; continue; }
      float top = sqrtf(2 * ACCEL * a); if (top > speed) top = speed;
      vel[j] = vel[j] + ACCEL * dt; if (vel[j] > top) vel[j] = top;
      float go = vel[j] * dt; pos[j] = go >= a ? target[j] : pos[j] + (d > 0 ? go : -go);
    }
  }

  bool moving() const { for (int j = 0; j < JOINTS; j++) if (pos[j] != target[j]) return true; return false; }

  int report(char *out, size_t size, int signal) const {
    int n = snprintf(out, size, "A1,%s,%s,%llu,%c", id, boot, (unsigned long long)counter, state);
    for (int j = 0; j < JOINTS; j++) n += snprintf(out + n, size - n, ",%d", (int)lroundf(pos[j] * 10));
    for (int j = 0; j < JOINTS; j++) n += snprintf(out + n, size - n, ",%d", (int)lroundf(trim[j] * 10));
    for (int j = 0; j < JOINTS; j++) n += snprintf(out + n, size - n, ",%d", reversed[j] ? 1 : 0);
    n += snprintf(out + n, size - n, ",%d,%s", signal, name);
    char s[17]; signature(key, out, n, s);
    return n + snprintf(out + n, size - n, ",%s", s);
  }

 private:
  uint32_t lastHeard = 0, lastStep = 0, lastPose = 0, startAt[JOINTS];
  void freeze() { for (int j = 0; j < JOINTS; j++) { target[j] = pos[j]; vel[j] = 0; } }
  void setTargets(const float *v, uint32_t now) {
    int late = 0; bool changed = false;
    for (int j = 0; j < JOINTS; j++) {
      float t = clampf(v[j], JOINT_MIN[j], JOINT_MAX[j]);
      if (fabsf(t - target[j]) > 0.05f) {
        changed = true;
        if (pos[j] == target[j]) { startAt[j] = now + STAGGER_MS * late++; vel[j] = 0; }
        else if ((t - pos[j]) * (target[j] - pos[j]) < 0) vel[j] = 0;
        target[j] = t;
      }
    }
    if (changed) lastPose = now;
  }
};
