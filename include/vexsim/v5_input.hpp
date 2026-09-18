#pragma once
#include "vexsim/driver.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <string_view>

namespace vexsim {
// Firmware bridge bit order, independent of SDK enumeration values.
enum class V5Button : unsigned { L1,L2,R1,R2,Y,B,X,A,Up,Down,Left,Right };
struct V5Frame {
  std::uint32_t sequence{};
  bool connected{};
  std::array<int,4> sticks{}; // left X/Y, right X/Y; VEX counts -127..127.
  unsigned buttons{};
  bool down(V5Button b) const { return connected && (buttons&(1u<<static_cast<unsigned>(b))); }
};
// Bounded line receiver. Invalid or repeated frames never refresh the watchdog.
class V5Receiver {
 public:
  static constexpr double timeout_s=.2;
  void consume(std::string_view bytes,double now);
  V5Frame state(double now) const;
 private:
  std::string line_;
  bool overflow_{}, received_{};
  V5Frame latest_{};
  double received_at_{};
  void accept(double now);
};
// Reads the Brain's user serial port; sends no commands to the physical robot.
class V5SerialInput {
 public:
  explicit V5SerialInput(const std::string& port);
  ~V5SerialInput();
  V5SerialInput(const V5SerialInput&)=delete;
  V5SerialInput& operator=(const V5SerialInput&)=delete;
  V5Frame poll(double now);
 private:
  int fd_{-1};
  V5Receiver receiver_;
};
double v5_axis(const V5Frame& frame,const AxisBinding& binding);
bool v5_button(const V5Frame& frame,const std::string& name);
MechanismButtons v5_mechanisms(const V5Frame& frame,const Controls& controls);
}
