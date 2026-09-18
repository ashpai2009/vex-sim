#pragma once
#include "vexsim/v5_input.hpp"
#include <array>
#include <memory>
#include <span>

namespace vexsim {
// V5 USB joystick interface: VID 0x2888, PID 0x0503, report ID 1.
// The report contains 16 digital bits, four 0..254 axes and an eight-way hat.
class V5UsbReceiver {
 public:
  bool consume(std::span<const std::uint8_t> report, double arrived_at);
  V5Frame state(double now) const;
  void disconnect();
  std::uint64_t reports() const { return reports_; }
  const std::array<std::uint8_t,8>& last_report() const { return report_; }
 private:
  bool received_{};
  double received_at_{};
  std::uint64_t reports_{};
  std::array<std::uint8_t,8> report_{};
  V5Frame latest_{};
};
// Input-only macOS HID reader. No serial port, Brain, firmware or output reports.
// Construction, polling and destruction must run on the same UI thread.
class V5UsbInput {
 public:
  V5UsbInput();
  ~V5UsbInput();
  V5UsbInput(const V5UsbInput&)=delete;
  V5UsbInput& operator=(const V5UsbInput&)=delete;
  V5Frame poll();
  bool device_present() const;
  std::string error() const;
  std::uint64_t reports() const;
  std::array<std::uint8_t,8> last_report() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
