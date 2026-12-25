#pragma once
#include "hardware.hpp"
#include <functional>

namespace d1 {
// One posture trial. The session does not own the board's CAN descriptors.
class MotorSession {
 public:
  using Clock=std::chrono::steady_clock;
  enum class Use { Ground, Suspended };
  MotorSession(CanOutput& output, Sample& s, Use use);
  MotorSession(const MotorSession&)=delete;
  MotorSession& operator=(const MotorSession&)=delete;
  ~MotorSession();
  using Interlock=std::function<bool()>;
  void preflight();
  void start(const Interlock& held);
  void exchange(const Cycle& frames,const Interlock& held);
  bool stop() noexcept;
  unsigned disabled() const {return confirmed_;}
  unsigned enabled() const {return enabled_;}
  unsigned enables=0, disables=0;
 private:
  enum class Stage {idle,ready,starting,running,stopping,stopped,unconfirmed};
  using Point=Clock::time_point;
  CanOutput& tx;
  Sample& s;
  const Use use;
  Stage phase=Stage::idle;
  unsigned enabled_=0,confirmed_=0;
  uint64_t seq=0;
  Point fresh{};
  bool send_control(unsigned i,int operation) noexcept;
  bool read_reply(unsigned i,Point until);
  void drain() noexcept;
  void check_joint(unsigned i,bool stationary);
};
}
