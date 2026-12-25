#pragma once
#include <array>
#include <functional>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <linux/can.h>

namespace d1 {
struct Packet {
  unsigned bus=0;
  canfd_frame frame{};
};
using Cycle=std::array<Packet,12>;
Packet make_packet(size_t joint,float kp,float kd,float q,float dq,float tau);

// Single-cycle authorization supplied only by the owner of the actuator lifecycle.
// It is never inferred from joystick events, FSM state, or a successful sensor read.
struct TxPermit {
  uint64_t sequence=0;
  uint16_t enabled_mask=0;
  std::chrono::steady_clock::time_point expires{};
};

class CanOutput {
 public:
  CanOutput()=default;
  ~CanOutput();
  CanOutput(const CanOutput&)=delete;
  CanOutput& operator=(const CanOutput&)=delete;
  // Borrow the board's existing descriptors. This does not grant transmission.
  void attach(int front,int rear);
  // Open only the two isolated vcan links. No caller-supplied interface names.
  void attach_virtual(bool feedback=false);
  void submit(const Cycle& batch,const TxPermit* grant=nullptr,
              const std::function<void(unsigned)>& receive={});
  uint64_t sent()const{return sent_;}
  uint64_t blocked()const{return blocked_;}
  bool virtual_only()const{return virtual_;}
 private:
  friend class MotorSession;
  int sockets_[2]={-1,-1};
  bool virtual_=false,fault_=false;
  uint64_t sent_=0,blocked_=0,last_sequence_=0;
};
}
