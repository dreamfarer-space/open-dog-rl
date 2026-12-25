#pragma once
#include <array>
#include <string>
#include <memory>
#include "can_tx.hpp"

struct Sample {
  std::array<float,12> q{},dq{},tau{};
  std::array<float,4> quat{};
  std::array<float,3> gyro{};
  double motor_age_ms=0, imu_age_ms=0;
  std::array<unsigned,12> state{},mos{},rotor{};
  unsigned verified=0;
  size_t queries=0;
};

struct Board {
  static inline const std::array<std::string,12> names={"LF_HAA","LF_HFE","LF_KFE","RF_HAA","RF_HFE","RF_KFE",
                                                    "LH_HAA","LH_HFE","LH_KFE","RH_HAA","RH_HFE","RH_KFE"};
  virtual void bind_output(d1::CanOutput&)=0;
  virtual bool watchdog_checked() const=0;
  virtual bool refresh_imu(Sample&)=0;
  virtual bool sample(Sample&)=0;
  virtual ~Board()=default;
};
std::unique_ptr<Board> connect_board();
