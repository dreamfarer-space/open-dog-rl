#include "motor_session.hpp"
#include "protocol.hpp"
#include "mapping.hpp"
#include <algorithm>
#include <cmath>
#include <cerrno>
#include <poll.h>
#include <sys/socket.h>
#include <stdexcept>
#include <thread>
#include <cstdio>

namespace d1 {
using namespace std::chrono;
using namespace std::chrono_literals;
namespace dm=open_dog_hardware;
namespace {
void check(bool ok,const char* why){
  if(!ok)throw std::runtime_error(why);
}
constexpr int query=0xcc,enable=0xfc,disable=0xfd;
constexpr unsigned full=0xfff;
}
MotorSession::MotorSession(CanOutput& output,Sample& sample,Use mode):tx(output),s(sample),use(mode){
  check(tx.sockets_[0]>=0&&tx.sockets_[1]>=0&&!tx.fault_,"invalid CAN session");
}
MotorSession::~MotorSession(){
  if(phase==Stage::starting||phase==Stage::running||phase==Stage::stopping)stop();
}
void MotorSession::drain() noexcept{
  for(int fd:tx.sockets_){
    canfd_frame f{};
    for(int k=0;k<128&&recv(fd,&f,sizeof(f),MSG_DONTWAIT)>0;k++){}
  }
}
bool MotorSession::send_control(unsigned i,int op) noexcept{
  if(i>=12)return false;
  canfd_frame f{};f.flags=CANFD_BRS;
  if(op==query){
    f.can_id=0x7ff;f.len=4;f.data[0]=1+i%6;f.data[2]=query;
  }else{
    if(op==enable){if(phase!=Stage::starting)return false;}
    else if(op!=disable||phase!=Stage::stopping)return false;
    f.can_id=1+i%6;f.len=8;
    std::fill_n(f.data,7,0xff);f.data[7]=op;
  }
  if(send(tx.sockets_[i/6],&f,sizeof(f),MSG_DONTWAIT|MSG_NOSIGNAL)!=sizeof(f))return false;
  if(op==enable)++enables;
  if(op==disable)++disables;
  return true;
}
bool MotorSession::read_reply(unsigned i,Point until){
  const int bus=i/6,id=1+i%6;
  pollfd pf[2]={{tx.sockets_[0],POLLIN,0},{tx.sockets_[1],POLLIN,0}};
  while(true){
    auto now=Clock::now();
    if(now>=until)return false;
    timespec dt{0,long(duration_cast<nanoseconds>(until-now).count())};
    auto n=ppoll(pf,2,&dt,nullptr);
    if(n<0&&errno==EINTR)continue;
    if(!n)return false;
    check(n>0&&!pf[1-bus].revents&&pf[bus].revents==POLLIN,"unexpected traffic or CAN poll error");
    canfd_frame f{};
    check(recv(tx.sockets_[bus],&f,sizeof(f),MSG_DONTWAIT)==sizeof(f)&&f.len==8&&
          f.can_id==unsigned(16+id)&&(f.data[0]&15)==id,"invalid feedback address or frame");
    check(Clock::now()<=until,"late motor reply");
    dm::Payload p{};std::copy_n(f.data,8,p.begin());
    const auto v=dm::decode_feedback(p,{pmax,vmax,tmax});
    s.state[i]=v.state;s.q[i]=direction[i]*v.position;s.dq[i]=direction[i]*v.velocity;
    s.tau[i]=direction[i]*v.torque;s.mos[i]=v.mos_temperature;s.rotor[i]=v.rotor_temperature;
    if(v.state==1)enabled_|=1u<<i;
    else enabled_&=~(1u<<i);
    return true;
  }
}
void MotorSession::check_joint(unsigned i,bool stationary){
  const char* reason=nullptr;
  if(s.state[i]!=(stationary?0u:1u))reason="unexpected motor state";
  else if(s.mos[i]>=70||s.rotor[i]>=70)reason="temperature";
  else if(use==Use::Suspended){
    constexpr float lo[]={-1.57f,-1.57f,-2.25f},hi[]={1.57f,2.4f,0.5f};
    if(!(s.q[i]>=lo[i%3]&&s.q[i]<=hi[i%3]))reason="joint position";
    else if(!(std::abs(s.dq[i])<=(stationary?.15f:1.2f)))reason="joint speed";
    else if(stationary&&std::abs(s.q[i]-(i%3==2?-2.101f:0.f))>.55f)reason="outside suspended start pose";
  }
  if(reason){
    std::fprintf(stderr,"joint=%s reason=%s state=%u q=%.5f dq=%.5f mos=%u rotor=%u\n",
      Board::names[i].c_str(),reason,s.state[i],s.q[i],s.dq[i],s.mos[i],s.rotor[i]);
    throw std::runtime_error(reason);
  }
}
void MotorSession::preflight(){
  check(phase==Stage::idle||phase==Stage::ready,"preflight state");
  phase=Stage::idle;
  check(s.verified==12,"incomplete configuration");
  const auto start=Clock::now();
  for(unsigned i=0;i<12;i++){
    check(send_control(i,query)&&read_reply(i,Clock::now()+3ms),"preflight timeout");
    check_joint(i,true);
  }
  check(Clock::now()-start<20ms,"stale preflight");
  fresh=Clock::now();phase=Stage::ready;
}
void MotorSession::start(const Interlock& held){
  check(phase==Stage::ready&&Clock::now()-fresh<20ms&&held(),"missing fresh preflight or local input");
  phase=Stage::starting;confirmed_=0;
  const auto deadline=Clock::now()+50ms;
  try{
    for(unsigned i=0;i<12;i++){
      check(held()&&Clock::now()<deadline,"enable cancelled");
      check(send_control(i,enable),"enable send failed");
      if(!read_reply(i,Clock::now()+2ms)){
        check(send_control(i,query)&&read_reply(i,Clock::now()+2ms),"missing enable acknowledgment");
      }
      check_joint(i,false);
    }
    check(enabled_==full&&Clock::now()<deadline&&held(),"incomplete enable");
    fresh=Clock::now();phase=Stage::running;
  }catch(...){stop();throw;}
}
void MotorSession::exchange(const Cycle& frames,const Interlock& held){
  constexpr auto feedback_max_age=12ms;
  const auto batch_timeout=use==Use::Ground?12ms:5ms;
  const auto last_feedback=fresh;
  const auto first_frame=tx.sent();
  auto start=Clock::now();
  try{
    check(phase==Stage::running&&enabled_==full,"invalid running state");
    check(held(),"operator stop");
    // Reject stale inputs before sending. Scheduling and computation before this
    // point do not consume the new batch's CAN send/receive budget.
    start=Clock::now();
    check(start-last_feedback<feedback_max_age,"stale motor feedback before batch");
    // One absolute deadline shared by all 12 sends and replies, never per motor.
    const TxPermit permit{++seq,uint16_t(enabled_),start+batch_timeout};
    tx.submit(frames,&permit,[&](unsigned i){
      check(read_reply(i,permit.expires),"missing command feedback");
      check_joint(i,false);
      check(held(),"operator stop");
    });
    fresh=Clock::now();s.motor_age_ms=duration<double,std::milli>(fresh-start).count();
  }catch(...){
    const auto failed=Clock::now();
    stop();
    std::fprintf(stderr,"exchange fault sent=%llu/12 pre_batch_ms=%.3f elapsed_ms=%.3f since_feedback_ms=%.3f\n",
      (unsigned long long)(tx.sent()-first_frame),duration<double,std::milli>(start-last_feedback).count(),
      duration<double,std::milli>(failed-start).count(),
      duration<double,std::milli>(failed-last_feedback).count());
    throw;
  }
}
bool MotorSession::stop() noexcept{
  if(phase==Stage::stopped)return true;
  if(phase==Stage::unconfirmed)return false;
  phase=Stage::stopping;
  tx.fault_=true; // Inhibit further motion even after complete shutdown.
  unsigned good_rounds=0;
  for(int round=0;round<5;round++){
    // Always address all 12 axes. A failed link cannot suppress the other link.
    for(unsigned i=0;i<12;i++){
      send_control((i%2)*6+i/2,disable);
      std::this_thread::sleep_for(100us);
    }
    std::this_thread::sleep_for(2ms);
    drain();
    confirmed_=0;
    for(unsigned i=0;i<12;i++){
      try{
        if(send_control(i,query)&&read_reply(i,Clock::now()+2ms)&&s.state[i]==0)confirmed_|=1u<<i;
      }catch(...){drain();}
    }
    good_rounds=confirmed_==full?good_rounds+1:0;
    if(good_rounds==2){phase=Stage::stopped;return true;}
  }
  phase=Stage::unconfirmed;
  std::fprintf(stderr,"STOP UNCONFIRMED: mask=0x%03x; isolate motor power\n",confirmed_);
  return false;
}
}
