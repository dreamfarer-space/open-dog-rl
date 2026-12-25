// D1 S100 hardware input. The sampling path emits only 0x7ff reads.
#include "hardware.hpp"
#include "protocol.hpp"
#include "mapping.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <chrono>
#include <stdexcept>
#include <string>
#include <cerrno>
#include <cmath>

namespace {
using namespace std::chrono;
using Clock=steady_clock;
namespace dm=open_dog_hardware;
struct File {
  int fd=-1;
  ~File(){if(fd>=0)::close(fd);}
};
void must(bool x,const char* why){if(!x)throw std::runtime_error(why);}

class Sensors final:public Board {
  File can[2],imu;
  dm::ImuDecoder decoder;
  Clock::time_point latest{};
  size_t reads=0;
  bool valid_timeout=true;
  const dm::MotorRanges ranges{d1::pmax,d1::vmax,d1::tmax};

  void ask(int bus,int id,int reg){
    canfd_frame f{};
    f.can_id=0x7ff;f.flags=CANFD_BRS;
    f.len=reg?8:4;f.data[0]=id;f.data[2]=reg?0x33:0xcc;f.data[3]=reg;
    must(::write(can[bus].fd,&f,sizeof(f))==sizeof(f),"CAN query failed");
    ++reads;
  }
  void verify(const uint8_t* p,int id,int reg){
    const auto n=dm::little_u32(p+4);
    const auto f=dm::little_float(p+4);
    switch(reg){
      case 7: must(n==unsigned(id+16),"reply ID");break;
      case 8: must(n==unsigned(id),"motor ID");break;
      case 9: must(n!=0,"no motor watchdog");valid_timeout &= n==2000;break;
      case 10:must(n==1,"expected MIT mode");break;
      case 21:must(std::abs(f-d1::pmax)<.001,"P_MAX differs from D1");break;
      case 22:must(std::abs(f-d1::vmax)<.001,"V_MAX differs from D1");break;
      case 23:must(std::abs(f-d1::tmax)<.001,"T_MAX differs from D1");break;
      default:throw std::logic_error("register");
    }
  }
  // One request per motor. No concurrent outstanding requests for the same ID.
  // Age is an upper bound from the beginning of the request batch to the read.
  void cycle(Sample& out,int reg){
    const auto start=Clock::now();

    const auto deadline=start+(reg?milliseconds(30):milliseconds(10));
    pollfd pf[2]={{can[0].fd,POLLIN,0},{can[1].fd,POLLIN,0}};
    // The two interfaces share one gs_usb bridge. Keep only one request outstanding.
    for(int next=1;next<=6;++next){
      for(int b=0;b<2;++b){
        bool ready=false;
        for(int attempt=0;attempt<3&&!ready;++attempt){
          must(Clock::now()<deadline,"12-axis request deadline");
          ask(b,next,reg);
          int n;
          do {n=poll(pf,2,1);} while(n<0&&errno==EINTR);
          must(n>=0,"CAN poll failed");
          if(n==0)continue;
          must(pf[1-b].revents==0&&pf[b].revents==POLLIN,"unexpected CAN traffic");
          ready=true;
        }
        must(ready,"no feedback after query retries");
        canfd_frame f{};
        must(::read(can[b].fd,&f,sizeof(f))==sizeof(f)&&f.len==8,"CAN-FD frame size");
        must(f.can_id>=17&&f.can_id<=22,"unexpected traffic");
        int id=f.can_id-16,i=b*6+id-1;
        must(id==next&&(f.data[0]&15)==id,"unexpected motor id");
        if(reg){
          must(f.data[0]==id&&f.data[1]==0&&f.data[2]==0x33&&f.data[3]==reg,"register response");
          verify(f.data,id,reg);
        }else{
          dm::Payload bytes{};
          std::copy_n(f.data,8,bytes.begin());
          auto v=dm::decode_feedback(bytes,ranges);
          out.state[i]=v.state;out.mos[i]=v.mos_temperature;out.rotor[i]=v.rotor_temperature;
          must(!v.state,"motor not disabled at preflight");
          out.q[i]=v.position*d1::direction[i];
          out.dq[i]=v.velocity*d1::direction[i];
          out.tau[i]=v.torque*d1::direction[i];
        }
      }
    }
    out.queries=reads;
    out.motor_age_ms=duration<double,std::milli>(Clock::now()-start).count();
  }
  bool read_imu(Sample& out){
    std::array<double,9> v{};
    uint8_t buf[1024];
    for(int part=0;part<8;part++){
      auto n=::read(imu.fd,buf,sizeof(buf));
      if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
      must(n>=0,"serial read failed");
      if(!n)break;
      for(int i=0;i<n;i++){
        if(!decoder.feed(buf[i],v))continue;
        // Same RPY in degrees and body rates as upstream dm_imu/src/imu_driver.cpp.
        constexpr double k=0.008726646259971648;
        auto cr=cos(v[6]*k),sr=sin(v[6]*k),cp=cos(v[7]*k),sp=sin(v[7]*k),cy=cos(v[8]*k),sy=sin(v[8]*k);
        out.quat={float(cr*cp*cy+sr*sp*sy),float(sr*cp*cy-cr*sp*sy),float(cr*sp*cy+sr*cp*sy),float(cr*cp*sy-sr*sp*cy)};
        for(int a=0;a<3;a++)out.gyro[a]=v[3+a];
        latest=Clock::now();
      }
    }
    out.imu_age_ms=duration<double,std::milli>(Clock::now()-latest).count();
    return latest!=Clock::time_point{} && out.imu_age_ms<100;
  }
public:
  Sensors(){
    for(int b=0;b<2;b++){
      int fd=can[b].fd=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
      const int yes=1;
      sockaddr_can a{};a.can_family=AF_CAN;a.can_ifindex=if_nametoindex(b?"can1":"can0");
      must(a.can_ifindex&&fd>=0&&setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FD_FRAMES,&yes,sizeof(yes))==0&&
        bind(fd,reinterpret_cast<sockaddr*>(&a),sizeof(a))==0,"SocketCAN-FD unavailable");
    }
    imu.fd=open("/dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_DMIMU20250212-if00",O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    termios t{};must(imu.fd>=0&&tcgetattr(imu.fd,&t)==0,"DM IMU port");
    cfmakeraw(&t);t.c_cflag&=~(PARENB|CSTOPB|CSIZE|CRTSCTS);t.c_cflag|=CS8|CLOCAL|CREAD;
    must(cfsetispeed(&t,B921600)==0&&cfsetospeed(&t,B921600)==0&&tcsetattr(imu.fd,TCSANOW,&t)==0,"IMU baudrate");
    Sample startup;
    cycle(startup,0);
    for(int r:{7,8,9,10,21,22,23})cycle(startup,r);
  }
  void bind_output(d1::CanOutput& port) override {port.attach(can[0].fd,can[1].fd);}
  bool watchdog_checked() const override {return valid_timeout;}
  bool refresh_imu(Sample& s) override {return read_imu(s);}
  bool sample(Sample& s) override {
    cycle(s,0);
    s.verified=12;
    return read_imu(s);
  }
};
}
std::unique_ptr<Board> connect_board(){return std::make_unique<Sensors>();}
