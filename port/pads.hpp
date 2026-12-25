#pragma once
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <array>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
#include <stdexcept>

namespace pads {
using Bits=std::array<unsigned char,KEY_MAX/8+1>;
inline bool has(const Bits& a,unsigned code){return code<=KEY_MAX && (a[code/8]&(1u<<(code%8)));}
inline std::vector<std::string> devices(){
  std::vector<std::string> paths;
  for(auto& e:std::filesystem::directory_iterator("/dev/input"))
    if(e.path().filename().string().rfind("event",0)==0)paths.push_back(e.path().string());
  std::sort(paths.begin(),paths.end());
  return paths;
}
struct Pad {
  std::string path;
  int fd=-1;
  int a=BTN_SOUTH,b=BTN_EAST,x=BTN_X,lb=BTN_TL,rb=BTN_TR,rx=ABS_RX,up=BTN_DPAD_UP;
  bool valid=false,hat=false;
  bool left=false,right=false,north=false;
  std::array<input_absinfo,ABS_CNT> axes{};
  explicit Pad(const std::string& device,bool full=true):path(device){
    fd=open(path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);
    Bits keys{},abs{},state{};
    if(fd<0||ioctl(fd,EVIOCGBIT(EV_KEY,sizeof(keys)),keys.data())<0||
       ioctl(fd,EVIOCGBIT(EV_ABS,sizeof(abs)),abs.data())<0)return;
    if(!has(keys,a)&&has(keys,BTN_TRIGGER)){
      a=BTN_TRIGGER;b=a+1;x=a+2;lb=a+4;rb=a+5;
    }
    if(!has(keys,lb)||!has(keys,rb)||!has(keys,a)||!has(keys,b))return;
    if(!full){valid=true;return;}
    if(!has(keys,x))x=BTN_WEST;
    if(!has(abs,rx))rx=ABS_Z;
    hat=has(abs,ABS_HAT0Y);
    if(!has(keys,up)&&has(keys,KEY_UP))up=KEY_UP;
    if(!has(keys,x)||(!hat&&!has(keys,up)))return;
    for(int i:{ABS_X,ABS_Y,rx}){
      if(!has(abs,i)||ioctl(fd,EVIOCGABS(i),&axes[i])<0||axes[i].maximum<=axes[i].minimum)return;
    }
    if(hat&&ioctl(fd,EVIOCGABS(ABS_HAT0Y),&axes[ABS_HAT0Y])<0)return;
    if(ioctl(fd,EVIOCGKEY(sizeof(state)),state.data())<0)return;
    left=has(state,lb);right=has(state,rb);north=has(state,up);
    char name[160]={};
    ioctl(fd,EVIOCGNAME(sizeof(name)-1),name);
    std::fprintf(stderr,"PAD %s %s A=%d B=%d X=%d LB=%d RB=%d RX=%d hat=%d\n",
      path.c_str(),name,a,b,x,lb,rb,rx,int(hat));
    valid=true;
  }
  ~Pad(){if(fd>=0)close(fd);}
  Pad(const Pad&)=delete;
  Pad& operator=(const Pad&)=delete;
  bool connected()const{
    pollfd p{fd,POLLIN,0};
    return fd>=0&&poll(&p,1,0)>=0&&!(p.revents&(POLLERR|POLLHUP|POLLNVAL));
  }
  float axis(int code)const{
    const auto& v=axes[code];
    float z=2.f*(float(v.value)-v.minimum)/(float(v.maximum)-v.minimum)-1.f;
    return std::abs(z)<.05f?0.f:std::clamp(-z,-1.f,1.f);
  }
  // Only D1 FSM inputs are consumed. Opening a device never produces a button press.
  Input::Gamepad read_key(){
    using G=Input::Gamepad;
    G key=G::None;
    bool stop=false;
    input_event ev[32];
    for(;;){
      auto n=read(fd,ev,sizeof(ev));
      if(n<0&&errno==EINTR)continue;
      if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
      if(n<=0||n%sizeof(input_event))throw std::runtime_error("pad disconnected");
      for(int i=0;i<int(n/sizeof(input_event));i++){
        const auto& e=ev[i];
        if(e.type==EV_SYN&&e.code==SYN_DROPPED)throw std::runtime_error("pad lost events");
        if(e.type==EV_ABS&&e.code<ABS_CNT)axes[e.code].value=e.value;
        if(e.type!=EV_KEY)continue;
        if(e.code==lb)left=e.value;
        if(e.code==rb)right=e.value;
        if(e.code==up)north=e.value;
        if(e.value!=1)continue;
        if(left&&e.code==x)stop=true;
        if(!left&&!right){
          if(e.code==a)key=G::A;
          if(e.code==b)key=G::B;
          if(e.code==x)key=G::X;
        }
      }
    }
    if(stop)return G::LB_X;
    if(key==G::None&&right&&(north||(hat&&axes[ABS_HAT0Y].value<0)))return G::RB_DPadUp;
    return key;
  }
  std::vector<float> commands()const{
    const auto p=rl_command::ShapePlanarCommand(axis(ABS_Y),axis(ABS_X));
    return {p.x,p.y,rl_command::ShapeYawCommand(axis(rx))};
  }
};
using List=std::vector<std::unique_ptr<Pad>>;
inline void scan(List& list){
  list.erase(std::remove_if(list.begin(),list.end(),[](auto& p){return !p->connected();}),list.end());
  for(const auto& path:devices()){
    if(std::any_of(list.begin(),list.end(),[&](auto& p){return p->path==path;}))continue;
    auto p=std::make_unique<Pad>(path);
    if(p->valid)list.push_back(std::move(p));
  }
}
}
