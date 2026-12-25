#include "can_tx.hpp"
#include "mapping.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <linux/can/raw.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <stdexcept>
#include <string>
#include <system_error>
#include <sys/socket.h>
#include <unistd.h>

namespace d1 {
namespace {
struct FD {
  int n;
  ~FD(){if(n>=0)close(n);}
};
void need(bool cond,const char* what){
  if(!cond) throw std::runtime_error(what);
}
// sysfs may be shared across network namespaces. Check the actual kernel link
// kind in the current namespace, independently of the interface name.
bool is_vcan(unsigned index){
  FD route{socket(AF_NETLINK,SOCK_RAW|SOCK_CLOEXEC,NETLINK_ROUTE)};
  if(!index||route.n<0)return false;
  struct {nlmsghdr h; ifinfomsg link;} req{};
  req.h.nlmsg_len=NLMSG_LENGTH(sizeof(ifinfomsg));
  req.h.nlmsg_type=RTM_GETLINK;req.h.nlmsg_flags=NLM_F_REQUEST;req.h.nlmsg_seq=1;
  req.link.ifi_family=AF_UNSPEC;req.link.ifi_index=index;
  sockaddr_nl dst{};dst.nl_family=AF_NETLINK;
  if(sendto(route.n,&req,req.h.nlmsg_len,0,reinterpret_cast<sockaddr*>(&dst),sizeof(dst))<0)return false;
  alignas(nlmsghdr) unsigned char buf[16384]{};
  int n=recv(route.n,buf,sizeof(buf),0);
  if(n<=0)return false;
  auto h=reinterpret_cast<nlmsghdr*>(buf);
  if(!NLMSG_OK(h,n)||h->nlmsg_type!=RTM_NEWLINK||h->nlmsg_len<NLMSG_LENGTH(sizeof(ifinfomsg)))return false;
  auto info=static_cast<ifinfomsg*>(NLMSG_DATA(h));
  if(unsigned(info->ifi_index)!=index)return false;
  int len=IFLA_PAYLOAD(h);
  for(auto a=IFLA_RTA(info);RTA_OK(a,len);a=RTA_NEXT(a,len)){
    if((a->rta_type&NLA_TYPE_MASK)!=IFLA_LINKINFO)continue;
    int inner=RTA_PAYLOAD(a);
    for(auto k=static_cast<rtattr*>(RTA_DATA(a));RTA_OK(k,inner);k=RTA_NEXT(k,inner)){
      if((k->rta_type&NLA_TYPE_MASK)==IFLA_INFO_KIND)
        return RTA_PAYLOAD(k)==5 && std::string(static_cast<char*>(RTA_DATA(k)),5)==std::string("vcan\0",5);
    }
  }
  return false;
}
void validate_socket(int fd,const char* name){
  sockaddr_can a{};socklen_t len=sizeof(a);
  int fd_mode=0;socklen_t size=sizeof(fd_mode);
  need(getsockname(fd,reinterpret_cast<sockaddr*>(&a),&len)==0&&a.can_family==AF_CAN&&
       a.can_ifindex>0&&unsigned(a.can_ifindex)==if_nametoindex(name)&&
       getsockopt(fd,SOL_CAN_RAW,CAN_RAW_FD_FRAMES,&fd_mode,&size)==0&&fd_mode==1,
       "wrong D1 CAN-FD binding");
}
bool special(const canfd_frame& f){
  return std::all_of(f.data,f.data+7,[](uint8_t b){return b==0xff;})&&f.data[7]>=0xfb;
}
}
Packet make_packet(size_t joint,float kp,float kd,float q,float dq,float tau){
  need(joint<12&&std::isfinite(kp)&&std::isfinite(kd)&&std::isfinite(q)&&
       std::isfinite(dq)&&std::isfinite(tau),"invalid D1 command");
  auto payload=encode(joint,kp,kd,q,dq,tau);
  Packet p{};
  p.bus=joint/6;
  p.frame.can_id=1+joint%6; // D1 MIT_MODE = 0
  p.frame.len=8;
  p.frame.flags=CANFD_BRS;
  std::copy(payload.begin(),payload.end(),p.frame.data);
  need(!special(p.frame),"reserved motor management word");
  return p;
}
CanOutput::~CanOutput(){
  if(virtual_)for(auto fd:sockets_)if(fd>=0)close(fd);
}
void CanOutput::attach(int front,int rear){
  need(sockets_[0]<0&&!virtual_,"output already bound");
  validate_socket(front,"can0");validate_socket(rear,"can1");
  sockets_[0]=front;sockets_[1]=rear;
}
void CanOutput::attach_virtual(bool feedback){
  need(sockets_[0]<0&&!virtual_,"output already bound");
  need(!if_nametoindex("can0")&&!if_nametoindex("can1"),"test needs isolated network namespace");
  const char* names[]={"d1front","d1rear"};
  virtual_=true;
  for(unsigned b=0;b<2;b++){
    const auto idx=if_nametoindex(names[b]);
    need(is_vcan(idx),"expected vcan link");
    const int fd=sockets_[b]=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
    sockaddr_can a{};a.can_family=AF_CAN;a.can_ifindex=idx;
    const int yes=1;
    need(fd>=0&&setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FD_FRAMES,&yes,sizeof(yes))==0&&
         (feedback||setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,nullptr,0)==0)&&
         bind(fd,reinterpret_cast<sockaddr*>(&a),sizeof(a))==0,"could not bind virtual output");
    validate_socket(fd,names[b]);
    need(is_vcan(idx),"virtual interface changed");
  }
}
void CanOutput::submit(const Cycle& batch,const TxPermit* grant,const std::function<void(unsigned)>& receive){
  need(!fault_,"output fault latched");
  try{
    // Complete validation before queuing any part of this cycle.
    for(size_t i=0;i<batch.size();i++){
      const auto& p=batch[i];const auto& f=p.frame;
      need(p.bus==i/6&&f.can_id==1+i%6&&f.len==8&&f.flags==CANFD_BRS&&!special(f),
           "invalid D1 CAN batch");
    }
    if(!grant){blocked_+=batch.size();return;}
    need(sockets_[0]>=0&&sockets_[1]>=0&&grant->enabled_mask==0xfff&&
         grant->sequence>last_sequence_,"invalid or reused output permit");
    need(virtual_||bool(receive),"live cycle needs a feedback receiver");
    last_sequence_=grant->sequence;
    for(const auto& p:batch){
      need(std::chrono::steady_clock::now()<grant->expires,"expired output permit");
      auto n=send(sockets_[p.bus],&p.frame,CANFD_MTU,MSG_DONTWAIT|MSG_NOSIGNAL);
      if(n<0)throw std::system_error(errno,std::generic_category(),"D1 CAN-FD send");
      need(n==CANFD_MTU,"short CAN-FD send");
      ++sent_;
      if(receive)receive(p.bus*6+p.frame.can_id-1);
    }
  }catch(...){fault_=true;throw;}
}
}
