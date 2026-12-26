#pragma once
#include "controller.hpp"
#include "timing.hpp"
#include <poll.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <utility>

// As in the field driver, there is one local link per arm. Only the C++ pair
// participates in the slot barriers. Python can stop, never enqueue positions.
namespace site {
using namespace force_edg;
#ifdef __linux__
constexpr int channel_type=SOCK_SEQPACKET;
#else
constexpr int channel_type=SOCK_STREAM; // local simulator on macOS
#endif
struct Stopped {};
inline void nonblocking(int fd) {
    const int flags=fcntl(fd,F_GETFL,0);
    verify(flags>=0&&fcntl(fd,F_SETFL,flags|O_NONBLOCK)==0,"nonblocking_socket");
}
inline void local_fd(int fd) {
    int type=0;socklen_t size=sizeof type;
    sockaddr_storage addr{};socklen_t n=sizeof addr;
    verify(fd>=3&&!getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&size)&&type==channel_type&&
           !getpeername(fd,reinterpret_cast<sockaddr*>(&addr),&n)&&addr.ss_family==AF_UNIX,
           "not_local_socket");
    nonblocking(fd);
}
struct Args {
    int mask=0;
    std::string selection,label,id,profile;
    Axes axes=Axes::XYZ;
    int fd[2]{-1,-1};
    Tuning params[2];
    bool uses(int j)const{return (mask&(1<<j))!=0;}
    Args(int argc,char** argv) {
        verify(argc==8,"launch_from_python");
        selection=argv[1];label=argv[2];id=argv[3];
        mask=selection=="both"?3:selection=="right"?2:selection=="left"?1:0;
        verify(mask&&id.size()>=6&&id.size()<=19&&id.find_first_not_of("0123456789")==std::string::npos,
               "selection_or_id");
        if(label=="hold")axes=Axes::Hold;
        else if(label=="z")axes=Axes::Z;
        else verify(label=="xyz","axes");
        for(int j=0;j<2;++j) {
            fd[j]=std::stoi(argv[4+j]);
            verify(std::to_string(fd[j])==argv[4+j],"bad_fd");
            if(!uses(j)){verify(fd[j]==-1&&std::string(argv[6+j])=="-","inactive_side");continue;}
            local_fd(fd[j]);
            std::string arg=argv[6+j];
            verify(arg.size()<160&&arg.find_first_not_of("0123456789eE+.,-")==std::string::npos,
                   "tuning_format");
            profile+=std::to_string(j)+"="+arg+"|";
            std::replace(arg.begin(),arg.end(),',',' ');
            std::istringstream in(arg);auto& p=params[j];std::string extra;
            verify(bool(in>>p.mass>>p.damping>>p.deadband>>p.speed)&&!(in>>extra),"tuning_values");
            p.validate();
        }
        verify(fd[0]!=fd[1],"duplicate_channel");
    }
};

struct Bridge {
    int fd;
    NS heartbeat=0;
    bool stopped=false;
    Slot dropped=0;
    // Each Python message is a pair of native, signed 64-bit integers.
    // Only the newest timestamp extends the lease. Old queued messages cannot.
    bool control() {
        check();
        for(int k=0;k<64;++k) {
            NS msg[2]{};
            const auto n=::recv(fd,msg,sizeof msg,MSG_DONTWAIT);
            if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
            if(n<0&&errno==EINTR){check();continue;}
            verify(n==ssize_t(sizeof msg),"python_disconnected");
            verify((msg[0]==0||msg[0]==1)&&msg[1]>=heartbeat&&msg[1]<=mono(),"control_protocol");
            heartbeat=msg[1];stopped|=msg[0]==1;
        }
        verify(heartbeat>0&&mono()-heartbeat<=500*ms,"python_heartbeat_timeout");
        return stopped||stop_signal;
    }
    void startup() {verify(!control(),"cancelled_before_start");}
    template<class Frame>
    void feedback(Slot i,const Frame& s,const Metrics& m) {
        struct Packet {NS slot,host;Q q,w;V force,offset,measured,speed;NS holding;};
        static_assert(sizeof(Packet)==216);
        const Packet p{i,s.frame,joints(s.st.jointVal.jVal),six(s.st.torqSensor),
                       m.user_N,m.model.offset_mm,m.measured_mm,m.model.speed_mm_s_vec,m.model.holding?1:0};
        const auto n=::send(fd,&p,sizeof p,MSG_DONTWAIT);
        if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR)){++dropped;return;}
        verify(n==ssize_t(sizeof p),"python_feedback");
    }
};
struct Peer {
    int fd;
    struct Point {Slot phase;NS stamp;NS stop;};
    void close_link()noexcept{if(fd>=0){::close(fd);fd=-1;}}
    ~Peer(){close_link();}
    void connected()const {
        if(fd<0)return;
        pollfd p{fd,POLLIN,0};
        verify(::poll(&p,1,0)>=0&&!(p.revents&(POLLHUP|POLLERR|POLLNVAL)),"peer_lost");
    }
    template<class Watch=force_edg::NoBarrier>
    Point sync(Slot phase,NS stamp,NS deadline,bool stop=false,Watch watch={}) {
        check();
        Point self{phase,stamp,stop?1:0},other{};
        if(fd<0)return self;
        verify(mono()<=deadline&&::send(fd,&self,sizeof self,MSG_DONTWAIT)==ssize_t(sizeof self),
               "peer_send");
        for(;;) {
            check();const NS left=deadline-mono();verify(left>0,"peer_timeout");
            pollfd p{fd,POLLIN,0};
            const int rc=::poll(&p,1,1);
            if(!rc)watch();
            if(!rc||(rc<0&&errno==EINTR))continue;
            verify(rc>0&&(p.revents&POLLIN)&&
                   ::recv(fd,&other,sizeof other,MSG_DONTWAIT)==ssize_t(sizeof other),"peer_lost");
            verify(other.phase==phase&&other.stamp>0&&other.stamp<=mono()&&mono()<=deadline,
                   "peer_phase_or_time");
            return other;
        }
    }
    void ready(Bridge& app,Slot slot,NS deadline) {
        const bool stop=app.control();
        const Point b=sync(2*slot,mono(),deadline,stop);
        if(stop||b.stop)throw Stopped{};
        connected();
    }
    void ack(Slot slot,NS stamp,NS deadline) {
        const Point b=sync(2*slot+1,stamp,deadline);
        verify(std::abs(b.stamp-stamp)<=ms,"send_skew");
    }
};

// No SDK object may exist when forking. Close all peer descriptors on error,
// including the ones inherited from Python, before any blocking cleanup.
template<class Worker> bool launch(const Args& args,Worker worker) {
    auto one=[&](int j,int fd){
        Peer peer{fd};Bridge app{args.fd[j]};
        bool success=false;
        try{success=worker(j,app,peer);}
        catch(const std::exception& e){peer.close_link();std::cerr<<"worker "<<j<<" "<<e.what()<<'\n';}
        catch(...){peer.close_link();}
        ::close(app.fd);
        return success;
    };
    if(args.mask!=3)return one(args.mask==1?0:1,-1);
    int link[2];
    verify(!::socketpair(AF_UNIX,channel_type,0,link),"peer_socket");
    nonblocking(link[0]);nonblocking(link[1]);
    const auto child=::fork(); verify(child>=0,"fork_failed");
    if(!child) {
        ::close(link[1]);::close(args.fd[1]);
        const bool ok=one(0,link[0]);
        _exit(ok?0:2);
    }
    ::close(link[0]);::close(args.fd[0]);
    const bool right=one(1,link[1]);
    int status=0;pid_t pid;
    do{pid=::waitpid(child,&status,0);}while(pid<0&&errno==EINTR);
    return right&&pid==child&&WIFEXITED(status)&&!WEXITSTATUS(status);
}
inline void signals() {
    for(int sig:{SIGINT,SIGTERM,SIGHUP})::signal(sig,handler);
    ::signal(SIGPIPE,SIG_IGN);
}
} // namespace site
