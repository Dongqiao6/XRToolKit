// field driver.cpp 77..119
void host(int mask){
 char hostName[128]{};
 verify(sizeof(unsigned long)==8&&gethostname(hostName,sizeof(hostName)-1)==0&&string(hostName)=="helios-desktop","host");
 verify(fs::current_path()==root&&fs::canonical("/proc/self/exe")==fs::path(root)/"build"/binaryName&&
        fs::canonical("data")==fs::path(root)/"data","location");
 verify(!getenv("LD_PRELOAD")&&!getenv("LD_LIBRARY_PATH"),"unclean_runtime");
 ifstream maps("/proc/self/maps");string line;bool mapped=false;
 while(getline(maps,line))if(line.find("libjakaAPI.so")!=string::npos){
  verify(line.size()>=strlen(sdkPath)&&line.compare(line.size()-strlen(sdkPath),strlen(sdkPath),sdkPath)==0,"sdk_path");mapped=true;
 }
 verify(mapped,"library_unverified");
 ifaddrs* list=nullptr;verify(getifaddrs(&list)==0,"interfaces");bool found=false;
 for(auto p=list;p;p=p->ifa_next)if(p->ifa_addr&&p->ifa_addr->sa_family==AF_INET&&
    strcmp(p->ifa_name,"eno1")==0&&reinterpret_cast<sockaddr_in*>(p->ifa_addr)->sin_addr.s_addr==inet_addr(client))found=true;
 freeifaddrs(list);verify(found,"client_ip");
 // Cooperate with both generations of probes. Descriptors held until the process exits.
 for(auto path:{"../data","../field_20261223/live/.power.lock","../field_20261223/live/left.lock",
                "../field_20261223/live/right.lock","data"}){
  int fd=open(path,O_RDONLY|O_NOFOLLOW|O_CLOEXEC);
  verify(fd>=0&&flock(fd,LOCK_EX|LOCK_NB)==0,"project_lock");
 }
 for(int i=0;i<2;++i){
  if(!(mask&(1<<i)))continue;
  const int p=ports[i];
  int fd=socket(AF_INET,SOCK_DGRAM,0);verify(fd>=0,"socket");
  sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(p);a.sin_addr.s_addr=htonl(INADDR_ANY);
  int rc=::bind(fd,reinterpret_cast<sockaddr*>(&a),sizeof a);::close(fd);verify(!rc,"port_busy");
 }
}
void identity(int i){
 ifstream arp("/proc/net/arp");string line;
 while(getline(arp,line)){
  istringstream row(line);string ip,hw,flags,mac,mask,dev;
  if(row>>ip>>hw>>flags>>mac>>mask>>dev && ip==ips[i]&&dev=="eno1"&&flags=="0x2"&&mac==macs[i])return;
 }
 throw runtime_error("cabinet_identity_mismatch");
}
struct Sample{
 NS begin=0,end=0,frame=0,first=0; int polls=0,repeats=0,crossed=0;
 NS genStart=0,genEnd=0,python=0,accepted=0;double progress=0;int leg=-1;
 NS due=0,lo=0,hi=0,send=0,done=0,real=0;
 int pre=missing,stat=missing,post=missing,rc=missing;
 Tick a{},b{}; EDGState st{}; Q cmd{};
};
Q vec(const double* values){Q q{};copy_n(values,6,q.begin());return q;}
