#pragma once
#include "site.hpp"
#include "bridge.hpp"
#include "log.hpp"

namespace site {
inline Side arm_side(int j){return j?Side::Right:Side::Left;}
struct Session {
    const Args& args;
    fs::path base,dir;
    Q reviewed[2]{},zero[2]{};
    NS valid_from=0,real=0;
    explicit Session(const Args& in):args(in),base(fs::path("data")/in.id),
        dir(mode==Mode::Preview?base:base/"run"){}
    string boot()const {
        string b;ifstream f("/proc/sys/kernel/random/boot_id");
        verify(bool(f>>b)&&b.size()==36,"boot_id");return b;
    }
    // Only the start authorization expires. Never a running-session timer.
    void valid()const {
        if(mode==Mode::Preview)return;
        const NS n=mono(),w=wall();
        verify(valid_from>0&&n>=valid_from&&n-valid_from<expiry&&
               real>0&&w>=real&&w-real<expiry,"review_expired");
    }
    void open() {
        verify(fs::space("data").available>64ULL*1024*1024,"disk_space");
        if(mode==Mode::Preview) {
            verify(fs::create_directory(dir),"observation_exists");
        } else {
            verify(isatty(0)&&isatty(1),"interactive_terminal_required");
            auto ticket=base/"review.txt";
            verify(fs::canonical(ticket)==fs::absolute(ticket)&&!fs::exists(dir),"review_path_or_used");
            ifstream in(ticket);
            string format,b,key,selection,axis,profile,extra;
            verify(bool(in>>format>>b>>key>>selection>>axis>>profile>>valid_from>>real)
                   &&format=="S5-FORCE-3"&&b==boot()&&key==args.id&&selection==args.selection&&
                   axis==args.label&&profile==args.profile,"review_mismatch");
            for(int j=0;j<2;++j)if(args.uses(j)) {
                for(auto* v:{&reviewed[j],&zero[j]})for(double& x:*v)
                    verify(bool(in>>x)&&isfinite(x),"review_data");
                check_start(reviewed[j],arm_side(j));
                check_load(zero[j],2.,.35,"review_preload");
            }
            verify(!(in>>extra),"trailing_ticket_data");valid();
            const string phrase="REAL-"+args.selection+"-"+args.label+"-"+args.id;
            cout<<"REAL servo "<<args.selection<<" "<<args.label<<" until manual stop (Ctrl+C).\n"
                <<"Continuous travel without a start radius. Verify protected workspace, cabinet REAL mode, independent stops, clearance, load directions, "
                <<"and unloaded start. No automatic return.\n"
                <<"Type "<<phrase<<" to authorize this run: "<<flush;
            Bridge supervisor[2]{{args.fd[0]},{args.fd[1]}};
            for(;;){
                for(int j=0;j<2;++j)if(args.uses(j))supervisor[j].startup();
                pollfd p{0,POLLIN,0};
                int n=::poll(&p,1,50);
                verify(n>=0,"tty_interrupted");valid();
                if(n)break;
            }
            string response;
            verify(bool(getline(cin,response))&&response==phrase,"not_confirmed");
            valid();check();verify(!stop_signal&&fs::create_directory(dir),"used_or_cancelled");
        }
        for(int j=0;j<2;++j)if(args.uses(j))
            verify(fs::create_directory(dir/names[j]),"arm_directory");
    }
    void finish(bool success)const {
        if(!success||mode!=Mode::Preview)return;
        // Issued only after ALL selected observers passed their post-checks.
        ostringstream data;
        data<<"S5-FORCE-3 "<<boot()<<' '<<args.id<<' '<<args.selection<<' '
            <<args.label<<' '<<args.profile<<' '<<mono()<<' '<<wall()<<'\n';
        for(int j=0;j<2;++j)if(args.uses(j)){
            ifstream f(dir/names[j]/"reference.txt");
            string line;
            verify(bool(getline(f,line))&&!line.empty(),"reference_missing");
            data<<line<<'\n';
        }
        ofstream f;f.exceptions(ios::badbit|ios::failbit);
        f.open(dir/"review.tmp");f<<data.str();f.close();
        fs::rename(dir/"review.tmp",dir/"review.txt");
    }
};

// A bounded flight recorder. No disk operations or container growth at 125 Hz.
struct Row {Sample s{};Metrics m{};};
class Recorder {
    static constexpr Slot capacity=4096;
    vector<Row> ring_{size_t(capacity)};
    Slot count_=0;
public:
    Slot attempted=0,returned_ok=0,committed=0,holds=0;
    double peak_step=0,peak_speed=0,peak_force=0;
    Row& next(){
        auto& row=ring_[count_++%capacity];row={};return row;
    }
    void accept(const Metrics& m) {
        ++committed;if(committed>lead && m.model.holding)++holds;
        peak_step=max(peak_step,m.step_mm);
        peak_speed=max(peak_speed,m.measured_speed);
        peak_force=max(peak_force,length(m.user_N));
    }
    Slot oldest()const{return std::max<Slot>(0,count_-capacity);}
    void save(const fs::path& dir) {
        if(count_>capacity)std::rotate(ring_.begin(),ring_.begin()+count_%capacity,ring_.end());
        else ring_.resize(static_cast<size_t>(count_));
        write_rows(dir,ring_,oldest());
    }
};

inline void record(const Session& t,int id,const Arm& a,const Bridge& app,Recorder& log,
                   const Q& base,const string& reason,bool post,bool success) {
    const auto dir=t.dir/names[id];
    ofstream f;f.exceptions(ios::badbit|ios::failbit);f.open(dir/"summary.txt");
    f<<setprecision(17)<<"result="<<(success?"stopped":"aborted")<<"\nreason="<<reason
     <<"\nprogram="<<binaryName<<"\nside="<<names[id]<<"\nselection="<<t.args.selection
     <<"\naxes="<<t.args.label<<"\nprofile="<<t.args.profile<<"\ncommitted="<<log.committed
     <<"\nsend_attempts="<<log.attempted<<"\nsend_rc_zero="<<log.returned_ok
     <<"\nfirst_saved_slot="<<log.oldest()<<"\ntelemetry_dropped="<<app.dropped
     <<"\npeak_step_mm="<<log.peak_step<<"\npeak_feedback_speed_mm_s="<<log.peak_speed
     <<"\npeak_external_N="<<log.peak_force<<"\nholding_frames="<<log.holds
     <<"\nservo_off_rc="<<a.off_servo<<"\nedg_off_rc="<<a.off_edg<<"\nlogout_rc="<<a.out
     <<"\nuncertain="<<a.uncertain<<"\npostcheck="<<post<<"\ninterrupted="<<int(interrupted)
     <<"\nreference_valid="<<a.ref.qualified<<"\nreference_rad=";
    for(double x:a.ref.reads[1].joint)f<<x<<' ';
    f<<"\nactual_rad=";for(double x:a.ref.reads[1].actual)f<<x<<' ';
    f<<"\nreference_wrench=";for(double x:base)f<<x<<' ';
    f<<'\n';f.close();
    log.save(dir);
    if(success&&mode==Mode::Preview){
        f.open(dir/"reference.txt");f<<setprecision(17);
        for(auto& v:{a.ref.locked(),base})for(double x:v)f<<x<<' ';
        f<<'\n';f.close();
    }
}
} // namespace site
