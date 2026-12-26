#pragma once
#include "controller.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace force_edg {
template<class Rows> void write_rows(const std::filesystem::path& dir, const Rows& rows,Slot first=0) {
    using namespace std;
    ofstream f;f.exceptions(ios::badbit|ios::failbit);
    f.open(dir/"frames.csv");
    f<<"slot,phase,due_ns,frame_ns,calc_start_ns,calc_end_ns,send_ns,done_ns,rc_pre,rc_stat,rc_post,rc_send,"
       "polls,repeats,crossed,s0,ns0,c0,s,ns,c,committed";
    for(auto key:{"q_rad","dq_rad_s","wrench","q_cmd_rad"})for(int k=1;k<=6;++k)f<<','<<key<<k;
    for(auto key:{"force_N","effective_N","offset_mm","speed_mm_s","measured_mm"})
        for(char k:{'x','y','z'})f<<','<<key<<'_'<<k;
    f<<",actual_speed_mm_s,step_mm,holding,velocity_limited,time_capped\n"<<setprecision(17);
    Slot i=first;
    for(auto& row:rows) {
        const auto& s=row.s;const auto& m=row.m;
        f<<i<<','<<(i<lead?"baseline":"admit")<<','
         <<s.due<<','<<s.frame<<','<<s.genStart<<','<<s.genEnd<<','<<s.send<<','<<s.done
         <<','<<s.pre<<','<<s.stat<<','<<s.post<<','<<s.rc<<','<<s.polls<<','<<s.repeats<<','<<s.crossed;
        for(auto tick:{s.a,s.b})for(auto n:tick)f<<','<<n;
        f<<','<<m.committed;
        if(!s.stat) {
            for(auto v:{joints(s.st.jointVal.jVal),joints(s.st.jointVel.jVel),six(s.st.torqSensor)})
                for(double x:v)f<<','<<x;
        } else f<<string(18,',');
        if(m.committed||s.send) {for(double x:s.cmd)f<<','<<x;}
        else f<<string(6,',');
        for(auto v:{m.user_N,m.model.filtered_N,m.model.offset_mm,m.model.speed_mm_s_vec,m.measured_mm})
            for(double x:v)f<<','<<x;
        f<<','<<m.measured_speed<<','<<m.step_mm<<','<<m.model.holding<<','
         <<m.model.velocity_limited<<','<<m.model.time_capped<<'\n';
        ++i;
    }
    f.close();
}

} // namespace force_edg
