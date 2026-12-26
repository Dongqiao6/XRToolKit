// Offline only. This produces the same column schema as the field recorder.
// The arm is a pure eight-slot delay. There is no contact/environment model.
#include "../tests/fixture.hpp"
#include "log.hpp"
#include <iostream>
#include <vector>

int main(int argc,char** argv){
    using namespace sim;
    namespace fs=std::filesystem;
    if(argc!=2||!fs::create_directory(argv[1])) {
        std::cerr<<"usage: simulate NEW_DIRECTORY\n";return 1;
    }
    const fs::path dir=argv[1];
    struct Row {Frame s;Metrics m;};
    std::vector<Row> rows;
    Rig rig(Axes::XYZ);
    for(int i=0;i<1000;++i) {
        const double scale=i<lead ? 0. : i<500 ? 1. : i<625 ? 0. : i<750 ? 1. : i<875 ? -1. : 0.;
        auto s=rig.sample(scaled({6,4,-5},scale));
        rig.run(s);
        s.genStart=s.frame;s.genEnd=s.send;
        rows.push_back({s,rig.metrics});
    }
    write_rows(dir,rows);
    std::ofstream f(dir/"summary.txt");
    f<<"program=simulation\naxes=xyz\nresult=complete\ncommitted="<<rig.control.issued()
     <<"\nphysical_sends=0\n";
    f.close();
    std::cout<<"Synthetic XYZ demo only, no SDK or physical sends. "<<dir<<'\n';
}
