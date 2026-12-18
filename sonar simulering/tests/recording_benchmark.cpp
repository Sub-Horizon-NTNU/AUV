// Offline comparison. Scoring references below never enter analyze_recording.
#include "raw_scan.hpp"
#include "sonar/io.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace viewer;

// Longitudinal wire positions from the Aberdeen descriptor pp. 4-23.
// Equal X positions refer to distinct objects. No measured lateral coordinates.
const std::vector<std::vector<double>> targets{
    {},{2},{2,4},{2,4},{2,4},{2,2},{2,2,4},{2,4},{4},{2,4},
    {2,4},{2,4},{2,2,4},{2,2,4,4},{2,2,4,4,4},{2,2,4,4,4,5.5},
    {1,2,2,4,4,4,5.5},{1,2,2,2.5,4,4,4,4.5},{2,2.5},{2}
};

unsigned aligned(const PoolEstimate &fit, const std::vector<double> &reference) {
    std::vector<double> xs;
    for (auto &o : fit.objects)
        if (std::abs(o.center_xy_m[1])<1.5) xs.push_back(o.center_xy_m[0]+0.1);
    std::sort(xs.begin(),xs.end());
    std::size_t i=0;
    unsigned count=0;
    for (double x : reference) {
        while (i<xs.size() && xs[i]<x-0.30) ++i;
        if (i<xs.size() && xs[i]<=x+0.30) { ++count; ++i; }
    }
    return count;
}

void report(const std::string &id, const RawScan &frame, bool sparse,
            const std::vector<double> *reference=nullptr) {
    std::array<unsigned,256> hist{};
    double delta=0;
    unsigned n=0, neighbours=0;
    for (unsigned h=0; h<400; ++h) if (frame.present[h]) {
        for (unsigned b=0; b<frame.bins; ++b) {
            if ((b+0.5)*frame.range_m/frame.bins<0.75) continue;
            const auto i=h*frame.bins+b;
            ++n;
            ++hist[frame.bytes[i]];
            if (b+1<frame.bins) { delta+=std::abs(frame.bytes[i]-frame.bytes[i+1]); ++neighbours; }
        }
    }
    const auto quantile = [&](double q) {
        unsigned total=0;
        for (unsigned i=0; i<hist.size(); ++i) if ((total+=hist[i])>q*n) return i;
        return 255u;
    };
    for (const auto method : {RecordingFit::Direct,RecordingFit::Plateau}) {
        if (sparse && method==RecordingFit::Plateau) continue;
        const auto fit = analyze_recording(frame,method,sparse);
        std::cout<<id<<','<<(method==RecordingFit::Direct ? "direct" : "plateau")<<','
                 <<frame.present.count()<<','<<quantile(0.5)<<','<<quantile(0.95)<<','
                 <<100.*hist[0]/n<<','<<100.*hist[255]/n<<','<<delta/neighbours<<','
                 <<fit.walls.size()<<','<<fit.objects.size()<<',';
        if (reference) {
            unsigned sides=0;
            bool end=false;
            constexpr double cosine=0.984807753; // 10 degrees
            for (const auto &wall : fit.walls) {
                if (std::abs(wall.normal_y)>=cosine && std::abs(wall.offset_m-1.5)<=0.2) ++sides;
                if (wall.normal_x>=cosine && std::abs(wall.offset_m-5.9)<=0.2) end=true;
            }
            std::cout<<sides<<','<<end<<','<<reference->size()<<','<<aligned(fit,*reference);
        } else std::cout<<",,,";
        std::cout<<",\"";
        for (const auto &w : fit.walls) std::cout<<w.normal_x<<' '<<w.normal_y<<' '<<w.offset_m<<'|';
        std::cout<<"\",\"";
        for (const auto &o : fit.objects) std::cout<<o.center_xy_m[0]<<' '<<o.center_xy_m[1]<<'|';
        std::cout<<"\"\n";
    }
}
}

int main(int argc,char **argv) try {
    if (argc!=3) throw std::invalid_argument("Usage: sonar_recordings DIRECTORY CONFIG");
    const std::filesystem::path root=argv[1];
    std::cout<<std::fixed<<std::setprecision(4)
             <<"source,fit,headings,median,p95,zero_pct,clip_pct,mean_abs_bin_delta,walls,candidates,"
               "side_matches,end_match,targets,x_matches,wall_nx_ny_m,object_xy_m\n";
    for (unsigned i=1;i<=targets.size();++i) {
        const auto id=std::to_string(i+100).substr(1);
        auto file=root/(id+".csv");
        if (!std::filesystem::exists(file)) file=root/(id+"_S1_G1.csv");
        std::ifstream in(file);
        if (!in) throw std::runtime_error("Missing "+file.string());
        PoolRecording r;
        r.load(in,file.string());
        report(id,r.frame,false,&targets.at(i-1));
    }
    for (char c='A'; c<='G'; ++c) {
        const auto id=std::string("msis-")+c;
        auto file=root/(id+".txt");
        if (!std::filesystem::exists(file)) file=root/"MSIS Sonar Data"/std::string(1,c)/"result.txt";
        std::ifstream in(file);
        if (!in) continue;
        PoolRecording r;
        r.load(in,file.string());
        report(id,r.frame,true);
    }
    const auto cfg=sonar::read_config(argv[2]);
    for (const auto &test : std::vector<std::pair<std::string,double>>{
         {"off",0.},{"low",1e-9},{"medium",1e-8},{"high",1e-7},{"stress",1e-6}}) {
        auto scene=cfg;
        scene.settings.water_backscatter_per_m=test.second;
        RawScan sim;
        for (unsigned k=300;k<=500;++k) {
            const auto h=k%400;
            sim.receive(h,sonar::simulate_ping(scene,h).profile,scene.settings);
        }
        report("sim-"+test.first,sim,false,&targets.front());
    }
} catch (const std::exception &e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
