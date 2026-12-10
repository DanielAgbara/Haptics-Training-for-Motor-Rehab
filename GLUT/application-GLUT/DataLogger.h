#pragma once
// C++14. Single writer on graphics/shutdown thread; never write files in servo.
#include "ExperimentManager.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <locale>
#include <cerrno>
#include <iterator>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif
namespace rehabexperiment {
struct TraceRow {
    double time, ly, lz, ry, rz;
    std::size_t leftTarget, rightTarget; // zero-based next checkpoint; count = finish
    bool leftFinished, rightFinished;
};
class DataLogger {
    std::string folder;
    unsigned id;
    bool leftDominant;
    static bool mkdirNew(const std::string& p) {
#ifdef _WIN32
        int r = _mkdir(p.c_str());
#else
        int r = mkdir(p.c_str(), 0777);
#endif
        if (r == 0) return true;
        if (errno == EEXIST) return false;
        throw std::runtime_error("Cannot create directory: " + p);
    }
    static std::ofstream output(const std::string& p, bool append=false) {
        std::ofstream f(p.c_str(), append ? std::ios::app : std::ios::out);
        f.exceptions(std::ios::failbit | std::ios::badbit);
        f.imbue(std::locale::classic()); f << std::setprecision(17);
        return f;
    }
    // Shared reference files must be identical across participants.
    static void reference(const std::string& p, const std::string& content) {
        std::ifstream f(p.c_str());
        if (f.good()) {
            std::string old((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            if (old != content) throw std::runtime_error("Reference changed: " + p + "; archive the data folder before changing protocol/geometry.");
        } else { auto out=output(p); out << content; out.close(); }
    }
    static const char* filename(Phase p) {
        return p == Phase::PreTest ? "pretest.csv" : p == Phase::PostTest ? "postest.csv" : "training.csv";
    }
public:
    // Root must be the actual source folder, not the executable output directory.
    DataLogger(const std::string& root, unsigned participant, bool left,
               const ExperimentConfig& cfg, const std::vector<rehabpath::Trajectory>& paths)
        : folder(root+"/data/"+std::to_string(participant)), id(participant), leftDominant(left) {
        const std::string data=root+"/data";
        mkdirNew(data); mkdirNew(data+"/trajectory_meta");
        std::ostringstream assignments; assignments << "participant_id,block_1,block_2,block_3\n";
        for (unsigned i=0;i<12;++i) {
            const auto plan=makeSchedule(cfg,i,false);
            assignments << i+1;
            for (unsigned b=1;b<=3;++b) {
                for (const auto& t:plan) if(t.phase==Phase::ConditionTrial && t.block==b) { assignments << ',' << name(t.condition); break; }
            }
            assignments << '\n';
        }
        reference(data+"/block_assignment.csv",assignments.str());
        for (const auto& p:paths) {
            std::ostringstream s; s.imbue(std::locale::classic()); s << std::setprecision(17);
            s << "point_index,y_m,z_m,arc_length_m,region,target_index,radius_m\n";
            double arc=0;
            for (std::size_t i=0;i<p.points.size();++i) {
                if(i) arc+=(p.points[i]-p.points[i-1]).length();
                s << i << ',' << p.points[i].y() << ',' << p.points[i].z() << ',' << arc;
                if(i==0) s << ",start,," << p.start.radius;
                else if(i+1==p.points.size()) s << ",finish," << p.checkpoints.size() << ',' << p.finish.radius;
                else {
                    bool gate=false;
                    for(std::size_t j=0;j<p.checkpoints.size();++j) if(p.checkpoints[j].pointIndex==i) {
                        s << ",checkpoint," << j << ',' << p.checkpoints[j].region.radius; gate=true; break;
                    }
                    if(!gate) s << ",,,";
                }
                s << '\n';
            }
            reference(data+"/trajectory_meta/"+p.id+".csv",s.str());
        }
        if(!mkdirNew(folder)) throw std::runtime_error("Participant folder already exists: " + folder + "; refusing to overwrite.");
        for(const char* file:{"pretest.csv","training.csv","postest.csv"}) {
            auto f=output(folder+"/"+file);
            f << "participant_id,dominant_hand,non_dominant_hand,trial_id,attempt,block,condition,trajectory_id,timestamp_s,left_y_m,left_z_m,right_y_m,right_z_m,left_target_waypoint,right_target_waypoint,left_finished,right_finished,attempt_status\n";
            f.close();
        }
    }
    void save(const Trial& t,unsigned attempt,unsigned selectedBlock,const std::vector<TraceRow>& rows,bool completed) const {
        if(!t.scored() || rows.empty()) return;
        auto f=output(folder+"/"+filename(t.phase),true);
        for(const auto& r:rows) {
            f << id << ',' << (leftDominant?"L,R":"R,L") << ',' << t.number << ',' << attempt << ','
              << (t.phase==Phase::PostTest?selectedBlock:t.block) << ',' << name(t.condition) << ',' << t.shape << ','
              << r.time << ',' << r.ly << ',' << r.lz << ',' << r.ry << ',' << r.rz << ',' << r.leftTarget << ',' << r.rightTarget
              << ',' << r.leftFinished << ',' << r.rightFinished << ',' << (completed?"completed":"aborted") << '\n';
        }
        f.close();
    }
};
} // namespace rehabexperiment
