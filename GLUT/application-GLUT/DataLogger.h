#pragma once
// CSV export for completed AND aborted attempts. Call outside the servo loop.
// Provide an existing, unique participant/session directory; no personal names.
#include "PerformanceMetrics.h"
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>

namespace rehabexperiment {
class DataLogger {
    std::string folder;
    static std::ofstream create(const std::string& path) {
        // Refuse to overwrite existing experiment data. Single writer only.
        {std::ifstream existing(path);if(existing.good()) throw std::runtime_error("File already exists: "+path);}
        std::ofstream f(path);f.imbue(std::locale::classic());f.exceptions(std::ios::failbit|std::ios::badbit);
        f<<std::setprecision(17);return f;
    }
    static std::string csv(const std::string& s) {
        std::string out="\"";for(char c:s){if(c=='\"')out+='\"';out+=c;}return out+'\"';
    }
    static void vector(std::ostream& f,const cVector3d& v) {f<<','<<v.x()<<','<<v.y()<<','<<v.z();}
    static void number(std::ostream& f,double x) {if(std::isfinite(x))f<<x;}
public:
    explicit DataLogger(std::string existingSessionFolder):folder(existingSessionFolder) {
        if(folder.empty())throw std::invalid_argument("Session directory required");
    }
    void saveSchedule(const ExperimentConfig& cfg,const std::vector<Trial>& plan,unsigned slot,
                      unsigned leaderDeviceIndex) const {
        if(leaderDeviceIndex>1)throw std::invalid_argument("Invalid leader device");
        auto f=create(folder+"/schedule.csv");
        f<<"trial,phase,condition,shape,block,scored\n";
        for(const auto& t:plan)f<<t.number<<','<<name(t.phase)<<','<<name(t.condition)<<','<<csv(t.shape)<<','<<t.block<<','<<t.scored()<<'\n';
        f.close();
        auto c=create(folder+"/config.csv");
        c<<"parameter,value\nseed,"<<cfg.seed<<"\nslot,"<<slot<<"\nleader_device,"<<leaderDeviceIndex
         <<"\nshape_1,"<<csv(cfg.shapes[0])<<"\nshape_2,"<<csv(cfg.shapes[1])<<"\nrepetitions,"<<cfg.repetitionsPerShape
         <<"\nanalysis_hz,"<<cfg.analysisHz<<"\nmax_gap_s,"<<cfg.maxSampleGapS<<"\ntimeout_s,"<<cfg.trialTimeoutS
         <<"\nrequested_force_cap_n,"<<cfg.maxForceN<<"\nK,"<<cfg.stiffness<<"\nBF,"<<cfg.followerDamping<<"\nBL,"<<cfg.leaderDamping<<'\n';
        c.close();
    }
    // Save exact path geometry so the offline analysis can reproduce the arcs.
    void savePath(const rehabpath::Trajectory& path) const {
        if(path.id.empty()||path.id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")!=std::string::npos)
            throw std::invalid_argument("Unsafe path ID");
        auto f=create(folder+"/path_"+path.id+".csv");
        f<<"point_index,x_m,y_m,z_m,region,radius_m\n";
        for(std::size_t i=0;i<path.points.size();++i) {
            f<<i;vector(f,path.points[i]);
            if(i==0)f<<",start,"<<path.start.radius;
            else if(i+1==path.points.size())f<<",finish,"<<path.finish.radius;
            else {bool gate=false;for(const auto& cp:path.checkpoints)if(cp.pointIndex==i){f<<",checkpoint,"<<cp.region.radius;gate=true;break;}if(!gate)f<<",,";}
            f<<'\n';
        }
        f.close();
    }
    void saveAttempt(const Trial& trial,unsigned attempt,const Events& ev,const std::vector<Sample>& samples,
                     State terminal,const std::string& reason,const TrialMetrics& metrics) const {
        if(terminal!=State::Completed && terminal!=State::Aborted)throw std::logic_error("Save terminal attempts only");
        const std::string base=folder+"/trial_"+std::to_string(trial.number)+"_attempt_"+std::to_string(attempt);
        auto f=create(base+"_samples.csv");
        f<<"time_s,valid";
        for(const char* h:{"L","F"}) {
            for(const char* v:{"task_pos_m","task_vel_mps","device_pos_m","raw_force_n","limited_force_n"})
                for(const char* axis:{"x","y","z"})f<<','<<h<<'_'<<v<<'_'<<axis;
            f<<','<<h<<"_saturated";
        }
        f<<'\n';
        for(const auto& s:samples) {
            f<<s.time<<','<<s.valid;
            for(unsigned h=0;h<2;++h){vector(f,s.position[h]);vector(f,s.velocity[h]);vector(f,s.rawPosition[h]);vector(f,s.rawForce[h]);vector(f,s.limitedForce[h]);f<<','<<s.saturated[h];}
            f<<'\n';
        }
        f.close();
        auto e=create(base+"_events.csv");e<<"event,hand,checkpoint,time_s\n";
        if(std::isfinite(ev.go))e<<"go,,,"<<ev.go<<'\n';
        for(unsigned h=0;h<2;++h) {
            const auto& p=ev.hand[h];const char* label=h==0?"L":"F";
            if(p.started)e<<"start_exit,"<<label<<",,"<<p.startTime<<'\n';
            for(std::size_t j=0;j<p.checkpointTimes.size();++j)e<<"checkpoint,"<<label<<','<<j+1<<','<<p.checkpointTimes[j]<<'\n';
            if(p.finished)e<<"finish,"<<label<<",,"<<p.finishTime<<'\n';
        }
        e.close();
        auto m=create(base+"_summary.csv");
        m<<"field,value\ntrial,"<<trial.number<<"\nattempt,"<<attempt<<"\nphase,"<<name(trial.phase)<<"\ncondition,"<<name(trial.condition)
         <<"\nshape,"<<csv(trial.shape)<<"\nblock,"<<trial.block<<"\nscored,"<<trial.scored()<<"\ncompleted,"<<(terminal==State::Completed)
         <<"\nreason,"<<csv(reason)<<"\nanalyzable,"<<metrics.analyzable<<"\nanalysis_reason,"<<csv(metrics.reason)<<'\n';
        auto field=[&](const std::string& key,double v){m<<key<<',';number(m,v);m<<'\n';};
        field("completion_s",metrics.completionS);field("separation_rms_mm",metrics.separationRmsMm);
        field("mean_signed_checkpoint_lag_s",metrics.meanSignedCheckpointLagS);field("mean_absolute_checkpoint_lag_s",metrics.meanAbsoluteCheckpointLagS);
        field("start_lag_s",metrics.startLagS);field("finish_lag_s",metrics.finishLagS);field("sampling_hz",metrics.samplingHz);
        field("largest_gap_s",metrics.largestGapS);field("net_commanded_work_j",metrics.netCommandedWorkJ);
        for(unsigned h=0;h<2;++h) {
            std::string prefix=h==0?"L_":"F_";const auto& v=metrics.hand[h];
            field(prefix+"path_rms_mm",v.pathRmsMm);field(prefix+"mean_speed_mps",v.meanSpeedMps);
            field(prefix+"force_rms_n",v.forceRmsN);field(prefix+"peak_force_n",v.peakForceN);
            field(prefix+"saturation_fraction",v.saturationFraction);field(prefix+"commanded_work_j",v.commandedWorkJ);
        }
        m.close();
    }
};
} // namespace rehabexperiment
