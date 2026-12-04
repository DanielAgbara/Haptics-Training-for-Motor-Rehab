#pragma once
// Offline trial metrics. All timestamps use the same clock; lengths in meters.
// No calculations here belong in the real-time haptic loop.
#include "ExperimentManager.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace rehabexperiment {
inline double missing() { return std::numeric_limits<double>::quiet_NaN(); }
inline double dot(const cVector3d& a, const cVector3d& b) {
    return a.x()*b.x()+a.y()*b.y()+a.z()*b.z();
}
// Distance to the closest point ON a segment, not merely its sampled vertices.
inline double segmentDistance(const cVector3d& p, const cVector3d& a, const cVector3d& b) {
    const auto d = b-a;
    const double dd = dot(d,d);
    const double u = dd > 0 ? (std::max)(0.0,(std::min)(1.0,dot(p-a,d)/dd)) : 0.0;
    return (p-(a+d*u)).length();
}
inline double pathError(const rehabpath::Trajectory& path, const cVector3d& p, std::size_t nextCheckpoint) {
    const auto bounds = rehabpath::activeArc(path,nextCheckpoint);
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t j=bounds.first; j<bounds.second; ++j)
        best = (std::min)(best,segmentDistance(p,path.points[j],path.points[j+1]));
    return best;
}
struct HandMetrics {
    double pathRmsMm = missing(), meanSpeedMps = missing();
    double forceRmsN = missing(), peakForceN = missing(), saturationFraction = missing();
    double commandedWorkJ = missing();
};
struct TrialMetrics {
    bool analyzable = false;
    std::string reason;
    HandMetrics hand[2];
    double completionS = missing(), separationRmsMm = missing();
    double meanSignedCheckpointLagS = missing(), meanAbsoluteCheckpointLagS = missing();
    double startLagS = missing(), finishLagS = missing();
    double samplingHz = missing(), largestGapS = missing(), netCommandedWorkJ = missing();
};
// Interpolate positions on a single GO-anchored time grid. No extrapolation.
inline cVector3d interpolate(const std::vector<Sample>& data, double t, unsigned hand) {
    auto it = std::lower_bound(data.begin(),data.end(),t,[](const Sample& s,double x){return s.time<x;});
    if (it == data.end()) return data.back().position[hand];
    if (it == data.begin() || it->time == t) return it->position[hand];
    const auto& a = *(it-1);
    return a.position[hand]+(it->position[hand]-a.position[hand])*((t-a.time)/(it->time-a.time));
}
// Only analyze completed trials with valid, gap-free coverage. The caller
// retains aborted/incomplete attempts in the log, regardless of analyzability.
inline TrialMetrics evaluate(const rehabpath::Trajectory& path, const Events& ev,
                             const std::vector<Sample>& data, const ExperimentConfig& cfg) {
    cfg.validate();
    TrialMetrics out;
    if (data.size()<2 || !std::isfinite(ev.go) || !ev.hand[0].finished || !ev.hand[1].finished) {
        out.reason="incomplete"; return out;
    }
    const double finish=(std::max)(ev.hand[0].finishTime,ev.hand[1].finishTime);
    for (unsigned h=0;h<2;++h) {
        const auto& e=ev.hand[h];
        if (!e.started || !std::isfinite(e.startTime) || !std::isfinite(e.finishTime) ||
            e.startTime<ev.go || e.finishTime<=e.startTime || e.checkpointTimes.size()!=path.checkpoints.size()) {
            out.reason="invalid_events"; return out;
        }
        double prev=e.startTime;
        for (double t:e.checkpointTimes) {
            if (!std::isfinite(t) || t<prev || t>e.finishTime) {out.reason="invalid_checkpoints";return out;}
            prev=t;
        }
    }
    if (data.front().time>ev.go || data.back().time<finish) {out.reason="missing_coverage";return out;}
    double gap=0;
    for (std::size_t i=0;i<data.size();++i) {
        const auto& s=data[i];
        if (!s.valid || !std::isfinite(s.time)) {out.reason="invalid_sample";return out;}
        for (unsigned h=0;h<2;++h)
            if (!std::isfinite(s.position[h].length()) || !std::isfinite(s.velocity[h].length()) ||
                !std::isfinite(s.rawPosition[h].length()) || !std::isfinite(s.rawForce[h].length()) ||
                !std::isfinite(s.limitedForce[h].length())) {out.reason="nonfinite_sample";return out;}
        if(i) {
            const double dt=s.time-data[i-1].time;
            if (!(dt>0)) {out.reason="nonmonotonic_time";return out;}
            gap=(std::max)(gap,dt);
        }
    }
    out.largestGapS=gap;
    out.samplingHz=(data.size()-1)/(data.back().time-data.front().time);
    if(gap>cfg.maxSampleGapS) {out.reason="sample_gap";return out;}
    if(finish-ev.go>cfg.trialTimeoutS) {out.reason="timeout";return out;}
    out.completionS=finish-ev.go;
    out.startLagS=ev.hand[1].startTime-ev.hand[0].startTime;
    out.finishLagS=ev.hand[1].finishTime-ev.hand[0].finishTime;
    double err[2]={0,0}, travel[2]={0,0}, sep=0;
    std::size_t n[2]={0,0}, nSep=0;
    cVector3d last[2];
    // The same uniform time grid for both hands; each hand has its own interval.
    const std::size_t count=static_cast<std::size_t>(std::floor(out.completionS*cfg.analysisHz));
    for(std::size_t k=0;k<=count;++k) {
        const double t=ev.go+k/cfg.analysisHz;
        cVector3d p[2]; bool inside[2]={false,false};
        for(unsigned h=0;h<2;++h) {
            const auto& e=ev.hand[h];
            inside[h]=t>=e.startTime && t<=e.finishTime;
            if(!inside[h]) continue;
            p[h]=interpolate(data,t,h);
            // Use the preceding arc at the checkpoint arrival itself.
            const std::size_t next=std::lower_bound(e.checkpointTimes.begin(),e.checkpointTimes.end(),t)-e.checkpointTimes.begin();
            const double d=pathError(path,p[h],next);
            err[h]+=d*d;
            if(n[h]) travel[h]+=(p[h]-last[h]).length();
            last[h]=p[h]; ++n[h];
        }
        if(inside[0]&&inside[1]) {const double d=(p[0]-p[1]).length();sep+=d*d;++nSep;}
    }
    if(n[0]<2 || n[1]<2) {out.reason="insufficient_grid_samples";return out;}
    for(unsigned h=0;h<2;++h) {
        out.hand[h].pathRmsMm=1000*std::sqrt(err[h]/n[h]);
        out.hand[h].meanSpeedMps=travel[h]*cfg.analysisHz/(n[h]-1);
        double f2=0,peak=0,work=0;std::size_t nf=0,ns=0;
        // Force outcomes use the full GO-to-later-finish servo interval.
        for(std::size_t i=0;i<data.size();++i) {
            const auto& s=data[i]; if(s.time<ev.go || s.time>finish) continue;
            const double f=s.limitedForce[h].length(); f2+=f*f;peak=(std::max)(peak,f);++nf;
            if(s.saturated[h]) ++ns;
            if(i && data[i-1].time>=ev.go)
                work+=dot(data[i-1].limitedForce[h],s.rawPosition[h]-data[i-1].rawPosition[h]);
        }
        if(nf) {out.hand[h].forceRmsN=std::sqrt(f2/nf);out.hand[h].peakForceN=peak;
                out.hand[h].saturationFraction=double(ns)/nf;out.hand[h].commandedWorkJ=work;}
    }
    if(nSep && (std::max)(ev.hand[0].startTime,ev.hand[1].startTime) < (std::min)(ev.hand[0].finishTime,ev.hand[1].finishTime)) out.separationRmsMm=1000*std::sqrt(sep/nSep);
    out.netCommandedWorkJ=out.hand[0].commandedWorkJ+out.hand[1].commandedWorkJ;
    if(!path.checkpoints.empty()) {
        double signedLag=0,absLag=0;
        for(std::size_t j=0;j<path.checkpoints.size();++j) {
            double d=ev.hand[1].checkpointTimes[j]-ev.hand[0].checkpointTimes[j];signedLag+=d;absLag+=std::abs(d);
        }
        out.meanSignedCheckpointLagS=signedLag/path.checkpoints.size();
        out.meanAbsoluteCheckpointLagS=absLag/path.checkpoints.size();
    }
    out.analyzable=true;return out;
}
} // namespace rehabexperiment
