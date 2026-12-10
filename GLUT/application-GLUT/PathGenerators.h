#pragma once
// PathGenerators.h - geometric paths and time-parameterized minimum-jerk trajectory.
// Adapted in C++ from the mathematical methods in testbed_bimanual/src/utils/path_generation.
// Header-only: include from application-GLUT.cpp; no Visual Studio project edits required.
// All coordinates are meters. Pure precomputation: do NOT generate paths in the servo loop.
#include "chai3d.h"
#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
#include <string>
#include <utility>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <locale>

namespace rehabpath {
using chai3d::cVector3d;
using Path = std::vector<cVector3d>;
static const double PI = 3.14159265358979323846;
inline double clamp(double v, double lo, double hi) { return (std::max)(lo, (std::min)(hi,v)); }
inline double norm(const cVector3d& v) { return v.length(); }
inline double length(const cVector3d& a,const cVector3d& b) { return norm(b-a); }
inline cVector3d lerp(const cVector3d& a, const cVector3d& b,double t){return a+(b-a)*t;}
inline double wrap(double a){while(a>PI)a-=2*PI;while(a<-PI)a+=2*PI;return a;}
inline void validate(const Path& w){
    if(w.size()<2) throw std::invalid_argument("At least two waypoints required");
    for(size_t i=1;i<w.size();++i) if(length(w[i-1],w[i])<1e-10)
        throw std::invalid_argument("Consecutive waypoints must differ");
}
inline Path line(const cVector3d& a,const cVector3d& b,int count=200){
    if(count<2)throw std::invalid_argument("count must be >= 2");
    Path p; p.reserve(count);
    for(int i=0;i<count;++i)p.push_back(lerp(a,b,double(i)/(count-1)));
    return p;
}
// Reparameterize a polyline by approximately uniform arclength (geometry only).
inline Path resample(const Path& raw,int count=200){
    if(raw.size()<2 || count<2)throw std::invalid_argument("Invalid resample input");
    std::vector<double> s(raw.size(),0.0);
    for(size_t i=1;i<raw.size();++i)s[i]=s[i-1]+length(raw[i-1],raw[i]);
    if(s.back()<1e-12) return Path(count,raw.front());
    Path result;result.reserve(count); size_t seg=1;
    for(int i=0;i<count;++i){
        double target=s.back()*double(i)/(count-1);
        while(seg+1<s.size() && s[seg]<target)++seg;
        double span=s[seg]-s[seg-1];
        result.push_back(lerp(raw[seg-1],raw[seg], span>1e-12 ? (target-s[seg-1])/span : 0.0));
    }
    result.front()=raw.front();result.back()=raw.back();return result;
}
inline std::vector<double> chordParams(const Path& w){
    validate(w); std::vector<double> t(w.size(),0.0);
    for(size_t i=1;i<w.size();++i)t[i]=t[i-1]+length(w[i-1],w[i]);
    return t;
}
// Cubic piecewise Bezier, tangent-based controls; tension 0 is smooth, 1 chord aligned.
inline Path bezier(const Path& w,int count=200,double tension=0.0){
    auto t=chordParams(w);tension=clamp(tension,0.0,1.0);
    Path tangent(w.size());
    tangent[0]=(w[1]-w[0])/(t[1]-t[0]);
    size_t n=w.size();tangent[n-1]=(w[n-1]-w[n-2])/(t[n-1]-t[n-2]);
    for(size_t i=1;i+1<n;++i)tangent[i]=(w[i+1]-w[i-1])/(t[i+1]-t[i-1]);
    Path raw;raw.reserve((n-1)*64);
    for(size_t k=0;k+1<n;++k){
        double dt=t[k+1]-t[k];cVector3d delta=w[k+1]-w[k];
        cVector3d c1=(1-tension)*(w[k]+tangent[k]*(dt/3.0)) + tension*(w[k]+delta/3.0);
        cVector3d c2=(1-tension)*(w[k+1]-tangent[k+1]*(dt/3.0)) + tension*(w[k+1]-delta/3.0);
        for(int j=0;j<=64;++j){ if(k>0 && j==0)continue;
            double u=double(j)/64.0,v=1-u;
            raw.push_back((v*v*v)*w[k]+(3*v*v*u)*c1+(3*v*u*u)*c2+(u*u*u)*w[k+1]);
        }
    }
    return resample(raw,count);
}
// Natural cubic spline through 3D waypoints using nonuniform chord-length knots.
inline Path spline(const Path& w,int count=200){
    auto t=chordParams(w);size_t n=w.size();
    Path M(n,cVector3d(0,0,0));
    if(n>2){
        std::vector<double> lower(n-2),diag(n-2),upper(n-2);
        Path rhs(n-2);
        for(size_t i=1;i+1<n;++i){
            double h0=t[i]-t[i-1],h1=t[i+1]-t[i];size_t j=i-1;
            lower[j]=h0;diag[j]=2*(h0+h1);upper[j]=h1;
            rhs[j]=6.0*((w[i+1]-w[i])/h1-(w[i]-w[i-1])/h0);
        }
        for(size_t j=1;j<n-2;++j){double f=lower[j]/diag[j-1];diag[j]-=f*upper[j-1];rhs[j]-=f*rhs[j-1];}
        M[n-2]=rhs[n-3]/diag[n-3];
        for(int j=int(n)-4;j>=0;--j) M[size_t(j)+1]=(rhs[size_t(j)]-upper[size_t(j)]*M[size_t(j)+2])/diag[size_t(j)];
    }
    Path raw;raw.reserve((n-1)*65);
    for(size_t k=0;k+1<n;++k){double h=t[k+1]-t[k];
        for(int j=0;j<=64;++j){if(k>0 && j==0)continue;
            double u=double(j)/64.0,a=1-u,b=u;
            raw.push_back(a*w[k]+b*w[k+1]+(h*h/6.0)*((a*a*a-a)*M[k]+(b*b*b-b)*M[k+1]));
        }
    }
    return resample(raw,count);
}
// Approximate clothoid-like segments in YZ plane: quadratic heading / linear curvature
// with endpoint correction, as in the reference Python implementation.
inline Path clothoid(const Path& w,int count=200){
    validate(w); size_t n=w.size();std::vector<double> theta(n);
    for(size_t i=0;i<n;++i){
        cVector3d d=i==0?w[1]-w[0]:(i+1==n?w[n-1]-w[n-2]:w[i+1]-w[i-1]);
        theta[i]=std::atan2(d.z(),d.y());
        if(i>0)theta[i]=theta[i-1]+wrap(theta[i]-theta[i-1]);
    }
    Path raw;
    for(size_t k=0;k+1<n;++k){
        double dy=w[k+1].y()-w[k].y(),dz=w[k+1].z()-w[k].z();
        double L=std::sqrt(dy*dy+dz*dz);if(L<1e-10)throw std::invalid_argument("YZ segment too short");
        double turn=wrap(theta[k+1]-theta[k]);
        const int steps=80;double prevCos=std::cos(theta[k]),prevSin=std::sin(theta[k]);
        double yi=0,zi=0; Path segment;segment.reserve(steps+1);
        segment.emplace_back(0,0,0);
        for(int j=1;j<=steps;++j){double u=double(j)/steps,angle=theta[k]+turn*u*u;
            double co=std::cos(angle),si=std::sin(angle),ds=L/steps;
            yi+=0.5*(prevCos+co)*ds;zi+=0.5*(prevSin+si)*ds;
            segment.emplace_back(0,yi,zi);prevCos=co;prevSin=si;
        }
        for(int j=0;j<=steps;++j){if(k>0 && j==0)continue;
            double u=double(j)/steps;
            raw.emplace_back(0,w[k].y()+segment[j].y()+u*(dy-yi),
                                 w[k].z()+segment[j].z()+u*(dz-zi));
        }
    }
    return resample(raw,count);
}
// Planar (YZ) line/circular-arc "screw-like" approximation from reference project.
// This is NOT full SE(3) screw interpolation.
inline Path screw(const Path& w,int count=200){
    validate(w);size_t n=w.size();Path raw;
    for(size_t i=0;i+1<n;++i){
        double ay=w[i].y(),az=w[i].z(),by=w[i+1].y(),bz=w[i+1].z();
        bool arc=false;double cy=0,cz=0,turn=0;
        if(i>0){
            double py=w[i-1].y(),pz=w[i-1].z();
            double A=2*(ay-py),B=2*(az-pz),C=2*(by-py),D=2*(bz-pz);
            double det=A*D-B*C;double area=(ay-py)*(bz-pz)-(az-pz)*(by-py);
            if(std::abs(det)>1e-10 && std::abs(area)>1e-8){
                double e=ay*ay+az*az-py*py-pz*pz;
                double f=by*by+bz*bz-py*py-pz*pz;
                cy=(e*D-B*f)/det;cz=(A*f-e*C)/det;
                turn=area>0?1.0:-1.0;arc=true;
            }
        }
        const int steps=80;
        double a0=0,da=0,r=0;
        if(arc){
            r=std::hypot(ay-cy,az-cz);
            a0=std::atan2(az-cz,ay-cy);
            double a1=std::atan2(bz-cz,by-cy);da=wrap(a1-a0);
            if(turn>0 && da<0)da+=2*PI;
            if(turn<0 && da>0)da-=2*PI;
            if(r<1e-10)arc=false;
        }
        for(int j=0;j<=steps;++j){if(i>0 && j==0)continue;
            double u=double(j)/steps;
            if(arc)raw.emplace_back(0,cy+r*std::cos(a0+da*u),cz+r*std::sin(a0+da*u));
            else raw.emplace_back(0,ay+(by-ay)*u,az+(bz-az)*u);
        }
    }
    return resample(raw,count);
}
// Quintic interpolation through waypoints, optimizing interior velocities and
// accelerations to minimize integral ||jerk||^2 dt. Endpoint velocity and
// acceleration are fixed to zero; segment times are chord-proportional.
// Computation uses quadratic least squares (exact 3-point Gauss integration of
// squared quadratic jerk), not a general nonlinear optimizer.
inline bool linearSolve(std::vector<std::vector<double> > A,std::vector<double> b,std::vector<double>& x){
    int n=int(b.size());x.assign(n,0);
    for(int col=0;col<n;++col){
        int pivot=col;for(int r=col+1;r<n;++r)if(std::abs(A[r][col])>std::abs(A[pivot][col]))pivot=r;
        if(std::abs(A[pivot][col])<1e-14)return false;
        std::swap(A[col],A[pivot]);std::swap(b[col],b[pivot]);
        double d=A[col][col];for(int j=col;j<n;++j)A[col][j]/=d;b[col]/=d;
        for(int r=0;r<n;++r){if(r==col)continue;double f=A[r][col];
            for(int j=col;j<n;++j) A[r][j]-=f*A[col][j];
            b[r]-=f*b[col];
        }
    }
    x=b;return true;
}
inline std::array<double,6> quintic(double q0,double q1,double v0,double v1,double a0,double a1,double T){
    double c0=q0,c1=v0*T,c2=0.5*a0*T*T;
    double Q=q1-c0-c1-c2,V=v1*T-c1-2*c2,A=a1*T*T-2*c2;
    return {{c0,c1,c2,10*Q-4*V+0.5*A,-15*Q+7*V-A,6*Q-3*V+0.5*A}};
}
inline double evaluate(const std::array<double,6>& c,double u){
    return (((((c[5]*u+c[4])*u+c[3])*u+c[2])*u+c[1])*u+c[0]);
}
inline double jerk(const std::array<double,6>& c,double u,double T){
    return (6*c[3]+24*c[4]*u+60*c[5]*u*u)/(T*T*T);
}
struct TimedPath {Path points;std::vector<double> times;std::vector<cVector3d> velocities;};
inline TimedPath minimumJerk(const Path& w,double totalTime=4.0,int count=200){
    auto chords=chordParams(w);if(count<2 || totalTime<=0)throw std::invalid_argument("Invalid trajectory size/time");
    size_t n=w.size(),segments=n-1;std::vector<double> durations(segments),times(n,0);
    for(size_t i=0;i<segments;++i){durations[i]=totalTime*(chords[i+1]-chords[i])/chords.back();times[i+1]=times[i]+durations[i];}
    // Fit each coordinate independently: unknown interior waypoint v and a.
    std::vector<std::array<double,6> > coeffs(segments*3);
    const double node[3]={0.1127016653792583,0.5,0.8872983346207417};
    const double weight[3]={5.0/18.0,8.0/18.0,5.0/18.0};
    for(int dim=0;dim<3;++dim){
        int m=2*int(n-2);std::vector<double> x(m,0.0);
        // J = sum_3point weights * T * jerk^2 = ||b + J*x||^2.
        std::vector<std::vector<double> > H(m,std::vector<double>(m,0));
        std::vector<double> g(m,0);
        for(size_t k=0;k<segments;++k){double T=durations[k];
            double q0=w[k](dim),q1=w[k+1](dim);
            auto base=quintic(q0,q1,0,0,0,0,T);
            std::vector<std::array<double,6> > basis(m);
            for(int a=0;a<m;++a){
                int wp=a/2+1;bool isVel=(a%2==0);
                double v0=(int(k)==wp && isVel)?1:0,v1=(int(k+1)==wp && isVel)?1:0;
                double a0=(int(k)==wp && !isVel)?1:0,a1=(int(k+1)==wp && !isVel)?1:0;
                basis[a]=quintic(q0,q1,v0,v1,a0,a1,T);
            }
            for(int p=0;p<3;++p){
                double b=jerk(base,node[p],T);
                std::vector<double> j(m);
                for(int a=0;a<m;++a)j[a]=jerk(basis[a],node[p],T)-b;
                double wt=weight[p]*T;
                for(int a=0;a<m;++a){g[a]+=wt*j[a]*b;
                    for(int z=0;z<m;++z)H[a][z]+=wt*j[a]*j[z];}
            }
        }
        if(m>0){for(int a=0;a<m;++a)H[a][a]+=1e-10;for(double& v:g)v=-v;
            if(!linearSolve(H,g,x))throw std::runtime_error("Minimum-jerk optimizer failed");}
        for(size_t k=0;k<segments;++k){
            auto vAt=[&](size_t wp){return (wp>0 && wp+1<n)?x[2*(wp-1)]:0.0;};
            auto aAt=[&](size_t wp){return (wp>0 && wp+1<n)?x[2*(wp-1)+1]:0.0;};
            coeffs[k*3+dim]=quintic(w[k](dim),w[k+1](dim),vAt(k),vAt(k+1),aAt(k),aAt(k+1),durations[k]);
        }
    }
    TimedPath result;result.points.reserve(count);result.times.reserve(count);result.velocities.reserve(count);
    size_t k=0;
    for(int i=0;i<count;++i){double t=totalTime*double(i)/(count-1);
        while(k+1<segments && t>times[k+1])++k;
        double u=clamp((t-times[k])/durations[k],0.0,1.0);cVector3d p,v;
        for(int d=0;d<3;++d){const auto& c=coeffs[k*3+d];p(d)=evaluate(c,u);
            v(d)=(c[1]+2*c[2]*u+3*c[3]*u*u+4*c[4]*u*u*u+5*c[5]*u*u*u*u)/durations[k];}
        result.points.push_back(p);result.velocities.push_back(v);result.times.push_back(t);
    }
    result.points.front()=w.front();result.points.back()=w.back();return result;
}

// ============================================================================
// EXPERIMENTAL TRAJECTORY LIBRARY
// ============================================================================
// Geometry only: all new shapes lie in the YZ task plane (X = 0).
// Coordinates and region radii are in meters. Traversal is self-paced.
// Generate once before a trial; do not construct paths in the servo loop.

struct Region {
    cVector3d center;
    double radius;

    bool contains(const cVector3d& position) const {
        return (position - center).length() <= radius;
    }
};

struct Checkpoint {
    std::size_t pointIndex; // Index in the ordered polyline, not a spatial ID.
    double arcLength;      // Distance from start along the polyline (m).
    Region region;
};

enum class TrialGroup { Familiarization, Block, Advanced };

inline const char* groupName(TrialGroup group) {
    switch (group) {
        case TrialGroup::Familiarization: return "familiarization";
        case TrialGroup::Block: return "block";
        case TrialGroup::Advanced: return "advanced";
    }
    return "unknown";
}

struct Trajectory {
    std::string id;
    std::string name;
    Path points;
    bool closed = false;
    double totalLength = 0.0;
    Region start;
    Region finish;
    std::vector<Checkpoint> checkpoints;
    TrialGroup group = TrialGroup::Block;
    std::string difficulty; // Proposed difficulty, not a validated ranking.
};

struct LibraryConfig {
    int samples = 401;
    double startRadius = 0.004;
    double finishRadius = 0.004;
    double checkpointRadius = 0.004;
    // These are development defaults, not finalized experimental parameters.
    double lineLength = 0.10;
    double circleRadius = 0.04;
    double halfWidth = 0.06;
    double halfHeight = 0.035;
    double superellipseExponent = 4.0;
    double verticalOffset = -0.020; // Physical trajectory Z translation (m).
    // Independent geometric scaling; checkpoint radii stay fixed.
    double blockScale = 1.0;
    double advancedScale = 1.15;
};

inline void requirePositive(double value, const char* message) {
    if (!std::isfinite(value) || value <= 0.0)
        throw std::invalid_argument(message);
}

// Sample a parametric planar curve, then distribute points by arc length.
// A closed curve includes a duplicate endpoint to represent one full lap.
template<class Function>
inline Path planarCurve(Function f, bool closed, int count = 401) {
    if (count < 3) throw std::invalid_argument("Curve needs at least 3 samples");
    const int denseCount = (std::max)(2001, count);
    Path raw;
    raw.reserve(denseCount);
    for (int i = 0; i < denseCount; ++i)
        raw.push_back(f(2.0 * PI * i / (denseCount - 1)));
    if (closed) raw.back() = raw.front();
    return resample(raw, count);
}

inline Path ellipse(double a, double b, int count = 401) {
    requirePositive(a, "Invalid ellipse half-width");
    requirePositive(b, "Invalid ellipse half-height");
    return planarCurve([=](double t) {
        return cVector3d(0, a * std::cos(t), b * std::sin(t));
    }, true, count);
}

inline Path circle(double radius, int count = 401) {
    return ellipse(radius, radius, count);
}

inline Path figureEight(double a, double b, int count = 401) {
    requirePositive(a, "Invalid figure-eight half-width");
    requirePositive(b, "Invalid figure-eight half-height");
    return planarCurve([=](double t) {
        return cVector3d(0, a * std::sin(t), b * std::sin(2.0 * t));
    }, true, count);
}

// Superellipse (hyperellipse in 2D): |y/a|^n + |z/b|^n = 1.
// n=2 yields an ellipse; n>2 produces a rounded rectangular shape.
inline Path superellipse(double a, double b, double n = 4.0, int count = 401) {
    requirePositive(a, "Invalid superellipse half-width");
    requirePositive(b, "Invalid superellipse half-height");
    requirePositive(n, "Invalid superellipse exponent");
    return planarCurve([=](double t) {
        const double c = std::cos(t), s = std::sin(t);
        return cVector3d(0, a * std::copysign(std::pow(std::abs(c), 2.0/n), c),
                           b * std::copysign(std::pow(std::abs(s), 2.0/n), s));
    }, true, count);
}

inline Path sineWave(double span, double amplitude, int count = 401) {
    requirePositive(span, "Invalid sine-wave span");
    requirePositive(amplitude, "Invalid sine-wave amplitude");
    return planarCurve([=](double t) {
        return cVector3d(0, span * (t/(2.0*PI)-0.5), amplitude * std::sin(t));
    }, false, count);
}

inline Path spiral(double radius, int count = 401) {
    requirePositive(radius, "Invalid spiral radius");
    return planarCurve([=](double t) {
        const double r = radius * (0.25 + 0.75*t/(2.0*PI));
        return cVector3d(0, r*std::cos(t), r*std::sin(t));
    }, false, count);
}

// Advanced paths: dimensions are supplied by the caller.
inline Path roseFive(double a, double b, int count = 401) {
    requirePositive(a, "Invalid rose half-width");
    requirePositive(b, "Invalid rose half-height");
    return planarCurve([=](double t) {
        t *= 0.5; // One traversal of all five petals.
        const double r = std::cos(5.0*t);
        return cVector3d(0, a*r*std::cos(t), b*r*std::sin(t));
    }, true, count);
}

inline Path lissajous34(double a, double b, int count = 401) {
    requirePositive(a, "Invalid Lissajous half-width");
    requirePositive(b, "Invalid Lissajous half-height");
    return planarCurve([=](double t) {
        return cVector3d(0, a*std::sin(3.0*t + PI/4.0), b*std::sin(4.0*t));
    }, true, count);
}

inline Path tripleSine(double a, double b, int count = 401) {
    requirePositive(a, "Invalid triple-sine half-width");
    requirePositive(b, "Invalid triple-sine amplitude");
    return planarCurve([=](double t) {
        return cVector3d(0, a*(t/PI-1.0), b*std::sin(3.0*t));
    }, false, count);
}

// Wrap any existing geometric generator in the same experimental metadata.
// Fractions are strictly ordered arc-length fractions in (0,1).
// For self-intersections, choose fractions on both sides of each crossing.
inline Trajectory makeTrajectory(const std::string& id, const std::string& name,
                                 const Path& points, bool closed,
                                 const std::vector<double>& fractions,
                                 const LibraryConfig& config = LibraryConfig()) {
    validate(points);
    requirePositive(config.startRadius, "Invalid start radius");
    requirePositive(config.finishRadius, "Invalid finish radius");
    requirePositive(config.checkpointRadius, "Invalid checkpoint radius");
    if (closed && length(points.front(), points.back()) > 1e-8)
        throw std::invalid_argument("Closed path must return to start");
    if (fractions.empty()) throw std::invalid_argument("At least one checkpoint required");
    Trajectory result;
    result.id = id;
    result.name = name;
    if (!std::isfinite(config.verticalOffset))
        throw std::invalid_argument("Invalid trajectory vertical offset");
    result.points = points;
    // Translate actual task geometry, not just the rendered object.
    for (auto& point : result.points)
        point = point + cVector3d(0, 0, config.verticalOffset);
    const auto& translated = result.points;
    result.closed = closed;
    result.start = Region{translated.front(), config.startRadius};
    result.finish = Region{translated.back(), config.finishRadius};
    std::vector<double> cumulative(translated.size(), 0.0);
    for (std::size_t i = 0; i < translated.size(); ++i) {
        if (!std::isfinite(translated[i].length()) || std::abs(translated[i].x()) > 1e-8)
            throw std::invalid_argument("Experimental path must be finite and planar (X=0)");
        if (i) cumulative[i] = cumulative[i-1] + length(translated[i-1], translated[i]);
    }
    result.totalLength = cumulative.back();
    requirePositive(result.totalLength, "Invalid path length");
    double lastFraction = 0.0;
    std::size_t lastIndex = 0;
    for (double f : fractions) {
        if (!std::isfinite(f) || f <= lastFraction || f >= 1.0)
            throw std::invalid_argument("Checkpoint fractions must increase within (0,1)");
        const double target = f * result.totalLength;
        auto it = std::lower_bound(cumulative.begin(), cumulative.end(), target);
        std::size_t index = static_cast<std::size_t>(it - cumulative.begin());
        if (index > 0 && target-cumulative[index-1] < cumulative[index]-target) --index;
        if (index <= lastIndex || index >= translated.size()-1)
            throw std::invalid_argument("Insufficient samples for distinct checkpoints");
        result.checkpoints.push_back(Checkpoint{index, cumulative[index],
            Region{translated[index], config.checkpointRadius}});
        lastIndex = index;
        lastFraction = f;
    }
    // Reject overlapping successive gates, including the start and finish.
    Region previous = result.start;
    for (const auto& cp : result.checkpoints) {
        if (length(previous.center, cp.region.center) <= previous.radius + cp.region.radius)
            throw std::invalid_argument("Adjacent checkpoint regions overlap");
        previous = cp.region;
    }
    if (length(previous.center, result.finish.center) <= previous.radius + result.finish.radius)
        throw std::invalid_argument("Last checkpoint overlaps finish region");
    return result;
}

// Full library in protocol order. Use buildGroup() to select a trial phase.
inline std::vector<Trajectory> buildLibrary(const LibraryConfig& c = LibraryConfig()) {
    requirePositive(c.lineLength, "Invalid line length");
    requirePositive(c.blockScale, "Invalid block scale");
    requirePositive(c.advancedScale, "Invalid advanced scale");
    auto scaled = [](Path points, double factor) {
        for (auto& point : points) point = point * factor;
        return points;
    };
    const std::vector<double> familiarGates = {0.2, 0.4, 0.6, 0.8};
    const std::vector<double> openGates = {0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875};
    const std::vector<double> loopGates = openGates;
    const std::vector<double> eightGates = {0.08, 0.20, 0.32, 0.43, 0.57, 0.68, 0.80, 0.92};
    const Path waypoints = {cVector3d(0,-0.05,0), cVector3d(0,-0.02,0.025),
                            cVector3d(0,0.02,-0.025), cVector3d(0,0.05,0)};
    std::vector<Trajectory> library;
    auto add = [&](Trajectory t, TrialGroup group, const char* difficulty) {
        t.group = group;
        t.difficulty = difficulty;
        library.push_back(std::move(t));
    };
    add(makeTrajectory("line", "Straight line", line(cVector3d(0,-c.lineLength/2,0), cVector3d(0,c.lineLength/2,0),c.samples),false,familiarGates,c), TrialGroup::Familiarization, "easy");
    add(makeTrajectory("circle", "Circle", scaled(circle(c.circleRadius,c.samples), c.blockScale),true,loopGates,c), TrialGroup::Block, "easy");
    add(makeTrajectory("superellipse", "Hyperellipse / superellipse", scaled(superellipse(c.halfWidth,c.halfHeight,c.superellipseExponent,c.samples), c.blockScale),true,loopGates,c), TrialGroup::Block, "moderate");
    add(makeTrajectory("sine", "Sinusoidal wave", scaled(sineWave(c.lineLength,c.halfHeight,c.samples), c.blockScale),false,openGates,c), TrialGroup::Block, "moderate");
    add(makeTrajectory("ellipse", "Ellipse", scaled(ellipse(c.halfWidth,c.halfHeight,c.samples), c.blockScale),true,loopGates,c), TrialGroup::Block, "easy");
    add(makeTrajectory("bezier", "Piecewise Bezier", scaled(bezier(waypoints,c.samples), c.blockScale),false,openGates,c), TrialGroup::Block, "moderate");
    add(makeTrajectory("spiral", "Spiral", scaled(spiral(c.halfWidth,c.samples), c.blockScale),false,openGates,c), TrialGroup::Block, "hard");
    add(makeTrajectory("clothoid", "Clothoid-like curve", scaled(clothoid(waypoints,c.samples), c.blockScale),false,openGates,c), TrialGroup::Block, "moderate");
    add(makeTrajectory("figure8", "Figure eight", scaled(figureEight(c.halfWidth,c.halfHeight,c.samples), c.blockScale),true,eightGates,c), TrialGroup::Block, "hard");
    add(makeTrajectory("triple_sine", "Triple sinusoidal wave", scaled(tripleSine(c.halfWidth,c.halfHeight,c.samples), c.advancedScale),false,{0.07692308, 0.15384615, 0.23076923, 0.30769231, 0.38461538, 0.46153846, 0.53846154, 0.61538462, 0.69230769, 0.76923077, 0.84615385, 0.92307692},c), TrialGroup::Advanced, "very_hard");
    add(makeTrajectory("rose5", "Five-petal rose", scaled(roseFive(c.halfWidth,c.halfHeight,c.samples), c.advancedScale),true,{0.06000000, 0.13000000, 0.23000000, 0.32000000, 0.43000000, 0.52000000, 0.63000000, 0.72000000, 0.83000000, 0.92000000},c), TrialGroup::Advanced, "very_hard");
    add(makeTrajectory("lissajous34", "Lissajous 3:4", scaled(lissajous34(c.halfWidth,c.halfHeight,c.samples), c.advancedScale),true,{0.06250000, 0.12500000, 0.18750000, 0.25000000, 0.31250000, 0.37500000, 0.43750000, 0.50000000, 0.56250000, 0.62500000, 0.68750000, 0.75000000, 0.81250000, 0.87500000, 0.93750000},c), TrialGroup::Advanced, "very_hard");
    return library;
}

// Select only trajectories appropriate for the requested phase.
inline std::vector<Trajectory> buildGroup(TrialGroup group,
                                          const LibraryConfig& c = LibraryConfig()) {
    auto library = buildLibrary(c);
    library.erase(std::remove_if(library.begin(), library.end(),
        [group](const Trajectory& t) { return t.group != group; }), library.end());
    return library;
}

// Export the actual geometry and ordered gates, not just generator parameters.
// Call once before the experiment, outside the haptic servo loop.
// The caller supplies an existing workspace directory and a CSV filename.
inline void saveTrajectoryMetadata(const std::string& filename,
                                    const std::vector<Trajectory>& library) {
    std::ofstream out(filename.c_str());
    if (!out) throw std::runtime_error("Cannot open trajectory metadata: " + filename);
    out.imbue(std::locale::classic());
    out << std::setprecision(17);
    out << "trajectory_id,name,group,difficulty,closed,total_length_m,sample_count,checkpoint_count,record_type,record_index,point_index,arc_length_m,x_m,y_m,z_m,radius_m\n";
    for (const auto& t : library) {
        auto row = [&](const char* type, std::size_t index, std::size_t pointIndex,
                       double arc, const cVector3d& p, double radius) {
            out << t.id << ',' << t.name << ',' << groupName(t.group) << ','
                << t.difficulty << ',' << (t.closed ? 1 : 0) << ',' << t.totalLength
                << ',' << t.points.size() << ',' << t.checkpoints.size() << ','
                << type << ',' << index << ',' << pointIndex << ',' << arc << ','
                << p.x() << ',' << p.y() << ',' << p.z() << ',';
            if (radius > 0.0) out << radius;
            out << '\n';
        };
        double arc = 0.0;
        for (std::size_t i = 0; i < t.points.size(); ++i) {
            if (i) arc += length(t.points[i-1], t.points[i]);
            row("path_point", i, i, arc, t.points[i], 0.0);
        }
        row("start", 0, 0, 0.0, t.start.center, t.start.radius);
        for (std::size_t i = 0; i < t.checkpoints.size(); ++i) {
            const auto& cp = t.checkpoints[i];
            row("checkpoint", i, cp.pointIndex, cp.arcLength, cp.region.center, cp.region.radius);
        }
        row("finish", 0, t.points.size()-1, t.totalLength, t.finish.center, t.finish.radius);
    }
    out.close();
    if (!out) throw std::runtime_error("Failed writing trajectory metadata: " + filename);
}

// Independent per-hand tracking state. Reset before every trial. Call update
// only after the experiment manager issues GO with both hands at the start.
// This helper does not command forces or control the overall trial clock.
struct HandProgress {
    bool started = false;
    bool finished = false;
    std::size_t nextCheckpoint = 0;
    double startTime = 0.0;
    double finishTime = 0.0;
    std::vector<double> checkpointTimes;

    void reset(const Trajectory& trajectory) {
        started = finished = false;
        nextCheckpoint = 0;
        startTime = finishTime = 0.0;
        checkpointTimes.clear();
        checkpointTimes.reserve(trajectory.checkpoints.size());
    }

    void update(const Trajectory& trajectory, const cVector3d& position, double time) {
        if (finished || !std::isfinite(position.length()) || !std::isfinite(time)) return;
        if (!started) {
            if (trajectory.start.contains(position)) return;
            started = true;
            startTime = time;
        }
        if (nextCheckpoint < trajectory.checkpoints.size()) {
            if (trajectory.checkpoints[nextCheckpoint].region.contains(position)) {
                checkpointTimes.push_back(time);
                ++nextCheckpoint;
            }
            return;
        }
        if (trajectory.finish.contains(position)) {
            finished = true;
            finishTime = time;
        }
    }
};

// Arc bounds for branch-aware closest-point error. Capture these indices with
// each sample (before advancing the checkpoint for that sample, consistently).
inline std::pair<std::size_t,std::size_t> activeArc(const Trajectory& t, std::size_t nextCheckpoint) {
    if (nextCheckpoint > t.checkpoints.size())
        throw std::out_of_range("Checkpoint index out of range");
    return {nextCheckpoint == 0 ? 0 : t.checkpoints[nextCheckpoint-1].pointIndex,
            nextCheckpoint == t.checkpoints.size() ? t.points.size()-1 : t.checkpoints[nextCheckpoint].pointIndex};
}

} // namespace rehabpath
