#pragma once
#include "drive_odometry.h"
#include "field_mcl.h"

namespace matchtoggle {
// Driver control never calls autonomous updatePose(), which can brake the
// drivetrain and monitor a lift target left over from autonomous.
struct DriverPose {
  PoseEKF p;
  DriveSide left, right;
  double zero=0;
  field::MCL particles;
  // The field in use: the one autonomous measured, or the Brain's choice.
  field::Map map=field::competitionMap;
  bool seeded=false;
  double lastStep=0, lastWall=0, nextWall=0;
  struct Sample { double ms, travel, heading; };
  Sample history[8] = {};
  unsigned count=0;

  void seed(double now) {
    seeded=false;
    for (double v:p.state) if (!isfinite(v)) return;
    if (!isfinite(zero) || !isfinite(p.lastTracker)) return;
    particles.map=map;
    particles.init(p.state[0],p.state[1],p.state[2],1.5,3*PoseEKF::rad);
    lastStep=lastWall=now;
    nextWall=now+40;
    count=0;
    seeded=true;
  }

  // Carry over measured travel and encoder baselines as well as the pose.
  // The first driver tick then includes any coast during the mode change.
  void inherit(const PoseEKF &end, const DriveSide &l, const DriveSide &r,
               double trackerZero, double now) {
    p=end;
    left=l;
    right=r;
    zero=trackerZero;
    seed(now);
  }

  // All four wall centers have the same geometry up to a 90-degree rotation.
  // After a deliberate reset, treat the wall behind us as the X-min wall.
  void resetAtRear(double tracker, double now) {
    const auto &m=map;
    p=PoseEKF();
    p.resetWallAxis(0,m.xMin+walls::halfLength/walls::mmPerIn,0.75);
    p.resetWallAxis(1,(m.yMin+m.yMax)/2,1.5);
    p.resetWallAxis(2,0,3*PoseEKF::rad);
    zero=tracker;
    seed(now);
  }

  bool usable(double now) const {
    if (!seeded || now-lastWall>2000) return false;
    const auto &m=particles.map;
    return p.state[0]>=m.xMin && p.state[0]<=m.xMax &&
           p.state[1]>=m.yMin && p.state[1]<=m.yMax && isfinite(p.state[2]) &&
           p.P[0][0]<=25 && p.P[1][1]<=25 &&
           p.P[2][2]<=15*15*PoseEKF::rad*PoseEKF::rad;
  }

  // Correct only an axis that a range beam actually measured. Erase old
  // cross-correlations without changing the physical tracking-wheel travel.
  void correct(int axis, double residual, double sigma, double limit) {
    const double variance=p.P[axis][axis];
    const double gain=variance/(variance+sigma*sigma);
    const double delta=fmax(-limit,fmin(limit,gain*residual));
    const double applied=fabs(residual)>1e-8 ? delta/residual : gain;
    p.resetWallAxis(axis,p.state[axis]+delta,sqrt(variance*(1-applied)));
  }

  // Drive travel in inches, turn in degrees, time and latency in milliseconds.
  template<class Ranges>
  void step(double now, double ds, double turn, double tracker, double delayMs, Ranges read) {
    if (!seeded) return;
    const double dt=now-lastStep;
    lastStep=now;
    const double allowance=count==0 ? 8.0 : 2.0;
    if (!(dt>=0 && dt<=250 && fabs(ds)<=allowance+0.095*dt &&
          fabs(turn)<=allowance*6+0.75*dt &&
          fabs(tracker-zero-p.lastTracker)<=allowance+0.095*dt)) {
      seeded=false; // Bad baselines disable assistance only.
      return;
    }
    const double before=p.travel();
    p.step(ds,turn,tracker-zero);
    particles.predict(p.travel()-before,turn*PoseEKF::rad);
    history[count++%8]={now,p.travel(),p.state[2]};
    if (now<nextWall || fabs(turn)>2) return;
    nextWall=now+40;
    // Compare a delayed wall sample with the pose at its measurement time.
    double back=0, yaw=0;
    for (unsigned i=1; i<=count && i<=8; ++i) {
      const Sample &old=history[(count-i)%8];
      if (now-old.ms<delayMs) continue;
      back=p.travel()-old.travel;
      yaw=p.state[2]-old.heading;
      break;
    }
    double ranges[4];
    read(ranges);
    const int beams=particles.update(ranges,p.state[0],p.state[1],p.state[2],back,yaw);
    field::Estimate e;
    if (!beams || !particles.estimate(e) || e.sx>2.5 || e.sy>2.5 ||
        hypot(e.x-p.state[0],e.y-p.state[1])>14) return;
    lastWall=now;
    if (particles.seesX) correct(0,e.x-p.state[0],fmax(0.5,e.sx),0.15);
    if (particles.seesY) correct(1,e.y-p.state[1],fmax(0.5,e.sy),0.15);
    const double dh=remainder(e.h-p.state[2],2*3.141592653589793);
    if (beams>=2 && e.sh<1.5*PoseEKF::rad && fabs(dh)<8*PoseEKF::rad)
      correct(2,dh,fmax(PoseEKF::rad,e.sh),0.25*PoseEKF::rad);
  }
};
} // namespace matchtoggle
