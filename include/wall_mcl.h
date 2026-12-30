#pragma once
#include "wall_sensors.h"

namespace walls {
// Local Monte Carlo localization. Start a cloud after the turn on each
// drive. Use oblique or opposite walls that the direct axis resets miss.
// The wall endpoints below are in the starting chassis frame, in inches.
struct WallMCL {
  struct Particle { double x,y,h,w; };
  struct Beam {
    double forward, left, wall, residual, sigma;
    unsigned mask;
  };
  static constexpr int size=64;
  Particle cloud[size], next[size];
  unsigned seed, sources;
  double tracker, arc, heading, correction[2], lastError[2];
  int updates, resamples, streak[2];
  unsigned previous[2];

  double uniform() {
    seed=1664525u*seed+1013904223u;
    return (seed>>8)/16777216.0;
  }
  double noise() { return 2*(uniform()+uniform()+uniform()-1.5); }

  void begin(const PoseEKF &p) {
    seed=0x5321u; // Repeatable given the same encoder and sensor trace.
    sources=updates=resamples=0;
    tracker=p.lastTracker;
    arc=p.wheelArc;
    heading=p.state[2];
    for (int k=0;k<2;++k) {
      correction[k]=lastError[k]=0;
      previous[k]=streak[k]=0;
    }
    const double sx=fmax(1.25,fmin(1.8,sqrt(p.P[0][0])));
    const double sy=fmax(1.25,fmin(1.8,sqrt(p.P[1][1])));
    const double sh=fmin(2*PoseEKF::rad,sqrt(p.P[2][2]));
    // Stratify the small cloud over all three dimensions. Pair opposite
    // samples so the prior mean is exactly the tracker estimate.
    for (int i=0;i<size/2;++i) {
      const double dx=sx*((i%4)-1.5+0.8*(uniform()-0.5));
      const double dy=sy*(((i/4)%4)-1.5+0.8*(uniform()-0.5));
      const double dh=sh*((i/16)-1.5+0.8*(uniform()-0.5));
      cloud[i]       ={p.state[0]+dx,p.state[1]+dy,heading+dh,1.0/size};
      cloud[size-1-i]={p.state[0]-dx,p.state[1]-dy,heading-dh,1.0/size};
    }
  }

  void predict(const PoseEKF &p) {
    const double da=(p.wheelArc-arc)/PoseEKF::offset;
    const double ds=p.lastTracker-tracker-(p.wheelArc-arc);
    const double spread=sqrt(fabs(ds)+3*fabs(da));
    for (auto &q:cloud) {
      const double mid=q.h+da*0.5, c=cos(mid),s=sin(mid);
      const double forward=ds+0.07*spread*noise(), side=0.08*spread*noise();
      q.x+=forward*c-side*s;
      q.y+=forward*s+side*c;
      // Carry any independent heading fix without adding it to wheel motion.
      q.h+=p.state[2]-heading+0.22*PoseEKF::rad*spread*noise();
    }
    tracker=p.lastTracker;
    arc=p.wheelArc;
    heading=p.state[2];
  }

  // Associate the measured endpoint with a single wall. Reject ambiguous
  // corners, grazing beams, short returns from field objects and large jumps.
  static int beam(const PoseEKF &p,int i,double raw,Beam &b) {
    if (!(raw>=60 && raw<=1850)) return -1;
    const auto &m=mounts[i];
    const double d=calibratedMM(raw,m.at200,m.at400,m.inset)/mmPerIn;
    const double a=m.angle*PoseEKF::rad;
    b.forward=m.forwardMM/mmPerIn+d*cos(a);
    b.left=m.leftMM/mmPerIn+d*sin(a);
    b.mask=1u<<i;
    const double c=cos(p.state[2]),s=sin(p.state[2]);
    const double x=p.state[0]+b.forward*c-b.left*s;
    const double y=p.state[1]+b.forward*s+b.left*c;
    const double dx=cos(p.state[2]+a),dy=sin(p.state[2]+a);
    const double maxX=toggleWallX+liveFieldWidth(), maxY=endWallY+liveFieldWidth();
    int k;
    if (fabs(dx)>0.72 && y>endWallY+5 && y<maxY-5) {
      k=0;
      b.wall=dx<0 ? toggleWallX : maxX;
      b.residual=b.wall-x;
    } else if (fabs(dy)>0.72 && x>toggleWallX+5 && x<maxX-5) {
      k=1;
      b.wall=dy<0 ? endWallY : maxY;
      b.residual=b.wall-y;
    } else return -1;
    b.sigma=fmax(0.6,0.025*d);
    return fabs(b.residual)<=3.5 ? k : -1;
  }

  void resample() {
    double u=uniform()/size, cumulative=cloud[0].w;
    int j=0;
    for (int i=0;i<size;++i,u+=1.0/size) {
      while (j<size-1 && u>cumulative) cumulative+=cloud[++j].w;
      next[i]=cloud[j];
      next[i].w=1.0/size;
    }
    for (int i=0;i<size;++i) cloud[i]=next[i];
    ++resamples;
  }

  void sample(PoseEKF &p,const double ranges[4],bool used[2]) {
    Beam obs[2]={};
    for (int i=0;i<3;++i) {
      Beam b;
      const int k=beam(p,i,ranges[i],b);
      if (k<0 || used[k]) continue;
      if (i==1) {
        Beam middle;
        if (beam(p,3,ranges[3],middle)!=k || b.wall!=middle.wall ||
            fabs(b.residual-middle.residual)>0.65) continue;
        // Ports 5 and 7 see one wall. Count it only once.
        b.forward=(b.forward+middle.forward)/2;
        b.left=(b.left+middle.left)/2;
        b.residual=(b.residual+middle.residual)/2;
        b.mask|=middle.mask;
      }
      if (!obs[k].mask || b.sigma<obs[k].sigma) obs[k]=b;
    }
    bool valid=false;
    for (int k=0;k<2;++k) {
      const Beam &b=obs[k];
      if (!b.mask || b.mask!=previous[k] || fabs(b.residual-lastError[k])>0.55)
        streak[k]=0;
      previous[k]=b.mask;
      lastError[k]=b.residual;
      if (b.mask && ++streak[k]>=3) valid=true;
    }
    if (!valid) return;
    predict(p);
    ++updates;
    double total=0, squared=0, mean[2]={};
    for (auto &q:cloud) {
      const double c=cos(q.h),s=sin(q.h);
      for (int k=0;k<2;++k) {
        if (streak[k]<3) continue;
        const Beam &b=obs[k];
        const double hit=k ? q.y+b.forward*s+b.left*c : q.x+b.forward*c-b.left*s;
        const double z=(b.wall-hit)/b.sigma;
        q.w*=0.05+0.95/(1+z*z); // Robust likelihood with an outlier floor.
      }
      total+=q.w;
      squared+=q.w*q.w;
      mean[0]+=q.w*q.x;
      mean[1]+=q.w*q.y;
    }
    for (auto &q:cloud) q.w/=total;
    if (total*total<size*0.5*squared) resample();
    for (int k=0;k<2;++k) {
      if (streak[k]<3) continue;
      const Beam &b=obs[k];
      sources|=b.mask;
      // A single angled range cannot separate yaw from translation.
      // Only publish a supported positional shift, once per free axis.
      const double delta=mean[k]/total-p.state[k];
      if (streak[k]<6 || fabs(b.residual)<0.85 || fabs(delta)<0.45 ||
          delta*b.residual<=0 || fabs(delta)>fabs(b.residual)+0.25) continue;
      correction[k]=copysign(fmin(1.25,fmin(fabs(delta),fabs(b.residual))),delta);
      p.resetWallAxis(k,p.state[k]+correction[k],fmax(1.0,b.sigma));
      used[k]=true;
    }
  }
};
}
