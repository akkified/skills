#pragma once
#include "wall_sensors.h"

namespace walls {
// Only used near the starting mark. For better repeatability, replace these
// expected raw mm values with readings at the exact square starting pose.
// Order: right, left front, rear, left middle. Keep the rear inset when
// the rear sensor is inside its 20 mm blind zone at the starting wall.
constexpr double oppositeY = endWallY + fieldWidth;
constexpr double startMM[] = {
  -endWallY * mmPerIn - halfWidth + mounts[0].at400 - 400,
  oppositeY * mmPerIn - halfWidth + mounts[1].at400 - 400,
  rearInset,
  oppositeY * mmPerIn - halfWidth + mounts[3].at400 - 400
};

struct Start {
  double raw[4][5] = {};
  bool x = false, y = false, heading = false;

  // Require a cluster of three valid measurements. A missing reading is zero.
  double stable(int i) const {
    double a[5];
    int n = 0;
    for (double v : raw[i]) {
      if (!(v >= 20 && v <= 2000)) continue;
      int j = n++;
      while (j && a[j-1] > v) { a[j] = a[j-1]; --j; }
      a[j] = v;
    }
    // The two bad samples may both be low, both high or missing.
    int best = 0, length = 0;
    for (int lo = 0, hi = 0; hi < n; ++hi) {
      while (a[hi] - a[lo] > (i == 2 ? 12 : 28)) ++lo;
      if (hi-lo+1 > length) { best = lo; length = hi-lo+1; }
    }
    if (length < 3) return 0;
    return (a[best+(length-1)/2] + a[best+length/2]) / 2;
  }

  // During a tape-practice turn, pause facing A (90) or the loader (180).
  // Both left sensors must see the SAME wall in at least three frames.
  // A rear reading at 90 supplies the other coordinate independently.
  // On the B diagonal correct only heading. Use the changing rear range
  // during the drive to check the remaining distance to the goal.
  unsigned fixAtTurn(PoseEKF &p, Lane lane) const {
    if (lane!=Lane::faceA && lane!=Lane::faceB && lane!=Lane::faceLoader) return 0;
    const bool faceLoader=lane==Lane::faceLoader;
    const bool diagonal=lane==Lane::faceB;
    const double heading=diagonal ? 26 : (faceLoader ? 180 : 90);
    if (fabs(headingError(heading,p.heading()))>10) return 0;
    const int axis=faceLoader ? 1 : 0;
    const double wall=faceLoader ? endWallY : toggleWallX;
    double rotations[5], positions[5];
    int count=0;
    for (int i=0; i<5; ++i) {
      const double f=raw[1][i], m=raw[3][i];
      if (diagonal) {
        const double ranges[4]={raw[0][i],f,raw[2][i],m};
        double angle,wallX;
        if (GoalReturn::leftView(p,ranges,angle,wallX)) {
          rotations[count]=headingError(angle/PoseEKF::rad,p.heading());
          positions[count++]=wallX;
        }
        continue;
      }
      if (!(f>=30 && f<=850 && m>=30 && m<=850)) continue;
      const double front=calibratedMM(f,mounts[1].at200,mounts[1].at400,0);
      const double middle=calibratedMM(m,mounts[3].at200,mounts[3].at400,0);
      const double a=atan2(front-middle,spacing);
      const double yaw=headingError(heading-a/PoseEKF::rad,p.heading());
      const double pos=wall+((halfWidth+middle)*cos(a)-middleForward*sin(a))/mmPerIn;
      if (fabs(a)>15*PoseEKF::rad || fabs(yaw)>10 || fabs(pos-p.state[axis])>4) continue;
      rotations[count]=yaw;
      positions[count++]=pos;
    }
    unsigned mask=0;
    // Choose the largest group that agrees on angle and position. A
    // single frozen beam or a view through the corner can split the set.
    int best=0;
    double yaw=0, position=0;
    for (int i=0; i<count; ++i) {
      int votes=0;
      double sumYaw=0, sumPos=0;
      for (int j=0; j<count; ++j) {
        if (fabs(rotations[i]-rotations[j])>(diagonal ? 1.25 : 3.0) ||
            fabs(positions[i]-positions[j])>(diagonal ? 0.9 : 0.5)) continue;
        ++votes;
        sumYaw+=rotations[j];
        sumPos+=positions[j];
      }
      if (votes>best) {
        best=votes;
        yaw=sumYaw/votes;
        position=sumPos/votes;
      }
    }
    if (best>=3) {
      if (!diagonal) p.resetWallAxis(axis,position,0.65);
      p.resetWallAxis(2,p.state[2]+yaw*PoseEKF::rad,2.5*PoseEKF::rad);
      mask=0xA;
    }
    if (lane==Lane::faceA) {
      const double gap=turnClearance(p,true,stable(2));
      if (gap>=hypot(halfWidth,halfLength)/mmPerIn &&
          fabs(endWallY+gap-p.state[1])<=2) {
        p.resetWallAxis(1,endWallY+gap,0.7);
        mask|=4;
      }
    }
    return mask;
  }

  // The first toggle stays put on tape, but the far side wall is farther away.
  PoseEKF estimate(double farWallY = oppositeY) {
    PoseEKF p;
    const double right = stable(0), front = stable(1), rear = stable(2), middle = stable(3);
    const double extraMM = (farWallY-oppositeY)*mmPerIn;
    const double dr = right-startMM[0];
    const double df = front-startMM[1]-extraMM, dm = middle-startMM[3]-extraMM;
    const bool r = right && fabs(dr) < 5*mmPerIn;
    const bool l = front && middle && fabs(df) < 5*mmPerIn && fabs(dm) < 5*mmPerIn;
    const bool consistent = !r || !l || fabs(dr + dm) < 2.0*mmPerIn;
    // A short baseline at long range is noisy. Blend with the nominal square
    // start, and reject implausible angles rather than turning toward a pin.
    const double angle = atan2(dm-df, spacing);
    heading = l && consistent && fabs(angle) < 9*PoseEKF::rad;
    // Just 3 mm of differential bias is nearly two degrees at this spacing.
    p.state[2] = heading ? fmax(-2*PoseEKF::rad, fmin(2*PoseEKF::rad, angle*0.5)) : 0;
    const double c = cos(p.state[2]);
    x = rear && fabs(rear-startMM[2]) <= 5*mmPerIn;
    if (x) p.state[0] = fmax(0, ((rear-startMM[2]+halfLength)*c-halfLength)/mmPerIn);
    const double yr = endWallY*(1-c) + dr*c/mmPerIn;
    const double yl = farWallY*(1-c) - dm*c/mmPerIn;
    y = consistent && (r || heading);
    if (y) {
      // Far-wall absolute accuracy is much worse than repeatability.
      const double estimate = r && heading ? (yr+yl)/2 : 0.5*(r ? yr : yl);
      const double limit = r && heading ? 1.5 : 0.75;
      p.state[1] = fmax(-limit, fmin(limit, estimate));
    }
    // Variances in inches squared and radians squared. Travel starts at zero.
    p.P[0][0] = x ? 0.36 : 4;
    p.P[1][1] = y ? (r && heading ? 2.25 : 4) : 9;
    double sigma = (heading ? 3.0 : 5.0) * PoseEKF::rad;
    p.P[2][2] = sigma*sigma;
    return p;
  }
};
}
