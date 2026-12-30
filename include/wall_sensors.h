#pragma once
#include "pose_ekf.h"

namespace walls {
// Measurements in mm. Forward and left are positive relative to chassis center.
constexpr double mmPerIn = 25.4;
constexpr double fieldWidth = 140.41; // VEX field, inches between the inside wall faces.
// The field actually in use, as measured at the start of autonomous.
inline double &liveFieldWidth() { static double width = fieldWidth; return width; }
constexpr double halfLength = 15.75 * mmPerIn / 2;
constexpr double halfWidth = 14.25 * mmPerIn / 2;
constexpr double spacing = 88.9;        // Port 5 is 3.5 inches ahead of 7.
constexpr double leftInset = 15;       // Provisional: same as right.
constexpr double rightInset = 15;
constexpr double rearInset = 10;
constexpr double middleForward = 0;    // Provisional along-rail positions.
constexpr double rightForward = 0;
constexpr double rearLeft = 0;
constexpr double toggleWallX = -halfLength / mmPerIn; // Rear flush at startup.
constexpr double endWallY = -69.0; // End wall in the starting chassis frame.
struct Mount { double forwardMM, leftMM, angle, at200, at400, inset; };
constexpr Mount mounts[] = {
  {rightForward, -halfWidth + rightInset, -90, 205, 418, rightInset}, // 4
  {middleForward + spacing, halfWidth - leftInset, 90, 208, 401, leftInset}, // 5
  {-halfLength + rearInset, rearLeft, 180, 190, 410, rearInset}, // 6
  {middleForward, halfWidth - leftInset, 90, 220, 420, leftInset} // 7
};

// Tape distances were measured from the chassis edge. Convert to sensor-face
// distance, holding the nearest correction outside the measured interval.
inline double calibratedMM(double raw, double at200, double at400, double inset) {
  double t = fmax(0.0, fmin(1.0, (raw - at200) / (at400 - at200)));
  return raw + inset + (1-t)*(200-at200) + t*(400-at400);
}

// Project either the rear beam (leaving A) or the right beam (leaving B)
// onto the perpendicular wall. This clearance check must also work when
// the wall is closer than the position filter predicted.
inline double turnClearance(const PoseEKF &p, bool fromA, double raw) {
  if (!(raw>=20 && raw<=2000)) return INFINITY;
  const auto &m=mounts[fromA ? 2 : 0];
  const double beam=p.state[2]+m.angle*PoseEKF::rad;
  if (sin(beam)>-0.76) return INFINITY;
  const double range=calibratedMM(raw,m.at200,m.at400,m.inset);
  return -(m.forwardMM*sin(p.state[2])+m.leftMM*cos(p.state[2])+range*sin(beam))/mmPerIn;
}

// Clearance in inches between the left rail's front corner and the side
// wall. At 180 degrees port 5 faces that wall. Angling the claw left
// brings the corner closer than the sensor, which sits farther back.
inline double loaderCornerGap(const PoseEKF &p, double raw) {
  if (!(raw>=20 && raw<=500) || fabs(headingError(180,p.heading()))>32) return INFINITY;
  const auto &m=mounts[1];
  const double edge=calibratedMM(raw,m.at200,m.at400,0);
  return ((halfLength-m.forwardMM)*sin(p.state[2])-edge*cos(p.state[2]))/mmPerIn;
}

// Reject invalid returns, large jumps and views oblique to the two known walls.
// Project the sensor face and beam into the same frame as the route.
struct Observation { int axis; double residual, sigma; };
inline bool project(const PoseEKF &p, int index, double raw, Observation &obs,
                    bool pickupWall = false, bool diagonalB = false) {
  if (index < 0 || index >= 4 || !(raw >= 60 && raw <= 1650)) return false;
  const Mount &m = mounts[index];
  const double ray = p.state[2] + m.angle * PoseEKF::rad;
  const double c = cos(p.state[2]), s = sin(p.state[2]);
  const double distance = calibratedMM(raw, m.at200, m.at400, m.inset);
  const double x = m.forwardMM*c - m.leftMM*s + distance*cos(ray);
  const double y = m.forwardMM*s + m.leftMM*c + distance*sin(ray);
  if (!pickupWall && cos(ray) < -0.9659) {
    obs.axis = 0;
    obs.residual = toggleWallX - x/mmPerIn - p.state[0];
  } else if (sin(ray) < (diagonalB ? -0.7880 : (pickupWall ? -0.9063 : -0.9659))) {
    obs.axis = 1;
    obs.residual = endWallY - y/mmPerIn - p.state[1];
  } else return false;
  obs.sigma = fmax(0.8, 0.05 * distance/mmPerIn) + (obs.axis == 1 ? 0.5 : 0);
  // A small yaw error moves an oblique ray along the wall. Propagate the
  // normal component of that error, especially during the angled reverse.
  double lever = (obs.axis == 0 ? y : x) / mmPerIn;
  obs.sigma = hypot(obs.sigma, lever * sqrt(fmax(0.0, p.P[2][2])));
  return fabs(obs.residual) <= fmin(3.0, 2.5 * obs.sigma);
}

inline double median3(double a, double b, double c) {
  return fmax(fmin(a,b), fmin(fmax(a,b),c));
}

// Port 6 looks along -Y when backing from A. Convert successive ranges to
// the distance at the start of the leg using the signed ground tracker.
// This removes motion from the median and lets brief dropouts coast on the
// tracker. A frozen range cannot keep moving the destination backwards.
struct RearApproach {
  double samples[3]={}, initial=0, lastRaw=0, changedAt=0, lastFix=0;
  int count=0, fixes=0;
  double firstRaw=0;

  double sample(const PoseEKF &p, double raw, double gap, double travel) {
    const double predicted=p.state[1]-endWallY;
    if (!isfinite(gap) || fabs(headingError(90,p.heading()))>10 ||
        fabs(gap-predicted)>5.0) {
      count=0;
    } else {
      if (!firstRaw) firstRaw=raw;
      if (fabs(raw-lastRaw)>0.5) { lastRaw=raw; changedAt=travel; }
      if (fabs(travel-changedAt)>0.45) {
        count=0;
      } else {
        samples[count++%3]=gap-travel;
        const double a=samples[0], b=samples[1], c=samples[2];
        // A stationary or already frozen value is not an initial fix.
        const bool moving=fixes || (travel< -0.5 && firstRaw-raw>6);
        if (moving && count>=3 && fmax(a,fmax(b,c))-fmin(a,fmin(b,c))<0.65) {
          const double candidate=median3(a,b,c);
          if (!fixes || fabs(candidate-initial)<0.8+0.08*fabs(travel-lastFix)) {
            initial=candidate;
            lastFix=travel;
            ++fixes;
          }
        }
      }
    }
    return fixes && fabs(travel-lastFix)<2.5 ? initial+travel : INFINITY;
  }
};

// The lane is named for the direction the claw faces, including in reverse.
// A and the first toggle share the X reference. At the loader and along
// the final reverse, the same left pair now faces the perpendicular wall.
// The diagonal to B uses the right sensor projected onto that wall.
enum class Lane { none, faceA, faceLoader, faceB, crossing, midfield };

struct LaneReset {
  const Lane lane;
  const bool goalReturn;
  const int axis;
  const double heading;
  int count=0, fixes=0;
  double residual[3]={}, firstTravel=0, lastTravel=0, lastError=0;
  double correction=0, yawChange=0;
  double yaw[7]={};
  int samples=0;
  bool squared=false, opposite=false;

  explicit LaneReset(Lane l, bool toGoal=false, double bHeading=26) : lane(l), goalReturn(toGoal),
      axis(l==Lane::faceA || l==Lane::midfield ? 0 : 1),
      heading(axis==0 ? 90 : (l==Lane::faceB ? bHeading : 180)) {}

  bool longLane() const { return goalReturn || lane==Lane::crossing || lane==Lane::midfield; }
  bool active() const { return lane!=Lane::none && fixes<(longLane() ? 8 : 2); }
  unsigned sources() const { return !fixes ? 0 : (lane==Lane::faceB || opposite ? 1 : 0xA); }

  bool read(const PoseEKF &p, const double ranges[4], Observation &obs) const {
    if (lane==Lane::none || fabs(headingError(heading,p.heading()))>12) return false;
    // Facing black, port 4 looks along +X. Only accept the full-field
    // opposite wall close to the predicted range. The normal three-sample
    // consistency and travel checks apply to this view too.
    if (opposite) {
      if (lane!=Lane::midfield || !(ranges[0]>=60 && ranges[0]<=1850)) return false;
      const Mount &m=mounts[0];
      const double beam=calibratedMM(ranges[0],m.at200,m.at400,m.inset);
      const double dx=(m.forwardMM*cos(p.state[2])+(beam-m.leftMM)*sin(p.state[2]))/mmPerIn;
      obs={0,toggleWallX+liveFieldWidth()-dx-p.state[0],2.5};
      return fabs(obs.residual)<=2.0;
    }
    const bool diagonal=lane==Lane::faceB;
    const int sensor=diagonal ? 0 : 1;
    if (!project(p,sensor,ranges[sensor],obs,false,diagonal) || obs.axis!=axis) return false;
    if (!diagonal) {
      Observation middle;
      if (!project(p,3,ranges[3],middle) || middle.axis!=axis ||
          fabs(obs.residual-middle.residual)>0.6) return false;
      obs.residual=(obs.residual+middle.residual)/2;
      obs.sigma=fmax(obs.sigma,middle.sigma);
    }
    return fabs(obs.residual)<=2.0;
  }

  // At the loader the sensors are only about 4 inches from the wall.
  // Compare their calibrated difference with the current heading at each
  // sample, so a real steering correction doesn't look like sensor noise.
  void squareLoader(PoseEKF &p, const double ranges[4]) {
    if (lane!=Lane::faceLoader || squared) return;
    const double front=calibratedMM(ranges[1],mounts[1].at200,mounts[1].at400,0);
    const double middle=calibratedMM(ranges[3],mounts[3].at200,mounts[3].at400,0);
    const double error=atan2(front-middle,spacing)/PoseEKF::rad;
    const double innovation=headingError(180-error,p.heading());
    if (fabs(innovation)>9) return;
    int j=samples++;
    while (j && yaw[j-1]>innovation) { yaw[j]=yaw[j-1]; --j; }
    yaw[j]=innovation;
    if (samples<7) return;
    samples=0;
    if (yaw[4]-yaw[2]>3) return;
    const double change=(yaw[2]+yaw[3]+yaw[4])/3;
    p.resetWallAxis(2,p.state[2]+change*PoseEKF::rad,2.5*PoseEKF::rad);
    yawChange+=change;
    squared=true;
  }

  // Compare projected errors while moving. Sample twice on the short legs
  // and keep checking while carrying the last pin across the longer lane.
  void sample(PoseEKF &p, const double ranges[4]) {
    if (!active()) return;
    Observation obs;
    if (!read(p,ranges,obs)) { count=0; return; }
    squareLoader(p,ranges);
    const double ds=p.travel()-firstTravel;
    // A long blind stretch breaks the heading baseline. On the two long
    // runs we have room to verify a fresh group for position alone.
    const double gap=fabs(p.travel()-lastTravel);
    const bool reacquire=longLane() && gap>2.4;
    if (fixes && !reacquire) {
      const double maxGap=axis==0 || longLane() ? 2.4 : 1.75;
      if (gap>maxGap || fabs(obs.residual-lastError)>0.32+0.12*fmin(1.0,gap)) {
        count=0;
        return;
      }
      lastTravel=p.travel();
      lastError=obs.residual;
      if (fabs(ds)<5.0) return;
    }
    residual[count++%3]=obs.residual;
    const double a=residual[0], b=residual[1], c=residual[2];
    if (count<3 || fmax(a,fmax(b,c))-fmin(a,fmin(b,c))>0.45) return;
    const double delta=median3(a,b,c);
    const double measured=p.state[axis]+delta;
    // The direct wall angle already includes the drift over this baseline.
    if (fixes && !squared && !reacquire) {
      // Positive yaw reduces X facing A and Y facing the loader.
      // On the diagonal to B, the Y derivative is cos(heading).
      const double slope=delta/(lane==Lane::faceB ? ds*cos(p.state[2]) : -ds);
      if (fabs(slope)>0.16) return;
      const double prior=p.heading();
      p.observe(2,atan(slope),3*PoseEKF::rad,0.4,5);
      yawChange+=p.heading()-prior;
    }
    firstTravel=lastTravel=p.travel();
    lastError=obs.residual-delta;
    p.resetWallAxis(axis,measured,obs.sigma);
    correction+=delta;
    ++fixes;
    count=0;
  }

  // Aim down the centerline early. Extend the lookahead over the last five
  // inches so the claw enters almost square instead of chasing small errors.
  // On the long crossing, steer back toward the lane before reaching the wall.
  double turnError(const PoseEKF &p, double remaining, double original, bool backwards,
                   double centerline) const {
    if (!fixes) return original;
    double angle;
    if (lane==Lane::faceLoader && !backwards) {
      // Correct the lateral offset while there is room. Taper the
      // requested angle over the last five inches to square the rollers.
      const double lookahead=fmax(0.75*remaining,4.0+7.0*(5.0-remaining));
      angle=atan2(p.state[1]-centerline,lookahead)/PoseEKF::rad;
    } else if (lane==Lane::faceLoader && backwards) {
      // On the way out, correct only toward open space. Leave room for
      // the corner to swing around before turning to either goal.
      const double margin=centerline+0.4-p.state[1];
      angle=atan2(fmax(0,margin),fmax(remaining,5.0))/PoseEKF::rad;
    } else if (lane==Lane::crossing && backwards && remaining>10.0) {
      angle=atan2(centerline-p.state[1],10.0)/PoseEKF::rad;
    } else return original;
    return headingError(heading+fmax(-9,fmin(9,angle)),p.heading());
  }
};

// On the six scoring drives after loader pickups, LaneReset handles the side wall.
// Use the other coordinate for the rear range, which grows as we drive.
// The controller recomputes the goal bearing and range after each fix.
struct GoalReturn {
  struct Sample { double error, yaw, rear, travel; };
  Sample window[3]={};
  int count=0, fixes=0;
  unsigned group=0, sources=0;
  double lastFix=0, correction=0, yawChange=0;

  // At B the rear beam points near the intersection of the two walls.
  // If 5 and 7 see the starting wall, their range difference measures
  // heading. The two beams are 3.5 inches apart along the chassis.
  static bool leftView(const PoseEKF &p, const double r[4], double &angle, double &wallX) {
    if (!(r[1]>=150 && r[1]<=1850 && r[3]>=150 && r[3]<=1850)) return false;
    const double front=calibratedMM(r[1],mounts[1].at200,mounts[1].at400,0);
    const double middle=calibratedMM(r[3],mounts[3].at200,mounts[3].at400,0);
    angle=atan2(spacing,front-middle);
    if (fabs(headingError(angle/PoseEKF::rad,p.heading()))>7 ||
        fabs(angle/PoseEKF::rad-26)>12) return false;
    wallX=toggleWallX+((middle+halfWidth)*sin(angle)-middleForward*cos(angle))/mmPerIn;
    return fabs(wallX-p.state[0])<=3.0;
  }

  void sample(PoseEKF &p, LaneReset &side, const double r[4]) {
    const bool diagonal=side.lane==Lane::faceB;
    const int axis=diagonal ? 0 : 1;
    const double travel=p.lastTracker-p.wheelArc;
    if (fixes && travel-lastFix<4) return;
    if (fabs(headingError(side.heading,p.heading()))>12) { count=0; return; }

    double angle=0, leftX=0;
    const bool left=diagonal && leftView(p,r,angle,leftX);
    const double yaw=left ? headingError(angle/PoseEKF::rad,p.heading()) : 0;
    const double h=left ? angle : p.state[2];
    const auto &m=mounts[2];
    const double rear=(calibratedMM(r[2],m.at200,m.at400,m.inset)-m.forwardMM)/mmPerIn;
    const double rearX=toggleWallX+rear*cos(h)+m.leftMM*sin(h)/mmPerIn;
    const double rearY=endWallY+rear*sin(h)-m.leftMM*cos(h)/mmPerIn;
    // A rear hit on the end wall cannot measure X on the diagonal.
    // Near the corner require confirmation from the independent left pair.
    const bool useRear=r[2]>=60 && r[2]<=1650 &&
        (!diagonal || (left ? fabs(rearX-leftX)<1 && rearY<=p.state[1]+0.8
                    : rearY<p.state[1]-1.25));
    const unsigned mask=(left ? 0xAu : 0u) | (useRear ? 4u : 0u);
    const double measured=diagonal ? (useRear ? rearX : leftX) : rearY;
    const double error=measured-p.state[axis];
    if (!mask || fabs(error)>3.0) { count=0; return; }
    if (group!=mask) { group=mask; count=0; }
    window[count++%3]={error,yaw,rear,travel};
    if (count<3) return;
    const auto &old=window[count%3];
    if (travel-old.travel<0.5 || (useRear && rear-old.rear<0.2)) return;
    const double shift=median3(window[0].error,window[1].error,window[2].error);
    const double turn=median3(window[0].yaw,window[1].yaw,window[2].yaw);
    for (const auto &w:window)
      if (fabs(w.error-shift)>0.45 || fabs(w.yaw-turn)>1.5) return;
    // Avoid chasing a sequence of short returns from a field object.
    if (fabs(correction+shift)>3.5 || fabs(yawChange+turn)>7) return;
    if (left) {
      if (fabs(turn)>0.5) {
        p.resetWallAxis(2,p.state[2]+turn*PoseEKF::rad,2.5*PoseEKF::rad);
        yawChange+=turn;
        side.count=0;
      }
      side.squared=true; // Don't apply the same yaw again through the lane slope.
    }
    if (fabs(shift)>0.10) {
      p.resetWallAxis(axis,p.state[axis]+shift,diagonal ? 1.2 : 0.9);
      correction+=shift;
    }
    sources|=mask;
    ++fixes;
    lastFix=travel;
    count=0;
  }
};

// Positive error requests a left turn. Facing the camera, the toggle wall
// is on our left. A closer front sensor means we need to turn right.
inline bool parallelError(double front, double middle, double &error) {
  if (!(front >= 150 && front <= 850 && middle >= 150 && middle <= 850)) return false;
  // Compare chassis-edge distances. The two curves already remove the parallel bias.
  double diff = calibratedMM(front, mounts[1].at200, mounts[1].at400, 0)
              - calibratedMM(middle, mounts[3].at200, mounts[3].at400, 0);
  error = atan2(diff, spacing) / PoseEKF::rad;
  return fabs(error) <= 35;
}

// The orbit should see the starting wall. Two sensors on the same nearby
// obstruction can agree on an angle but disagree with the expected range.
inline bool orbitError(const PoseEKF &p, double front, double middle, double &error,
                       double *wallX = nullptr) {
  if (!parallelError(front, middle, error) ||
      fabs(headingError(90 - error, p.heading())) > 25) return false;
  const double edge = calibratedMM(middle, mounts[3].at200, mounts[3].at400, 0);
  const double normal = (halfWidth + edge)*cos(error*PoseEKF::rad)
                        - middleForward*sin(error*PoseEKF::rad);
  const double measuredX=toggleWallX + normal/mmPerIn;
  if (!(fabs(measuredX-p.state[0])<=4)) return false;
  if (wallX) *wallX=measuredX;
  return true;
}

// At most one update per coordinate per window. Filter innovations since the
// robot moves between samples. A gap or a sensor change starts a new group.
struct Window {
  double residual[4][3] = {};
  int count[4] = {}, axes[4] = {};
  bool used[2] = {}, paired = false;
  unsigned sources = 0;

  void interrupt() {
    for (int &n : count) n = 0;
  }

  void sample(PoseEKF &p, const double readings[4], bool beforeFarPin = false) {
    // Never treat the two views of the same wall as independent position
    // measurements. Require both throughout the reverse before the third pin.
    const bool pair = beforeFarPin || (readings[1] && readings[3]);
    if (paired != pair) count[1] = count[3] = 0;
    paired = pair;
    for (int i=0; i<4; ++i) {
      if (pair && i == 3) continue;
      const bool leftPair = pair && i == 1;
      const bool pickupWall = leftPair && beforeFarPin;
      Observation obs;
      if (!project(p, i, readings[i], obs, pickupWall) || used[obs.axis] ||
          (beforeFarPin && !leftPair && obs.axis == 1)) {
        count[i]=0;
        continue;
      }
      if (leftPair) {
        Observation middle;
        if (!project(p, 3, readings[3], middle, pickupWall) ||
            obs.axis != middle.axis || fabs(obs.residual-middle.residual) > 1.0) {
          count[i]=0;
          continue;
        }
        obs.residual = (obs.residual + middle.residual) / 2;
        obs.sigma = fmax(obs.sigma, middle.sigma);
      }
      if (axes[i] != obs.axis) count[i]=0;
      axes[i]=obs.axis;
      double *r = residual[i];
      r[count[i]++ % 3] = obs.residual;
      if (count[i] < 3 || fmax(r[0],fmax(r[1],r[2])) - fmin(r[0],fmin(r[1],r[2])) > 0.9)
        continue;
      p.observe(obs.axis, median3(r[0],r[1],r[2]), obs.sigma, 0.6, 1.0);
      sources |= leftPair ? 0xA : 1u << i;
      used[obs.axis]=true;
    }
  }
};

// While stopped, the left pair can also measure yaw against either known
// wall. Keep this separate from the position update and use only close pairs.
struct HeadingWindow {
  double errors[5] = {};
  int count = 0;
  bool used = false;

  void sample(PoseEKF &p, double front, double middle) {
    if (used) return;
    double error;
    Observation f, m;
    if (!parallelError(front, middle, error) ||
        !project(p, 1, front, f) || !project(p, 3, middle, m) ||
        f.axis != m.axis || fabs(f.residual - m.residual) > 0.6) {
      return;
    }
    const double normalHeading = f.axis == 0 ? 90 : 180;
    double innovation = headingError(normalHeading - error, p.heading());
    if (fabs(innovation) > 9) return;
    errors[count++ % 5] = innovation;
    if (count < 5) return;
    double sorted[5];
    for (int i=0; i<5; ++i) {
      int j=i;
      while (j && sorted[j-1] > errors[i]) { sorted[j]=sorted[j-1]; --j; }
      sorted[j]=errors[i];
    }
    if (sorted[3]-sorted[1] > 3) return;
    p.observe(2, sorted[2]*PoseEKF::rad, 6*PoseEKF::rad, 0.9, 6);
    used=true;
  }
};
}
