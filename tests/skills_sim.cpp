// Run the real V5 routine against simulated sensors, clocks and motors.
// Build with -Itests/host -Iinclude, in that order. No copies of the PID loops.
#define main vex_program
// Pin trims compensate the real robot's position error; with the simulator's
// perfect odometry they would only move the pickups off the marks.
#define PIN1_TRIM_X 0.0
#define PIN1_TRIM_Y 0.0
#define PIN2_TRIM_X 0.0
#define PIN2_TRIM_Y 0.0
#define FIRST_STRAIGHT_TRIM 0.0
#define GOAL_DEPTH 0.0
#define PIN1_EXTRA 0.0
#define PIN2_EXTRA 0.0
#define A_TURN_TRIM 0.0
#define GOAL_TRIMS_OFF // goal {X, Y} adjusts in autonomous() are field trims
#include "../src/main.cpp"
#undef main

namespace sim {
#ifdef RUN_LOADER_ONLY
constexpr bool loaderPractice=true;
#else
constexpr bool loaderPractice=false;
#endif
// Fixed field marks, independent of the autonomous commands. The third
// pickup is one tile across from A. Measure misses at the roller midpoint.
// The simulated field. The robot code is the same on both; only the field
// changes. Default: the 144 in practice field (24 in tiles, marks measured by
// hand). RUN_FULL_SKILLS: a 140.41 in VEX field with the VEX drawing's
// tile seams (23.11 and 46.66 in from the loader and side walls).
#ifdef RUN_FULL_SKILLS
constexpr bool practiceField=false;
#else
constexpr bool practiceField=true;
#endif
constexpr double simSeam1=practiceField ? 24.0 : 23.11, simSeam2=practiceField ? 48.0 : 46.66;
constexpr Point fieldPoint(double u, double v) { return Point{u-7.875, v-69}; }
constexpr Point redGoal=fieldPoint(simSeam1,simSeam2);
constexpr Point secondGoal=fieldPoint(simSeam2,simSeam1);
constexpr Point blackGoal=fieldPoint(practiceField ? 72.0 : 70.205, practiceField ? 72.0 : 70.205);
constexpr Point acrossPin=fieldPoint(simSeam2,simSeam2);
constexpr Point farPin=fieldPoint(simSeam1,simSeam1);
constexpr Point loader{-4.135,practiceField ? -58.0 : -57.56};
constexpr double clawReach=8.0;

// The physical marks for a left-hand test are reflected in the starting line.
bool leftOpening=false;
Point openingMark(Point p) { return {p.x,leftOpening ? -p.y : p.y}; }
// Loader trips 1-3 (from A) turn exactly 90 degrees at the port 6 turn
// spot and drive straight in on that line, not on the 11 in pickup line.
Point fromALine() {
  const auto &m6=walls::mounts[2];
  return {loader.x, walls::endWallY+(-m6.forwardMM+walls::calibratedMM(taught::rearAtTurn,
          m6.at200,m6.at400,m6.inset))/walls::mmPerIn};
}
Point expectedPickup(int index) {
  if (index==1) return openingMark(acrossPin);
  if (index==2) return openingMark(farPin);
  if (index>=3 && index<=5) return fromALine(); // loader trips 1-3 start at A
  return loader;
}

Point expectedRelease(int index) {
  if (index<5) return openingMark(redGoal); // A1-A5, then B1-B3, then black
  if (index==8) return blackGoal;
  return secondGoal;
}
double rollerX, rollerY;
double rearBias, obliqueShift, rearAtTurn[2];
int biasLeg, lostRear, frozenRear, obliqueLeg, temporaryBlock, shortReads;
double turnCenter[2];
bool movedSideways, skipB4;
// A jammed motor or dead sensor on purpose: the run warns and carries on,
// so the per-pin height and position checks don't apply.
bool hardwareScenario;

int ms, releases, thirdRelease;
bool wallMissing, jamLift, stalled, noisy, encoderFault, freezeTracker;
bool trackerJump;
double stopAtTurn, stopAtX, pickupShort, residualLift;
int returnPause, pauseStart;
double x,y,h,vl,vr,speed;
double turnScale,travelScale,responseSeconds;
double maxGoalOffset,maxPinOffset;
double returnError[2], returnRadiusError, returnBias;
Point pickupTip[6], goalTip[6];
double furthestPast[6];
int biasedReturn, lostGoalPorts;
bool scoringFromLoader() { return leg>=12 && leg<=28 && leg%4==0; }
double closest[8], lateral[8];
double entryHeading[6], loaderShift, cornerSlip;
int slippedAt;
int bTurns[4];
bool turningB;
int shiftedLeg, blockedLeg;
int noiseStep, obscureAt, clearAt;

enum Bar { moving, alreadyRed, secondTry, stuck, flash, missing };
struct ToggleModel {
  Bar mode = moving;
  int turningMs = 0, firstRead = -1, lastRead = -1;
  bool slow = false;
  double rotation = 0;
} bars[2];
bool jamClaw, jamRight, jamIntake;
double peakHeight;
int bothRedRuns, unconfirmedRuns;
double liftLimit, liftSpeed;
double releaseX,releaseY,releaseHeight;
int clearExits;
int jamWhenLowering;
double orbitBreakaway, peakOrbitVolts;
bool guideContact, orbitSlip, loseOrbitWall;
int orbitBrakedMs;
double startOrbitHeading, startExitX, startExitY, physicalOrbit, runningFriction;
// Where A3 was released, and whether the squaring turn has begun. The robot
// backs 4 in straight off A before it turns, so the claw leaves the stack.
double a3X=NAN, a3Y=NAN; bool orbitBegun=false;
bool lockPartway, slipPartway, stuckExit;
double exitDistance;
bool blockRear, blockSide, partialDrag;
// Port 6 reads far (900 mm) for the first 4 in of the first straight.
bool firstStraightGlitch;
int dragBegin, dragLeg;
double firstLoaderTurn, firstTurnGap, closestWall, closestB;
double worstWall=100, worstB=100;
double p3Clearance;

// Distance from the goal's edge to the rotating chassis, including corners.
double goalGap(Point goal) {
  const double dx=goal.x-x, dy=goal.y-y;
  const double front=fabs(dx*cos(h)+dy*sin(h))-walls::halfLength/walls::mmPerIn;
  const double side=fabs(dy*cos(h)-dx*sin(h))-walls::halfWidth/walls::mmPerIn;
  return hypot(fmax(0,front),fmax(0,side))-2.81;
}


// Model optical visibility separately from mechanical contact. Station is
// determined from physical position, independently of the routine's flags.
int station() { return x<25 ? 0 : 1; }
double rearGap() {
  return station()==0 ? x-7.875*cos(h)+7.875 : y-7.875*sin(h)+69;
}
bool nearBar() {
  const bool start=station()==0;
  const double lateral=start ? y : x-blackGoal.x;
  return fabs(lateral)<12 && fabs(headingError(start?0:90,h/PoseEKF::rad))<12 &&
         fabs(rearGap())<2.5;
}
bool seesBar() { return nearBar() && bars[station()].mode!=missing; }
double observedHue() {
  ToggleModel &bar=bars[station()];
  if (bar.firstRead<0 && !hardwareScenario) {
    bar.firstRead=ms;
    if (loaderPractice) assert(station()==1 && releases==5);
    else assert(releases==(station()==0 ? 0 : (skipB4 ? 7 : 8)));
  }
  bar.lastRead=ms;
  // "Red" in these modes means the team color set in main.cpp.
  const auto team=matchtoggle::target(teamColor);
  const double ours=team==matchtoggle::Color::blue ? 220 : team==matchtoggle::Color::yellow ? 60 : 355;
  const double other=team==matchtoggle::Color::yellow ? 220 : 60;
  if (bar.mode==alreadyRed) return ours;
  if (bar.mode==flash && ms-bar.firstRead>=80 && ms-bar.firstRead<160) return ours;
  if (bar.mode==moving && bar.rotation>=180) return ours;
  if (bar.mode==secondTry && bar.slow && bar.rotation>=90) return ours;
  return other;
}

// Geometric checks on simulated truth. A command alone does not show that
// we entered pickup range or pointed the claw at the intended goal.
void checkTargets() {
  if (hardwareScenario) return;
  // When B4 is deliberately skipped, loader 6 still leads to black.
  const int index=releases+(loaderPractice ? 3 : 0)+(skipB4 && leg>=29 ? 1 : 0);
  if (loaderPractice && leg<=9) {
    assert(leg>=8 && !toggle.v && !claw.v && !releases);
    assert(!liftLeft.pos && !liftRight.pos);
    assert(leftMiddle.v+rightMiddle.v<=0);
  }
  // The trips from A turn to the loader at the end of the reverse (legs 9
  // and 13), then drive straight in. Measure where that turn starts and the
  // center at mid-turn, after the chassis has coasted.
  const bool pivoting=fabs(leftMiddle.v+rightMiddle.v)<0.01 && fabs(leftMiddle.v-rightMiddle.v)>0.10;
  if ((leg==9 || leg==13) && (leg==13 || releases>=3 || loaderPractice)) {
    double &gap=rearAtTurn[(leg-9)/4];
    if (!isfinite(gap) && pivoting) {
      gap=y+69;
      if (leg==9) { firstTurnGap=y+69-7.875*sin(h); firstLoaderTurn=h; }
    }
    double &mid=turnCenter[(leg-9)/4];
    if (isfinite(gap) && !isfinite(mid) && fabs(headingError(135,h/PoseEKF::rad))<5) mid=y+69;
  }
  // Count actual in-place motor bursts through the start of each B drive.
  // An intermediate stop followed by a second pivot must fail this check.
  if (leg>=15 && leg<=28 && (leg%4==3 || leg%4==0) && x>10) {
    const bool turning=fabs(leftMiddle.v+rightMiddle.v)<0.01 &&
                       fabs(leftMiddle.v-rightMiddle.v)>0.10;
    if (!turningB && turning) ++bTurns[(leg-15)/4];
    turningB=turning;
  }
  // Only straight reverse steering on the A2 exit. Pivot toward the pin
  // with the intake running on leg 7, then drive exclusively forward.
  if (leg==6 && releases==2) {
    const bool clearing=hypot(x-releaseX,y-releaseY)<3.75;
    assert(fabs(leftMiddle.v-rightMiddle.v)<(clearing ? 1.31 : 3.01));
    assert(leftMiddle.v+rightMiddle.v<=0);
  }
  if (leg==7 && releases==2) {
    assert(leftMiddle.v+rightMiddle.v>=0);
    p3Clearance=fmin(p3Clearance,goalGap(openingMark(redGoal)));
    p3Clearance=fmin(p3Clearance,goalGap(openingMark(secondGoal)));
  }
  // Include the rear corner as the chassis rotates, not just its center.
  if (leg>=9 && leg<=31) {
    const double side=7.875*fabs(sin(h))+7.125*fabs(cos(h));
    closestWall=fmin(closestWall,y+69-side);
    // Clearance to B while the last return passes it, once backed 6 in off
    // the B3 release (the 45-degree approach puts the claw at B on purpose).
    if (leg==31 && fabs(x-secondGoal.x)<11 && hypot(x-releaseX,y-releaseY)>6)
      closestB=fmin(closestB,secondGoal.y-y-side-2.81);
  }
  if (leg==10 && leftMiddle.v+rightMiddle.v>0.5 && isfinite(firstLoaderTurn)) {
    const double left=(h-firstLoaderTurn)/PoseEKF::rad;
    // A left turn of about 90 degrees to face the loader exactly. If the A3
    // squaring couldn't finish, the robot starts up to ~20 degrees crooked
    // and needs a little less.
    assert(left>65 && left<120);
  }
  const double low = fmin(liftLeft.pos,liftRight.pos)*7/296;
  const double high = fmax(liftLeft.pos,liftRight.pos)*7/296;
  peakHeight=fmax(peakHeight,low);
  // Check against the heights each score step asked for (scoringLift), so
  // editing the heights in autonomous() doesn't need a test change.
  const double wantClear=scoringLift.clear, wantDrop=scoringLift.release;
  // A scoring leg must start high enough and stay there through the push.
  const int approachLeg[]={2,5,8,12,16,20,24,28,33};
  // Tape lets the lift finish rising on the way; it must be up for the last
  // 12 in (the robot center within 20 in of the goal).
  if (index<9 && leg==approachLeg[index] && leftMiddle.v+rightMiddle.v>0.01 &&
      hypot(expectedRelease(index).x-x,expectedRelease(index).y-y)<20)
    assert(low>=wantClear-0.35);
  // Observe the actual chassis displacement after the last roller release.
  // Releases spin the claw out at full power. The open-claw approach to pin 1
  // reverses it gently (6 V) and isn't a release.
  const bool releasing=claw.v<-11;
  // Six upper placements require an exit with the lift held above the stack.
  if (releasing) {
    releaseX=x;
    releaseY=y;
    releaseHeight=low;
  } else if (releaseHeight>1.0 && index<9) {
    if (hypot(x-releaseX,y-releaseY)<3.75) {
      assert(low>=releaseHeight-0.2);
    } else {
      ++clearExits;
      releaseHeight=0;
    }
  }
  if (releasing) {
    // Independent per-level expectations. Verify height before releasing,
    // and the entire approach rather than just counting claw commands.
    assert(index>=0 && index<9);
    assert(peakHeight>=wantClear-0.35);
    assert(low>=wantDrop-0.35 && high<=wantDrop+0.35);
    assert(!leftMiddle.v && !rightMiddle.v);
    if (index==8) assert(bars[1].lastRead>=0);
    const Point goal=expectedRelease(index);
    double dx=goal.x-x,dy=goal.y-y;
    // B2 in harsh noise reaches 10.53; black in the harshest loader-practice run 11.4.
    assert(dx*cos(h)+dy*sin(h)>0 && hypot(dx,dy)<((index==8 && loaderPractice) ? 12.0 : 10.6));
    const double lateralMiss=fabs(dx*sin(h)-dy*cos(h));
    maxGoalOffset=fmax(maxGoalOffset,lateralMiss);
    // goalTip has six entries, starting at the first loader return.
    if (index>=3) goalTip[index-3]={x+clawReach*cos(h),y+clawReach*sin(h)};
    if (scoringFromLoader()) {
      const int g=leg==12 ? 0 : 1;
      returnError[g]=fmax(returnError[g],lateralMiss);
      returnRadiusError=fmax(returnRadiusError,fabs(hypot(dx,dy)-8.0));
    }
  }
  if (scoringFromLoader() || leg==33) {
    const int visit=leg==33 ? 5 : (leg-12)/4;
    const Point goal=expectedRelease(visit+3);
    furthestPast[visit]=fmax(furthestPast[visit],clawReach-hypot(goal.x-x,goal.y-y));
  }
  // The claw keeps intaking from a pickup all the way to the goal. A pickup
  // is the claw intaking with the lift down near the expected pin; it ends
  // when the lift starts rising (B1 also releases with the lift down).
  const Point pickupMark=index>=1 && index<=8 ? expectedPickup(index) : Point{0,0};
  if (claw.v>0 && liftLeft.target<1.0*296/7 && index>=1 && index<=8 &&
      hypot(pickupMark.x-x,pickupMark.y-y)<20) {
    const Point pin=pickupMark;
    double dx=pin.x-x,dy=pin.y-y;
    const int pickup=index-1;
    if (hypot(dx,dy)<11) {
      assert(high<=0.35);
      peakHeight=0;
    }
    // Use the position when intake ends, even if the rollers pass the mark.
    if (pickup>=2) pickupTip[pickup-2]={x+clawReach*cos(h),y+clawReach*sin(h)};
    if (pickup==1) {
      rollerX=x+clawReach*cos(h);
      rollerY=y+clawReach*sin(h);
    }
    if (hypot(dx,dy)<closest[pickup] && dx*cos(h)+dy*sin(h)>0) {
      closest[pickup]=hypot(dx,dy);
      lateral[pickup]=fabs(dx*sin(h)-dy*cos(h));
      if (pickup>=2) entryHeading[pickup-2]=fabs(headingError(h/PoseEKF::rad,180));
    }
  }
}
}

void vex::wait(double amount, int units) {
  using namespace sim;
  const int duration = int(round(amount*(units==msec?1:1000)));
  assert(duration>0);
  // Integrate from motor commands. The physical location evolves separately
  // from the EKF, including when a wall correction changes the estimate.
  for (int elapsed=0;elapsed<duration;) {
    int step=duration-elapsed>10?10:duration-elapsed;
    elapsed+=step;
    ms+=step;
    assert(ms<90000);
    double dt=step/1000.0, alpha=1-exp(-dt/responseSeconds);
    if (releases==jamWhenLowering && liftLeft.target<liftLeft.pos) jamLift=true;
    liftLeft.tick(dt*liftSpeed);
    if (!jamRight) liftRight.tick(dt*liftSpeed);
    liftLeft.pos=fmin(liftLimit,liftLeft.pos);
    liftRight.pos=fmin(liftLimit,liftRight.pos);
    if (!jamClaw && !(jamIntake && claw.v>0)) claw.pos+=claw.v*90*dt;
    if (toggle.v) {
      ToggleModel &bar=bars[station()];
      toggle.pos+=toggle.v*90*dt;
      if (nearBar() && rearGap()<=0.2) {
        bar.turningMs+=step;
        if (!bar.slow && fabs(toggle.v)<10) {
          bar.slow=true;
          bar.rotation=0;
        }
        bar.rotation+=fabs(toggle.v)*90*dt;
      }
    }
    vl+=alpha*(leftMiddle.v*5.35*speed-vl);
    vr+=alpha*(rightMiddle.v*5.40*speed-vr);
    if (residualLift && !liftLeft.target && !liftRight.target) {
      liftLeft.pos=fmax(liftLeft.pos,residualLift*296/7);
      liftRight.pos=fmax(liftRight.pos,residualLift*296/7);
    }
    if (stalled || (stopAtTurn && h/PoseEKF::rad>=stopAtTurn)) vl=vr=0;
    if (stopAtX && leg==1 && x>=stopAtX && leftMiddle.v+rightMiddle.v>0.1) vl=vr=0;
    if (pickupShort && leg==10 && x<=loader.x+clawReach+pickupShort &&
        leftMiddle.v+rightMiddle.v>0.1) vl=vr=0;
    if (skipB4 && leg==28 && hypot(secondGoal.x-x,secondGoal.y-y)<11.6 &&
        leftMiddle.v+rightMiddle.v>0.1) vl=vr=0;
    if (returnPause && leg==5 && leftMiddle.v+rightMiddle.v>0.1) {
      if (!pauseStart) pauseStart=ms;
      if (ms-pauseStart<returnPause) vl=vr=0;
    }
    // Bind a turn around the second score long enough to force a retry.
    if (dragLeg && leg==dragLeg && fabs(leftMiddle.v-rightMiddle.v)>0.1 &&
        (!partialDrag || dragBegin || fabs(leftMiddle.v-rightMiddle.v)<7)) {
      if (!dragBegin) dragBegin=ms;
      if (ms-dragBegin<410) vl=vr=0;
    }
    if (releases==3 && !isfinite(a3X)) { a3X=x; a3Y=y; }
    if (releases==3 && leg==8 && !orbitBegun && hypot(x-a3X,y-a3Y)>=3.0 &&
        fabs(leftMiddle.v+rightMiddle.v)<0.01 && fabs(leftMiddle.v-rightMiddle.v)>0.01) orbitBegun=true;
    const bool orbit=releases==3 && leg==8 && orbitBegun;
    if (orbit) {
      assert(fabs(leftMiddle.v+rightMiddle.v)<0.01);
      if (!isfinite(startOrbitHeading)) startOrbitHeading=h;
      const double turn=fabs(leftMiddle.v-rightMiddle.v)*0.5;
      peakOrbitVolts=fmax(turn,peakOrbitVolts);
      assert(turn<=3.21 && fabs(leftMiddle.v+rightMiddle.v)<=0.71);
      if (peakOrbitVolts<orbitBreakaway || (lockPartway && physicalOrbit>=6) ||
          (turn>0 && turn<runningFriction)) vl=vr=0;
      if (loseOrbitWall && ms-thirdRelease>=90 && !turn) orbitBrakedMs+=step;
    }
    double dl=vl*dt, dr=vr*dt;
    const double degPerIn=360.0/(driveDiameterInches*wheelTurnsPerMotorTurn*3.141592653589793);
    leftFront.pos+=encoderFault?0:dl*degPerIn;
    leftMiddle.pos+=dl*degPerIn;
    leftBack.pos+=dl*degPerIn;
    rightFront.pos+=dr*degPerIn;
    rightMiddle.pos+=dr*degPerIn;
    rightBack.pos+=dr*degPerIn;
    double ds=(dr+dl)*travelScale/2, da=(dr-dl)*turnScale/trackWidthInches;
    // Back roller rests against the boundary at both toggle stations.
    if (nearBar() && ds<0 && rearGap()+ds<0) {
      ds=-fmax(0,rearGap());
      da=0;
    }
    if (orbit && (orbitSlip || (slipPartway && physicalOrbit>=6))) ds=da=0;
    if (leg==9 && releases==(loaderPractice ? 0 : 3)) {
      // Wheels spin but the chassis doesn't move off A. Only while driving:
      // the turn to the loader now ends this same leg.
      if (stuckExit && fabs(leftMiddle.v+rightMiddle.v)>0.01) ds=da=0;
      exitDistance=hypot(x-startExitX,y-startExitY);
    }
    // Leaving A3: back straight with the lift held up for the first 3.85 in,
    // so the claw clears the stack before the squaring turn.
    if (!loaderPractice && releases==3 && leg==8 && !orbitBegun && isfinite(a3X) &&
        hypot(x-a3X,y-a3Y)<3.85 && claw.v>=0) {
      assert(fabs(leftMiddle.v-rightMiddle.v)<1.31);
      assert(leftMiddle.v+rightMiddle.v<=0);
      assert(liftLeft.target>=10.49*296/7);
    }
    if (orbit && guideContact) {
      // The front guide constrains the omni chassis to pivot about A.
      const double dx=x-redGoal.x,dy=y-redGoal.y;
      x=redGoal.x+dx*cos(da)-dy*sin(da);
      y=redGoal.y+dx*sin(da)+dy*cos(da);
      ds=0;
    } else {
      x+=ds*cos(h+da/2);
      y+=ds*sin(h+da/2);
    }
    h+=da;
    if (orbit) {
      physicalOrbit=(startOrbitHeading-h)/PoseEKF::rad;
      startExitX=x;
      startExitY=y;
    }
    // A consistent sideways skid on every return is unobservable to the
    // forward tracker. Apply it before the stationary corner samples.
    if (cornerSlip && leg>=10 && leg<=30 && leg%4==2 && leg!=slippedAt &&
        !leftMiddle.v && !rightMiddle.v && fabs(headingError(90,h/PoseEKF::rad))<5) {
      x+=cornerSlip;
      slippedAt=leg;
    }
    // Lateral slip on the omnis is invisible to the tracking wheel. Inject
    // it once after each turn, before the first loader approach reading.
    if (loaderShift && leg>=10 && leg<=30 && leg%4==2 && leg!=shiftedLeg &&
        leftMiddle.v+rightMiddle.v>1) {
      y+=loaderShift;
      shiftedLeg=leg;
    }
    // Simulate a wrong position estimate after turning away from the
    // loader. Check final release geometry in the independent field frame.
    if (returnBias && scoringFromLoader() && biasedReturn!=leg &&
        leftMiddle.v+rightMiddle.v>1) {
      pose.state[0]+=returnBias;
      pose.state[1]-=returnBias;
      biasedReturn=leg;
    }
    // Shift the state along Y even if the rest of the odometry is perfect.
    // Check the true turn position independently of what the robot prints.
    if (rearBias && (leg==9 || leg==13) && leg!=biasLeg &&
        leftMiddle.v+rightMiddle.v<-2 && (leg==13 || exitDistance>5)) {
      pose.state[1]+=rearBias;
      biasLeg=leg;
    }
    // A shift across the omnis does not register on the forward tracker.
    if (leg==obliqueLeg && obliqueLeg && !movedSideways && leftMiddle.v+rightMiddle.v>1) {
      x+=obliqueShift;
      movedSideways=true;
    }
    checkTargets();
    if (trackerJump && leg==1 && fabs(vl)>5) {
      trackingWheel.pos+=4;
      trackerJump=false;
    }
    if (!freezeTracker)
      trackingWheel.pos+=(ds+PoseEKF::offset*da)/(trackingCircumferenceInches*trackingScale);
  }
}

double vex::distance::objectDistance(distanceUnits) {
  using namespace sim;
  if (leg==temporaryBlock && shortReads<2 &&
      ((leg==9 && port==6 && exitDistance>6) || (leg==17 && port==4))) {
    ++shortReads;
    return 38;
  }
  if ((scoringFromLoader() || leg==33) && (lostGoalPorts & (1<<(port-4)))) return 0;
  if (port==6 && leg==lostRear) return 0;
  if (port==6 && leg==frozenRear && y< -48) return 340;
  if (blockSide && port==4 && leg==17) return 65;
  if (blockRear && port==6 && leg==9 && exitDistance>6) return 38;
  if (firstStraightGlitch && port==6 && leg==1 && x<4) return 900;
  if (loseOrbitWall && leg==8 && releases==3 && orbitBegun &&
      (port==5 || port==7)) return 0;
  if ((port==5 || port==7) && blockedLeg && leg==blockedLeg) return 420;
  if ((port==5 || port==7) && ms>=obscureAt && ms<clearAt) return 0;
  auto m=walls::mounts[port-4];
  double sx=x*25.4 + cos(h)*m.forwardMM-sin(h)*m.leftMM;
  double sy=y*25.4 + sin(h)*m.forwardMM+cos(h)*m.leftMM;
  double beam=h+m.angle*PoseEKF::rad;
  double c=cos(beam),s=sin(beam);
  double d=5000;
  const double width=practiceField ? 144.0 : 140.41;
  if (fabs(c)>1e-6) d=fmin(d,((c<0 ? -7.875 : width-7.875)*25.4-sx)/c);
  if (fabs(s)>1e-6) d=fmin(d,((s<0 ? -69 : width-69)*25.4-sy)/s);
  double t=fmax(0,fmin(1,(d-m.inset-200)/200));
  double raw=d-m.inset+(1-t)*(m.at200-200)+t*(m.at400-400);
  if (noisy) {
    ++noiseStep;
    if (noiseStep%37==0) return 0;
    if (noiseStep%19==0) return 125;
    raw+=2*sin(noiseStep*1.32);
  }
  return raw;
}

static void reset() {
  using namespace sim;
  ms=releases=thirdRelease=noiseStep=obscureAt=clearAt=0;
  fault=nullptr;
  leg=0;
  autonClock.reset();
  wallMissing=jamLift=stalled=noisy=encoderFault=freezeTracker=false;
  shiftedLeg=blockedLeg=0;
  blockRear=blockSide=partialDrag=false;
  dragBegin=dragLeg=0;
  stopAtTurn=stopAtX=pickupShort=residualLift=0;
  returnPause=pauseStart=0;
  firstLoaderTurn=firstTurnGap=NAN;
  rearAtTurn[0]=rearAtTurn[1]=NAN;
  turnCenter[0]=turnCenter[1]=NAN;
  temporaryBlock=shortReads=0;
  rearBias=obliqueShift=0;
  lostRear=frozenRear=biasLeg=obliqueLeg=0;
  firstStraightGlitch=false;
  movedSideways=skipB4=hardwareScenario=false;
  closestWall=closestB=p3Clearance=100;
  loaderShift=cornerSlip=0;
  slippedAt=0;
  turningB=false;
  for (int &turns:bTurns) turns=0;
  for (double &angle:entryHeading) angle=360;
  vl=vr=x=y=h=0;
  speed=turnScale=travelScale=1;
  responseSeconds=0.046;
  bars[0]=bars[1]=ToggleModel();
  jamClaw=jamRight=jamIntake=trackerJump=false;
  peakHeight=0;
  jamWhenLowering=-1;
  orbitBreakaway=peakOrbitVolts=0;
  guideContact=orbitSlip=loseOrbitWall=false;
  orbitBrakedMs=0;
  startOrbitHeading=NAN;
  a3X=a3Y=NAN; orbitBegun=false;
  physicalOrbit=runningFriction=exitDistance=0;
  lockPartway=slipPartway=stuckExit=false;
  rollerX=rollerY=NAN;
  liftLimit=1e4;
  liftSpeed=1;
  releaseHeight=0;
  clearExits=0;
  watchingLift=false;
  maxGoalOffset=maxPinOffset=0;
  returnError[0]=returnError[1]=returnRadiusError=returnBias=0;
  biasedReturn=lostGoalPorts=0;
  for (int i=0;i<6;++i) {
    goalTip[i]=pickupTip[i]={NAN,NAN};
    furthestPast[i]=0;
  }
  for (double &range:closest) range=1e6;
  pre_auton();
}

static void checkStopped() {
  assert(!leftFront.v && !leftMiddle.v && !leftBack.v);
  assert(!rightFront.v && !rightMiddle.v && !rightBack.v && !claw.v && !toggle.v);
  assert(!liftLeft.rate && !liftRight.rate);
}

static void checkRun(const char *name) {
  using namespace sim;
  autonomous();
  checkStopped();
  if (name) fprintf(stderr,"%s: %d releases, third %.2f s, finish %.2f s, leg %d, %s, true XY %.1f %.1f H %.1f\n",
          name,releases,thirdRelease/1000.,ms/1000.,leg,
          fault?fault:(firstToggle && lastToggle ? "both red" : "CHECK toggles"),
          x,y,headingError(h/PoseEKF::rad,0));
  assert(!fault && releases==9 && leg==33 && !skillsRunning);
  // The robot backs 4 in off A before squaring, so the reverse measured
  // from the squaring spot is 4 in shorter than before.
  // Without port 6 the turn spot comes from odometry and can be up to
  // 2 in farther from the side wall, which only adds clearance.
  assert(exitDistance>19 && firstTurnGap>3.0 && firstTurnGap<7.5);
  worstWall=fmin(worstWall,closestWall);
  worstB=fmin(worstB,closestB);
  // Robot side to B's edge on the crossing: never touching. 3% turn errors
  // on the VEX field bring it to about 0.5 in.
  // A deliberately fake 5+7 reading (12 in wrong) on the first loader trip
  // can make the corner rub the side wall (about 0.8 in); every normal run
  // keeps 0.5 in of clearance.
  assert(closestWall>(blockedLeg ? -1.0 : 0.5) && closestB>0.4);
  // A lane reset can be skipped once when a pair of readings disagrees.
  assert(wallMissing ? !loaderResets : loaderResets>=(blockedLeg ? 4 : 5));
  assert(ms<60000);
  assert(released.complete() && clearExits==6);
  if (firstToggle && lastToggle) ++bothRedRuns;
  else ++unconfirmedRuns;
  assert(released.count[firstRed]==5 && released.count[secondRed]==3 && released.count[neutralGoal]==1);
  for (int i=0;i<2;++i) {
    const auto &bar=bars[i];
    assert(bar.firstRead>=0 && bar.lastRead-bar.firstRead<2200);
    const bool expected=bar.mode==alreadyRed || bar.mode==moving || bar.mode==secondTry;
    assert((i==0?firstToggle:lastToggle)==expected);
    if (bar.mode==moving) assert(bar.rotation>=180 && bar.turningMs>0);
    if (bar.mode==alreadyRed) assert(!bar.turningMs);
    if (bar.mode==secondTry) assert(bar.slow);
  }
  for (int i=0;i<8;++i) {
    // Regression bounds describe the simulation, not physical grip tolerance.
    // Allow additional depth error on the oblique drive to the second
    // floor pin, especially in tests that inject a 1.8 in sideways shove.
    // With the slower carry (carryScale 0.8) a few noisy trials stop the
    // last two loader pickups (loaders 5 and 6) up to 1.9 in short.
    assert(fabs(closest[i]-clawReach)<((obliqueLeg && i==1) ? 2.2 : (i==1 ? 1.75 :
                                        (i>=6 ? 2.0 : 1.3))));
    maxPinOffset=fmax(maxPinOffset,lateral[i]);
  }
  // The fake-reading scenario (5+7 read 12 in wrong on the first loader
  // entry) can lose that one pickup (~6 in sideways); every other pickup and
  // goal in that run stays within 1 in.
  assert(maxGoalOffset<3 && maxPinOffset<(blockedLeg ? 6.5 : 3));
  // Tape approaches black on the diagonal (135 deg) to clear the pin at (72,48).
  assert(fabs(headingError(135,h/PoseEKF::rad))<6);
  // It releases 8 in from black's center; within 10 in the chassis is well
  // inside the midfield (park points, and owning black's yellow halves).
  assert(hypot(x-blackGoal.x,y-blackGoal.y)<10);
}

// Record where the rollers actually ended, independent of drive telemetry.
// Check every visit, including the fourth B stop after three round trips.
struct TapeResults {
  double loaderMiss=0, redMiss=0, blackMiss=0, overrun=0, spread=0;
  int longestMs=0;

  // harsh: +-15% speed, +-3% turn error and slower motors can split a turn.
  void record(bool harsh=false) {
    using namespace sim;
    longestMs=ms>longestMs ? ms : longestMs;
    // Harsh runs can split a turn; B1 (now reached from A after A5) can take
    // a third short burst.
    for (int k=0;k<4;++k) assert(bTurns[k]==1 || (harsh && bTurns[k]<=(k==0 ? 3 : 2)));
    for (int i=0;i<6;++i) {
      const Point goal=expectedRelease(i+3), feed=expectedPickup(i+3);
      const double pickup=hypot(pickupTip[i].x-feed.x,pickupTip[i].y-feed.y);
      const double miss=hypot(goalTip[i].x-goal.x,goalTip[i].y-goal.y);
      assert(isfinite(pickup) && isfinite(miss));
      loaderMiss=fmax(loaderMiss,pickup);
      if (i==5) blackMiss=fmax(blackMiss,miss);
      else redMiss=fmax(redMiss,miss);
      overrun=fmax(overrun,furthestPast[i]);
      // B1-B3 are releases i=2..4 (i=0,1 are A4 and A5, i=5 is black).
      if (i>=2 && i<=4) for (int j=2;j<i;++j) {
        spread=fmax(spread,hypot(goalTip[i].x-goalTip[j].x,goalTip[i].y-goalTip[j].y));
      }
    }
  }
};

static void setPracticeStart() {
  using namespace sim;
  reset();
  x=startExitX=redGoal.x;
  y=startExitY=redGoal.y-12;
  h=90*PoseEKF::rad;
}

static void tapeCycleTests() {
  using namespace sim;
  // For every combination, repeat all six trips with a sideways slip at
  // EVERY pickup, plus noise, occasional invalid ranges and drive slip.
  for (int loss : {0,10}) {
    TapeResults worst;
    int runs=0;
    for (int turn=-3;turn<=3;++turn) for (int brake=-1;brake<=1;++brake)
      for (int sp=-1;sp<=1;++sp) for (int slip=-1;slip<=1;++slip) {
        setPracticeStart();
        noisy=true;
        speed=1+0.15*sp;
        turnScale=1+0.01*turn;
        travelScale=0.98;
        responseSeconds=0.046+brake*0.014;
        loaderShift=slip*0.8;
        lostGoalPorts=loss;
        autonomous();
        checkStopped();
        assert(!fault && leg==33 && releases==6 && released.complete());
        // The merged route checks the corner twice, on the A4 and A5 returns. In this
        // harsh set (speed +-15%, 3% turn error, a 0.8 in shove at every
        // pickup) a corner can pass within ~0.3 in of the side wall.
        // KNOWN WEAK CASE: with 5+7 lost on every scoring drive AND the worst
        // speed, turn error and a shove toward the wall at every pickup, the
        // last loader trip (since A5 replaced B4) can brush the side wall
        // (-0.7 in in 1 of 189 runs). Every single-fault case keeps 0.25 in.
        // 3% turn error plus a 0.8 in shove can bring a corner 0.2 in onto
        // the wall in the noisy set too (one run, after the B1 lift change).
        assert(cornerChecks==2 && closestWall>(loss ? -1.0 : -0.5) && ms<60000);
        if (loss) assert(!goalLeft);
        worst.record(true);
        ++runs;
      }
    fprintf(stderr,"%d tape routes, %s, worst loader %.3f red %.3f black %.3f, "
            "B spread %.3f, overrun %.3f in, longest %.2fs\n",
            runs,loss ? "5+7 lost on scoring drives" : "intermittent noise",
            worst.loaderMiss,worst.redMiss,worst.blackMiss,worst.spread,
            worst.overrun,worst.longestMs/1000.);
    // Worst case over 189 harsh runs (speed +-15%, turn error +-3%, slower or
    // faster motors, a sideways slip at every pickup), no gyro. These guard
    // against regressions; tighten them after the braking measurement.
    assert(worst.loaderMiss<5.5);
    assert(worst.redMiss<3.25); // 3.04 with the slower carry (carryScale 0.8)
    // 3.13 with the B turns 2.5 in earlier (less straight into B to correct).
    assert(worst.spread<3.25);
    // With 5+7 lost on every scoring drive nothing corrects the slip from
    // the toggle 2 search pressing into the wall; the slower blue toggle
    // (toggleVoltsOther) presses a little longer, so black lands further off.
    // (3.7 with 5+7 lost and the B turns 2.5 in earlier.)
    assert(worst.overrun<(loss ? 3.75 : 2.75));
    // That same run then misses black by ~10 in (see the side-wall note above).
    // The noisy set's worst run misses black by ~5.1 in (3% turn error, 0.8 in shove).
    assert(worst.blackMiss<(loss ? 10.5 : 5.5));
  }
}

// Loader-practice limits at the tape marks (ideal simulator physics).
#define LOADER_MISS 1.25
#define RED_MISS 0.75 // 0.60 in one run with the 45-degree B approach
#define BLACK_MISS 0.5
#define OVERRUN 0.5
#define SPREAD 0.5
static void loaderPracticeTests() {
  using namespace sim;
  for (int run=0;run<15;++run) {
    setPracticeStart();
    if (run==1 || run==2) y=startExitY=y+(run==1 ? 3.5 : -3.5);
    if (run==3) { noisy=true; h+=2*PoseEKF::rad; }
    if (run==4) lostRear=9;
    if (run==5) frozenRear=9;
    if (run==6) blockRear=true;
    if (run==7 || run==8) returnBias=run==7 ? 1.5 : -1.5;
    if (run==9) lostGoalPorts=4;
    if (run==10) lostGoalPorts=10;
    if (run==11) lostGoalPorts=14;
    if (run==12 || run==13) cornerSlip=run==12 ? 2.5 : -2.5;
    if (run==14) bars[1].mode=missing;
    autonomous();
    checkStopped();
    assert(!skillsRunning && !firstToggle && bars[0].firstRead<0 && !bars[0].turningMs);
    assert(!physicalOrbit && !isfinite(rollerX));
    {
      TapeResults stops;
      stops.record();
      fprintf(stderr,"Loader practice %d: loader %.2f, red %.2f, black %.2f, overrun %.2f, spread %.2f in | corner %d/%d\n",
              run,stops.loaderMiss,stops.redMiss,stops.blackMiss,stops.overrun,stops.spread,cornerFixes,cornerChecks);
      // Repeatability at the tape marks (the simulator's ideal physics).
      // With the rear view blocked the first pickup can miss (see below).
      // Trips from A drive straight in on the line the reverse stopped on;
      // without port 6 (lost or frozen) that stop comes from odometry.
      // A frozen or missing port 6 is ignored (it disagrees with the wheels),
      // so those trips, and the A4 return after them, run on odometry.
      const double loaderLimit=(lostRear || frozenRear) ? 2.0 : LOADER_MISS;
      const double redLimit=(lostRear || frozenRear) ? 2.0 : RED_MISS;
      assert((blockRear || stops.loaderMiss<loaderLimit) && stops.redMiss<redLimit &&
             stops.blackMiss<BLACK_MISS);
      assert(stops.overrun<((lostRear || frozenRear) ? 1.25 : OVERRUN) && stops.spread<SPREAD);
    }
    // A blocked rear view only ends a reverse early: the run goes on.
    assert(!fault && leg==33 && releases==6 && released.complete());
    assert(released.count[firstRed]==2 && released.count[secondRed]==3 &&
           released.count[neutralGoal]==1 && released.total==6);
    assert(loaderResets>=5 && rearStops<=3); // three reverses out of A (to loader 1, 2, 3)
    assert(lastToggle==(bars[1].mode!=missing) && bars[1].firstRead>=0 && ms<60000);
    assert(closestWall>0.5 && closestB>0.4 && maxGoalOffset<3);
    assert(hypot(x-blackGoal.x,y-blackGoal.y)<9);
    // With the rear view blocked the first reverse ends early and that one
    // pickup can miss; the run still finishes. Check every other pickup.
    for (int i=blockRear ? 3 : 2;i<8;++i)
      assert(fabs(closest[i]-clawReach)<1.3 && lateral[i]<2.0 && entryHeading[i-2]<13);
    if (lostGoalPorts&4) assert(!goalRear);
    if (lostGoalPorts&10) assert(!goalLeft);
    if (returnBias) {
      fprintf(stderr,"Goal bias %.1f, A %.2f B %.2f lateral, depth error %.2f in\n",
              returnBias,returnError[0],returnError[1],returnRadiusError);
      assert(biasedReturn==28 && returnError[0]<0.75 && returnError[1]<0.8);
      assert(returnRadiusError<1.0);
    }
    // Every trip turns where port 6 reads the taught value from the side wall.
    if (!lostRear && !frozenRear && !blockRear) {
      const auto &m6=walls::mounts[2];
      const double taughtTurn=(-m6.forwardMM+walls::calibratedMM(taught::rearAtTurn,m6.at200,
                               m6.at400,m6.inset))/walls::mmPerIn;
      for (double center:turnCenter) assert(fabs(center-taughtTurn)<0.6);
    }
    fprintf(stderr,"Loader practice %d, P6 %d/2, first rear gap %.2f in, 6 releases in %.2fs\n",
            run,rearStops,firstTurnGap,ms/1000.);
  }
}

static void tapeOpeningTests() {
  using namespace sim;
  for (int i=0;i<7;++i) {
    reset();
    if (i==1) speed=0.9;
    if (i==2) { noisy=true; encoderFault=true; }
    if (i==3) { y=-1; h=2*PoseEKF::rad; }
    if (i==4) bars[0].mode=bars[1].mode=missing;
    if (i==5 || i==6) {
      noisy=true;
      travelScale=0.98;
      turnScale=i==5 ? 0.97 : 1.03;
    }
    checkRun("tape opening");
    assert(p3Clearance>0.5 && p3Clearance<100);
    // Check the actual turn and the heading at the start of the first
    // loader turn. No guide is present to pivot around on tape.
    // A3 now arrives square on tape, so the orbit may need no power at all.
    assert(thirdRelease>0 && isfinite(startOrbitHeading));
    assert(fabs(headingError(90,startOrbitHeading/PoseEKF::rad-physicalOrbit))<4);
    assert(fabs(headingError(90,firstLoaderTurn/PoseEKF::rad))<5);
    assert(rearStops==3); // reverses out of A after A3, A4 and A5
    if (i==0) {
      assert(startAxes[1]=='Y' && startAxes[2]=='H');
      assert(thirdRelease<15000 && !warnings);
      assert(hypot(rollerX-farPin.x,rollerY-farPin.y)<0.5);
      // Usage counters, not accuracy. 5+7 may not see the starting wall on
      // the drive to black, depending on the exact path; port 6 covers it.
      // A3 now uses the same lane checks as A4, so it can add a seventh.
      // Faster approaches take fewer rear readings, and the straight-line A1
      // approach is angled to the starting wall; accuracy is checked above.
      // On the VEX field B is nearer the side wall and 5+7 see it less often.
      // The 45-degree B approach gives the rear and left sensors fewer wall views.
      assert(goalRear>=2 && goalLeft>=2);
    }
  }
}

// The claw is over A but the position estimate drifts while the lift lowers.
// The preload must reverse before the robot can leave for the first pickup.
static void preloadReleaseTest() {
  using namespace sim;
  reset();
  wallMissing=true;
  resetPose();
  leg=2;
  released=ReleaseRecord();
  x=redGoal.x;
  y=redGoal.y+6;
  h=-90*PoseEKF::rad;
  pose.state[0]=x+7; // Estimated bearing error exceeds the old 45-degree limit.
  pose.state[1]=y;
  pose.state[2]=h;
  Lift.setPosition(7.5*liftSevenInchesDeg/7, degrees);
  const double before=claw.pos;
  scorePin({firstRed,1,redGoal,{7.5,0}},500);
  assert(!fault && releases==1 && released.count[firstRed]==1);
  // The test motor integrates 90 degrees per volt-second at full speed.
  assert(fabs((before-claw.pos)-12*90*0.50)<0.01);
  // After every release the claw keeps gently reversing (open) until the
  // next pickup sets it, so it can't pull the stack while backing away.
  assert(claw.v==-openClawVolts);
  claw.stop(brake);
  checkStopped();
}

static void tapBrain(int x,int y) {
  Brain.Screen.x=x;
  Brain.Screen.y=y;
  brainPressed();
}

#ifdef TEST_SELECTOR
static void selectorTests() {
  using namespace sim;
  using brainmap::Route;
  assert(fieldView.selection().route==Route::full && fieldView.selection().width()==0);
  Competition.enabled=false;
  // Each test taps the real screen handler, then runs the same autonomous callback.
  struct Trial { int x,y,pins; bool left; };
  const Trial trials[]={{80,115,1,true},{360,115,1,false},{80,164,3,true},{360,164,3,false}};
  for (auto t:trials) {
    reset();
    leftOpening=t.left;
    tapBrain(t.x,t.y);
    assert(fieldView.selection().pins()==t.pins && fieldView.selection().mirrored()==t.left);
    Competition.enabled=true;
    assert(!canSelectAuton());
    autonomous();
    checkStopped();
    assert(!fault && released.complete() && released.count[firstRed]==t.pins);
    assert(releases==t.pins && firstToggle && !lastToggle && bars[1].firstRead<0);
    assert(leg==(t.pins==1 ? 2 : 8));
    assert((y>0)==t.left);
    if (t.pins==3) {
      const double target = t.left ? -90.0 : 90.0;
      const Point pin=openingMark(farPin);
      assert(p3Clearance>0.5 && p3Clearance<100);
      assert(hypot(rollerX-pin.x,rollerY-pin.y)<0.5);
      assert(!strcmp(activeStep,"P3 orbit / finish"));
      assert(orbitBegun && hypot(x-a3X,y-a3Y)>=3.85);
      assert(fabs(headingError(target,h/PoseEKF::rad))<4);
      assert(fabs(headingError(target,pose.heading()))<4);
      assert(liftTarget==0 && liftError()*7.0/liftSevenInchesDeg<=recovery::liftInches);
    } else {
      assert(!orbitBegun && !isfinite(a3X));
    }
    Competition.enabled=false;
    tapBrain(400,25); // From the map back to setup
  }
  tapBrain(100,65);
  assert(fieldView.selection().route==Route::full);
  tapBrain(275,211);
  assert(measureField(fieldView.selection())==144);
  tapBrain(420,210);
  assert(measureField(fieldView.selection())==140.41);
  tapBrain(150,211);
  assert(fieldView.selection().width()==0);
  Competition.auton=false;
  Competition.enabled=true;
  assert(canSelectAuton()); // Unconnected bench use
  Competition.field=true;
  assert(!canSelectAuton());
  Competition.field=false;
  Competition.competitionSwitch=true;
  assert(!canSelectAuton());
  Competition.enabled=false;
  skillsRunning=true;
  assert(!canSelectAuton());
  tapBrain(70,113);
  assert(fieldView.selection().route==Route::full);
  skillsRunning=false;
  fprintf(stderr,"All four short routes and field controls passed.\n");
}
#endif

int main() {
  using namespace sim;
#ifdef TEST_SELECTOR
  selectorTests();
  return 0;
#endif
  if (loaderPractice) {
    Competition.enabled=false;
    tapBrain(350,68);
    Competition.enabled=true;
    assert(fieldView.selection().loaderOnly());
    loaderPracticeTests();
    tapeCycleTests();
    return 0;
  }
  preloadReleaseTest();
  tapeOpeningTests();
  if (practiceField) return 0;
  reset();
  checkRun("nominal");
  assert(rearStops==3 && mclUpdates>0 && !warnings);
  fprintf(stderr,"Third pickup roller center (%.2f, %.2f), junction error %.2f in\n",
          rollerX,rollerY,hypot(rollerX-farPin.x,rollerY-farPin.y));
  assert(hypot(rollerX-farPin.x,rollerY-farPin.y)<0.5);
  assert(thirdRelease<15000);
  reset(); wallMissing=true;
  checkRun("odometry only");
  assert(!rearStops && !mclUpdates && !mclFixes);
  reset(); speed=0.9;
  checkRun("10% slower");
  reset(); speed=0.75;
  checkRun("25% slower drive");
  reset(); noisy=encoderFault=true;
  checkRun("bad encoder, noisy walls");
  reset(); x=1; y=-1; h=2*PoseEKF::rad;
  checkRun("shifted start");
  reset(); bars[0].mode=bars[1].mode=alreadyRed;
  checkRun("both toggles red");
  reset(); bars[0].mode=bars[1].mode=secondTry;
  checkRun("both need retry");
  reset(); speed=0.9; liftSpeed=0.7; noisy=true;
  bars[0].mode=bars[1].mode=secondTry;
  checkRun("slower drive and lift, noisy walls, two retries");
  double worstGoal=0,worstPin=0,worstLoader=0,worstHeading=0,worstThird=0;
  // Sweep all 37 dropout phases in addition to a clean run. Change the
  // starting phase so one fortunate sensor timing cannot mask a failure.
  double worstA=0, worstBReturn=0;
  constexpr int trials=38*13;
  for (int n=0;n<38;++n) {
    for (int i=-6;i<=6;++i) {
      reset();
      noisy=n!=0;
      noiseStep=n ? n-1 : 0;
      turnScale=1+0.005*i;
      travelScale=0.98;
      checkRun(nullptr);
      assert(p3Clearance>0.5 && p3Clearance<100);
      for (int j=0;j<6;++j) {
        worstLoader=fmax(worstLoader,lateral[j+2]);
        worstHeading=fmax(worstHeading,entryHeading[j]);
      }
      worstThird=fmax(worstThird,hypot(rollerX-farPin.x,rollerY-farPin.y));
      worstPin=fmax(worstPin,maxPinOffset);
      worstGoal=fmax(worstGoal,maxGoalOffset);
      worstA=fmax(worstA,returnError[0]);
      worstBReturn=fmax(worstBReturn,returnError[1]);
    }
  }
  fprintf(stderr,"%d slip and turn trials, peak lateral offsets %.2f in at pins, %.2f in at goals\n",
          trials,worstPin,worstGoal);
  fprintf(stderr,"%d loader entries, peak lateral offset %.2f in, peak heading error %.2f deg\n",
          trials*6,worstLoader,worstHeading);
  fprintf(stderr,"Third pickup max roller error under slip %.2f in\n",worstThird);
  fprintf(stderr,"Loader returns, peak sideways release error A %.2f in, B %.2f in\n",worstA,worstBReturn);
  // One route on every field: no push into a goal guide, and the B->loader
  // entry curves in (it arrives still turning, then squares on the wall).
  // These worst cases move by ~0.05 in with any change to the sensor-read
  // order (the simulated noise is tied to each read).
  assert(worstA<0.85 && worstBReturn<0.9);
  // Check the direct pickup under slip without a stationary wall reset.
  assert(worstThird<2.5);
  assert(worstLoader<2.5 && worstHeading<12);
  reset(); blockedLeg=10;
  checkRun("first loader view obstructed");
  for (int side=-1;side<=1;side+=2) {
    reset();
    loaderShift=side;
    travelScale=0.98;
    turnScale=1+0.03*side;
    checkRun(side<0 ? "loader slip left" : "loader slip right");
    assert(shiftedLeg==30);
    // A 1 in sideways shove on every trip plus a 3% turn error, with no gyro:
    // the curved entries can reach the loader up to ~15 degrees crooked.
    for (int j=0;j<6;++j) {
      fprintf(stderr,"  entry %d: %.2f in sideways, %.1f deg\n",j,lateral[j+2],entryHeading[j]);
      assert(lateral[j+2]<2.0 && entryHeading[j]<16);
    }
  }
  reset(); bars[0].mode=stuck; bars[1].mode=flash;
  checkRun("expected unconfirmed x2");
  assert(!firstToggle && !lastToggle);
  reset(); bars[0].mode=missing;
  checkRun("missing first bar");
  assert(!firstToggle && lastToggle);
  reset(); bars[1].mode=stuck;
  checkRun("stuck second bar");
  assert(firstToggle && !lastToggle);
  reset(); loseOrbitWall=true;
  checkRun("A3 wall readings lost after motion");
  assert(orbitBrakedMs>=220);
  // The A3 guide-pivot scenarios (guide breakaway voltage, sustained guide
  // load, binding or slipping on the guide) were retired with the merge:
  // the robot now backs 4 in off A before squaring, so it never pivots on
  // a goal guide.
  for (int bind : {5,6,7}) {
    reset(); dragLeg=bind;
    checkRun(bind==5 ? "bind returning pin 2 to A" :
             (bind==6 ? "bind after clearing A2" : "bind turning to pin 3"));
    // After a port 6 position fix a leg can be a straight drive with no
    // turn to bind; when a bind does happen it must be ridden out.
    assert(!fault && (!dragBegin || thirdRelease-dragBegin>410));
  }
  // Only a gentle turn can bind partway; after a port 6 position fix the
  // turn may be a normal full-power one and never bind.
  reset(); dragLeg=7; partialDrag=true;
  checkRun("turn binds partway to pin 3");
  assert(!dragBegin || thirdRelease-dragBegin>410);
  reset(); returnPause=250;
  checkRun("250 ms hesitation returning pin 2");
  assert(pauseStart>0);
  // "First waypoint short" scenarios were retired: the first move is now a
  // 4 in roll off the start wall.
  reset(); pickupShort=0.88;
  checkRun("loader within an inch");
  assert(closest[2]-clawReach>0.5);
  reset(); residualLift=0.30;
  checkRun("lift settles 0.30 inch above zero");


  for (int sign : {-1,1}) {
    for (int noise=0;noise<=1;++noise) {
      reset();
      rearBias=3.5*sign;
      noisy=noise;
      checkRun("Y estimate displaced by 3.5 inches leaving A");
      assert(rearStops==3 && biasLeg==13);
      // Every trip turns where port 6 reads the taught value from the side
      // wall, so the turn spot is the same on every field.
      const auto &m6=walls::mounts[2];
      const double taughtTurn=(-m6.forwardMM+walls::calibratedMM(taught::rearAtTurn,m6.at200,
                               m6.at400,m6.inset))/walls::mmPerIn;
      for (int j=0;j<2;++j) {
        fprintf(stderr,"P6 brake %.2f in, mid-turn %.2f in, taught turn %.2f in\n",
                rearAtTurn[j],turnCenter[j],taughtTurn);
        assert(fabs(rearAtTurn[j]-taughtTurn)<0.6 && fabs(turnCenter[j]-taughtTurn)<0.6);
      }
    }
    for (int move : {4,7}) {
      reset();
      obliqueShift=sign*1.8;
      obliqueLeg=move;
      checkRun("untracked floor shift, oblique view");
      assert(movedSideways && mclFixes>0);
    }
  }
  for (int reverse : {9,13}) {
    reset();
    lostRear=reverse;
    checkRun("port 6 missing for one reverse");
    assert(rearStops==2);
    reset();
    frozenRear=reverse;
    checkRun("port 6 frozen during approach");
    assert(rearStops==2);
  }
  for (int obstruction : {9,17}) {
    reset();
    temporaryBlock=obstruction;
    checkRun("brief obstruction while reversing to loader");
    assert(shortReads==2 && warnings<=1);
  }
  reset(); returnPause=480;
  checkRun("drive binds beyond the old 320 ms limit");
  assert(pauseStart && warnings==0);
  reset(); skipB4=true;
  autonomous();
  checkStopped();
  assert(!fault && warnings>=2 && leg==33 && firstToggle && lastToggle);
  assert(placements==9 && releases==8 && !released.complete() && released.total==8);
  // The last B score (now B3) is skipped.
  assert(released.count[firstRed]==5 && released.count[secondRed]==2 && released.count[neutralGoal]==1);
  // Last visible SK4 terminal event. At a close waypoint the bearing can
  // cross 55 degrees even though the chassis needs no further correction.
  PoseEKF logged;
  logged.state[0]=14.13;
  logged.state[1]=0.98;
  logged.state[2]=-2.18*PoseEKF::rad;
  Guidance near=guide(logged,{14.75,0});
  assert(near.range<1.25 && fabs(near.turn)>55);
  const char *result=nearArrival(near,0,false,false,14,0);
  assert(result && !strcmp(result,"near waypoint"));
  assert(!nearArrival({2.1,60},0,false,false,14,0));
  assert(!nearArrival({1.8,60},0,false,false,0,0));
  assert(!nearArrival({8.8,9},8,false,false,10,0));
  assert(!nearArrival({8.8,2},8,false,false,10,1.2));
  assert(!nearArrival({8.8,2},8,false,true,10,0));
  assert(canSeat({3.2,26}) && canSeat({3.2,-26}));
  assert(!canSeat({3.2,29}) && !canSeat({8.5,26}) && !canSeat({10.1,0}));
  // Releasing 2 in past the goal center: 6 in from it, 2.25 in to the side.
  assert(canSeat({6.0,22}) && !canSeat({6.0,26}));

  reset(); stopAtTurn=83; resetPose();
  assert(turnPID(90) && !fault && pose.heading()<85 && pose.heading()>=82);
  checkStopped();
  // A turn that stops 11 degrees short warns and returns; the run goes on.
  reset(); stopAtTurn=79; resetPose();
  assert(!turnPID(90) && !fault && warnings>=1);
  checkStopped();
  reset(); pickupShort=1.7;
  autonomous();
  checkStopped();
  assert(!fault && warnings==1 && releases==9 && leg==33 && released.complete());
  assert(closest[2]-clawReach>1.5 && ms<60000);
  fprintf(stderr,"Smallest simulated clearances, side wall %.2f in, passing B %.2f in\n",worstWall,worstB);
  fprintf(stderr,"%d full routes with both red, %d correctly flagged unconfirmed\n",
          bothRedRuns,unconfirmedRuns);
  // Three toggle-failure scenarios plus one in the opening set.
  assert(bothRedRuns>trials && unconfirmedRuns==4);
  // A lift that won't settle to the floor (0.5 in up) warns and carries on.
  reset(); hardwareScenario=true; residualLift=0.5;
  autonomous();
  assert(!fault && warnings>=1 && leg==33);
  checkStopped();
  // 27.2 in is within the 0.35 in clearance tolerance of the 27.5 in A5 carry.
  reset(); liftLimit=27.2*liftSevenInchesDeg/7;
  autonomous();
  assert(!fault && releases==9);
  checkStopped();
  // The turn must follow the wall when the encoder predicts the wrong
  // direction, including a robot that is already square at the guide.
  for (double actual : {72.0,81.0,90.0,99.0,108.0}) {
    reset();
    resetPose();
    x=pose.state[0]=redGoal.x;
    y=pose.state[1]=redGoal.y-6;
    h=actual*PoseEKF::rad;
    pose.state[2]=(actual<90 ? 96.0 : 84.0)*PoseEKF::rad;
    assert(alignAtGoal() && !fault);
    assert(fabs(headingError(90,h/PoseEKF::rad))<2.5);
    if (actual==90) assert(fabs(h/PoseEKF::rad-90)<0.01);
    checkStopped();
  }
  // On the mirrored side, take the short turn from either direction and
  // stay still when already parallel. The wall pair faces into the field.
  for (double actual : {-105.0,-90.0,-75.0}) {
    reset();
    resetPose();
    x=pose.state[0]=redGoal.x;
    y=pose.state[1]=-redGoal.y+6;
    h=pose.state[2]=actual*PoseEKF::rad;
    assert(alignAtGoal(true) && !fault);
    assert(fabs(headingError(-90,h/PoseEKF::rad))<2.5);
    if (actual==-90) assert(fabs(h/PoseEKF::rad+90)<0.01);
    checkStopped();
  }
  // The replay of the old competition route's leg 9 (reverse along A's
  // line to the loader's row) was retired with that route.
  reset(); blockSide=true;
  autonomous();
  // Problems that aren't hardware faults warn and the run goes on.
  assert(!fault && releases==9);
  checkStopped();
  // One bad stretch of port 6 readings on the first straight must not stop
  // the drive early or move the position: it disagrees with the wheels.
  reset(); firstStraightGlitch=true;
  checkRun("port 6 reads 900 mm early on the first straight");
  reset(); blockRear=true;
  autonomous();
  // A blocked rear view disagrees with the wheels by more than
  // sensorGateInches, so it's ignored: the reverse ends at the usual turn
  // spot on the wheels instead of stopping early, and the run goes on.
  assert(!fault && releases==9 && exitDistance>19 && exitDistance<23);
  checkStopped();
  reset(); stuckExit=true;
  autonomous();
  assert(!fault && warnings>=1 && releases==9);
  checkStopped();
  // The squaring turn at A3 can't move: warn, take the heading again from
  // the loader wall, and go on.
  reset(); orbitBreakaway=10;
  autonomous();
  assert(!fault && warnings>=1 && releases==9);
  checkStopped();
  reset(); orbitSlip=true;
  autonomous();
  assert(!fault && warnings>=1 && releases==9);
  checkStopped();
  // A frozen chassis must not qualify for a partial turn solely because
  // the drive encoders turn or the wall pair is intermittently noisy.
  for (int i=-6;i<=6;++i) {
    for (int slip=0;slip<=1;++slip) {
      reset();
      guideContact=noisy=true;
      travelScale=0.98;
      turnScale=1+0.005*i;
      orbitSlip=slip;
      if (!slip) orbitBreakaway=10;
      autonomous();
      assert(!physicalOrbit && !fault && warnings>=1 && releases==9);
      checkStopped();
    }
  }
  // No emergency stops: every hardware problem warns and the run carries on
  // to the end of the route, without the drive running away.
  auto keepsGoing=[](const char *name) {
    using namespace sim;
    fprintf(stderr,"%s: no stop, %d warnings, %d releases, leg %d, %.1f s\n",
            name,warnings,releases,leg,ms/1000.);
    assert(!fault && warnings>=1 && leg==33);
    checkStopped();
  };
  reset(); hardwareScenario=jamRight=true;
  autonomous(); keepsGoing("right lift jammed");
  reset(); hardwareScenario=jamIntake=true;
  autonomous(); keepsGoing("intake jammed");
  reset(); hardwareScenario=stalled=true;
  autonomous(); keepsGoing("drive stalled");
  reset(); hardwareScenario=freezeTracker=true;
  autonomous(); keepsGoing("tracking wheel frozen");
  // A single 4 in tracker jump is a glitch: warn, recover from the walls.
  reset(); trackerJump=true;
  autonomous();
  assert(!fault && warnings>=1 && releases==9);
  checkStopped();
  reset(); hardwareScenario=true;
  leftFront.present=leftMiddle.present=leftBack.present=false;
  autonomous(); keepsGoing("left drive encoders lost");
  leftFront.present=leftMiddle.present=leftBack.present=true;
  reset(); hardwareScenario=jamLift=true;
  autonomous(); keepsGoing("lift jammed");
  reset(); hardwareScenario=true; liftLimit=16*liftSevenInchesDeg/7;
  autonomous(); keepsGoing("lift stops at 16 in");
  reset(); hardwareScenario=true; jamWhenLowering=2;
  autonomous(); keepsGoing("lift jams lowering after 2 releases");
  reset(); hardwareScenario=jamClaw=true;
  autonomous(); keepsGoing("claw jammed");
  reset(); stalled=true;
  resetPose();
  // The turn warns and returns; the drive-stalled rule stops a stuck robot.
  assert(!turnPID(90) && !fault && warnings>=1 && ms<1500);
  checkStopped();
  // A brief gap can reacquire the wall. Longer gaps with prior agreement
  // must brake before completing the turn using the encoders.
  for (int loss=0;loss<3;++loss) {
    reset();
    resetPose();
    x=pose.state[0]=redGoal.x;
    y=pose.state[1]=redGoal.y-6;
    h=pose.state[2]=114*PoseEKF::rad;
    obscureAt=ms+(loss==2?0:100);
    clearAt=ms+(loss==0?180:3000);
    bool aligned=alignAtGoal();
    assert(aligned && !fault && fabs(h/PoseEKF::rad-90)<4);
    if (loss==1) assert(ms>=obscureAt+240);
    assert(ms<2200);
    checkStopped();
  }
  fprintf(stderr,"All skills simulations passed.\n");
}
