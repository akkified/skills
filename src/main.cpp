#include "vex.h"
#include "start_pose.h"
#include "wall_mcl.h"
#include "field_mcl.h"
#include "drive_odometry.h"
#include "driver_pose.h"
#include "match_toggles.h"
#include "brain_map.h"
#include <string>
#include <atomic>

using namespace vex;

// MATCH SETUP. One toggle color for autonomous and driver control.
const std::string teamColor = "red"; // "red", "blue" or "yellow"
// Toggle roller power (volts) while searching for the team color. Red works
// at full power. On blue, full power carried the blue face past the sensor
// before the roller could stop, so blue and yellow spin slower. Autonomous
// retries once at half this; driver control uses it for every spin.
constexpr double toggleVoltsRed = 12;
constexpr double toggleVoltsOther = 6;
inline double toggleVolts() { return teamColor == "red" ? toggleVoltsRed : toggleVoltsOther; }
constexpr double leftRollerFromBack = 2.0;  // inches to the optical center
constexpr double rightRollerFromBack = 2.0;
// Wall + color toggle trigger: a roller counts as at a wall when its side's
// distance sensor puts the chassis edge within this many inches.
constexpr double toggleWallGap = 3.0;

// Delay between the robot being somewhere and a distance sensor reporting it,
// in seconds. 0.055 is an estimate for the V5 Distance Sensor (about 33 ms
// between updates plus processing). The desktop simulator's sensors have no
// delay, so tests/run.sh builds with -DSENSOR_LATENCY=0.
#ifndef SENSOR_LATENCY
#define SENSOR_LATENCY 0.055
#endif

// Choose the run and field size on the Brain before enabling autonomous.
// A fresh program launch starts with Full 9 - Right and automatic field size.

// A global instance of competition
competition Competition;

// Set this to the measured motor degrees for 7 inches, or teach it with Y and X.
double liftSevenInchesDeg = 296;

brain Brain;
brainmap::View fieldView;
encoder trackingWheel(Brain.ThreeWirePort.G); // Uses G and H.
const double trackingDiameterInches = 3.125;
const double trackingCircumferenceInches = trackingDiameterInches * 3.141592653589793;
// Straight run measured 48.25 in on tape and 47.55 in at the previous scale.
const double trackingScale = 0.88150434;
const int trackingSign = 1; // Use -1 if pushing forward gives a negative reading.

const double driveDiameterInches = 3.5;
const double wheelTurnsPerMotorTurn = 36.0 / 60.0;
// Effective track width calibrated from 89 degrees estimated and 96.65 measured.
const double trackWidthInches = 13.12;
const double turnDegreesPerMotorDegree = wheelTurnsPerMotorTurn * driveDiameterInches
                                         / (2.0 * trackWidthInches);

// Turn PID uses degrees, seconds, and volts. Positive turns go left.
const double turnKP = 0.28;
const double turnKD = 0.015;
const double turnMaxVolts = 6.0;

// Drive PID uses inches, seconds, and volts.
const double driveKP = 1.25;
const double driveKD = 0.10;
const double driveToleranceInches = 0.50;
const double rearBrakeLead = 0.40; // Inches before the A-to-loader turn mark.
// Measured braking of the drivetrain, in in/s^2. A real chassis needs about
// speed^2 / (2 x this) inches to stop. Measure it: drive straight at full
// speed, brake, and see how far it coasts (stop distance = v^2 / 2a).
const double brakeDecel = 220.0;
// Inches the robot will still roll after the brakes go on at this speed.
double stoppingDistance(double speed) {
  return speed*speed/(2*brakeDecel);
}
// Volts allowed with `remaining` inches left on a tape approach. Braking is
// handled by stoppingDistance(), so the taper only keeps the last inch gentle.
// (Was 1.35 + 0.68/in with a 1.1 V floor: about 13 s of every run was spent
// creeping through the last 4 in of drives.)
double approachVolts(double remaining) {
  return 2.2+0.9*fmax(0,remaining-1.5);
}
const double approachFloorVolts = 1.6;

// SK6 fallback limits. Aim for the usual accuracy first. These only apply
// after a retry, a short settling period or a drive that has already braked.
namespace recovery {
constexpr double waypointInches = 2.0;
constexpr double pickupShortInches = 1.0;
constexpr double turnDegrees = 8.0;
constexpr double liftInches = 0.35;
constexpr double liftSettleMs = 150;
constexpr double shortReturnSeconds = 1.4;
constexpr double shortStallSeconds = 0.32;
}

// Raw readings taught on the practice field, in mm, exactly as the Brain's
// top row shows them. Tape practice only. Re-teach these if the field moves.
namespace taught {
constexpr double rearAtTurn = 130;    // Port 6 at the turn spot. 81 and 100 were too close.
constexpr double leftAtPickup = 150;  // Ports 5 and 7 at your spot 2 (now for reference only).
constexpr double squareDiff = 4;      // Port 5 minus port 7 when square (152 - 148).
constexpr double maxExtraInches = 4;  // Most the position may pass the taught spot before turning.
constexpr double creepVolts = 2.0;    // Minimum reverse power on port 6, so it can't stall.
// Port 6 at two more spots, raw mm from the Brain's top row. 0 = not taught
// yet: that move keeps stopping on the filtered position instead.
// Leaving toggle 1, at the turn toward A1: rear edge 16.1 in from the loader
// wall. 420 is calculated from the robot's geometry for a straight wall (the
// practice field's wall bows in a little there, so a reading taught on it is
// not used).
constexpr double rearAtFirstTurn = 420;
constexpr double rearAtA = 0;         // Facing 90 deg, rollers on A's tape (A3, A4).
}
// Odometry Y where port 6 stopped the A reverse, minus the planned lane Y.
// Later trips back from B aim at that same physical spot.
double laneOffsetY = 0;

double trackingInches() {
  return trackingSign * trackingWheel.position(turns) * trackingCircumferenceInches * trackingScale;
}

motor leftFront(PORT21, ratio6_1, true);
motor leftMiddle(PORT20, ratio6_1, true);
motor leftBack(PORT18, ratio6_1, true);

motor rightFront(PORT11, ratio6_1, false);
motor rightMiddle(PORT12, ratio6_1, false);
motor rightBack(PORT13, ratio6_1, false);

motor liftLeft(PORT14, false);
motor liftRight(PORT16, true);
motor claw(PORT15, true);
motor toggle(PORT9, true);
optical toggleSensor(PORT8);
optical leftToggleSensor(PORT2);
optical rightToggleSensor(PORT1);

matchtoggle::Color readToggleColor(optical &sensor) {
  if (!sensor.installed()) return matchtoggle::Color::unknown;
  const double hue=sensor.hue();
  if (!sensor.isNearObject()) return matchtoggle::Color::unknown;
  return matchtoggle::classify(hue,sensor.brightness());
}

vex::distance rightWall(PORT4);
vex::distance leftFrontWall(PORT5);
vex::distance backWall(PORT6);
vex::distance leftMiddleWall(PORT7);

double readMM(vex::distance &sensor) {
  if (!sensor.installed() || !sensor.isObjectDetected()) return 0;
  double mm = sensor.objectDistance(distanceUnits::mm);
  return mm >= 20 && mm <= 2000 ? mm : 0;
}

motor_group LeftDrive(leftFront, leftMiddle, leftBack);
motor_group RightDrive(rightFront, rightMiddle, rightBack);
motor_group Lift(liftLeft, liftRight);

controller Controller1 = controller(primary);

struct Point { double x, y; };
struct LiftHeights { double clear, release; };
// Where the loader-to-B drive turns to face B (set by scoreAtB, used by the
// trip back to the loader).
struct BSpot { double x, y, ux, uy; bool set; } bTurnSpot{0, 0, 0, 0, false}; // ux,uy: unit vector toward B
// The heights the score in progress asked for (also read by the simulator).
LiftHeights scoringLift{0, 0};
constexpr double fourthClearance = 21.0; // Also used by driver lift calibration.
enum GoalId { firstRed, secondRed, neutralGoal };
struct Placement {
  GoalId goal;
  int level;
  Point center;
  LiftHeights lift;
};

struct ReleaseRecord {
  int total = 0;
  int count[3] = {};
  int expectedReleases = 9;
  bool complete() const {
    // Opening tests score only on A. Loader practice still expects six pins.
    if (expectedReleases<=3) return total==expectedReleases && count[firstRed]==expectedReleases;
    // Full 9: A1-A5, B1-B3, black. Loader practice (6): A4, A5, B1-B3, black.
    return total==expectedReleases && count[firstRed]==(expectedReleases==6 ? 2 : 5) &&
           count[secondRed]==3 && count[neutralGoal]==1;
  }
};

struct Guidance {
  double range;
  double turn;
};

inline Guidance guide(const PoseEKF &p, Point target, bool backwards = false) {
  double dx = target.x - p.state[0], dy = target.y - p.state[1];
  double bearing = atan2(dy, dx) / PoseEKF::rad;
  return {hypot(dx, dy), headingError(bearing + (backwards ? 180 : 0), p.heading())};
}

// A small sideways estimate close to the stack can look like a large
// bearing error. Never increase the permitted distance to the goal.
// The goal must be on the claw's line: judge by how far it sits to the side
// of that line, not by the angle alone. With the claw stopping 2 in past the
// goal center, the robot center is only 6 in away, so an ordinary 2 in
// offset read as ~20 degrees and the preload was never released.
bool canSeat(const Guidance &aim) {
  if (!(aim.range>0 && aim.range<=10)) return false;
  const double angle=fabs(aim.turn);
  return angle<=27 && aim.range*sin(angle*PoseEKF::rad)<=2.5;
}

PoseEKF pose;
// Fixed storage outside the V5 competition callback stack.
field::MCL fieldMcl;
int mclUpdates=0, mclFixes=0;
double nextMclTime=0;
int goalRear=0, goalLeft=0;
int cornerFixes=0, cornerChecks=0;
DriveSide leftEncoders, rightEncoders;
double trackerZero, lastPoseTime;
timer autonClock;
std::atomic<bool> skillsRunning{false};
std::atomic<bool> driverPoseAvailable{false};
const char *fault = nullptr;
int leg = 0;
int loaderResets = 0;
int warnings = 0, placements = 0, rearStops = 0;
const char *activeStep = "opening";
bool firstToggle, lastToggle;
ReleaseRecord released;
char startAxes[4] = "---";

void logRecovery(const char *kind, double error) {
  printf("RECOVER,%.2f,%d,%s,%.2f\n",autonClock.time(seconds),leg,kind,error);
}

void stopDrive() {
  LeftDrive.stop(brake);
  RightDrive.stop(brake);
}

// The Brain's rows get overwritten by the next move. The controller screen
// keeps the reason: row 1 = STOP (run ended), row 2 = last warning, row 3 = step.
void controllerNote(int row, const char *label, const char *reason) {
  Controller1.Screen.setCursor(row,1);
  Controller1.Screen.clearLine(row);
  Controller1.Screen.print("%s L%d %s",label,leg,reason);
}

// Missing a waypoint or a placement never latches the motor interlock.
void warn(const char *reason) {
  ++warnings;
  printf("WARN,%.2f,%d,%s,%s\n",autonClock.time(seconds),leg,activeStep,reason);
  fieldView.printAt(10,75,true,"Continue %d %s              ",leg,reason);
  controllerNote(2,"WARN",reason);
}

// How far a distance-sensor reading may disagree with the wheels (tracking
// wheel and drive encoders) and still stop, steer or correct the robot. A
// reading further off than this is ignored and the robot carries on with its
// wheels: one bad reading (a cable, a pin, a robot, the beam missing the
// wall) can no longer stop it early or move it somewhere else. Lower trusts
// the wheels more; higher lets the walls fix more wheel slip.
constexpr double sensorGateInches = 4.0;
// True when a sensor value agrees with the wheels. Logs each ignored source
// once per drive.
bool sensorAgrees(double sensorInches, double wheelInches, const char *what) {
  const double diff = sensorInches - wheelInches;
  if (isfinite(diff) && fabs(diff) <= sensorGateInches) return true;
  static int loggedLeg = -1;
  static const char *loggedWhat = nullptr;
  if (loggedLeg != leg || loggedWhat != what) {
    loggedLeg = leg;
    loggedWhat = what;
    printf("SENSOR_IGNORED,%.2f,%d,%s,%.1f\n",autonClock.time(seconds),leg,what,diff);
    fieldView.printAt(10,75,true,"Ignored %s %.1f in          ",what,diff);
  }
  return false;
}

// Reserve this for missing control feedback, a jam or an unsafe physical move.
// Hold mechanisms immediately. The remaining commands cannot restart them.
// No emergency stops. Each problem (a stalled claw, intake, lift or drive, a
// missing motor or sensor, a blocked turn) warns once per drive and the run
// goes on: the step that hit it ends early (with the drive stopped so it
// can't run away) and the route continues with the next one. `fault` is
// never set, so nothing ends the run.
bool warnOnce(const char *reason) {
  static int lastLeg = -1;
  static const char *last = nullptr;
  if (lastLeg != leg || last != reason) {
    lastLeg = leg;
    last = reason;
    warn(reason);
  }
  return true;
}
bool fail(const char *reason) {
  warnOnce(reason);
  stopDrive();
  return false;
}

// Tape practice has no stacks or guides to knock over, so a motion problem
// (a turn that came up short, a drive that didn't move, a heading check) is
// logged and the route carries on from wherever the robot actually is.
// Real hardware faults (motor unplugged, encoder lost, lift jam) still stop.
// Set this to true to use the same behaviour with real goals.
// Small problems warn on the controller and the run goes on; only hardware
// faults (a dead motor or sensor) stop it.
constexpr bool softStops = true;

bool motionProblem(const char *reason) {
  if (!softStops) return fail(reason);
  stopDrive();
  warn(reason);
  return false;
}

// Watch both motors while the lift moves in parallel with the drivetrain.
double liftTarget = 0, bestLiftError = 0, lastLiftProgress = 0;
bool watchingLift = false;
// Set when the lift stalls; cleared by the next lift command. While set,
// nothing waits for the lift.
bool liftStuck = false;
// Height a reverse out of a goal lowers the lift to once clear of the stack
// (normally the floor). Set to 1 in for the trip back from B1.
double exitLiftInches = 0;

double liftError() {
  const double left = liftLeft.position(degrees), right = liftRight.position(degrees);
  if (!isfinite(left) || !isfinite(right)) return INFINITY;
  return fmax(fabs(left-liftTarget), fabs(right-liftTarget));
}

bool monitorLift() {
  // Lift problems never stop the run, or the drive with it.
  if (!liftLeft.installed() || !liftRight.installed()) return warnOnce("lift motor");
  const double left = liftLeft.position(degrees), right = liftRight.position(degrees);
  if (!isfinite(left) || !isfinite(right) ||
      fabs(left-right) > liftSevenInchesDeg/7.0) warnOnce("lift unequal");
  if (!watchingLift) return true;
  const double error = fmax(fabs(left-liftTarget),fabs(right-liftTarget));
  if (error <= recovery::liftInches*liftSevenInchesDeg/7.0) {
    watchingLift = false;
  } else if (bestLiftError-error > 3) {
    bestLiftError = error;
    lastLiftProgress = autonClock.time(seconds);
  } else if (autonClock.time(seconds)-lastLiftProgress > 0.35) {
    // Stuck: stop pushing (hold where it is) and carry on.
    Lift.stop(hold);
    watchingLift = false;
    liftStuck = true;
    warnOnce("lift stalled");
  }
  return true;
}

bool moveLift(double inches, int speed) {
  if (fault) return false;
  if (!liftLeft.installed() || !liftRight.installed()) warnOnce("lift motor");
  liftTarget = inches * liftSevenInchesDeg / 7.0;
  liftStuck = false;
  bestLiftError = liftError();
  lastLiftProgress = autonClock.time(seconds);
  watchingLift = true;
  Lift.spinToPosition(liftTarget, degrees, speed, velocityUnits::pct, false);
  return true;
}

// Check the actual encoders. A motor group can time out below its target.
bool waitForLift(double inches, bool clearingStack = false) {
  const double requested = inches * liftSevenInchesDeg / 7.0;
  if (fabs(liftTarget-requested) > 0.01) warnOnce("lift target");
  timer clock;
  clock.reset();
  double nearSince = -1;
  while (clock.time(msec) < 1400) {
    if (!monitorLift()) return false;
    if (liftStuck) return true; // already warned: carry on at its height
    const double error=liftError()*7.0/liftSevenInchesDeg;
    if (error<=0.20) return true;
    // Never trade away clearance over a stack. At pickup and release,
    // require both encoders to stay close for the full settling period.
    if (!clearingStack && error<=recovery::liftInches) {
      if (nearSince<0) nearSince=clock.time(msec);
      if (clock.time(msec)-nearSince>=recovery::liftSettleMs) {
        logRecovery("lift in",error);
        return true;
      }
    } else nearSince=-1;
    wait(10,msec);
  }
  // A slow or stuck lift is logged and the route carries on at its height.
  warnOnce("lift slow");
  return true;
}

void reportPose(const char *event, unsigned ports = 0) {
  // One USB console record per event, never one per control iteration.
  printf("POSE,%.2f,%d,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u\n",
         autonClock.time(seconds), leg, event, pose.state[0], pose.state[1],
         headingError(pose.heading(),0), sqrt(pose.P[0][0]), sqrt(pose.P[1][1]),
         sqrt(pose.P[2][2])/PoseEKF::rad, ports);
}

void readWalls(double ranges[4]) {
  ranges[0] = readMM(rightWall);
  ranges[1] = readMM(leftFrontWall);
  ranges[2] = readMM(backWall);
  ranges[3] = readMM(leftMiddleWall);
}

double motorDegrees(motor &m) {
  return m.installed() ? m.position(degrees) : NAN;
}

bool driveDeltas(double &dl, double &dr) {
  bool l = leftEncoders.sample(motorDegrees(leftFront), motorDegrees(leftMiddle),
                               motorDegrees(leftBack), dl);
  bool r = rightEncoders.sample(motorDegrees(rightFront), motorDegrees(rightMiddle),
                                motorDegrees(rightBack), dr);
  return l && r;
}

// Field size in use, inside wall to inside wall (inches). Set by measureField.
double fieldSize = 144.0;

// Measure the field side wall to side wall before anything moves: port 4 to
// the near side wall, port 7 (or 5) to the far one. A reading at ~65 in is
// only good to a few percent, and the two known fields are 3.6 in apart, so
// snap to the nearer one instead of trusting the raw number.
double measureField(brainmap::Selection run) {
  const char *how = "measured";
  double width = run.width();
  if (width > 0) {
    how = "selected";
  } else if (run.loaderOnly()) {
    // Facing A mid-field, the side beams don't span the field.
    width = 144.0;
    how = "practice start";
  } else {
    walls::Start view;
    for (int n=0; n<5; ++n) {
      wait(20,msec);
      double ranges[4];
      readWalls(ranges);
      for (int i=0; i<4; ++i) view.raw[i][n]=ranges[i];
    }
    const double right = view.stable(0), middle = view.stable(3), front = view.stable(1);
    const auto &mr = walls::mounts[0];
    const auto &ml = walls::mounts[middle ? 3 : 1];
    const double left = middle ? middle : front;
    if (right && left) {
      const double mm = walls::calibratedMM(right,mr.at200,mr.at400,mr.inset) - mr.leftMM +
                        walls::calibratedMM(left,ml.at200,ml.at400,ml.inset) + ml.leftMM;
      const double raw = mm/walls::mmPerIn;
      printf("FIELD,%.2f\n",raw);
      if (raw > 134 && raw < 150) width = fabs(raw-140.41) < fabs(raw-144.0) ? 140.41 : 144.0;
    }
    if (!width) {
      // No clean reading: assume a competition field and say so.
      width = 140.41;
      how = "NOT measured";
      warn("field size");
    }
  }
  fieldSize = width;
  walls::liveFieldWidth() = width;
  fieldView.printAt(10,225,true,"Field %.1f in (%s)          ",width,how);
  printf("FIELD_USED,%.2f,%s\n",width,how);
  return width;
}

void resetPose(const Point *practiceStart=nullptr) {
  if (fault) return;
  walls::Start start;
  // Establish the wheel baselines after collecting stationary wall readings.
  for (int n=0; n<5; ++n) {
    wait(20,msec);
    double ranges[4];
    readWalls(ranges);
    for (int i=0; i<4; ++i) start.raw[i][n]=ranges[i];
  }
  // Use the same wall locations for the first toggle reset and the particle filter.
  fieldMcl.map = field::Map{walls::toggleWallX, walls::toggleWallX+fieldSize,
                            walls::endWallY, walls::endWallY+fieldSize};
  if (practiceStart) {
    // At A the claw points along +Y. The ordinary toggle-start estimator
    // assumes +X and a rear bumper flush with the starting wall.
    pose=PoseEKF();
    pose.resetWallAxis(0,practiceStart->x,1.5);
    pose.resetWallAxis(1,practiceStart->y,2.0);
    pose.resetWallAxis(2,90*PoseEKF::rad,3*PoseEKF::rad);
    double angle,wallX;
    if (walls::orbitError(pose,start.stable(1),start.stable(3),angle,&wallX) &&
        fabs(angle)<=8) {
      pose.resetWallAxis(0,wallX,0.9);
      pose.resetWallAxis(2,(90-angle)*PoseEKF::rad,2.5*PoseEKF::rad);
      start.x=start.heading=true;
    }
    // Leave Y at the practice mark until port 6 has tracked real reverse
    // motion. RearApproach then sets both Y and the braking distance.
  } else {
    pose=start.estimate(fieldMcl.map.yMax);
  }
  leftEncoders = rightEncoders = DriveSide();
  double dl, dr;
  driveDeltas(dl, dr);
  // The practice start is placed by hand, so spread the cloud wider there.
  fieldMcl.init(pose.state[0],pose.state[1],pose.state[2],
                practiceStart ? 3.0 : 1.0, 3*PoseEKF::rad);
  nextMclTime=0;
  trackerZero = trackingInches();
  lastPoseTime = autonClock.time(seconds);
  // A match may cut autonomous off in mid-drive, before endAuton().
  driverPoseAvailable.store(true);
  fieldView.publish(pose,fieldMcl.map);
  printf("START,%.0f,%.0f,%.0f,%.0f,%d,%d,%d\n", start.stable(0), start.stable(1),
         start.stable(2), start.stable(3), start.x, start.y, start.heading);
  startAxes[0] = start.x ? 'X' : '-';
  startAxes[1] = start.y ? 'Y' : '-';
  startAxes[2] = start.heading ? 'H' : '-';
  fieldView.printAt(10, 100, true, "Start %s  %.1f %.1f %.1f deg     ",
                       startAxes, pose.state[0], pose.state[1], pose.heading());
  reportPose("start");
}

// Nudge one coordinate toward a measurement without moving the others
// through the filter's cross-coupling. Used for the background wall filter,
// whose readings arrive a little late: a coupled update let a slightly stale
// sideways reading drag the forward position along with it, up to 8 in over
// one loader entry in the realistic simulation.
void nudgeAxis(int i, double residual, double sigma, double maxStep) {
  const double var=sigma*sigma, gain=pose.P[i][i]/(pose.P[i][i]+var);
  pose.state[i]+=fmax(-maxStep,fmin(maxStep,gain*residual));
  pose.P[i][i]*=(1-gain);
}

// Move the particles with the wheels every cycle, weigh them against the
// walls every 40 ms, and nudge the EKF toward the cloud by at most 0.15 in
// and 0.4 degrees per update (about 3.7 in/s and 10 deg/s). Skip the wall weighing while
// spinning fast: the sensors lag and smear during a quick turn.
void fuseFieldMcl(double now, double ds, double dh) {
  fieldMcl.predict(ds, dh);
  if (now < nextMclTime || fabs(dh) > 2*PoseEKF::rad) return;
  nextMclTime = now + 0.04;
  double ranges[4];
  readWalls(ranges);
  // The distance sensors report where the robot was about SENSOR_LATENCY s
  // ago (V5: ~33 ms between updates plus processing). Score the particles at
  // that earlier pose, found from our own recent motion.
  static double logT[16], logTravel[16], logH[16];
  static int logN=0;
  logT[logN%16]=now; logTravel[logN%16]=pose.travel(); logH[logN%16]=pose.state[2]; ++logN;
  double backDs=0, backDh=0;
  for (int k=logN-1; k>=0 && k>logN-16; --k) {
    if (now-logT[k%16] >= SENSOR_LATENCY) {
      backDs=pose.travel()-logTravel[k%16];
      backDh=pose.state[2]-logH[k%16];
      break;
    }
  }
  const int beams = fieldMcl.update(ranges, pose.state[0], pose.state[1], pose.state[2], backDs, backDh);
  if (!beams) return;
  ++mclUpdates;
  field::Estimate e;
  if (!fieldMcl.estimate(e) || e.sx > 2.5 || e.sy > 2.5) return;
  const double dx = e.x - pose.state[0], dy = e.y - pose.state[1];
  // Far from the wheels: a bad reading, not drift. Keep driving on the
  // wheels instead of being pulled toward it. This filter only nudges
  // (0.15 in per update), so it gets a wider window than the hard stops and
  // resets: it still pulls back gradual wheel drift.
  if (hypot(dx, dy) > 2*sensorGateInches) return;
  // Only correct an axis a beam measured this cycle. With just the side wall
  // in view the cloud's along-wall position is a guess, and its spread can
  // still look tight; trusting it once dragged the pose 6 in out of the loader.
  if (fieldMcl.seesX) nudgeAxis(0, dx, fmax(0.5, e.sx), 0.15);
  if (fieldMcl.seesY) nudgeAxis(1, dy, fmax(0.5, e.sy), 0.15);
  // Heading only when several beams pin it down tightly.
  const double dHeading = remainder(e.h - pose.state[2], 2*3.141592653589793);
  if (beams >= 2 && e.sh < 1.5*PoseEKF::rad && fabs(dHeading) < 8*PoseEKF::rad)
    nudgeAxis(2, dHeading, fmax(1.0*PoseEKF::rad, e.sh), 0.4*PoseEKF::rad);
  if (fabs(dx) > 0.05 || fabs(dy) > 0.05) ++mclFixes;
}

bool updatePose() {
  if (fault) return false;
  if (!monitorLift()) return false;
  double dl, dr;
  if (!driveDeltas(dl,dr)) {
    // A lost drive encoder: keep going on what's left (the tracking wheel).
    warnOnce("drive encoder");
    if (!isfinite(dl)) dl = 0;
    if (!isfinite(dr)) dr = 0;
  }
  double tracker = trackingInches() - trackerZero;
  const double now = autonClock.time(seconds);
  double ds = (dl + dr) * driveDiameterInches * wheelTurnsPerMotorTurn * 3.141592653589793 / 720;
  // Free speed is about 66 in/s. Allow wheel offset and asynchronous sensor
  // updates, but stop on a reset or impossible jump instead of passing a goal.
  if (!isfinite(tracker) || fabs(tracker-pose.lastTracker) > 2 + 95*(now-lastPoseTime)) {
    // A single bad sample is a glitch: re-zero the wheel so it continues
    // from the drive-encoder distance. Only a repeated jump is a fault.
    // A lost wheel: keep going on the drive encoders.
    warnOnce(isfinite(tracker) ? "tracker glitch" : "tracking wheel");
    if (isfinite(tracker)) trackerZero += tracker - (pose.lastTracker + ds);
    tracker = pose.lastTracker + ds;
  }
  lastPoseTime = now;
  const double travelBefore = pose.travel();
  const double turnDeg = (dr - dl) * turnDegreesPerMotorDegree;
  pose.step(ds, turnDeg, tracker);
  fuseFieldMcl(now, pose.travel()-travelBefore, turnDeg*PoseEKF::rad);
  fieldView.publish(pose,fieldMcl.map);
  return true;
}

// Recheck the walls during existing mechanism waits. Ignore brake settling
// and take at most one correction per axis and one yaw correction per stop.
bool settleAtStop(int durationMs) {
  walls::Window wallsAtStop;
  walls::HeadingWindow yaw;
  timer clock;
  clock.reset();
  while (clock.time(msec) < durationMs) {
    double oldHeading = pose.heading(), oldTravel = pose.travel();
    if (!updatePose()) return false;
    if (clock.time(msec) >= 40 && fabs(pose.travel()-oldTravel) < 0.06 &&
        fabs(pose.heading()-oldHeading) < 0.5) {
      double ranges[4];
      readWalls(ranges);
      wallsAtStop.sample(pose,ranges);
      yaw.sample(pose,ranges[1],ranges[3]);
    } else {
      wallsAtStop.interrupt();
      yaw.count=0;
    }
    double remaining = durationMs-clock.time(msec);
    if (remaining > 0) wait(fmin(20,ceil(remaining)),msec);
  }
  reportPose(yaw.used ? "stop+yaw" : "stop", wallsAtStop.sources | (yaw.used ? 0xA : 0));
  return true;
}

void pre_auton(void) {
  trackingWheel.setPosition(0, degrees);
  toggleSensor.setLightPower(100, pct);
  toggleSensor.setLight(ledState::on);
  Lift.setStopping(hold);
  Lift.setTimeout(4, seconds);
}

bool turnAttempt(double targetDegrees, bool steerAfterTurn, bool retry) {
  fieldView.printAt(10, 75, "Turning %.1f deg          ", targetDegrees);
  if (!updatePose()) return false;
  const double start = pose.heading();
  const int sign = targetDegrees < 0 ? -1 : 1;
  double previousAngle = 0;
  double previousTime = 0;
  double lastMotion = 0;
  double lastMovingAngle = 0;
  bool reached = false;
  timer clock;
  clock.reset();

  while (clock.time(seconds) < 4.0) {
    double now = clock.time(seconds);
    double dt = now - previousTime;
    if (!updatePose()) return false;
    double angle = pose.heading() - start;
    double error = targetDegrees - angle;
    double rate = dt > 0 ? (angle - previousAngle) / dt : 0;
    if (sign * angle < -3.0) {
      break;
    }
    if (fabs(angle - lastMovingAngle) >= 0.25) {
      lastMovingAngle = angle;
      lastMotion = now;
    }
    if (fabs(error) <= (steerAfterTurn ? 3.5 : 2.0) &&
        fabs(rate) <= (steerAfterTurn ? 45.0 : 22.0)) {
      reached = true;
      break;
    }
    if (now - lastMotion > 0.36 && fabs(error) > 2.0) {
      break;
    }

    double volts = turnKP * error - turnKD * rate;
    if (retry && fabs(error)>3 && fabs(rate)<8)
      volts=copysign(fmax(1.8,fabs(volts)),error);
    const double limit=retry ? 3.5 : turnMaxVolts;
    volts = fmax(-limit, fmin(limit, volts));
    LeftDrive.spin(forward, -volts, volt);
    RightDrive.spin(forward, volts, volt);
    previousAngle = angle;
    previousTime = now;
    wait(20, msec);
  }

  stopDrive();
  const bool closeEnough = reached || fabs(targetDegrees - (pose.heading()-start)) <= 5;
  fieldView.printAt(10, 75, true, "Turn %s: %.1f deg       ",
                       closeEnough ? "done" : "stopped", pose.heading() - start);
  return closeEnough;
}

// Recompute the remaining angle after braking. Never repeat the whole turn
// or try to drive through a persistent stall or reversed motor response.
bool turnPID(double targetDegrees, bool steerAfterTurn = false) {
  if (!updatePose()) return false;
  const double start=pose.heading();
  if (turnAttempt(targetDegrees,steerAfterTurn,false)) return true;
  if (fault) return false;
  wait(80,msec);
  if (!updatePose()) return false;
  const double moved=pose.heading()-start;
  if (moved*copysign(1.0,targetDegrees)<-6) return motionProblem("turn reversed");
  const double residual=targetDegrees-moved;
  if (fabs(residual)<=5) return true;
  printf("TURN_RETRY,%d,%.1f,%.1f\n",leg,moved,residual);
  if (turnAttempt(residual,steerAfterTurn,true)) return true;
  if (fault) return false;
  const double retryMotion=pose.heading()-start-moved;
  if (retryMotion*copysign(1.0,residual)<-3) return motionProblem("turn reversed");
  // A small trim can fall inside static friction. Let normal steering
  // finish it without asking the motors to spin in place a third time.
  if (steerAfterTurn && fabs(targetDegrees)<=recovery::turnDegrees &&
      fabs(targetDegrees-(pose.heading()-start))<=recovery::turnDegrees) {
    logRecovery("steer trim",targetDegrees-(pose.heading()-start));
    return true;
  }
  if ((pose.heading()-start)*copysign(1.0,targetDegrees)<3) return motionProblem("turn");
  // Give the brakes time to settle before deciding that the retry failed.
  // Only hand a small residual to drive steering after real rotation.
  wait(60,msec);
  if (!updatePose()) return false;
  const double turned=pose.heading()-start;
  const double remaining=targetDegrees-turned;
  if (turned*copysign(1.0,targetDegrees)>=3 && fabs(remaining)<=recovery::turnDegrees &&
      fabs(remaining)<fabs(targetDegrees)) {
    logRecovery("turn deg",remaining);
    return true;
  }
  return motionProblem("turn");
}

// An intermediate stop at 90 degrees puts the beams perpendicular to
// both walls. At 180 degrees, 5 and 7 can see the loader lane directly.
// Never snap to a waypoint. Invalid measurements leave odometry intact.
// Small pivot to an exact heading. turnPID treats a few degrees as done and
// its proportional power is too weak to move the chassis that little, so
// use a minimum power and stop within 1 degree.
bool squareTo(double headingDeg) {
  timer clock;
  clock.reset();
  while (clock.time(msec) < 600) {
    if (!updatePose()) return false;
    const double err=headingError(headingDeg,pose.heading());
    if (fabs(err)<=1.0) break;
    const double volts=copysign(fmin(3.0,fmax(1.6,0.28*fabs(err))),err);
    LeftDrive.spin(forward,-volts,volt);
    RightDrive.spin(forward,volts,volt);
    wait(10,msec);
  }
  stopDrive();
  wait(60,msec);
  return updatePose();
}

bool checkTapeTurn(walls::Lane lane) {
  if (!updatePose()) return false;
  const bool diagonal=lane==walls::Lane::faceB;
  if (!diagonal) {
    const double turn=headingError(lane==walls::Lane::faceLoader ? 180 : 90,pose.heading());
    // A short turn is logged by turnPID; measure the walls from here anyway.
    if (fabs(turn)>2 && !turnPID(turn,true) && fault) return false;
  }
  stopDrive();
  wait(100,msec);
  if (!updatePose()) return false;
  unsigned mask=0;
  for (int attempt=0;attempt<2 && !(mask&0xA);++attempt) {
    walls::Start view;
    for (int n=0;n<5;++n) {
      wait(20,msec);
      const double before=pose.heading(), travel=pose.travel();
      if (!updatePose()) return false;
      if (fabs(pose.heading()-before)>0.6 || fabs(pose.travel()-travel)>0.08) continue;
      double ranges[4];
      readWalls(ranges);
      for (int i=0;i<4;++i) view.raw[i][n]=ranges[i];
    }
    mask|=view.fixAtTurn(pose,lane);
  }
  if (lane==walls::Lane::faceA) {
    ++cornerChecks;
    if (mask==14) ++cornerFixes;
    fieldView.printAt(10,125,true,"SK8 TAPE  Corner %d/%d      ",cornerFixes,cornerChecks);
  }
  reportPose(diagonal ? "B aim" : lane==walls::Lane::faceA ? "corner" : "loader wall",mask);
  // Facing the loader: finish exactly square (within 1 degree), using the
  // heading the wall reading just corrected, so the drive in is straight.
  // (Not at the A4 corner: there it made the harsh-simulation runs worse.)
  if (lane==walls::Lane::faceLoader && !squareTo(180)) return false;
  return true;
}

// While the guide is still around the stack, steering back to the XY
// waypoint can wedge it. Leave straight at the release height. Only the
// tracking wheel can authorize lowering, even if drive wheels spin.
bool clearGuide() {
  const double start = pose.lastTracker, heading = pose.heading();
  double best = 0, lastProgress = 0;
  timer clock;
  clock.reset();
  while (clock.time(msec) < 800) {
    if (!updatePose()) return false;
    const double turn = headingError(heading, pose.heading());
    const double backed = start - pose.lastTracker - PoseEKF::offset*turn*PoseEKF::rad;
    if (!isfinite(backed) || backed < -0.4 || fabs(turn) > 8) break;
    if (backed >= 4.0) {
      stopDrive();
      reportPose("guide clear");
      return moveLift(0,100);
    }
    if (backed > best + 0.08) {
      best = backed;
      lastProgress = clock.time(msec);
    }
    if (clock.time(msec)-lastProgress > 320) break;
    const double correction = fmax(-0.65, fmin(0.65, 0.14*turn));
    LeftDrive.spin(forward, -3.5-correction, volt);
    RightDrive.spin(forward, -3.5+correction, volt);
    wait(20,msec);
  }
  if (!softStops) return fail("guide blocked");
  // Tape: no stack to protect. Note it, lower the lift and carry on.
  stopDrive();
  warn("guide blocked");
  return moveLift(0,100);
}

// Consecutive short intakes and blocked drives (two in a row = hardware fault).
int intakeStalls = 0, clawStalls = 0, blockedDrives = 0;

// Back straight and slowly until the tracking wheel has measured 4 in since
// `startTravel`, so a claw over a stack is clear before the lift lowers.
bool finishGoalExit(double startTravel) {
  const double heading = pose.heading();
  timer clock;
  clock.reset();
  while (startTravel - pose.travel() < 4.0 && clock.time(msec) < 800) {
    const double correction = fmax(-0.65, fmin(0.65, 0.14*headingError(heading, pose.heading())));
    LeftDrive.spin(forward, -3.0-correction, volt);
    RightDrive.spin(forward, -3.0+correction, volt);
    wait(20,msec);
    if (!updatePose()) return false;
  }
  stopDrive();
  return true;
}

// rollThrough: reach the point at full speed and hand over without braking.
// curvedEntry: the robot arrives still turning onto the loader line; skip
// the stop-and-measure turn and let the entry steering finish squaring up.
enum class Approach { normal, shortReturn, beforeThirdPin, leaveGuide, secondToggle, loaderFromA,
                      rollThrough, curvedEntry };

// Raw port 6 readings during a straight sensor stop. A real wall reading
// changes by about as much as the robot moved. One that jumps more than
// 2 in against that is a bad return (a pin, a hand, a reflection), even when
// the 30 Hz sensor repeats it on two control cycles, which a median of three
// would let through. Three rejections in a row mean the robot really is
// somewhere else, so start over from the new readings.
struct RearTrack {
  double ref=NAN, refTravel=0;
  double cand=NAN, candTravel=0;
  int rejects=0, agree=0;
  // sign: +1 when the reading grows with travel, -1 when it shrinks.
  double accept(double reading, double travel, double sign) {
    if (!isfinite(reading)) return INFINITY;
    if (!isfinite(ref)) {
      // Start (or restart) only from three readings in a row that agree with
      // each other and with our motion. A bad return is repeated at most
      // twice by the 30 Hz sensor, so it can never become the reference.
      const bool consistent=isfinite(cand) &&
          fabs(reading-(cand+sign*(travel-candTravel)*walls::mmPerIn))<=30;
      agree=consistent ? agree+1 : 1;
      cand=reading;
      candTravel=travel;
      if (agree<3) return INFINITY;
      ref=reading;
      refTravel=travel;
      rejects=0;
      return reading;
    }
    const double predicted=ref+sign*(travel-refTravel)*walls::mmPerIn;
    if (fabs(reading-predicted)>50) {
      if (++rejects>=3) {
        ref=NAN;          // Really somewhere else: re-acquire from scratch.
        cand=reading;
        candTravel=travel;
        agree=1;
      }
      return INFINITY;
    }
    ref=reading;
    refTravel=travel;
    rejects=0;
    return reading;
  }
};

// A pair of short returns can come from a passing pin. Brake first, then
// require a clear view again before continuing toward the turn.
bool confirmClearance(bool rear, double brakeAt) {
  stopDrive();
  int clear=0;
  for (int i=0;i<7;++i) {
    wait(20,msec);
    if (!updatePose()) return false;
    const double gap=walls::turnClearance(pose,rear,readMM(rear ? backWall : rightWall));
    if (isfinite(gap) && gap>brakeAt+0.5) {
      if (++clear>=3) return true;
    } else clear=0;
  }
  return fail(rear ? "rear blocked" : "side blocked");
}

// The bearing to a waypoint can flip as we pass it. Once braked, accept a
// near miss only if the robot actually traveled in the requested direction.
// A pickup also needs the claw lined up. Blocked exits never reach this check.
const char *nearArrival(Guidance aim, double reach, bool scoring, bool backwards,
                        double traveled, double laneError) {
  if (scoring) return canSeat(aim) ? "at guide" : nullptr;
  if (!(traveled>=2.0)) return nullptr;
  if (!reach) return fabs(aim.range)<=recovery::waypointInches ? "near waypoint" : nullptr;
  if (!backwards && fabs(aim.range-reach)<=recovery::pickupShortInches &&
      fabs(aim.turn)<=8 && fabs(laneError)<=1.0) return "near pickup";
  return nullptr;
}

// For pins and goals the target is the object center. Stop one claw reach away.
// A reverse waypoint is the desired chassis center after clearing the goal.
// Open-claw approach (pin 1): while this is >= 0, the drive below switches
// the claw from reverse to intake once the claw is this many inches from its
// pickup point, and records where the claw was at that moment.
double clawIntakeAt = -1;
double clawIntakeFrom = NAN;
// Pickup slow zone (pins 1 and 2): while >= 0, the drive below caps its
// power at pickupSlowVolts once it is this many inches from its stop point.
double pickupSlowAt = -1, pickupSlowVolts = 12;
struct PickupSlowZone {
  PickupSlowZone(double inches, double volts) { pickupSlowAt=inches; pickupSlowVolts=volts; }
  ~PickupSlowZone() { pickupSlowAt=-1; }
};

bool moveToXY(Point target, double maxVolts, double reach = 0, bool backwards = false,
              double clearanceHeight = 0, bool lowerAfterBacking = false,
              walls::Lane lane = walls::Lane::none, Approach approach = Approach::normal,
              double rearStopMM = 0) {
  if (fault) return false;
  ++leg;
  if (!updatePose()) return false;
  if (approach==Approach::beforeThirdPin)
    fieldView.printAt(10, 200, "A3: odometry only         ");
  if (approach == Approach::leaveGuide || approach == Approach::beforeThirdPin) {
    if (!backwards || !lowerAfterBacking) return fail("exit direction");
    if (!clearGuide()) return false;
    lowerAfterBacking = false;
    wait(60,msec);
    if (!updatePose()) return false;
  }
  // Hold a field heading on the straight legs. A sideways shift while
  // pivoting against A must never cause a diagonal reverse toward a wall.
  const bool fromA = backwards && lane==walls::Lane::faceA;
  // The two reverses from A can now have separate port 6 targets.
  const double turnGapMM = fromA && rearStopMM>0 ? rearStopMM : taught::rearAtTurn;
  const bool fromB = backwards && lane==walls::Lane::faceB;
  const bool toToggle = approach==Approach::secondToggle;
  const bool intoLoader = lane==walls::Lane::faceLoader && !backwards;
  // Stop before the long turn and remeasure both axes between B and
  // the loader. The A reverse already finishes at this same bearing.
  const bool tapeMove=!toToggle && lane!=walls::Lane::crossing;
  const bool rollThrough=approach==Approach::rollThrough;
  const bool angledLoader=tapeMove && approach==Approach::loaderFromA;
  const bool trimEntry=angledLoader && intoLoader;
  const bool trimExit=angledLoader && backwards;
  const bool curvedEntry=approach==Approach::curvedEntry;
  if (intoLoader && !curvedEntry) {
    // One smooth turn straight to the loader. No stop facing A on the way.
    if (!checkTapeTurn(walls::Lane::faceLoader)) return false;
  }
  // No stop-and-measure pause before B: turnToPoint already faced B, and
  // GoalReturn checks heading with 5 + 7 while driving. One smooth motion.
  auto guidance = [&]() -> Guidance {
    if (fromA) return {pose.state[1]-target.y, headingError(90,pose.heading())};
    if (trimEntry) return guide(pose,target);
    if (intoLoader) return {pose.state[0]-target.x, headingError(180,pose.heading())};
    if (trimExit) return {target.x-pose.state[0],0};
    if (backwards && lane==walls::Lane::faceLoader)
      return {target.x-pose.state[0], headingError(180,pose.heading())};
    if (backwards && lane==walls::Lane::crossing) {
      // Ease onto the crossing line (target.y) in the first ~2 ft, well
      // before passing B. At most 4.5 degrees, so it never stops to turn.
      const double trim=atan2(target.y-pose.state[1],12.0)/PoseEKF::rad;
      return {target.x-pose.state[0], headingError(180+fmax(-4.5,fmin(4.5,trim)),pose.heading())};
    }
    return guide(pose,target,backwards);
  };
  Guidance aim = guidance();
  if (aim.range <= reach + (tapeMove ? 0.18 : driveToleranceInches)) {
    if (lowerAfterBacking) {
      warn("stack clearance");
      return finishGoalExit(pose.travel()) && moveLift(exitLiftInches,100);
    }
    return !clearanceHeight || waitForLift(clearanceHeight,true);
  }
  const bool scoring = clearanceHeight > 0;
  const bool pinReturn = approach == Approach::shortReturn;
  const bool beforeFarPin = approach == Approach::beforeThirdPin;
  // turnToPoint already made the entire loader-to-B turn. The wall fix
  // can change the estimated bearing. Blend that trim into the approach.
  const bool tapeToB=tapeMove && scoring && lane==walls::Lane::faceB;
  const double steerThreshold=trimEntry ? 25 : tapeToB ? 15 :
                              curvedEntry ? 25 :
                              (scoring || (tapeMove && intoLoader) ? 5 :
                               backwards ? (tapeMove ? 10 : 5) : 2);
  if (fabs(aim.turn)>steerThreshold) {
    // A turn that came up short is logged; steering finishes it while driving.
    if (!turnPID(aim.turn, pinReturn || backwards) && fault) return false;
  }

  if ((fromA || intoLoader) && !curvedEntry &&
      fabs(trimEntry ? headingError(180,pose.heading()) : guidance().turn)>8) {
    // A wall reading can move the heading estimate after the turn. Try one
    // correcting turn before giving up; only stop if it's still badly off.
    warn("loader heading retry");
    if (!turnPID(guidance().turn, true) && fault) return false;
    if (fabs(guidance().turn)>15 && !softStops) return fail("loader heading");
  }
  // Tape: don't stand still waiting for the lift. It keeps rising on the way
  // and the robot only holds if it is still low in the last 12 in.
  const bool liftOnTheWay=clearanceHeight>0;
  if (clearanceHeight && !liftOnTheWay && !waitForLift(clearanceHeight,true)) return false;
  if (!backwards && reach > 0 && !scoring && !waitForLift(0)) return false;
  if (!updatePose()) return false;
  const double direction = backwards ? -1 : 1;
  walls::Window wallWindow;
  const bool toGoal=scoring && !backwards &&
                    (lane==walls::Lane::faceA || lane==walls::Lane::faceB ||
                     lane==walls::Lane::midfield);
  // The rightward tape trim makes the diagonal shallower than the
  // untrimmed 26-degree run. Gate wall readings around this actual line.
  const double bHeading=tapeMove && lane==walls::Lane::faceB ?
      headingError(pose.heading()+guidance().turn,0) : 26;
  walls::LaneReset laneReset(lane,toGoal,bHeading);
  walls::GoalReturn goal;
  // Leave the other axis available for the ordinary odometry filter. Never
  // use the same side wall to update both the filter and the lane reset.
  if (lane!=walls::Lane::none) wallWindow.used[laneReset.axis]=true;
  // On a goal return the dedicated checks own both axes. Don't give
  // these same readings to the generic wall window or particle filter.
  if (toGoal) wallWindow.used[0]=wallWindow.used[1]=true;
  walls::RearApproach rear;
  if (fromA || toToggle) wallWindow.used[1]=true; // Port 6 owns Y on these reverses.
  bool rearLive=false;
  const double entryTravel = pose.travel();
  const double entryTracker = pose.lastTracker-pose.wheelArc;
  double lastGap=INFINITY, olderGap=INFINITY;
  double rearHeld=INFINITY, rearChangedAt=NAN;
  RearTrack rearTrack;
  double previousTravel = entryTravel, previousTime = 0;
  double bestRange = guidance().range, lastProgress = 0;
  const char *status = "timeout";
  bool arrived = false, rechecked=false, retriedDrive=false;
  timer clock;
  clock.reset();
  // The two short scoring returns end against the guide. Don't chase drift there.
  // The port 6 reverse may creep well past odometry. Give it extra time.
  const double timeLimit=pinReturn ? recovery::shortReturnSeconds :
                         (fromA ? 7.0 : 5.0);
  while (clock.time(seconds) < timeLimit) {
    double now = clock.time(seconds);
    if (!updatePose()) return false;
    aim = guidance();
    // Keep the rollers above the stack until the chassis has backed away.
    if (lowerAfterBacking && entryTravel - pose.travel() >= 4.0) {
      if (!moveLift(exitLiftInches,100)) return false;
      lowerAfterBacking = false;
    }
    // The left beams cross the starting wall at a shallow angle on B.
    // Capture them just after turning, while both are still in range.
    const bool earlyPair=toGoal && lane==walls::Lane::faceB;
    const bool checkLane=laneReset.active() && (earlyPair || now>=0.06) && aim.range>reach+2.5;
    const bool checkWalls=now>=0.06 && aim.range>reach+(beforeFarPin ? 1.0 : 4.0) &&
                          fabs(aim.turn)<6 && !(wallWindow.used[0] && wallWindow.used[1]);
    double ranges[4];
    if (checkLane || checkWalls) {
      readWalls(ranges);
      // Wait until clear of the goal before using the left wall readings.
      if (beforeFarPin && aim.range > 9) ranges[1] = ranges[3] = 0;
      double oldY = pose.state[1];
      bool hadY = wallWindow.used[1];
      if (checkWalls) wallWindow.sample(pose, ranges, beforeFarPin);
      else wallWindow.interrupt();
      // Wait until clear of toggle 2 before using the rear beam for black.
      if (checkLane && toGoal && (lane!=walls::Lane::midfield || pose.travel()-entryTravel>10))
        goal.sample(pose,laneReset,ranges);
      // With neither left beam available on the long trip to black, try
      // the opposite wall. Never mix different walls in one sample group.
      if (checkLane && tapeMove && lane==walls::Lane::midfield && !laneReset.fixes) {
        const bool useRight=!ranges[1] && !ranges[3] && pose.travel()-entryTravel>8;
        if (useRight!=laneReset.opposite) laneReset.count=0;
        laneReset.opposite=useRight;
      }
      if (checkLane) laneReset.sample(pose,ranges);
      // Share the same snapshot. Dedicated lane and port 6 resets take
      // precedence. At the guide keep the strict paired view for pin 3.
      if (beforeFarPin && !hadY && wallWindow.used[1])
        fieldView.printAt(10, 200, "A3: 5+7 Y %+.2f in     ", pose.state[1] - oldY);
      aim = guidance();
    } else wallWindow.interrupt();
    if (!checkLane) laneReset.count=0;
    double remaining = aim.range - reach;
    if (clawIntakeAt >= 0 && !backwards && remaining <= clawIntakeAt) {
      clawIntakeFrom = claw.position(degrees);
      claw.spin(forward, 12, volt);
      clawIntakeAt = -1;
    }
    if (fromA) {
      // Back up until port 6 reads the taught value. Raw mm, no field model,
      // and no change to the odometry estimate. Two of three valid samples.
      const double raw=(checkLane || checkWalls) ? ranges[2] : readMM(backWall);
      const double backed=-(pose.lastTracker-pose.wheelArc-entryTracker);
      const double reading=rearTrack.accept(raw>0 ? raw : INFINITY, backed, -1);
      double filtered=walls::median3(olderGap,lastGap,reading);
      olderGap=lastGap;
      lastGap=reading;
      // A reading stuck at one value while we back up 3 in is frozen, not real.
      if (!isfinite(rearChangedAt) || fabs(filtered-rearHeld)>6) {
        rearHeld=filtered;
        rearChangedAt=backed;
      }
      if (isfinite(filtered) && backed-rearChangedAt>3.0) filtered=INFINITY;
      // Where the taught reading puts the chassis center, so the corrected
      // position can stand in for port 6 when it has no usable reading.
      const auto &m6=walls::mounts[2];
      const double taughtY=walls::endWallY+(-m6.forwardMM+
          walls::calibratedMM(turnGapMM,m6.at200,m6.at400,m6.inset))/walls::mmPerIn;
      const double pastTaught=taughtY-pose.state[1];
      if (pastTaught > taught::maxExtraInches) {
        // Port 6 still says "far" but the position says we're well past
        // the spot: trust the position and turn here, clear of the wall.
        warn(isfinite(filtered) ? "rear disagrees" : "rear unseen");
        status="rear unseen";
        arrived=true;
        break;
      } else if (isfinite(filtered) &&
                 sensorAgrees((filtered-turnGapMM)/walls::mmPerIn,-pastTaught,"port 6 turn spot")) {
        remaining=(filtered-turnGapMM)/walls::mmPerIn;
        rearLive=true;
      } else {
        // No usable reading, or one far from the wheels: stop at the taught
        // spot by position.
        rearLive=false;
        remaining=-pastTaught;
      }
    } else if (rearStopMM>0) {
      // Drive until port 6 (facing the wall behind) reads the taught value.
      // Driving forward the reading grows; reversing it shrinks. Raw mm, so
      // the sensor calibration can't shift the stop.
      const double raw=(checkLane || checkWalls) ? ranges[2] : readMM(backWall);
      const double moved=fabs(pose.lastTracker-pose.wheelArc-entryTracker);
      const double reading=rearTrack.accept(raw>0 ? raw : INFINITY, moved, direction);
      double filtered=walls::median3(olderGap,lastGap,reading);
      olderGap=lastGap;
      lastGap=reading;
      if (!isfinite(rearChangedAt) || fabs(filtered-rearHeld)>6) {
        rearHeld=filtered;
        rearChangedAt=moved;
      }
      if (isfinite(filtered) && moved-rearChangedAt>3.0) filtered=INFINITY;
      if (remaining < -taught::maxExtraInches) {
        // The position says we're well past the spot: stop, whatever port 6 says.
        warn(isfinite(filtered) ? "rear disagrees" : "rear unseen");
        status="rear unseen";
        arrived=true;
        break;
      } else if (isfinite(filtered)) {
        // Port 6 decides the stop only while it agrees with the wheels, so
        // one bad reading can't end the drive early.
        const double sensed=direction*(rearStopMM-filtered)/walls::mmPerIn;
        rearLive=sensorAgrees(sensed,remaining,"port 6 stop");
        if (rearLive) remaining=sensed;
      } else rearLive=false;
      // No usable reading: keep the filtered-position distance.
    } else if (fromA || fromB || toToggle) {
      // Leave space for the full diagonal during the turn to the loader.
      // Port 6 faces the side wall leaving A. Port 4 sees it leaving B.
      const bool useRear=fromA || toToggle;
      const double raw=(checkLane || checkWalls) ? ranges[useRear ? 2 : 0]
                                                : readMM(useRear ? backWall : rightWall);
      const double gap=walls::turnClearance(pose,useRear,raw);
      const double distance=walls::median3(olderGap,lastGap,gap);
      olderGap=lastGap;
      lastGap=gap;
      const double radius=hypot(walls::halfWidth,walls::halfLength)/walls::mmPerIn;

      if (useRear) {
        const double travel=pose.lastTracker-pose.wheelArc-entryTracker;
        const double center=rear.sample(pose,raw,gap,travel);
        // Toggle 2 is a short contact approach. Its roller can be closer
        // than the wall, so a range may shorten that move but never extend it.
        // Either way the range must agree with the wheels.
        rearLive=isfinite(center) && (!toToggle ||
                 (center<=aim.range && aim.range-center<1.5)) &&
                 sensorAgrees(walls::endWallY+center,pose.state[1],"rear range");
        if (rearLive) {
          // The measured distance controls both deceleration and arrival.
          // Keep Y anchored for the next move and for loss of the beam.
          remaining=center-(target.y-walls::endWallY)-reach;
          const double y=walls::endWallY+center;
          if (fabs(y-pose.state[1])>0.15 || rear.fixes==1)
            pose.resetWallAxis(1,y,0.8);
          aim.range=remaining+reach;
        }
      }
      // With the rear beam tracking the wall, brake at 0.4 in of lead.
      // Reserve extra swing space when approaching diagonally from B.
      const bool measuredA=fromA && rearLive;
      const double margin=measuredA ? rearBrakeLead : (tapeMove && fromB ? 0.20 : 0.65);
      const double wanted=target.y-walls::endWallY+margin;
      const double swingFloor=radius+(measuredA ? 1.1 : 1.4);
      // Tape B returns end on odometry at the port 6 spot. Port 4 (flickery
      // through the clear wall) only guards the room needed to swing.
      const double brakeAt=fromB ? swingFloor : fmax(wanted,swingFloor);
      // If the turn point is inside the swing floor, braking at the floor is
      // the planned stop, not an obstacle. Allow for that shortfall.
      // remaining is along the path. On the shallow B diagonal each inch of
      // wall distance is several inches of path, so scale the shortfall.
      const double cutShort=fmax(0,swingFloor-wanted)/fmax(0.25,fabs(sin(pose.state[2])));
      // Port 4 flickers through the clear wall on the B reverse. In tape
      // practice that target is the spot port 6 already proved safe, so a
      // close reading only ends the reverse early; it never stops the run.
      const bool trustSide=!fromB;
      if (!toToggle && distance<=brakeAt) {
        if (trustSide && (distance<radius+0.15 || remaining>4.0+cutShort)) {
          if (rechecked) return fail(fromA ? "rear blocked" : "side blocked");
          if (!confirmClearance(fromA,brakeAt)) return false;
          rechecked=true;
          lastGap=olderGap=INFINITY;
          lastProgress=clock.time(seconds);
          warn("wall cleared");
          continue;
        }
        status="turn clearance";
        arrived=true;
        break;
      }
    }
    const double dt = now - previousTime;
    const double speed = dt > 0.005 ? direction * (pose.travel() - previousTravel) / dt : 0;
    // The guide cannot absorb the last fraction of an inch on tape.
    // Include brake travel and half a control tick at the measured speed.
    // Brake early enough to stop on the mark: half a control tick plus the
    // rolling distance at this speed (was capped at 0.7 in, which assumed an
    // instant stop and let fast entries roll into the loader wall).
    const double tapeLead=fmax(0.15,fmin(4.0,0.15+stoppingDistance(speed)));
    const double stopAt=tapeMove ? tapeLead :
        (rearLive && fromA ? rearBrakeLead : (backwards ? 0.85 : driveToleranceInches));
    if (trimEntry && remaining<5.0) {
      // P5 is behind the front-left corner. Project its wall reading
      // forward using heading. A pair of close readings ends only this
      // drive. The next command backs away along the entry path.
      const double raw=(checkLane || checkWalls) ? ranges[1] : readMM(leftFrontWall);
      const double gap=walls::loaderCornerGap(pose,raw);
      const double filtered=walls::median3(olderGap,lastGap,gap);
      olderGap=lastGap;
      lastGap=gap;
      const double coast=tapeLead*fmax(0,-sin(pose.state[2]));
      const double predicted=pose.state[1]-walls::endWallY+
          (walls::halfLength*sin(pose.state[2])+walls::halfWidth*cos(pose.state[2]))/walls::mmPerIn;
      if (filtered<=0.90+coast || (!isfinite(filtered) && predicted<=0.85+coast)) {
        status="loader clearance";
        arrived=true;
        break;
      }
    }
    // Rolling through: count the point reached within 1.5 in, before the
    // bearing to it can swing round as the robot passes at speed.
    if (remaining <= (rollThrough ? 1.5 : stopAt)) {
      status = "arrived";
      arrived = true;
      break;
    }
    if (aim.range < bestRange - 0.1) {
      bestRange = aim.range;
      lastProgress = now;
    }
    if (now - lastProgress > (pinReturn ? recovery::shortStallSeconds : 0.45)) {
      const double progress=direction*(pose.lastTracker-pose.wheelArc-entryTracker);
      // A brief bind at launch must not cancel a route. Only retry while
      // short of the point. Never push a second time against a seated guide.
      if (!retriedDrive && progress>=-0.1 && progress<0.5 && remaining>2) {
        stopDrive();
        wait(80,msec);
        retriedDrive=true;
        lastProgress=clock.time(seconds);
        logRecovery("drive retry",remaining);
        continue;
      }
      status = "stalled";
      break;
    }
    // Brake if we pass a waypoint instead of steering around to chase it.
    if (fabs(aim.turn) > 55) { status = "off course"; break; }
    // Cruise quickly, then slow down for the last few inches.
    double limit = maxVolts;
    if (fromA) limit=fmin(limit,2.0+fmax(0,remaining-3.0));
    if (scoring) limit = fmin(maxVolts, 2.5 + 1.8 * fmax(0, remaining - 4.0));
    else if (reach > 0) {
      // The straight loader run is about 11 inches. Keep its last
      // five inches at the same low limit, independent of sensor quality.
      // Floor pins: the last 8 in are slow. At 4 in the robot reached real
      // standing pins fast enough to knock them over (IMG_2248).
      const double slowZone = lane==walls::Lane::faceLoader ? 5.0 : 8.0;
      limit = fmin(maxVolts, 2.0 + 1.1 * fmax(0, remaining - slowZone));
    }
    if (pickupSlowAt>=0 && !backwards && remaining<=pickupSlowAt)
      limit=fmin(limit,pickupSlowVolts);
    // Give the right sensor several samples over the first few inches
    // on the shallower B line, before steering toward the release point.
    if (tapeToB) limit=fmin(limit,5.0);
    if (tapeMove) limit=fmin(limit,approachVolts(remaining));
    // The loader wall is right in front of the rollers: keep the old gentle
    // taper there, so a small position error can't roll the robot into it.
    if (tapeMove && intoLoader) limit=fmin(limit,1.35+0.68*fmax(0,remaining-1.5));
    double drive = fmax(0, fmin(limit, driveKP * remaining - driveKD * speed));
    // Only a physical guide can absorb the faster approach.
    if (tapeMove) drive=fmax(drive,intoLoader ? 1.1 : approachFloorVolts);
    else if (scoring) drive = fmax(drive, 2.0);
    // Rolling through: no slow-down, the next move takes over at speed.
    if (rollThrough) drive=limit=maxVolts;
    // Lift still rising: hold short of the goal (14 in, a 2 in margin on the
    // 12 in the lift needs) until it reaches clearance.
    if (liftOnTheWay && remaining<14 && !liftStuck &&
        liftError()*7.0/liftSevenInchesDeg>0.35) {
      drive=0;
      // Waiting for the lift is not a stall: without this the stall check
      // ended the drive after 0.45 s and the pin was released short of the
      // goal (A2 in IMG_2250).
      lastProgress=now;
    }
    if (fromA) {
      // Port 6 reverse: the slow taper must never drop below what actually
      // moves the robot, or it stalls short of the wall and gives up.
      const double floor=remaining>1.0 ? taught::creepVolts : 1.5;
      limit=fmax(limit,floor+0.6);
      drive=fmax(drive,floor);
    }
    if (trimEntry || trimExit) {
      // Follow the angled entry back out to the original turn lane.
      // Keep the chassis away from the wall by pointing the claw in
      // more steeply at the end. The rollers can reach past the corner.
      const double angle=trimEntry ? atan2(pose.state[1]-target.y,
                                          pose.state[0]-target.x+2.0*fmax(0,remaining-1.25))
                                   : atan2(target.y-pose.state[1],fmax(3.0,remaining));
      aim.turn=headingError(180+fmax(-5,fmin(22,angle/PoseEKF::rad)),pose.heading());
    } else if (tapeMove && intoLoader) {
      // Hold ports 5 and 7 at the taught pickup reading. The side wall is on
      // the left, so a positive turn (left) moves the robot toward it.
      const double r5=(checkLane || checkWalls) ? ranges[1] : readMM(leftFrontWall);
      const double r7=(checkLane || checkWalls) ? ranges[3] : readMM(leftMiddleWall);
      const double skew=atan2(r5-r7-taught::squareDiff,walls::spacing)/PoseEKF::rad;
      if (r5>=30 && r5<=700 && r7>=30 && r7<=700 && fabs(skew)<25) {
        // skew > 0: nose angled away from the wall. side > 0: too far away.
        // The side offset comes from the corrected position and the measured
        // pickup line (11 in from the side wall), at the ROLLERS, which sit
        // one claw reach ahead of the center. 5 and 7 keep it square.
        const double side=pose.state[1]+reach*sin(pose.state[2])-target.y;
        const double toward=atan2(side,fmax(4.0,remaining))/PoseEKF::rad;
        // A taught square value that is a few mm off would tilt the whole
        // entry. Keep the 5/7 angle within 4 degrees of the filter's heading.
        const double poseSkew=headingError(180,pose.heading());
        const double square=fmax(poseSkew-4,fmin(poseSkew+4,skew));
        aim.turn=fmax(-18,fmin(18,square+fmax(-15,fmin(15,toward))));
      } else {
        // No usable pair: aim with odometry as before.
        const double offset=pose.state[1]-target.y;
        const double trim=atan2(offset,fmax(reach,aim.range))/PoseEKF::rad;
        aim.turn=headingError(180+fmax(-10,fmin(10,trim)),pose.heading());
      }
    } else {
      aim.turn=laneReset.turnError(pose,remaining,aim.turn,backwards,
                                   laneReset.axis == 0 ? target.x : target.y);
    }
    // While creeping back on port 6, odometry can read past the target.
    // Keep holding 90 degrees there.
    const bool holdSteer = aim.range > 2.0 || fromA;
    double steer = holdSteer ? fmax(-1.5, fmin(1.5, 0.14 * aim.turn)) : 0;
    // Backing the first 4 in off a goal with the lift up: hold almost
    // straight, so the claw slides off a real stack instead of dragging it.
    if (backwards && lowerAfterBacking) steer = fmax(-0.65, fmin(0.65, steer));
    // Keep steering authority when cruising at the voltage limit.
    double volts = direction * fmin(drive, limit - fabs(steer));
    LeftDrive.spin(forward, volts - steer, volt);
    RightDrive.spin(forward, volts + steer, volt);
    previousTime = now;
    previousTravel = pose.travel();
    wait(20, msec);
  }
  if (!(rollThrough && arrived)) {
    stopDrive();
    if (tapeMove && backwards) wait(140,msec);
  }
  if (!updatePose()) return false;
  if (lowerAfterBacking) {
    // The move ended before the tracking wheel measured 4 in of reverse.
    // Finish those inches straight and slowly so the claw is off the stack,
    // then lower.
    warn("stack clearance");
    if (!finishGoalExit(entryTravel) || !moveLift(exitLiftInches,100)) return false;
  }
  if (!arrived) {
    aim=guidance();
    const double traveled=direction*(pose.lastTracker-pose.wheelArc-entryTracker);
    const double lateral=intoLoader ? pose.state[1]-target.y : 0;
    const char *accepted=nearArrival(aim,reach,scoring,backwards,traveled,lateral);
    if (accepted) {
      logRecovery(accepted,aim.range-reach);
      status=accepted;
      arrived=true;
    } else {
      printf("DRIVE_MISS,%d,%s,%.2f,%.1f,%.2f\n",leg,status,aim.range-reach,aim.turn,traveled);
    }
  }
  if (rearStopMM>0 && !fromA) {
    const double now6=readMM(backWall);
    printf("REAR_STOP,%d,%s,%.0f,%.0f\n",leg,status,now6,rearStopMM);
    fieldView.printAt(10,150,true,"P6 %.0f mm (want %.0f)          ",now6,rearStopMM);
    if (rearLive && arrived) {
      // Port 6 measures where the robot really is along the wall behind it,
      // whatever the tracking wheel thinks. Put the position there (and
      // re-center the wall filter), so the next turn and drive start from
      // the right spot. If it slid past (or short of) the taught reading
      // while braking, the reading after the stop says by how much.
      const double beam=pose.state[2]+3.141592653589793;
      // Five readings while stopped; use the middle one, and only if they
      // agree. One glitched reading must not move the whole opening.
      double reads[5];
      for (int n=0;n<5;++n) { wait(20,msec); reads[n]=readMM(backWall); }
      for (int i=1;i<5;++i)       // Sort the five (no <algorithm> on the V5 build).
        for (int j=i;j>0 && reads[j-1]>reads[j];--j) { const double t=reads[j]; reads[j]=reads[j-1]; reads[j-1]=t; }
      const double settled=reads[2];
      const bool steady=reads[1]>0 && reads[3]-reads[1]<=25;
      const double past=(steady && fabs(settled-rearStopMM)<150) ? (settled-rearStopMM)/walls::mmPerIn : 0;
      const double cx=target.x-direction*reach*cos(pose.state[2])+past*cos(pose.state[2]);
      const double cy=target.y-direction*reach*sin(pose.state[2])+past*sin(pose.state[2]);
      printf("REAR_RESET,%d,%.2f\n",leg,past);
      const bool alongX=fabs(cos(beam))>0.94, alongY=fabs(sin(beam))>0.94;
      // Only move the position if port 6 agrees with the wheels.
      if ((alongX || alongY) &&
          sensorAgrees(alongX ? cx : cy, pose.state[alongX ? 0 : 1], "port 6 reset")) {
        pose.resetWallAxis(alongX ? 0 : 1, alongX ? cx : cy, 0.5);
        fieldMcl.init(pose.state[0],pose.state[1],pose.state[2],1.0,2*PoseEKF::rad);
      }
    }
  }
  if (fromA) {
    // Remember where port 6 actually stopped us, in odometry terms.
    if (rearLive && arrived) laneOffsetY=pose.state[1]-target.y;
    const double now6=readMM(backWall);
    printf("REAR_TAUGHT,%d,%s,%.0f,%.0f,%.2f\n",leg,status,now6,turnGapMM,laneOffsetY);
    fieldView.printAt(10,150,true,"P6 %.0f mm (want %.0f) lane %+.1f in   ",
                         now6,turnGapMM,laneOffsetY);
  }
  if (fromA) {
    if (rearLive && arrived) ++rearStops;
    const double center=pose.state[1]-walls::endWallY;
    printf("REAR,%d,%s,%d,%.2f,%.2f\n",leg,rearLive ? "P6" : "tracker",rear.fixes,
           center,target.y-walls::endWallY);
    fieldView.printAt(10,200,true,"Rear %s %.2f in  P6 %d/2     ",
                         rearLive ? "P6" : "trk",center-walls::halfLength/walls::mmPerIn,rearStops);
  }
  if (lane!=walls::Lane::none) {
    printf("LANE,%d,%d,%.0f,%u,%d,%.2f,%.2f\n",leg,backwards,laneReset.heading,
           laneReset.sources(),laneReset.fixes,laneReset.correction,laneReset.yawChange);
    if (arrived && lane==walls::Lane::faceLoader && !backwards && laneReset.fixes)
      ++loaderResets;
  }
  if (toGoal) {
    const unsigned ports=goal.sources | laneReset.sources();
    if (ports&4) ++goalRear;
    if ((ports&0xA)==0xA) ++goalLeft;
    printf("GOAL,%d,%u,%d,%.2f,%.2f\n",leg,ports,goal.fixes,goal.correction,goal.yawChange);
    fieldView.printAt(10,150,true,"Goals P6 %d/6  P5+7 %d/6    ",goalRear,goalLeft);
  }
  reportPose(status,wallWindow.sources | laneReset.sources() | goal.sources | (rear.fixes ? 4u : 0u));
  fieldView.printAt(10, 50, true, "%s  X %.1f Y %.1f H %.1f     ", status,
                       pose.state[0], pose.state[1], headingError(pose.heading(), 0));
  if (!arrived) {
    // A passing bearing or a short pickup ends only this drive. Recompute
    // the next bearing from the actual stop. Don't mistake spinning drive
    // wheels for a chassis that moved, or turn across a blocked loader lane.
    const double progress=direction*(pose.lastTracker-pose.wheelArc-entryTracker);
    // On the port 6 reverse odometry isn't the judge of where we are, so
    // only real lack of movement counts as blocked there.
    const bool taughtReverse=fromA;
    if (progress<0.5 || (((fromA && !taughtReverse) || fromB) && aim.range>4)) {
      // Two drives in a row that barely move mean the drive itself is stuck
      // (a hardware fault): stop rather than wander for the rest of the run.
      if (progress<0.5 && ++blockedDrives>=2) return fail("drive stalled");
      return motionProblem("drive blocked");
    }
    warn(status);
  }
  if (arrived) blockedDrives = 0;
  return arrived;
}

// The guide can pivot the omni chassis sideways without rolling the forward
// tracker. Re-anchor X from three stable wall pairs at the end of the orbit.
// Keep the usual, tighter lane gates once the robot starts backing away.
void resetOrbitX(const double samples[3]) {
  const double x=walls::median3(samples[0],samples[1],samples[2]);
  for (int i=0;i<3;++i) if (fabs(samples[i]-x)>0.4) return;
  const double shift=x-pose.state[0];
  if (fabs(shift)<0.5 || fabs(shift)>4) return;
  pose.resetWallAxis(0,x,0.9);
  printf("ORBIT_X,%.2f,%.2f\n",x,shift);
}

// If the turn binds partway through, brake and recheck the wall at rest.
// Three consistent readings must show real rotation toward parallel before
// we can finish the alignment clear of the guide.
bool checkPartialOrbit(double initialError, double turned) {
  if (fabs(turned)<3 || turned*initialError<=0) return false;
  double errors[5], wallX[3];
  int n=0;
  for (int i=0; i<15; ++i) {
    wait(20,msec);
    if (!updatePose()) return false;
    if (i<3) continue;
    double error;
    if (!walls::orbitError(pose,readMM(leftFrontWall),readMM(leftMiddleWall),error,&wallX[n%3]))
      continue;
    // Use a stationary median. A missed reading contributes no vote.
    int j=n++;
    while (j && errors[j-1]>error) {
      errors[j]=errors[j-1];
      --j;
    }
    errors[j]=error;
    if (n<5) continue;
    if (errors[3]-errors[1]>3) return false;
    const double median=errors[2];
    const double progress=(initialError-median)*copysign(1.0,initialError);
    if (progress<3 || (median*initialError<0 && fabs(median)>5)) return false;
    // A straight 4-inch exit must stay within 1.25 inches of the lane
    // direction. Finish turning only once the stack is clear.
    if (4*fabs(sin(median*PoseEKF::rad))>1.25) return false;
    const double innovation=headingError(90-median,pose.heading());
    if (fabs(innovation)>20) return false;
    // A slipping drive encoder cannot measure rotation about the guide.
    // Preserve the unwrapped heading and leave position and travel unchanged.
    pose.resetWallAxis(2,pose.state[2]+innovation*PoseEKF::rad,4*PoseEKF::rad);
    resetOrbitX(wallX);
    return true;
  }
  return false;
}

// Establish the direction while braked. A slipping drive encoder can put
// the predicted heading on the wrong side of parallel. Use the median of
// five consistent wall measurements that pass the range and heading gates.
bool measureOrbitStart() {
  double errors[5];
  int count=0;
  for (int i=0; i<9 && count<5; ++i) {
    if (i) wait(20,msec);
    if (!updatePose()) return false;
    double e;
    if (!walls::orbitError(pose,readMM(leftFrontWall),readMM(leftMiddleWall),e)) continue;
    int j=count++;
    while (j && errors[j-1]>e) { errors[j]=errors[j-1]; --j; }
    errors[j]=e;
  }
  if (count==5 && errors[3]-errors[1]<=3) {
    const double change=headingError(90-errors[2],pose.heading());
    pose.resetWallAxis(2,pose.state[2]+change*PoseEKF::rad,3*PoseEKF::rad);
    printf("ORBIT_START,%.1f,%.1f\n",errors[2],change);
  }
  return true;
}

// Pivot clear of A until parallel with the shared start/loader wall.
// Positive error turns left, negative turns right, zero needs no orbit.
bool alignAtGoal(bool mirrored = false) {
  if (fault) return false;
  stopDrive();
  // On the left opening ports 5 and 7 face away from the starting wall.
  // Use the tracked heading there, without the right opening's wall resets.
  const double targetHeading = mirrored ? -90.0 : 90.0;
  if (!mirrored && !measureOrbitStart()) return false;
  const double start = pose.heading();
  const double initialError = headingError(targetHeading,start);
  const double maxTurn = fmin(40.0,fmax(28.0,fabs(initialError)+6.0));
  bool wallMode = !mirrored && leftFrontWall.installed() && leftMiddleWall.installed();
  const char *status = "timeout";
  bool unsafe = false;
  double firstWallError = NAN, breakaway = 0;
  double previousHeading=start, coastUntil=0;
  double samples[3] = {}, wallX[3] = {};
  double lastReliable = 0, lastAgreement = 0, peakTurn = 0;
  double progressAt = start, poweredStill = 0, lastTick = 0, nextDisplay = 0;
  int turnDirection = 0;
  int good = 0, settled = 0;
  bool commanded = false, driving = false, conflict = false;
  reportPose("orbit start");
  timer clock;
  clock.reset();
  while (clock.time(msec) < 1800) {
    if (!updatePose()) return false;
    const double now = clock.time(msec);
    // Count only time with power applied. A bad wall sample brakes the
    // motors, but cannot erase accumulated time pushing against friction.
    const double rate=(pose.heading()-previousHeading)/fmax(1.0,now-lastTick);
    previousHeading=pose.heading();
    if (driving) poweredStill+=now-lastTick;
    lastTick=now;
    if (fabs(pose.heading()-progressAt)>=0.6) {
      progressAt=pose.heading();
      poweredStill=0;
    }
    const double moved = pose.heading()-start;
    const double encoderError = headingError(targetHeading,pose.heading());
    double error = encoderError;
    if (now>=nextDisplay) {
      fieldView.printAt(10,125,true,"SK6 turn %s  %.1f / %.1f deg    ",
                           wallMode ? "5+7" : "enc",moved,initialError);
      nextDisplay = now+150;
    }
    if (fabs(initialError)>45 || fabs(encoderError)>45) {
      status="heading"; unsafe=true; break;
    }
    if (fabs(moved)>=maxTurn) { status="limit"; break; }
    if (fabs(initialError)>6 && moved*copysign(1.0,initialError)<-3) {
      status="reversed"; unsafe=true;
      break;
    }
    if (wallMode) {
      double observed;
      const bool visible = walls::orbitError(pose,readMM(leftFrontWall),
                                             readMM(leftMiddleWall),observed,&wallX[good%3]);
      if (!visible || fabs(observed-encoderError)>12) {
        stopDrive();
        driving=false;
        good=settled=0;
        if (visible) conflict=true;
        if (now-lastReliable>=240) {
          // Never keep turning on stale range data. After braking, permit
          // a bounded encoder finish only if the two sources agreed.
          if (commanded && (conflict || lastAgreement>8)) {
            status="disagree";
            break;
          }
          wallMode=false;
          reportPose("orbit enc");
        }
        wait(20,msec);
        continue;
      }
      samples[good++%3]=observed;
      if (good<3) { wait(20,msec); continue; }
      lastReliable=now;
      lastAgreement=fabs(observed-encoderError);
      conflict=false;
      error=walls::median3(samples[0],samples[1],samples[2]);
      if (!commanded) firstWallError=error;
    }

    // The paired median lags by one sample and the chassis keeps rotating
    // briefly after braking. Coast to the target before reversing torque.
    if (driving && rate*error>0 && fabs(error)<=fmin(7.0,1.0+55*fabs(rate)))
      coastUntil=now+80;
    if (now<coastUntil) {
      stopDrive();
      driving=false;
      settled=0;
      wait(20,msec);
      continue;
    }
    if (fabs(error)<=2.0) {
      stopDrive();
      driving=false;
      breakaway=poweredStill=0;
      if (++settled>=5) {
        status=wallMode ? "parallel" : "estimated";
        if (wallMode) {
          double innovation=headingError(targetHeading-error,pose.heading())*PoseEKF::rad;
          pose.resetWallAxis(2,pose.state[2]+innovation,3*PoseEKF::rad);
          resetOrbitX(wallX);
        }
        break;
      }
    } else {
      settled=0;
      const int direction=error<0 ? -1 : 1;
      if (direction!=turnDirection) {
        turnDirection=direction;
        breakaway=poweredStill=0;
      }
      if (poweredStill>=440) { status="stuck"; break; }
      // Maintain torque under load instead of dropping it after a small twitch.
      // Release it at the target or a reversal. Never exceed the existing 3.2 V limit.
      if (poweredStill>=220) breakaway=3.2;
      else if (poweredStill>=100) breakaway=fmax(breakaway,2.5);
      const double power=fmax(breakaway,fmin(2.5,1.0+0.13*fabs(error)));
      const double turn=copysign(power,error);
      // Only a physical guide can anchor the orbit. On tape pivot in place.
      const double seat=0;
      peakTurn=fmax(peakTurn,power);
      LeftDrive.spin(forward,seat-turn,volt);
      RightDrive.spin(forward,seat+turn,volt);
      commanded=driving=true;
    }
    wait(20,msec);
  }
  stopDrive();
  if (!updatePose()) return false;
  const double turned=pose.heading()-start;
  bool partial=false;
  if (!unsafe && settled<5) {
    partial=isfinite(firstWallError) && checkPartialOrbit(firstWallError,turned);
    if (partial) status="clear first";
    else unsafe=true;
  }
  const double finalError=headingError(targetHeading,pose.heading());
  reportPose(status,partial || (wallMode && settled>=5) ? 0xA : 0);
  printf("ORBIT,%.2f,%s,%.1f,%.1f,%.1f,%.1f\n",autonClock.time(seconds),status,
         initialError,turned,finalError,peakTurn);
  fieldView.printAt(10,125,true,"SK6 %s %.1f deg err %.1f %.1fV   ",
                       status,turned,finalError,peakTurn);
  // Tape: no guide to protect, so a failed square-up warns and the next
  // moves carry on with the filtered heading. Real goals still stop.
  if (unsafe || (!partial && fabs(finalError)>12)) return motionProblem("orbit");
  return true;
}

// Keep the original search budget. Stop on the first flash of team color, then
// verify with the drivetrain braked. A flash during rotation is insufficient.
bool setTeamToggle(int station) {
  if (fault) return false;
  const auto wanted=matchtoggle::target(teamColor);
  if (wanted==matchtoggle::Color::unknown) {
    toggle.stop(hold);
    warn("check teamColor");
    return false;
  }
  timer clock;
  clock.reset();
  double matchSince = -1;
  const double start = toggle.position(degrees);
  const char *status = "timeout";
  bool confirmed = false, retry = false;
  while (clock.time(msec) < 2200) {
    if (!monitorLift()) { status = "lift fault"; break; }
    if (!toggle.installed()) { status = "motor missing"; break; }
    if (!toggleSensor.installed()) { status = "optical missing"; break; }
    const double now = clock.time(msec);
    if (readToggleColor(toggleSensor)==wanted) {
      stopDrive();
      toggle.stop(brake);
      if (matchSince < 0) matchSince = now;
      if (now - matchSince >= 120) {
        status = teamColor.c_str();
        confirmed = true;
        break;
      }
    } else {
      matchSince = -1;
      // Pause and reseat once, then search more slowly to reduce overshoot.
      // Both attempts share the same 2.2 s limit, including verification.
      if (now >= 1000 && now < 1100) {
        stopDrive();
        toggle.stop(brake);
      } else {
        retry = now >= 1100;
        toggle.spin(reverse, retry ? toggleVolts()/2 : toggleVolts(), volt);
        if (now < 400 || (retry && now < 1300)) {
          LeftDrive.spin(reverse, 1.1, volt);
          RightDrive.spin(reverse, 1.1, volt);
        } else stopDrive();
      }
    }
    wait(20, msec);
  }
  toggle.stop(hold);
  stopDrive();
  printf("TOGGLE,%.2f,%d,%s,%d,%.0f\n", autonClock.time(seconds), station, status,
         retry ? 2 : 1, fabs(toggle.position(degrees)-start));
  fieldView.printAt(10, 175, true, "Toggle %d: %s  try %d      ",
                       station, status, retry ? 2 : 1);
  return confirmed;
}

// Log release attempts separately from the optical checks. Roller rotation
// can detect a jam, but there is no sensor inside the claw to prove a capture.
constexpr double openClawVolts = 6;

bool releasePin(Placement pin, int reverseMs) {
  const LiftHeights heights = pin.lift;
  const bool preload = pin.goal==firstRed && pin.level==1;
  if (!claw.installed()) return fail("claw motor");
  if (!moveLift(heights.release, preload ? 65 : 72)) return false;
  // Keep enough stationary samples for yaw. Wait for the measured release
  // height on both lift motors instead of padding every placement equally.
  if (!settleAtStop(220) || !waitForLift(heights.release)) return false;
  Lift.stop(hold);
  if (!updatePose()) return false;
  const Guidance aim = guide(pose, pin.center);
  // A bad pose after lowering must not leave the preload blocking pickup 1.
  // Keep it if the tracker also reported a blocked approach. Later placements
  // (including B1) still require alignment.
  if (!canSeat(aim)) {
    // With the claw at the stack, keeping the pin is worse than an imperfect
    // release: backing away with it in the claw drags the stack over. So
    // release whenever the claw is at the goal (within 10.5 in of its
    // center, about claw reach + 2.5 in) and roughly facing it. Only a robot
    // clearly short of the goal keeps the pin.
    const bool atGoal = aim.range<=10.5 && fabs(aim.turn)<=45;
    if (atGoal) warn("off line, releasing");
    else if (!preload || blockedDrives>0) { warn("skip release"); return false; }
    else warn("preload off line");
  }
  if (pin.goal==firstRed && pin.level==3) fieldView.printAt(10,125,true,"SK6 A3 release                   ");
  const double before = claw.position(degrees);
  // Same reverse command as driver L2, for every goal. Finish ejecting before
  // backing up.
  claw.spin(reverse, 100, pct);
  wait(reverseMs, msec);
  // Then keep the claw open (gently reversing) while backing away from every
  // goal, so braked rollers can't grip the released pin and pull the stack.
  // The next pickup (or the end of the run) sets the claw again.
  claw.spin(reverse, openClawVolts, volt);
  if (!claw.installed()) return fail("claw motor");
  const double reverseDegrees = before - claw.position(degrees);
  if (preload) fieldView.printAt(350,100,"A1rev %.0fdeg",reverseDegrees);
  const double rotation = preload ? reverseDegrees : fabs(reverseDegrees);
  // Two releases in a row that barely turn the claw = jammed claw.
  if (!isfinite(rotation) || rotation < 15) {
    if (++clawStalls >= 2) return fail("claw stalled");
    return motionProblem("claw stalled");
  }
  clawStalls = 0;
  ++released.count[pin.goal];
  ++released.total;
  printf("RELEASE,%.2f,%d,%d,%.1f,%.1f,%.0f\n",autonClock.time(seconds),
         int(pin.goal)+1,pin.level,liftLeft.position(degrees),liftRight.position(degrees),rotation);
  fieldView.printAt(10, 175, true, "Releases A%d B%d Black%d       ",
                       released.count[firstRed],released.count[secondRed],released.count[neutralGoal]);
  return true;
}

// openFirst: drive in with the claw spinning in reverse (open) and switch to
// intake openLeadIn inches before the claw reaches the pin, so reversing
// rollers never push it away. openLeadIn counts from the stop point, so a
// caller that drives "extra" inches past the pin adds that extra to it.
bool collectPin(Point target, double volts, double reach, int dwellMs = 0,
                walls::Lane lane = walls::Lane::none, Approach approach=Approach::normal,
                double openLeadIn = -1) {
  if (fault) return false;
  if (!claw.installed()) return fail("claw motor");
  double before = claw.position(degrees);
  const bool openFirst = openLeadIn >= 0;
  if (openFirst) {
    claw.spin(reverse, openClawVolts, volt);
    clawIntakeAt = openLeadIn;
    clawIntakeFrom = NAN;
  } else claw.spin(forward, 12, volt);
  const bool reached=moveToXY(target, volts, reach, false, 0, false, lane, approach);
  if (openFirst) {
    // Arrived without passing the switch point (already close, or stopped
    // early): switch now. Measure the intake from the switch, not the start.
    if (clawIntakeAt >= 0) {
      clawIntakeFrom = claw.position(degrees);
      claw.spin(forward, 12, volt);
    }
    clawIntakeAt = -1;
    before = clawIntakeFrom;
  }
  if (fault) return false;
  if (dwellMs && !settleAtStop(dwellMs)) return false;
  // Keep the claw intaking all the way to the goal: no stop, no reverse,
  // until releasePin spins it out at the goal.
  const double rotation = fabs(claw.position(degrees)-before);
  if (!claw.installed()) return fail("claw motor");
  // One short intake can be a fluke (a pin seated early); two in a row means
  // the motor is jammed, which is a hardware fault: stop the run.
  if (!isfinite(rotation) || rotation < 15) {
    if (++intakeStalls >= 2) return fail("intake stalled");
    return motionProblem("intake stalled");
  }
  intakeStalls = 0;
  printf("INTAKE,%.2f,%d,%.0f\n",autonClock.time(seconds),placements+1,rotation);
  return reached;
}

// Each placement has an explicit goal and level, independent of earlier misses.
void scorePin(Placement pin, int reverseMs) {
  if (fault) return;
  ++placements;
  // Stop on the mark and release with the brakes on. No push against the
  // goal, so the same moves work with or without physical goals.
  if (!releasePin(pin, reverseMs)) return;
  if (pin.goal==firstRed && pin.level<=3) {
    const int x=10+(pin.level-1)*110;
    fieldView.printAt(x,100,"A%d %.2fs  ",pin.level,autonClock.time(seconds));
  }
}

void endAuton(brainmap::Selection run) {
  if (!fault) fieldView.publish(pose,fieldMcl.map);
  skillsRunning = false;
  const bool loaderPractice = run.loaderOnly();
  const bool finished = !fault && released.complete();
  // Short openings finish at or just clear of A and skip the second toggle.
  const bool togglesOK = (loaderPractice || firstToggle) && (run.openingOnly() || lastToggle);
  const char *result = run.preloadOnly() ? "Preload" : run.openingOnly() ? "Opening" :
                       loaderPractice ? "Cycle" : "Route";
  char confirmed[24];
  snprintf(confirmed,sizeof(confirmed),"%s+%s",run.openingOnly() ? result : loaderPractice ? "cycle" : "route",teamColor.c_str());
  const char *event=confirmed;
  if (!finished) {
    result="CHECK pins";
    event="check pins";
  } else if (!togglesOK) {
    result="CHECK toggles";
    event="check toggles";
  }
  stopDrive();
  claw.stop(finished ? brake : hold);
  Lift.stop(hold);
  toggle.stop(hold);
  double elapsed = autonClock.time(seconds);
  reportPose(fault ? fault : event);
  fieldView.printAt(365,150,true,"Wall %d/6",loaderResets);
  fieldView.printAt(300,200,true,"MCL %d/%d    ",mclFixes,mclUpdates);
  fieldView.printAt(10,175,true,"A%d B%d Black%d | T1 %s T2 %s     ",
      released.count[firstRed],released.count[secondRed],released.count[neutralGoal],
      loaderPractice ? "skip" : (firstToggle ? teamColor.c_str() : "?"),
      run.openingOnly() ? "skip" : (lastToggle ? teamColor.c_str() : "?"));
  if (!fault) {
    printf("FINISH,%.2f,%d,%d,%d\n",elapsed,leg,released.total,warnings);
    controllerNote(1,"DONE",result);
    fieldView.printAt(10,225,true,"Releases %d/%d  Warnings %d     ",released.total,released.expectedReleases,warnings);
    fieldView.printAt(10,75,true,"%s %.2fs  margin %+.2fs     ",
                         result,elapsed,60-elapsed);
  } else {
    printf("STOP,%.2f,%d,%s,%s\n",elapsed,leg,activeStep,fault);
    fieldView.printAt(10,75,true,"STOP %d %s  %.2fs        ",leg,fault,elapsed);
  }
}

// Keep the current pickup or score visible if a motion ends early.
void showStep(const char *name) {
  if (fault) return;
  activeStep=name;
  fieldView.printAt(10,225,true,"%-31s", name);
  printf("STEP,%.2f,%s\n",autonClock.time(seconds),name);
}

bool turnToPoint(Point goal) {
  if (!updatePose()) return false;
  return turnPID(guide(pose,goal).turn, true);
}

// Leaving the loader, B is almost straight behind the robot, so the
// "shorter" side can flip either way. Always swing right (clockwise from
// above). Small corrections under 90 degrees still go the short way.
bool turnRightTo(Point goal) {
  if (!updatePose()) return false;
  double turn=guide(pose,goal).turn;
  if (turn>90) turn-=360;
  return turnPID(turn, true);
}

// Drive while turning without asking either side for more than 12 V: keep
// the full turn and give up drive instead, so the steering is never lost.
void spinArc(double drive, double turn) {
  turn = fmax(-12.0, fmin(12.0, turn));
  const double room = 12.0 - fabs(turn);
  drive = fmax(-room, fmin(room, drive));
  LeftDrive.spin(forward, drive-turn, volt);
  RightDrive.spin(forward, drive+turn, volt);
}

// Turn while driving, for the trip from the loader to B. The robot arrives
// still rolling backwards out of the loader; it swings right at up to 6 V
// and starts driving toward the goal as soon as it points within 70 degrees,
// with forward power growing as the heading closes. It hands over to the
// normal goal approach (same sensors and stop) once it points within 12
// degrees and the lift has reached clearance. Never drives forward toward
// the goal before the lift is up.
bool curveTowards(Point goal, double maxVolts) {
  if (fault) return false;
  timer clock;
  clock.reset();
  if (!updatePose()) return false;
  double previousHeading=pose.heading(), previousTime=0;
  while (clock.time(seconds) < 3.0) {
    if (!updatePose()) return false;
    const double now=clock.time(seconds);
    const double rate=now>previousTime ? (pose.heading()-previousHeading)/(now-previousTime) : 0;
    previousHeading=pose.heading();
    previousTime=now;
    double err=guide(pose,goal).turn;
    if (err>90) err-=360;              // Always swing right, as turnRightTo does.
    const bool liftReady=liftError()*7.0/liftSevenInchesDeg<=0.35;
    if (fabs(err)<12 && liftReady) return true;
    const double angle=fmin(90.0,fabs(err)*90.0/70.0)*PoseEKF::rad;
    const double fade=liftReady ? pow(fmax(0.0,cos(angle)),2) : 0;
    const double turn=fmax(-turnMaxVolts,fmin(turnMaxVolts,turnKP*err-turnKD*rate));
    // Arrive at the hand-over slow enough to stop where the approach wants.
    const double toGoal=hypot(goal.x-pose.state[0],goal.y-pose.state[1])-8.0;
    const double drive=fmin(maxVolts*fade,approachVolts(toGoal));
    spinArc(drive, turn);
    wait(10,msec);
  }
  return motionProblem("curve to goal");
}

// Boomerang move to a pose. The robot chases a "carrot" point set back from
// the goal along the final heading by `lead` x the remaining distance, so it
// curves in and arrives pointing the right way. `object` is the pin or goal;
// the rollers stop on it, one `reach` ahead of the center. Turns at most 4 V
// while driving, and never drives the last 14 in toward a goal before the
// lift is at clearance. Ends once within 6 in and past the goal along the
// final heading; a miss of more than 2.5 in is logged and the route goes on.
bool moveToPose(Point object, double headingDeg, double lead, double maxVolts,
                double reach=0, double clearanceHeight=0) {
  if (fault) return false;
  ++leg;
  const double th=headingDeg*PoseEKF::rad, c=cos(th), s=sin(th);
  const Point goal{object.x-reach*c, object.y-reach*s};
  timer clock;
  clock.reset();
  if (!updatePose()) return false;
  double prevH=pose.heading(), prevT=0, prevTravel=pose.travel();
  const char *status="timeout";
  bool arrived=false;
  while (clock.time(seconds)<6.0) {
    if (!updatePose()) return false;
    const double now=clock.time(seconds), dt=now-prevT;
    const double rate=dt>0 ? (pose.heading()-prevH)/dt : 0;
    const double speed=dt>0.005 ? (pose.travel()-prevTravel)/dt : 0;
    prevH=pose.heading(); prevT=now; prevTravel=pose.travel();
    const double dx=goal.x-pose.state[0], dy=goal.y-pose.state[1];
    const double d=hypot(dx,dy), along=dx*c+dy*s;
    const double leadIn=fmax(0.15,fmin(4.0,0.15+stoppingDistance(fmax(0,speed))));
    if (d<=6 && along<=leadIn) {
      arrived=d<2.5;
      status=arrived ? "arrived" : "pose miss";
      break;
    }
    const Point carrot=d>6 ? Point{goal.x-lead*d*c, goal.y-lead*d*s}
                           : Point{goal.x+6*c, goal.y+6*s};
    const double err=guide(pose,carrot).turn;
    const bool liftReady=!clearanceHeight || liftError()*7.0/liftSevenInchesDeg<=0.35;
    const double remaining=d>6 ? d : along;
    double limit=fmin(maxVolts,approachVolts(remaining));
    if (clearanceHeight) limit=fmin(limit,2.5+1.8*fmax(0,remaining-4));
    double drive=fmax(approachFloorVolts,fmin(limit,1.25*remaining-0.1*speed));
    const double angle=fmin(90.0,fabs(err)*90.0/60.0)*PoseEKF::rad;
    drive*=pow(fmax(0.0,cos(angle)),2);
    if (!liftReady && d<14) drive=0;
    const double turn=fmax(-4.0,fmin(4.0,turnKP*err-turnKD*rate));
    spinArc(drive, turn);
    wait(10,msec);
  }
  stopDrive();
  wait(60,msec);
  if (!updatePose()) return false;
  reportPose(status);
  if (!arrived) warn(status);
  return arrived;
}

// Turn while driving onto a straight line, for the trip from B back to the
// loader. Aims at a point 12 in ahead along the line (from -> to), turning
// LEFT at up to 6 V, and adds forward power as the heading closes. Hands
// over to the normal loader entry once it points within 12 degrees of that
// lookahead point, roughly along the line, and the lift is down.
bool curveOntoLine(Point from, Point to, double maxVolts) {
  if (fault) return false;
  const double lu=to.x-from.x, lv=to.y-from.y, len=hypot(lu,lv);
  if (!(len>1)) return true;
  const double eu=lu/len, ev=lv/len;
  const double lineHeading=atan2(ev,eu)/PoseEKF::rad;
  timer clock;
  clock.reset();
  if (!updatePose()) return false;
  double previousHeading=pose.heading(), previousTime=0;
  while (clock.time(seconds) < 3.0) {
    if (!updatePose()) return false;
    const double now=clock.time(seconds);
    const double rate=now>previousTime ? (pose.heading()-previousHeading)/(now-previousTime) : 0;
    previousHeading=pose.heading();
    previousTime=now;
    const double along=(pose.state[0]-from.x)*eu+(pose.state[1]-from.y)*ev;
    const double ahead=fmin(len,fmax(0.0,along)+12);
    const Point look{from.x+eu*ahead, from.y+ev*ahead};
    double err=guide(pose,look).turn;
    if (err<-90) err+=360;             // Always swing left from B toward the loader.
    const bool liftReady=liftError()*7.0/liftSevenInchesDeg<=0.35;
    if (fabs(err)<12 && fabs(headingError(lineHeading,pose.heading()))<25 && liftReady)
      return true;
    const double angle=fmin(90.0,fabs(err)*90.0/70.0)*PoseEKF::rad;
    const double fade=liftReady ? pow(fmax(0.0,cos(angle)),2) : 0;
    const double turn=fmax(-turnMaxVolts,fmin(turnMaxVolts,turnKP*err-turnKD*rate));
    // Slow down as the loader gets close, so the entry can still stop on
    // the mark with realistic braking instead of rolling into the wall.
    const double toEnd=hypot(to.x-pose.state[0],to.y-pose.state[1])-8.0;
    const double drive=fmin(maxVolts*fade,approachVolts(toEnd));
    spinArc(drive, turn);
    wait(10,msec);
  }
  return motionProblem("curve to loader");
}

// The route itself is in autonomous() just below these helpers.
// Read the selector and measure the field once. Each run uses its own marks.
namespace skills {
using walls::Lane;

Point offset(Point mark, Point inches) {
  return {mark.x + inches.x, mark.y + inches.y};
}

// Keep the last step available to the controller even after a helper returns.
void numberedStep(const char *format, int pin, int number) {
  if (fault) return;
  static char text[40];
  snprintf(text, sizeof(text), format, pin, number);
  showStep(text);
}

constexpr double clawReach = 8.0;
#ifndef GOAL_DEPTH
#define GOAL_DEPTH 2.0
#endif
constexpr double goalReach = clawReach - GOAL_DEPTH;

struct Run {
  const brainmap::Selection choice;
  const double side;
  double seam1, seam2, tile;
  Point goalA, goalB, loader, center, corner, curveStart;

  explicit Run(brainmap::Selection selected)
      : choice(selected), side(selected.mirrored() ? -1.0 : 1.0) {
    fieldView.showMap();
    fieldView.clearPose();
    autonClock.reset();
    fault = nullptr;
    warnings = 0;
    setFieldMarks(measureField(choice));
    resetCounters();
  }

  // Shared field marks. Pickup and score adjustments never move these bases.
  void setFieldMarks(double fieldW) {
    const double between = fmax(0.0, fmin(1.0, (144.0-fieldW)/(144.0-140.41)));
    auto mark = [between](double practice, double competition) {
      return practice + (competition-practice)*between;
    };
    seam1 = mark(24.0, 23.11);
    seam2 = mark(48.0, 46.66);
    tile = seam2 - seam1;
    goalA = {walls::toggleWallX + seam1, side*(walls::endWallY + seam2)};
    goalB = {walls::toggleWallX + seam2, walls::endWallY + seam1};
    loader = {walls::toggleWallX + 3.74, walls::endWallY + mark(11.0, 11.44)};
    center = {walls::toggleWallX + fieldW/2, walls::endWallY + fieldW/2};
    corner = turnAtGap(taught::rearAtTurn);
    const double toB = hypot(goalB.x-corner.x, goalB.y-corner.y);
    curveStart = {corner.x + 12*(goalB.x-corner.x)/toB,
                  corner.y + 12*(goalB.y-corner.y)/toB};
  }

  // Convert the port 6 stop distance to a point in the same frame as odometry.
  Point turnAtGap(double gapMM) const {
    const auto &m6 = walls::mounts[2];
    const double y = walls::endWallY + (-m6.forwardMM +
        walls::calibratedMM(gapMM, m6.at200, m6.at400, m6.inset))/walls::mmPerIn;
    return {goalA.x, y};
  }

  void resetCounters() const {
    const bool loaderPractice = choice.loaderOnly();
    leg = loaderPractice ? 8 : 0;
    placements = loaderPractice ? 3 : 0;
    loaderResets = rearStops = intakeStalls = clawStalls = blockedDrives = 0;
    mclUpdates = mclFixes = 0;
    goalRear = goalLeft = 0;
    cornerFixes = cornerChecks = 0;
    laneOffsetY = 0;
    firstToggle = lastToggle = watchingLift = liftStuck = false;
    bTurnSpot.set = false;
    exitLiftInches = 0;
    released = ReleaseRecord();
    released.expectedReleases = choice.pins();
    for (int y=50; y<=200; y+=25) fieldView.printAt(10,y,true,"                                    ");
    fieldView.printAt(10,125,true,loaderPractice ? "SKILLS | A to P4" : "SKILLS | P1 preload");
    printf("POSE,seconds,leg,event,x,y,heading,sigmaX,sigmaY,sigmaH,wallMask\n");
    Controller1.Screen.clearScreen();
  }

  void startLoaderPractice() const {
    showStep("P4 setup / facing A");
    const Point practiceStart = offset(goalA, {0, -tile/2});
    stopDrive();
    toggle.stop(hold);
    claw.stop(brake);
    Lift.stop(hold);
    Lift.setPosition(0, degrees);
    liftTarget = 0;
    if (!claw.installed()) fail("claw motor");
    else resetPose(&practiceStart);
  }

  void driveToFirstTurn(double trim) const {
    // The desktop simulator supplies its own opening trims for ideal odometry.
#ifdef FIRST_STRAIGHT_TRIM
    trim = FIRST_STRAIGHT_TRIM;
#endif
    const double firstTurnX = goalA.x + trim;
    const double rearFirstTurnMM = taught::rearAtFirstTurn > 0 ?
        taught::rearAtFirstTurn + (seam1-24.0+trim)*walls::mmPerIn : 0;
    updatePose();
    const double distance = (firstTurnX-pose.state[0])/fmax(0.5,cos(pose.state[2]));
    const Point firstTurn{pose.state[0] + distance*cos(pose.state[2]),
                          pose.state[1] + distance*sin(pose.state[2])};
    const double trackerBefore = trackingInches();
    const double encBefore = LeftDrive.position(degrees)+RightDrive.position(degrees);
    moveToXY(firstTurn, 12, 0, false, 0, false, Lane::none, Approach::normal, rearFirstTurnMM);

    // Compare the first drive's tracking wheel, motor encoders and rear range.
    const double encInches = (LeftDrive.position(degrees)+RightDrive.position(degrees)-encBefore)/2/360*
                             driveDiameterInches*wheelTurnsPerMotorTurn*3.141592653589793;
    const double trackerInches = trackingInches()-trackerBefore;
    printf("FIRST_DRIVE,%.2f,%.2f,%.0f\n",trackerInches,encInches,readMM(backWall));
    fieldView.printAt(10,200,true,"Drive1 trk %.1f enc %.1f P6 %.0f   ",
                      trackerInches,encInches,readMM(backWall));
  }

  void scorePreload(Point adjust, LiftHeights lift, double driveTrim, int reverseMs) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks releases against the marks.
#endif
    const Point goal = offset(goalA, adjust);
    showStep("P1 preload / toggle 1");
    claw.stop(brake);
    if (!claw.installed()) {
      fail("claw motor");
    } else {
      Lift.setPosition(0, degrees);
      scoringLift = lift;
      moveLift(lift.clear, 100);
      firstToggle = setTeamToggle(1);
      resetPose();
    }
    showStep("P1 score A1");
    driveToFirstTurn(driveTrim);
    turnToPoint(goal);
    moveToXY(goal, 9, goalReach, false, lift.clear);
    scorePin({firstRed, 1, goal, lift}, reverseMs);
  }

  // Clear the stack straight back before lowering and turning for a floor pin.
  void backUp(double inches, const char *step) const {
    showStep(step);
    updatePose();
    const Point exit{pose.state[0] - inches*cos(pose.state[2]),
                     pose.state[1] - inches*sin(pose.state[2])};
    moveToXY(exit, 10, 0, true, 0, true);
  }

  // Pins 1 and 2: slow to pinSlowVolts for the last pinSlowInches before the
  // pin, then the usual final taper.
  // Drives that carry a loader pin to its goal (A4, A5, B1-B3, toggle 2
  // and black) run at this fraction of their old power, so the raised lift
  // shakes less. 1.0 = the old speed.
  static constexpr double carryScale = 0.8;
  // After scoring B1, lift this many inches before backing out of B; it goes
  // back down at the loader.
  static constexpr double b1LiftAfterRelease = 1.0;
  static constexpr double pinSlowInches = 10;
  static constexpr double pinSlowVolts = 3;

  void pickUpFloor1(Point adjust, double extra) const {
#ifdef PIN1_TRIM_X
    adjust = {PIN1_TRIM_X, PIN1_TRIM_Y};
#endif
#ifdef PIN1_EXTRA
    extra = PIN1_EXTRA;
#endif
    const Point pickup{walls::toggleWallX + seam2 + adjust.x,
                       side*(walls::endWallY + seam2 + adjust.y)};
    // Trying an open claw on pin 1 only: reverse on the way in, switch to
    // intake pin1IntakeLead inches before the claw reaches the pin.
    constexpr double pin1IntakeLead = 1.5;
    // Ease in: at most pinSlowVolts for the last pinSlowInches before the pin
    // (counted from the pin, not the stop "extra" inches past it).
    const PickupSlowZone slow(pinSlowInches + fmax(0.0, extra), pinSlowVolts);
    // The switch counts from the pin, not from the stop "extra" inches past it.
    collectPin(pickup, 10, clawReach - extra, 0, Lane::none, Approach::normal,
               pin1IntakeLead + fmax(0.0, extra));
  }

  // extra: inches further forward along the approach than the claw's normal
  // stop, as for pin 1.
  void pickUpFloor2(Point adjust, double extra = 0) const {
#ifdef PIN2_TRIM_X
    adjust = {PIN2_TRIM_X, PIN2_TRIM_Y};
#endif
#ifdef PIN2_EXTRA
    extra = PIN2_EXTRA;
#endif
    const Point pickup{goalA.x + adjust.x, goalA.y + side*(adjust.y - tile)};
    // Turn directly to the pin. Keep wall corrections active through
    // moveToXY without stopping to face the wall first. Open-claw approach,
    // same as pin 1: reverse on the way in, switch to intake pin2IntakeLead
    // inches before the claw reaches the pin.
    showStep("P3 pickup / mat junction");
    constexpr double pin2IntakeLead = 1.5;
    const PickupSlowZone slow(pinSlowInches + fmax(0.0, extra), pinSlowVolts);
    collectPin(pickup, 8, clawReach - extra, 160, Lane::none, Approach::normal,
               pin2IntakeLead + fmax(0.0, extra));
    if (!fault) {
      const double rollerX = pose.state[0] + clawReach*cos(pose.state[2]);
      const double rollerY = pose.state[1] + clawReach*sin(pose.state[2]);
      fieldView.printAt(10,150,true,"A3 rollers X %.1f Y %.1f in      ",rollerX,rollerY);
      printf("A3_ROLLERS,%.2f,%.2f,%.2f,%.2f\n",rollerX,rollerY,pickup.x,pickup.y);
    }
  }

  void raiseForScore(LiftHeights lift) const {
    scoringLift = lift;
    if (moveLift(lift.clear, 100)) wait(40, msec);
  }

  void scoreFloorPin(int level, Point adjust, LiftHeights lift, int reverseMs = 280) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks releases against the marks.
#endif
    const Point goal = offset(goalA, adjust);
    const Lane lane = level == 3 && !choice.mirrored() ? Lane::faceA : Lane::none;
    numberedStep("P%d score A%d", level, level);
    raiseForScore(lift);
    moveToXY(goal, 9, goalReach, false, lift.clear, false, lane);
    scorePin({firstRed, level, goal, lift}, reverseMs);
  }

  void goalOrbit() const {
    showStep(choice.openingOnly() ? "P3 orbit / finish" : "P3 orbit / A to loader");
    if (!fault && updatePose() && finishGoalExit(pose.travel()) && moveLift(0, 100)) {
      if (!alignAtGoal(choice.mirrored()) && !fault && !choice.mirrored()) measureOrbitStart();
      // Full 9 can finish lowering on the way to P4. Short runs brake here.
      if (choice.openingOnly() && !fault && waitForLift(0)) updatePose();
    }
  }

  // Back away from A until the rear sensor reaches this trip's turn distance.
  void pickUpFromA(int visit, Point adjust, double turnTrim) const {
#ifdef A_TURN_TRIM
    turnTrim = A_TURN_TRIM; // The desktop simulator checks the taught spot.
#endif
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0};        // ... and the loader mark.
#endif
    // turnTrim moves the port 6 stop: -1 backs up 1 in further (port 6
    // reads 25 mm less) before turning to the loader.
    const double gapMM = taught::rearAtTurn + turnTrim*walls::mmPerIn;
    numberedStep("P%d reverse parallel to wall / loader %d", visit + 3, visit);
    moveToXY(turnAtGap(gapMM), 8, 0, true, 0, true, Lane::faceA, Approach::normal, gapMM);
    numberedStep("P%d left turn / loader %d", visit + 3, visit);
    // Turn exactly 90 degrees to face the loader (wall reading, then a fine
    // square within 1 degree) and drive STRAIGHT in on the line the robot
    // stopped on: no sideways slide onto the 11 in pickup line. That line is
    // the port 6 turn spot (about 12.7 in from the side wall with 130 mm),
    // so the claw meets the loader about 1.7 in out from its center; adjust.y
    // moves it.
    if (!checkTapeTurn(Lane::faceLoader) || !updatePose()) return;
    const Point straightIn{loader.x + adjust.x, pose.state[1] + adjust.y};
    collectPin(straightIn, 6, clawReach, 100, Lane::faceLoader, Approach::curvedEntry);
  }

  // A loader pin onto A: level 4 (loader 1) or 5 (loader 2).
  void scoreA4(Point adjust, LiftHeights lift, Point exitTrim = {0, 0}, int reverseMs = 280) const {
    scoreAFromLoader(4, adjust, lift, exitTrim, reverseMs);
  }
  void scoreA5(Point adjust, LiftHeights lift, Point exitTrim = {0, 0}, int reverseMs = 280) const {
    scoreAFromLoader(5, adjust, lift, exitTrim, reverseMs);
  }
  void scoreAFromLoader(int level, Point adjust, LiftHeights lift, Point exitTrim, int reverseMs) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks releases against the marks.
#endif
    const Point goal = offset(goalA, adjust);
    numberedStep("P%d score A%d", level, level);
    raiseForScore(lift);
    moveToXY(offset(corner, exitTrim), 8*carryScale, 0, true, 0, false, Lane::faceLoader);
    checkTapeTurn(Lane::faceA);
    turnToPoint(goal);
    const double rearAtAMM = taught::rearAtA > 0 ?
        taught::rearAtA + (seam2-48.0)*walls::mmPerIn : 0;
    moveToXY(goal, 8*carryScale, goalReach, false, lift.clear, false, Lane::faceA, Approach::normal, rearAtAMM);
    scorePin({firstRed, level, goal, lift}, reverseMs);
  }

  // Roll out of B and curve left onto the loader line without a stop.
  void pickUpFromB(int visit, Point adjust, Point leaveTrim = {0, 0}, double laneX = 16) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks pickups against the loader mark.
#endif
    const Point pickup = offset(loader, adjust);
    numberedStep("P%d pickup / loader %d", visit + 3, visit);
    if (!bTurnSpot.set) return;
    // Back out of B along the same 45-degree line toward the turn spot
    // without stopping (lowering once clear of the stack), then one smooth
    // curve onto the loader line and in.
    const Point laneTop{bTurnSpot.x + laneX - 11, pickup.y};
    moveToXY(offset(Point{bTurnSpot.x, bTurnSpot.y}, leaveTrim), 8, 0, true, 0, true, Lane::faceB, Approach::rollThrough);
    curveOntoLine(laneTop, pickup, 6);
    if (exitLiftInches > 0) {
      // Back at the loader after B1: put the lift back down for the pickup.
      exitLiftInches = 0;
      moveLift(0, 100);
    }
    collectPin(pickup, 6, clawReach, 100, Lane::faceLoader, Approach::curvedEntry);
  }

  // Loader to B: back straight out along the loader line until B is 45
  // degrees off (about 25 in back), turn in place to face B, then drive
  // straight into B's corner on the diagonal. backTrim: inches further back
  // than that 45-degree spot (+ = further back, shallower angle).
  // deeper: inches further into B along the approach (the claw stops that
  // much past its usual spot). adjust moves the B point itself in field X/Y.
  void scoreAtB(int level, Point adjust, LiftHeights lift, double backTrim = 0,
                double deeper = 0, int reverseMs = 280) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks releases against the marks.
    deeper = 0;
#endif
    const Point goal = offset(goalB, adjust);
    numberedStep("P%d score B%d", level + 5, level); // B1 is loader trip 3 (P6)
    raiseForScore(lift);
    if (!updatePose()) return;
    // Keep the turn spot at least 13 in from the side wall (the loader line is
    // 11 in), so the turn there and the curve back keep the corners clear.
    const double spotY = fmax(pose.state[1], walls::endWallY + 13.0);
    const double sideGap = fabs(goal.y - spotY);
    const Point spot{goal.x - sideGap + backTrim, spotY};
    const double toGoal = hypot(goal.x - spot.x, goal.y - spot.y);
    bTurnSpot = {spot.x, spot.y, (goal.x - spot.x)/toGoal, (goal.y - spot.y)/toGoal, true};
    moveToXY(spot, 8*carryScale, 0, true, 0, false, Lane::faceLoader);
    turnToPoint(goal);
    moveToXY(goal, 8*carryScale, goalReach - deeper, false, lift.clear, false, Lane::faceB);
    scorePin({secondRed, level, goal, lift}, reverseMs);
    if (level == 1 && !fault) {
      // B1 only: lift 1 in off the floor before backing out of B, and hold it
      // there on the way back; pickUpFromB lowers it at the loader.
      if (moveLift(b1LiftAfterRelease, 100)) waitForLift(b1LiftAfterRelease);
      exitLiftInches = b1LiftAfterRelease;
    }
  }

  void crossToToggle2(LiftHeights lift, double wallGap) const {
    showStep("P9 cross / toggle 2");
    const Point toggleWall{center.x, walls::endWallY};
    const Point laneEnd = offset(toggleWall, {0, wallGap});
    raiseForScore(lift);
    moveToXY(laneEnd, 8*carryScale, 0, true, 0, false, Lane::crossing);
    moveToXY(toggleWall, 4, 7.875, true, 0, false, Lane::none, Approach::secondToggle);
    lastToggle = setTeamToggle(2);
  }

  void scoreBlack(Point adjust, LiftHeights lift, double offWall, int reverseMs = 280) const {
#ifdef GOAL_TRIMS_OFF
    adjust = {0, 0}; // The desktop simulator checks releases against the marks.
#endif
    const Point goal = offset(center, adjust);
    showStep("P9 score black");
    if (!fault && updatePose()) {
      const Point clearToggle{pose.state[0] + offWall*cos(pose.state[2]),
                              pose.state[1] + offWall*sin(pose.state[2])};
      --leg;  // Include this short clearance move in the toggle leg.
      moveToXY(clearToggle, 4);
    }
    moveToPose(goal, 135, 0.55, 10*carryScale, goalReach, lift.clear);
    scorePin({neutralGoal, 1, goal, lift}, reverseMs);
  }
};
}  // namespace skills

void autonomous(void) {
  skillsRunning = true;
  const auto run = fieldView.selection();
  const skills::Run bot(run);

  // First pair = {X, Y} inches added to that pickup or goal. {0, 0} uses its mark.
  // +X is away from the start wall. +Y is left at the start. Left mirrors floor pickup Y.
  // Second pair on scores = {lift clearance, release height} in inches.
  if (run.loaderOnly()) {
    bot.startLoaderPractice();
  } else {
    // P1 | PRELOAD + TOGGLE 1 -> A1
    bot.scorePreload({0, 0}, {7.5, 0}, -4, 500);  // First drive trim (in), claw reverse (ms)
    if (run.preloadOnly()) return endAuton(run);

    // P2 | FLOOR PIN 1 -> A2
    bot.backUp(10, "P2 pickup / floor 1");
    bot.pickUpFloor1({-1, 0.5}, 3);  // Drive 3 in extra along the approach
    bot.scoreFloorPin(2, {-2, 0}, {10, 4});

    // P3 | FLOOR PIN 2 -> A3
    bot.backUp(16.25, "P3 back away from A2");  // Leave room for the corner to clear A
    bot.pickUpFloor2({1, 0}, 5);
    bot.scoreFloorPin(3, {0, 1}, {14.5, 10});

    // Both three-pin runs finish here. Full 9 continues to the loader.
    bot.goalOrbit();
    if (run.openingOnly()) return endAuton(run);
  }

  // P4 | LOADER 1 -> A4
  bot.pickUpFromA(1, {-1.2, 0}, -0.5);  // Last number: inches closer to the wall (port 6) before turning; - = further back
  bot.scoreA4({0, 0}, {17, 10});

  // P5 | LOADER 2 -> A5 (estimated heights: measure them)
  bot.pickUpFromA(2, {-1.2, 0}, 0.5);
  bot.scoreA5({0.5, 3}, {21.5, 17});

  // P6 | LOADER 3 -> B1
  bot.pickUpFromA(3, {0, 3}, 0.5);
  // After the heights: turn toward B (- = earlier, in), then how much deeper into B (in)
  bot.scoreAtB(1, {0, 0}, {7.5, 0}, -2.5, 2);

  // P7 | LOADER 4 -> B2
  bot.pickUpFromB(4, {0, 0});
  bot.scoreAtB(2, {0, 0}, {10, 4}, -2.5, 2);

  // P8 | LOADER 5 -> B3
  bot.pickUpFromB(5, {0, 0});
  bot.scoreAtB(3, {0, 0}, {14.5, 10.5}, -2.5, 2);

  // P9 | LOADER 6 -> TOGGLE 2 -> BLACK
  const LiftHeights blackLift{10, 6};
  bot.pickUpFromB(6, {0, 0});
  bot.crossToToggle2(blackLift, 9.75);   // Lane distance from the wall
  bot.scoreBlack({0, 0}, blackLift, 3);  // Drive 3 in clear before turning
  endAuton(run);
}

// Keep the 300-particle arrays off the competition callback's stack.
matchtoggle::DriverPose driverLocation;

struct DriverToggles {
  matchtoggle::Assist assist;
  const matchtoggle::Color wanted=matchtoggle::target(teamColor);
  double resetSince=-1, nextDisplay=0;
  bool resetDone=false;
  char display[24]={};

  void begin() {
    // Use actual encoder/wall estimates even on a partial autonomous run.
    // Never assume we reached a waypoint or replay a previous match's pose.
    driverLocation.seeded=false;
    // Use the field autonomous measured. Without an autonomous this program
    // run, use the size picked on the Brain (Auto means the VEX field).
    const bool fromAuton=driverPoseAvailable.exchange(false);
    const double chosen=fieldView.selection().width();
    driverLocation.map=fromAuton ? fieldMcl.map : chosen>0 ?
      field::Map{walls::toggleWallX,walls::toggleWallX+chosen,walls::endWallY,walls::endWallY+chosen} :
      field::competitionMap;
    if (fromAuton) driverLocation.inherit(pose,leftEncoders,rightEncoders,trackerZero,0);
  }

  // Chassis edge to wall in inches for one distance sensor, NAN when it has
  // no usable reading. Very close readings count: the roller may be touching.
  static double edgeGap(vex::distance &sensor, const walls::Mount &m) {
    if (!sensor.installed() || !sensor.isObjectDetected()) return NAN;
    const double raw=sensor.objectDistance(distanceUnits::mm);
    if (!(raw>0 && raw<=2000)) return NAN;
    return walls::calibratedMM(raw,m.at200,m.at400,0)/walls::mmPerIn;
  }

  void tick(double now, double leftStick, double rightStick) {
    using namespace matchtoggle;
    auto &loc=driverLocation;
    double dl,dr;
    const bool l=loc.left.sample(motorDegrees(leftFront),motorDegrees(leftMiddle),
                                 motorDegrees(leftBack),dl);
    const bool r=loc.right.sample(motorDegrees(rightFront),motorDegrees(rightMiddle),
                                  motorDegrees(rightBack),dr);
    const double tracker=trackingInches();
    if (!l || !r) loc.seeded=false;
    const double ds=(dl+dr)*driveDiameterInches*wheelTurnsPerMotorTurn*3.141592653589793/720;
    loc.step(now,ds,(dr-dl)*turnDegreesPerMotorDegree,tracker,SENSOR_LATENCY*1000,readWalls);

    // Only poll a sensor once per tick. In auto the other two never get a vote.
    Color samples[4]={};
    bool sampled[4]={};
    auto read=[&](Side side) {
      const int i=static_cast<int>(side);
      if (!sampled[i]) {
        optical &sensor=side==Side::left ? leftToggleSensor :
                        side==Side::right ? rightToggleSensor : toggleSensor;
        samples[i]=readToggleColor(sensor);
        sampled[i]=true;
      }
      return samples[i];
    };

    // Optional re-zero: center the rear roller on any toggle, square to the
    // wall, sticks centered, then hold Up for 0.6 s. No drivetrain commands.
    const bool up=Controller1.ButtonUp.pressing();
    if (!up && resetDone) {
      resetDone=false;
      assist.locked=false;
    }
    if (up && !resetDone && l && r && fabs(dl)<2 && fabs(dr)<2 &&
        fabs(leftStick)<5 && fabs(rightStick)<5 && isfinite(tracker) &&
        read(Side::rear)!=Color::unknown) {
      if (resetSince<0) resetSince=now;
      if (now-resetSince>=600) {
        loc.resetAtRear(tracker,now);
        resetDone=true;
      }
    } else resetSince=-1;

    const double half=walls::halfLength/walls::mmPerIn;
    const Mounts mounts{leftRollerFromBack-half,rightRollerFromBack-half,0};
    const bool mapped=loc.usable(now);
    if (loc.seeded) fieldView.publish(loc.p,loc.particles.map,mapped);
    else fieldView.clearPose();
    const Contact mapHit=mapped ? facing(loc.p,loc.particles.map,mounts) : Contact{Side::none,-1};
    // Second trigger: the side distance sensors, which need no map.
    const bool wallSensing=rightWall.installed() || leftFrontWall.installed() ||
                           leftMiddleWall.installed() || backWall.installed();
    const Side atWall=nearWall({edgeGap(leftMiddleWall,walls::mounts[3]),
                                edgeGap(leftFrontWall,walls::mounts[1]),
                                edgeGap(rightWall,walls::mounts[0]),
                                edgeGap(backWall,walls::mounts[2])},toggleWallGap);
    // Name the wall from the map's heading when it has one, so both sources
    // agree on which toggle this is; otherwise one id per side. The wall
    // trigger comes first and the map second (see combine()).
    const Contact wallHit{atWall,atWall==Side::none ? -1 :
                          mapped ? wallFacing(loc.p.state[2],atWall) : 10+static_cast<int>(atWall)};
    const bool located=mapped || wallSensing;
    const Contact hit=combine(mapHit,wallHit,assist.watching,assist.station);
    const bool disabled=!Competition.isEnabled() || Competition.isAutonomous();
    const auto cmd=assist.step(now,wanted,hit,located,Controller1.ButtonDown.pressing(),
                               Controller1.ButtonB.pressing(),Controller1.ButtonA.pressing(),
                               disabled || up || !toggle.installed(),read);
    if (cmd==Command::stop) toggle.stop(hold);
    else toggle.spin(cmd==Command::down ? reverse : forward,toggleVolts(),volt);

    if (now<nextDisplay) return;
    nextDisplay=now+120;
    const char *mode=wanted==Color::unknown ? "COLOR?" : resetDone ? "RESET OK" :
                     up ? "ALIGN" : assist.manual ? "MAN" : !assist.enabled ? "OFF" :
                     !located ? "NO MAP" : assist.locked ? "LOCK" : mapped ? "AUTO" : "WALL";
    char text[24];
    snprintf(text,sizeof(text),"%s %.6s %s",mode,teamColor.c_str(),
             label(assist.watching!=Side::none ? assist.watching : hit.side));
    if (strcmp(text,display)!=0) {
      fieldView.driverStatus(text);
      strcpy(display,text);
      Controller1.Screen.setCursor(3,1);
      Controller1.Screen.print("%-19s",text);
    }
  }
};

// Keep the stick's direction. Half travel commands 25%, full travel 100%.
double squaredStick(double percent) {
  return percent * fabs(percent) / 100.0;
}

void usercontrol(void) {
  // Match the rear optical sensor's lighting during driver control.
  leftToggleSensor.setLightPower(100, pct);
  leftToggleSensor.setLight(ledState::on);
  rightToggleSensor.setLightPower(100, pct);
  rightToggleSensor.setLight(ledState::on);

  bool liftZeroSet = false;
  DriverToggles toggles;
  toggles.begin();
  timer driverClock;
  driverClock.reset();

  while (1) {
    const double tickStart=driverClock.time(msec);
    const double leftStick = Controller1.Axis3.position();

    // Tank drive. Square each side independently for finer low-speed control.
    const double rightStick = Controller1.Axis2.position();
    LeftDrive.spin(forward, squaredStick(leftStick), pct);
    RightDrive.spin(forward, squaredStick(rightStick), pct);

    // Split-stick arcade. To switch back, use this block instead of tank above.
    // const double rightStick = Controller1.Axis1.position();
    // const double scale = fmax(1.0, (fabs(leftStick) + fabs(rightStick)) / 100.0);
    // LeftDrive.spin(forward, (leftStick + rightStick) / scale, pct);
    // RightDrive.spin(forward, (leftStick - rightStick) / scale, pct);

    // Teach the lift travel for this program run.
    if (Controller1.ButtonY.pressing()) {
      Lift.setPosition(0, degrees);
      liftZeroSet = true;
    } else if (liftZeroSet && Controller1.ButtonX.pressing() && Lift.position(degrees) > 0) {
      liftSevenInchesDeg = Lift.position(degrees);
      liftZeroSet = false;
    }
    if (liftZeroSet) {
      fieldView.printAt(10,75,true,"L %.0f R %.0f   4th target %.0f deg   ",
                           liftLeft.position(degrees),liftRight.position(degrees),
                           fourthClearance*liftSevenInchesDeg/7.0);
    }

    // Slow the lift while measuring the 7-inch height.
    if (Controller1.ButtonR1.pressing()) {
      Lift.spin(forward, liftZeroSet ? 20 : 100, pct);
    } else if (Controller1.ButtonR2.pressing()) {
      Lift.spin(reverse, liftZeroSet ? 20 : 30, pct);
    } else {
      Lift.stop(hold);
    }

    if (Controller1.ButtonL1.pressing()) {
      claw.spin(forward, 100, pct);
    } else if (Controller1.ButtonL2.pressing()) {
      claw.spin(reverse, 100, pct);
    } else {
      claw.spin(forward, 30, pct);
    }

    // Auto starts on. Tap Down to turn the facing toggle to the team color.
    // A switches auto on/off. Tap B for the opposite direction, both to cancel.
    toggles.tick(tickStart,leftStick,rightStick);
    wait(fmax(1.0,20.0-(driverClock.time(msec)-tickStart)),msec);
  }
}

// Free drive without a field controller can also prepare the next run.
// An enabled competition period cannot change route or field size.
bool canSelectAuton() {
  if (skillsRunning.load()) return false;
  return !Competition.isEnabled() ||
         (!Competition.isAutonomous() && !Competition.isFieldControl() &&
          !Competition.isCompetitionSwitch());
}

void brainPressed() {
  fieldView.touch(Brain.Screen.xPosition(), Brain.Screen.yPosition(), canSelectAuton());
}

int main() {
  // Set up callbacks for autonomous and driver control periods.
  pre_auton();
  Brain.Screen.pressed(brainPressed);
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Display-only average for parallel calibration. Never auto-zero during a run.
  double differences[10] = {}, sum = 0;
  int next = 0, samples = 0;
  bool sawAuton = false;
  while (true) {
    // Raw millimeters in port order. Zero means no valid return.
    double f = readMM(leftFrontWall), m = readMM(leftMiddleWall);
    fieldView.printAt(10, 25, "4:%.0f 5:%.0f 6:%.0f 7:%.0f mm     ",
                         readMM(rightWall), f, readMM(backWall), m);
    if (f && m) {
      if (samples == 10) sum -= differences[next];
      else ++samples;
      differences[next] = f - m;
      sum += differences[next];
      next = (next + 1) % 10;
    } else {
      samples = next = 0;
      sum = 0;
    }
    // Keep the release times, orbit outcome and pin diagnostic visible
    // after a run. Only the top two rows are used by idle telemetry.
    // The competition runtime can end the callback before endAuton runs.
    // Report that separately from an internal STOP, even after a mode change.
    const bool inAuton = Competition.isEnabled() && Competition.isAutonomous();
    if (sawAuton && !inAuton && skillsRunning.exchange(false)) {
      const double elapsed = autonClock.time(seconds);
      fieldView.printAt(10,75,true,"Auton mode ended at %.1fs          ",elapsed);
      printf("MODE_END,%.2f\n",elapsed);
      // Not a robot fault: the autonomous period itself was ended.
      controllerNote(1,"STOP","auton time/mode ended");
      controllerNote(3,"at",activeStep);
    }
    sawAuton = inAuton;
    if (!inAuton) {
      char diff[16] = "--";
      if (samples == 10) snprintf(diff,sizeof(diff),"%.1f",sum/10);
      fieldView.printAt(10, 50, true, "T%.1f 5-7:%s L%.0f 7in:%.0f    ",
                           trackingInches(),diff,Lift.position(degrees),liftSevenInchesDeg);
    }
    fieldView.refresh(Brain.Screen,matchtoggle::target(teamColor),
                      Competition.isEnabled(),inAuton,skillsRunning.load(),canSelectAuton());
    wait(100, msec);
  }
}
