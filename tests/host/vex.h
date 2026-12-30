#pragma once
// Only used by host tests via -Itests/host. The V5 build uses include/vex.h.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <string>

namespace sim {
extern int ms, releases, thirdRelease;
extern bool wallMissing, jamLift;
double observedHue();
bool seesBar();
}

namespace vex {
enum { PORT1=1,PORT2,PORT4=4,PORT5,PORT6,PORT7,PORT8,PORT9,PORT11=11,PORT12,PORT13,
       PORT14,PORT15,PORT16,PORT18=18,PORT20=20,PORT21 };
enum { msec,seconds,volt,degrees,turns,pct,ratio6_1,hold,brake,primary };
enum directionType { forward=1,reverse=-1 };
enum class distanceUnits { mm };
enum class velocityUnits { pct };
enum class ledState { on };
enum class fontType { mono15, mono20 };
void wait(double amount, int units);
struct timer {
  int t=0;
  void reset() { t=sim::ms; }
  double time(int u) const { return (sim::ms-t)/(u==msec?1.0:1000.0); }
};
struct brain {
  struct { int G; } ThreeWirePort;
  struct Display {
    void clearScreen(uint32_t) {}
    void setPenColor(uint32_t) {}
    void setFillColor(uint32_t) {}
    void setPenWidth(uint32_t) {}
    void setFont(fontType) {}
    void drawRectangle(int,int,int,int) {}
    void drawLine(int,int,int,int) {}
    void drawCircle(int,int,int) {}
    int x=0, y=0;
    int xPosition() { return x; }
    int yPosition() { return y; }
    void pressed(void (*)()) {}
    bool render(bool,bool) { return true; }
    template<class... Args> void printAt(int,int,const char*,Args...) {}
    template<class... Args> void printAt(int,int,bool,const char*,Args...) {}
  } Screen;
};
struct motor {
  double pos=0, v=0, target=0, rate=0;
  bool present=true;
  int port;
  motor(int p,bool):port(p) {}
  motor(int p,int,bool):port(p) {}
  bool installed() { return present; }
  // Count each completed full-power claw reversal (a release) once, whether
  // it ends with a stop or with a new command such as a gentle open reverse.
  void endRelease(double next) {
    if (port==PORT15 && v<=-11 && next>-11 && ++sim::releases==3) sim::thirdRelease=sim::ms;
  }
  void spin(directionType d,double command,int units) {
    const double next=d*command*(units==pct?0.12:1);
    endRelease(next);
    v=next;
    assert(std::isfinite(v) && fabs(v)<=12.00001);
  }
  void stop(int) {
    endRelease(0);
    v=rate=0;
  }
  double position(int) { return pos; }
  void spinFor(directionType d,double duration,int u,int speed,velocityUnits) {
    assert(d==reverse);
    spin(d,speed,pct);
    wait(duration,u);
    stop(brake);
  }
  void tick(double dt) {
    if (rate==0 || sim::jamLift) return;
    pos += fmax(-rate*dt,fmin(rate*dt,target-pos));
    if (fabs(target-pos)<1e-6) rate=0;
  }
};
struct motor_group {
  motor &a,&b,*c;
  motor_group(motor &x,motor &y):a(x),b(y),c(nullptr) {}
  motor_group(motor &x,motor &y,motor &z):a(x),b(y),c(&z) {}
  void spin(directionType d,double v,int u) {
    a.spin(d,v,u); b.spin(d,v,u); if (c) c->spin(d,v,u);
  }
  void stop(int u) { a.stop(u); b.stop(u); if (c) c->stop(u); }
  void setStopping(int) {}
  void setTimeout(int,int) {}
  void setPosition(double p,int) { a.pos=b.pos=p; }
  double position(int) { return a.pos; }
  void spinToPosition(double p,int,int speed,velocityUnits,bool) {
    a.target=b.target=p;
    a.rate=b.rate=9.0*speed;
  }
  bool isDone() { return !a.rate && !b.rate; }
};
struct encoder {
  double pos=0;
  explicit encoder(int) {}
  void setPosition(double p,int) { pos=p; }
  double position(int) { return pos; }
};
struct distance {
  int port;
  explicit distance(int p):port(p) {}
  bool installed() { return !sim::wallMissing; }
  bool isObjectDetected() { return installed(); }
  double objectDistance(distanceUnits);
};
struct optical {
  int port;
  bool present=true;
  double testHue=NAN; // Default to the Skills field model. -1 means no object.
  int reads=0;
  explicit optical(int p):port(p) {}
  void setLightPower(int,int) {}
  void setLight(ledState) {}
  bool installed() { return present; }
  bool isNearObject() {
    ++reads;
    return isnan(testHue) ? sim::seesBar() : testHue>=0;
  }
  double brightness() { return 80; }
  double hue() { return isnan(testHue) ? sim::observedHue() : testHue; }
};
struct controller {
  explicit controller(int) {}
  struct Axis { double position() { return 0; } } Axis1,Axis2,Axis3;
  struct Button { bool held=false; bool pressing(){return held;} } ButtonB,ButtonDown,ButtonA,ButtonUp,ButtonX,
             ButtonY,ButtonL1,ButtonL2,ButtonR1,ButtonR2;
  struct {
    void setCursor(int,int) {}
    void clearLine(int) {}
    void clearScreen() {}
    template<class... Args> void print(const char*,Args...) {}
  } Screen;
};
struct competition {
  bool enabled=true, auton=true;
  bool field=false, competitionSwitch=false;
  bool isFieldControl(){return field;}
  bool isCompetitionSwitch(){return competitionSwitch;}
  bool isEnabled(){return enabled;}
  bool isAutonomous(){return auton;}
  void autonomous(void (*)()) {}
  void drivercontrol(void (*)()) {}
};
}
