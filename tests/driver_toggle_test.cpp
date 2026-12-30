// Host-side match driver tests. Use the same VEX adapter and logic as the Brain.
#define main vex_program
#include "../src/main.cpp"
#undef main

using namespace matchtoggle;
namespace sim {
int ms=0,releases=0,thirdRelease=0;
bool wallMissing=true,jamLift=false;
double observedHue() { assert(false); return 0; }
bool seesBar() { assert(false); return false; }
double backMM=0;
double sideMM[10]={}; // ports 4, 5 and 7; 0 means no reading
}
void vex::wait(double duration,int units) {
  sim::ms+=int(duration*(units==msec ? 1 : 1000));
}
double vex::distance::objectDistance(distanceUnits) { return port==6 ? sim::backMM : sim::sideMM[port]; }

static const double cx=62.33, cy=1.205;
static const Mounts testMounts{-5.875,-5.875,0};
static const Contact rightHit{Side::right,2}, none{Side::none,-1};

static void geometry() {
  // Rotate all three approaches through each of the four actual walls.
  for (int k=0;k<4;++k) {
    const double a=k*90*PoseEKF::rad;
    const int wall[]={2,1,3,0};
    for (Side side : {Side::right,Side::left,Side::rear}) {
      for (double along : {-12.,0.,12.,18.}) {
        const double x=along+(side==Side::left ? -5.875 : side==Side::right ? 5.875 : 0);
        const double y=-70.205+(side==Side::rear ? 7.875 : 7.125);
        PoseEKF p;
        p.state[0]=cx+x*cos(a)-y*sin(a);
        p.state[1]=cy+x*sin(a)+y*cos(a);
        p.state[2]=a+(side==Side::right ? 0 : side==Side::left ? 180 : 90)*PoseEKF::rad;
        const auto hit=facing(p,field::competitionMap,testMounts);
        if (along>13) assert(hit.side==Side::none);
        else assert(hit.side==side && hit.wall==wall[k]);
        // The wall-sensor trigger names the same wall from heading alone.
        assert(wallFacing(p.state[2],side)==wall[k]);
      }
    }
  }
  PoseEKF p;
  p.state[0]=cx; p.state[1]=-60;
  p.state[2]=-90*PoseEKF::rad; // claw faces the toggle
  assert(facing(p,field::competitionMap,testMounts).side==Side::none);
  p.state[2]=45*PoseEKF::rad;
  assert(facing(p,field::competitionMap,testMounts).side==Side::none);
  p.state[2]=15*PoseEKF::rad;
  assert(facing(p,field::competitionMap,testMounts).side==Side::right);
  p.state[1]=cy;
  assert(facing(p,field::competitionMap,testMounts).side==Side::none);
}

static void controllerTests() {
  assert(classify(360,80)==Color::red && classify(0,80)==Color::red);
  assert(classify(305,80)==Color::red && classify(30,80)==Color::yellow);
  assert(classify(100,80)==Color::blue && classify(0,2)==Color::unknown);
  assert(classify(NAN,60)==Color::unknown && classify(-1,80)==Color::unknown);
  assert(target("invalid")==Color::unknown);
  for (Color team : {Color::red,Color::yellow,Color::blue}) {
    const Color other=team==Color::red ? Color::blue : Color::red;
    Assist a;
    Color seen=other;
    auto sample=[&](Side s) { assert(s==Side::right); return seen; };
    auto tick=[&](int t, Contact hit=rightHit) {
      return a.step(t,team,hit,true,false,false,false,false,sample);
    };
    assert(tick(0)==Command::stop && tick(20)==Command::stop);
    assert(tick(40)==Command::down);
    seen=team;
    assert(tick(80)==Command::stop); // brake before confirming
    seen=other;
    assert(tick(100)==Command::stop && tick(140)==Command::down);
    seen=team;
    assert(tick(160)==Command::stop && tick(280)==Command::stop && a.locked);
    seen=other;
    assert(tick(320)==Command::stop && tick(600)==Command::stop);
    tick(620,none); tick(900,none);
    assert(!a.locked && tick(920)==Command::stop && tick(960)==Command::down);
    seen=Color::unknown;
    assert(tick(980)==Command::stop && tick(1120)==Command::stop && a.locked);
    a=Assist();
    seen=team;
    assert(tick(0)==Command::stop && tick(120)==Command::stop && a.locked);
    a=Assist(); seen=other;
    tick(0);
    assert(tick(2199)==Command::down && tick(2200)==Command::stop && a.locked);
    a=Assist();
    assert(a.step(0,team,rightHit,false,false,false,false,false,sample)==Command::stop);
    assert(a.step(50,team,rightHit,false,false,false,false,false,sample)==Command::stop);
    tick(60); tick(100);
    assert(tick(120,{Side::left,3})==Command::stop && a.locked);
    a=Assist();
    tick(0); assert(tick(40)==Command::down);
    assert(a.step(60,team,rightHit,true,false,false,true,false,sample)==Command::stop);
    assert(!a.enabled && tick(80)==Command::stop);
    assert(a.step(100,team,rightHit,true,false,false,true,false,sample)==Command::stop);
    assert(a.enabled && tick(120)==Command::stop && tick(160)==Command::down);
    assert(a.step(180,team,rightHit,false,false,false,false,false,sample)==Command::stop);
    assert(a.locked);
  }
}

static void setStart(double x,double y,double heading) {
  Competition.auton=false; Competition.enabled=true;
  leftToggleSensor.testHue=rightToggleSensor.testHue=toggleSensor.testHue=-1;
  leftToggleSensor.reads=rightToggleSensor.reads=toggleSensor.reads=0;
  rightToggleSensor.present=leftToggleSensor.present=toggleSensor.present=true;
  pose=PoseEKF();
  pose.resetWallAxis(0,x,1); pose.resetWallAxis(1,y,1);
  pose.resetWallAxis(2,heading*PoseEKF::rad,2*PoseEKF::rad);
  leftEncoders=rightEncoders=DriveSide();
  trackerZero=trackingInches();
  double dl,dr;
  driveDeltas(dl,dr);
  driverPoseAvailable=true;
}

static void motorTests() {
  assert(leftToggleSensor.port==2 && rightToggleSensor.port==1 && toggleSensor.port==8);
  const Color targetColor=target(teamColor);
  assert(targetColor!=Color::unknown);
  const double good=targetColor==Color::red ? 355 : targetColor==Color::blue ? 220 : 60;
  const double other=targetColor==Color::red ? 60 : 355;
  for (int i=0;i<3;++i) {
    setStart(cx,-61,i*90);
    DriverToggles t;
    t.begin();
    assert(!driverPoseAvailable && driverLocation.seeded);
    optical *list[]={&rightToggleSensor,&toggleSensor,&leftToggleSensor};
    for (auto s:list) s->testHue=good;
    list[i]->testHue=other;
    for (int ms=0; ms<=60; ms+=20) t.tick(ms,0,0);
    assert(toggle.v==-toggleVolts());
    for (int j=0;j<3;++j) assert(list[j]->reads==(i==j ? 4 : 0));
    list[i]->testHue=good;
    t.tick(80,0,0);
    assert(toggle.v==0);
    t.tick(200,0,0);
    assert(t.assist.locked && !toggle.v);
    assert(pose.state[2]==i*90*PoseEKF::rad); // original autonomous pose untouched
  }
  setStart(cx,-61,0);
  DriverToggles t;
  t.begin();
  rightToggleSensor.present=false;
  leftToggleSensor.testHue=other;
  t.tick(0,0,0); t.tick(80,0,0);
  assert(!toggle.v && !leftToggleSensor.reads);
  rightToggleSensor.present=true;
  rightToggleSensor.testHue=other;
  t.tick(100,0,0); t.tick(140,0,0);
  assert(toggle.v==-toggleVolts());
  Controller1.ButtonA.held=true;
  t.tick(160,0,0);
  assert(!toggle.v && !t.assist.enabled);
  Controller1.ButtonA.held=false;
  Controller1.ButtonDown.held=true;
  t.tick(180,0,0);
  assert(toggle.v==-toggleVolts());
  Controller1.ButtonB.held=true;
  t.tick(200,0,0);
  assert(!toggle.v);
  Controller1.ButtonB.held=Controller1.ButtonDown.held=false;
  t.tick(220,0,0);
  Controller1.ButtonB.held=true;
  t.tick(240,0,0);
  assert(toggle.v==toggleVolts());
  Controller1.ButtonB.held=false;
  Competition.enabled=false;
  t.tick(260,0,0);
  assert(!toggle.v);
  Competition.enabled=true;
  // The rear autonomous check uses the same team selector.
  toggleSensor.testHue=good;
  assert(setTeamToggle(1) && toggle.v==0);
  toggleSensor.testHue=other;
  assert(!setTeamToggle(2) && toggle.v==0);
}

static void downTapTests() {
  const double good=target(teamColor)==Color::red ? 355 : target(teamColor)==Color::blue ? 220 : 60;
  const double other=good==355 ? 60 : 355;
  auto &down=Controller1.ButtonDown.held;
  auto &b=Controller1.ButtonB.held;
  setStart(cx,-61,0);
  DriverToggles t;
  t.begin();
  assert(t.assist.enabled);
  int ms=0;
  // Toggle already on the team color: a Down tap never spins it.
  rightToggleSensor.testHue=good;
  t.assist.enabled=false; // isolate Down from the automatic trigger
  down=true;
  for (int i=0;i<10;++i) { t.tick(ms+=20,0,0); assert(!toggle.v); }
  assert(t.assist.locked);
  down=false;
  t.tick(ms+=20,0,0);
  // Wrong color: one tap spins until the team color shows, then stops,
  // with the button already released.
  rightToggleSensor.testHue=other;
  down=true;
  t.tick(ms+=20,0,0);
  assert(toggle.v==-toggleVolts() && t.assist.manual);
  down=false;
  for (int i=0;i<5;++i) { t.tick(ms+=20,0,0); assert(toggle.v==-toggleVolts()); }
  rightToggleSensor.testHue=good;
  for (int i=0;i<8;++i) t.tick(ms+=20,0,0);
  assert(!toggle.v && t.assist.locked && !t.assist.manual);
  // Holding Down after it reaches the color doesn't spin it further.
  down=true;
  t.tick(ms+=20,0,0);
  for (int i=0;i<20;++i) { t.tick(ms+=20,0,0); assert(!toggle.v); }
  down=false;
  t.tick(ms+=20,0,0);

  // No map and no color reading: it still tries, but only for 2.2 s,
  // even with Down held for three seconds.
  driverLocation.seeded=false;
  rightToggleSensor.testHue=-1;
  down=true;
  const int began=ms+20;
  bool stopped=false;
  for (int i=0;i<150;++i) {
    t.tick(ms+=20,0,0);
    if (ms-began<2200) assert(toggle.v==-toggleVolts());
    else stopped=stopped || !toggle.v;
  }
  assert(stopped && !toggle.v);
  down=false;
  t.tick(ms+=20,0,0);
  // Down + B cancels; releasing just B doesn't restart it.
  down=true;
  t.tick(ms+=20,0,0);
  assert(toggle.v==-toggleVolts());
  b=true;
  t.tick(ms+=20,0,0);
  assert(!toggle.v);
  b=false;
  t.tick(ms+=20,0,0);
  assert(!toggle.v);
  down=false;
  t.tick(ms+=20,0,0);
  down=true;
  t.tick(ms+=20,0,0);
  assert(toggle.v==-toggleVolts());
  Competition.enabled=false;
  t.tick(ms+=20,0,0);
  assert(!toggle.v);
  down=false;
  Competition.enabled=true;
}

static void resetTests() {
  setStart(cx,cy,123);
  driverPoseAvailable=false;
  DriverToggles t;
  t.begin();
  toggleSensor.testHue=target(teamColor)==Color::red ? 60 : 355;
  for(int ms=0;ms<100;ms+=20) t.tick(ms,0,0);
  assert(!driverLocation.seeded && !toggle.v);
  Controller1.ButtonUp.held=true;
  for(int ms=100;ms<=720;ms+=20) {
    t.tick(ms,0,0);
    assert(!toggle.v);
  }
  assert(t.resetDone && driverLocation.seeded);
  Controller1.ButtonUp.held=false;
  t.tick(740,0,0); t.tick(780,0,0);
  assert(toggle.v==-toggleVolts() && t.assist.watching==Side::rear);
  trackingWheel.pos+=100;
  t.tick(800,0,0);
  assert(!toggle.v && !driverLocation.seeded);
  trackingWheel.pos=0;
}

static void driveBy() {
  // Autonomous ended short. Continue from that actual position, with one inch
  // of unprocessed coast. Pass the right-hand wall toggle at 20 in/s.
  setStart(cx-22,-61.875,0);
  sim::wallMissing=false;
  DriverToggles t;
  t.begin();
  const int start=sim::ms;
  bool spun=false;
  for(int i=0;i<115;++i) {
    const double advance=(i==0 ? 1.0 : 0.4);
    const double delta=advance*360/(driveDiameterInches*wheelTurnsPerMotorTurn*3.141592653589793);
    for(motor *m : {&leftFront,&leftMiddle,&leftBack,&rightFront,&rightMiddle,&rightBack})
      m->pos+=delta;
    trackingWheel.pos+=advance/(trackingCircumferenceInches*trackingScale);
    const double x=cx-21+0.4*i;
    sim::backMM=x*25.4+10;
    const double along=x-cx-5.875;
    rightToggleSensor.testHue=fabs(along)<=12 ? (target(teamColor)==Color::red ? 60 : 355) : -1;
    t.tick(20*i,35,0);
    if (toggle.v) {
      assert(toggle.v==-toggleVolts() && fabs(along)<=12);
      spun=true;
    }
  }
  assert(spun && !toggle.v && driverLocation.particles.updates>10);
  assert(fabs(driverLocation.p.state[0]-(cx-21+0.4*114))<1);
  assert(sim::ms==start); // no sleeps in the driver assist
}

static void wallTriggerUnits() {
  const double n=NAN;
  assert(nearWall({n,n,n,n},3)==Side::none);
  assert(nearWall({1.0,1.2,n,n},3)==Side::left);
  assert(nearWall({n,1.2,n,n},3)==Side::left);
  assert(nearWall({1.0,4.0,n,n},3)==Side::none); // left rail 40 degrees off the wall
  assert(nearWall({n,n,2.9,n},3)==Side::right && nearWall({n,n,3.1,n},3)==Side::none);
  assert(nearWall({2.0,2.0,n,0.5},3)==Side::rear); // closest wins
  const Contact mapLeft{Side::left,0}, wallRight{Side::right,12};
  // The wall sensors come first, the map second.
  assert(combine(mapLeft,wallRight,Side::none,-1).side==Side::right);
  assert(combine(none,wallRight,Side::none,-1).wall==12);
  assert(combine(mapLeft,none,Side::none,-1).side==Side::left);
  // A running attempt keeps going when only one source still sees it.
  const Contact c=combine(none,{Side::left,11},Side::left,0);
  assert(c.side==Side::left && c.wall==0);
  assert(combine(none,none,Side::left,0).side==Side::none);
}

// No map at all (no autonomous, no Up reset): the right distance sensor
// says the wall is right there and the right optical sees a toggle face.
static void wallTriggerDriving() {
  const double good=target(teamColor)==Color::red ? 355 : target(teamColor)==Color::blue ? 220 : 60;
  const double other=good==355 ? 60 : 355;
  setStart(cx,cy,0);
  driverPoseAvailable=false;
  sim::wallMissing=false;
  sim::backMM=0;
  DriverToggles t;
  t.begin();
  int ms=0;
  // Away from the wall: nothing spins even if the optical sees the wrong color.
  sim::sideMM[4]=600;
  rightToggleSensor.testHue=other;
  for (;ms<=200;ms+=20) { t.tick(ms,0,0); assert(!toggle.v); }
  assert(!driverLocation.seeded && strstr(t.display,"WALL"));
  // At the wall, wrong color: spin, then stop and lock on our color.
  sim::sideMM[4]=40;
  t.tick(ms+=20,0,0); t.tick(ms+=40,0,0);
  assert(toggle.v==-toggleVolts() && t.assist.watching==Side::right);
  rightToggleSensor.testHue=good;
  for (int i=0;i<8;++i) t.tick(ms+=20,0,0);
  assert(!toggle.v && t.assist.locked);
  // Still at the same toggle: a color flash can't restart it.
  rightToggleSensor.testHue=other;
  for (int i=0;i<20;++i) { t.tick(ms+=20,0,0); assert(!toggle.v); }
  // Drive away for a quarter second, come back: it tries again.
  sim::sideMM[4]=600;
  for (int i=0;i<16;++i) t.tick(ms+=20,0,0);
  assert(!t.assist.locked);
  sim::sideMM[4]=40;
  t.tick(ms+=20,0,0); t.tick(ms+=40,0,0);
  assert(toggle.v==-toggleVolts());
  // A switches the whole assist off, wall trigger included.
  Controller1.ButtonA.held=true;
  t.tick(ms+=20,0,0);
  Controller1.ButtonA.held=false;
  for (int i=0;i<10;++i) { t.tick(ms+=20,0,0); assert(!toggle.v); }
  sim::sideMM[4]=0;
  rightToggleSensor.testHue=-1;
  sim::wallMissing=true;
}

int main() {
  wallTriggerUnits();
  geometry();
  controllerTests();
  wallTriggerDriving();
  motorTests();
  downTapTests();
  resetTests();
  driveBy();
  printf("Match toggle tests passed for %s\n",teamColor.c_str());
}
