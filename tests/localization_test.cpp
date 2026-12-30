#include "drive_odometry.h"
#include "start_pose.h"
#include "wall_mcl.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

static void same(double value,double expected) {
  assert(fabs(value-expected)<1e-7);
}

static void fill(walls::Start &s,int i,double v) {
  for (double &reading:s.raw[i]) reading=v;
}

static void startTests() {
  walls::Start s;
  PoseEKF p=s.estimate();
  assert(!s.x && !s.y && !s.heading);
  for (double v:p.state) same(v,0);
  assert(p.P[0][0]>0 && p.P[1][1]>0 && p.P[2][2]>0);
  // The rear sensor is below its minimum range at a flush start.
  for (int i=0; i<4; ++i) fill(s,i,walls::startMM[i]);
  p=s.estimate();
  assert(!s.x && s.y && s.heading);
  for (double v:p.state) same(v,0);
  // On the 144-inch practice field only the left wall moves. A valid
  // one-inch side shift must still agree on both sides of the robot.
  walls::Start tape=s;
  fill(tape,0,walls::startMM[0]+25.4);
  for (int i : {1,3})
    fill(tape,i,walls::startMM[i]+(144.0-walls::fieldWidth-1.0)*25.4);
  p=tape.estimate(walls::endWallY+144.0);
  assert(!tape.x && tape.y && tape.heading);
  same(p.state[1],1); same(p.heading(),0);

  fill(s,2,walls::startMM[2]+25.4);
  fill(s,0,walls::startMM[0]+25.4);
  for (int i=1;i<=3;i+=2) fill(s,i,walls::startMM[i]-25.4);
  s.raw[0][0]=0;
  s.raw[0][4]=1990;
  s.raw[1][0]=250;
  s.raw[1][4]=500;
  p=s.estimate();
  assert(s.x && s.y && s.heading);
  same(p.state[0],1); same(p.state[1],1); same(p.heading(),0); same(p.travel(),0);
  fill(s,1,walls::startMM[1]-25.4-6);
  p=s.estimate();
  assert(s.heading && p.heading()>1 && p.heading()<=2);
  fill(s,1,walls::startMM[1]-25.4-50);
  p=s.estimate();
  assert(!s.heading && s.y && p.heading()==0);
  fill(s,1,walls::startMM[1]+80);
  fill(s,3,walls::startMM[3]+80);
  fill(s,2,500);
  p=s.estimate();
  assert(!s.y && !s.x && !s.heading);
  for (double v:p.state) same(v,0);
  fill(s,0,NAN);
  fill(s,2,0);
  p=s.estimate();
  assert(!s.x && s.y && p.state[1]>=-0.75);
}

static void tapeWallTests() {
  using namespace walls;
  PoseEKF p;
  p.state[0]=toggleWallX+26;
  p.state[1]=endWallY+13;
  p.state[2]=454*PoseEKF::rad;
  p.state[3]=25;
  p.wheelArc=3;
  p.lastTracker=28;
  Start view;
  fill(view,1,mounts[1].at400);
  fill(view,3,mounts[3].at400);
  fill(view,2, (12-7.875)*25.4-10);
  view.raw[1][0]=0;
  view.raw[3][1]=150;
  view.raw[2][3]=0;
  view.raw[2][4]=900;
  assert(view.fixAtTurn(p,Lane::faceA)==14);
  same(p.state[0],toggleWallX+7.125+400/25.4);
  same(p.state[1],endWallY+12);
  same(p.heading(),450);
  same(p.travel(),25); same(p.wheelArc,3); same(p.lastTracker,28);
  view.raw[3][2]=0;
  fill(view,2,35);
  assert(!view.fixAtTurn(p,Lane::faceA)); // Two pairs and a blocked rear.
  assert(!view.fixAtTurn(p,Lane::faceLoader));
  p.state[2]=178*PoseEKF::rad;
  fill(view,1,118); fill(view,3,130);
  const double x=p.state[0];
  assert(view.fixAtTurn(p,Lane::faceLoader)==10);
  same(p.state[0],x);
  same(p.state[1],endWallY+7.125+110/25.4);
  same(p.heading(),180);
  fill(view,1,420); fill(view,3,439);
  assert(!view.fixAtTurn(p,Lane::faceLoader)); // Both see a different surface.

  LaneReset right(Lane::midfield,true);
  right.opposite=true;
  p.state[2]=90*PoseEKF::rad;
  p.state[0]=toggleWallX+69.25;
  double r[4]={450,0,0,0};
  for (int i=0;i<4;++i) right.sample(p,r);
  assert(!right.fixes);  // A room without a far wall must not snap to one.
  r[0]=(fieldWidth-70.2-7.125)*25.4+18;
  for (int i=0;i<3;++i) right.sample(p,r);
  assert(right.fixes==1 && right.sources()==1);
  same(p.state[0],toggleWallX+70.2);
}

static void encoderTests() {
  DriveSide side;
  double d;
  assert(!side.sample(120,-10,220,d));
  assert(side.sample(120,-5,225,d)); same(d,5);
  assert(side.sample(10000,0,230,d)); same(d,5);
  assert(side.sample(NAN,-4,226,d)); same(d,-4);
  assert(side.sample(0,-8,222,d)); same(d,-4);
  assert(!side.sample(NAN,NAN,NAN,d));
  assert(!side.sample(NAN,70,NAN,d));
  assert(side.sample(NAN,75,NAN,d)); same(d,5);
}

static void wallTests() {
  PoseEKF p;
  p.state[0]=walls::toggleWallX+(400+walls::halfWidth)/25.4;
  p.state[2]=90*PoseEKF::rad;
  p.P[0][0]=4;
  p.P[2][2]=0.1;
  double e;
  double projectedX=0;
  assert(walls::orbitError(p,401,420,e,&projectedX));
  same(e,0); same(projectedX,p.state[0]);
  // The same angle on a nearby obstruction must not steer the orbit.
  assert(!walls::orbitError(p,208,220,e));
  assert(!walls::orbitError(p,0,420,e));
  walls::Window w;
  double readings[4]={0,401,0,455};
  for (int i=0;i<6;++i) w.sample(p,readings);
  assert(!w.used[0]);
  readings[1]+=18; readings[3]=438;
  w.sample(p,readings); w.sample(p,readings); w.interrupt();
  w.sample(p,readings); w.sample(p,readings);
  assert(!w.used[0]);
  w.sample(p,readings);
  assert(w.used[0] && w.sources==10);
  p.state[2]=-265*PoseEKF::rad;
  walls::HeadingWindow yaw;
  for (int i=0;i<4;++i) yaw.sample(p,401,420);
  assert(!yaw.used);
  yaw.sample(p,150,750); // single bad pair in a stationary window
  yaw.sample(p,401,420);
  assert(yaw.used && p.heading() < -265 && p.heading()>=-270);
  double fixed=p.heading();
  yaw.sample(p,401,420);
  same(p.heading(),fixed);
}

static void laneTests() {
  using walls::Lane;
  using walls::LaneReset;
  // Each mount's calibrated 400 mm chassis gap. Only the facing side may
  // reset its coordinate, even when all sensors return plausible values.
  const double x=walls::toggleWallX+(400+walls::halfWidth)/25.4;
  const double y=walls::endWallY+(400+walls::halfWidth)/25.4;
  double readings[]={418,401,410,420};
  for (Lane lane : {Lane::faceA, Lane::faceLoader, Lane::faceB, Lane::crossing, Lane::midfield}) {
    for (int direction : {-1,1}) {
      LaneReset track(lane);
      PoseEKF p;
      p.state[0]=x-1;
      const double wallY=lane==Lane::faceB ?
        walls::endWallY+(400+walls::halfWidth)*cos(26*PoseEKF::rad)/25.4 : y;
      p.state[1]=wallY-1;
      p.state[2]=(track.heading+360)*PoseEKF::rad;
      p.state[3]=21;
      p.lastTracker=23;
      p.wheelArc=2;
      p.P[0][0]=p.P[1][1]=4;
      p.P[0][1]=p.P[1][0]=0.75;
      p.P[2][2]=0.02;
      const int axis=lane==Lane::faceA || lane==Lane::midfield ? 0 : 1;
      const double measured=axis ? wallY : x;
      const double other=p.state[1-axis];
      for (int i=0;i<2;++i) track.sample(p,readings);
      same(p.state[axis],measured-1);
      double bad[]={0,401,410,340};
      track.sample(p,bad);
      track.sample(p,readings);
      track.sample(p,readings);
      assert(!track.fixes);
      track.sample(p,readings);
      assert(track.fixes==1 && track.sources()==(lane==Lane::faceB ? 1u : 10u));
      same(p.state[axis],measured); same(p.state[1-axis],other);
      same(p.P[0][1],0); same(p.P[1][0],0);
      same(p.travel(),21); same(p.lastTracker,23); same(p.wheelArc,2);
      // Synthetic steady lateral drift in odometry. Reversing the chassis
      // reverses the expected yaw correction for the same discrepancy.
      for (int i=1;i<=12;++i) {
        p.state[3]=21+direction*i*0.5;
        p.state[axis]=measured-i*0.03;
        track.sample(p,readings);
        if (i<12) assert(track.fixes==1);
      }
      assert(track.fixes==2);
      if (lane==Lane::faceLoader) {
        assert(track.squared);
        same(track.yawChange,0);  // The pair measures parallel directly.
      } else assert(track.yawChange*direction*(lane==Lane::faceB ? 1 : -1)>0);
      assert(fabs(track.yawChange)<=5.00001);
      same(p.travel(),21+direction*6);
      same(p.lastTracker,23); same(p.wheelArc,2);
    }
  }
  PoseEKF p;
  p.state[1]=y;
  LaneReset approach(Lane::faceLoader);
  for (int i=0;i<4;++i) approach.sample(p,readings);
  assert(!approach.fixes);  // Wrong heading.
  p.state[2]=180*PoseEKF::rad;
  double nearObject[]={0,125,0,137};
  for (int i=0;i<4;++i) approach.sample(p,nearObject);
  assert(!approach.fixes);
  for (int i=0;i<3;++i) approach.sample(p,readings);
  // A small, sustained 15 mm step must not be interpreted as a turn.
  double step[]={0,386,0,405};
  for (int i=1;i<=15;++i) {
    p.state[3]=i*0.5;
    approach.sample(p,i<9 ? readings : step);
  }
  assert(approach.fixes==1);
  same(p.heading(),180); same(p.state[1],y);
  p.state[1]=-57.56+0.5;
  assert(approach.turnError(p,5,0,false,-57.56)>approach.turnError(p,1,0,false,-57.56));
  assert(approach.turnError(p,1,0,false,-57.56)>0);
  p.state[1]=-57.56-0.5;
  assert(approach.turnError(p,1,0,false,-57.56)<0);
}

static void filterTests() {
  PoseEKF p;
  const double arc=90*PoseEKF::rad;
  p.step(10*arc,90,(10+PoseEKF::offset)*arc);
  same(p.state[0],10); same(p.state[1],10); same(p.heading(),90);
  double travel=p.travel();
  p.observe(0,30,0.05,0.6,1);
  assert(p.state[0]<=10.60001 && fabs(p.heading()-90)<=1.00001);
  same(travel,p.travel());
  const double oldX=p.state[0], oldY=p.state[1], oldArc=p.wheelArc;
  p.resetWallAxis(2,450*PoseEKF::rad,4*PoseEKF::rad);
  same(p.heading(),450); same(p.state[0],oldX); same(p.state[1],oldY);
  same(p.wheelArc,oldArc); same(p.travel(),travel);
  for (int i=0;i<4;++i) if (i!=2) {
    same(p.P[i][2],0); same(p.P[2][i],0);
  }
  p.resetWallAxis(3,-5,1);
  same(p.travel(),travel);
  double prior=p.P[3][3];
  for (int i=0;i<500;++i) p.step(0,0,p.lastTracker);
  same(p.P[3][3],prior);
  PoseEKF slip;
  for (int i=1;i<=100;++i) slip.step(0.5,0,0.2*i);
  assert(fabs(slip.state[0]-20)<0.05);
  same(slip.heading(),0);
  // A spinning drive wheel with stationary tracking must not drag the pose.
  for (int i=0;i<80;++i) slip.step(0.4,0,20);
  assert(fabs(slip.state[0]-20)<0.05);
  for (int i=0;i<15000;++i) {
    const double a=4*sin(i*0.2), ds=0.5*cos(i*0.01);
    p.step(ds,a,p.lastTracker+ds+PoseEKF::offset*a*PoseEKF::rad);
    if (i%7==0) p.observe(i%3,0.2,0.15,0.6,1);
    for (int j=0;j<4;++j) {
      assert(isfinite(p.state[j]) && isfinite(p.P[j][j]) && p.P[j][j]>=0);
      for (int k=0;k<4;++k) same(p.P[j][k],p.P[k][j]);
    }
  }
}

static void particleTests() {
  // Along a 30-degree diagonal, rear and right beams see different walls.
  // Synthesize raw mm for a displaced robot. No direct lane resets here.
  PoseEKF p;
  p.state[0]=17;
  p.state[1]=-37;
  p.state[2]=30*PoseEKF::rad;
  p.P[0][0]=p.P[1][1]=2;
  p.P[2][2]=PoseEKF::rad*PoseEKF::rad;
  p.state[3]=p.lastTracker=17;
  const double x=18.6, y=-38.6, c=cos(p.state[2]);
  const double right=(y-walls::endWallY)*25.4/c-walls::halfWidth+18;
  const double rear=(x-walls::toggleWallX)*25.4/c-walls::halfLength+10;
  const double ranges[4]={right,0,rear,0};
  bool used[2]={};
  walls::WallMCL mcl;
  mcl.begin(p);
  for (int i=0;i<5;++i) mcl.sample(p,ranges,used);
  assert(!used[0] && !used[1]);
  mcl.sample(p,ranges,used);
  assert(used[0] && used[1] && mcl.sources==5 && mcl.resamples>0);
  assert(p.state[0]>17 && p.state[0]<=18.25 && p.state[1]<-37 && p.state[1]>=-38.25);
  same(p.heading(),30); same(p.travel(),17); same(p.lastTracker,17);
  double mass=0;
  for (auto &q:mcl.cloud) mass+=q.w;
  same(mass,1);
  // A reserved axis, a bad beam or intermittent returns must never move it.
  mcl.begin(p);
  for (int i=0;i<8;++i) mcl.sample(p,ranges,used);
  assert(!mcl.updates);
  used[0]=used[1]=false;
  const double missing[4]={NAN,0,0,0}, blocked[4]={100,130,110,0};
  for (int i=0;i<20;++i) {
    mcl.sample(p,missing,used);
    mcl.sample(p,blocked,used);
    mcl.sample(p,ranges,used);
  }
  assert(!mcl.updates && !used[0] && !used[1]);
  // A beam aimed near a corner cannot choose between adjacent walls.
  walls::WallMCL::Beam b;
  p.state[0]=walls::toggleWallX+25;
  p.state[1]=walls::endWallY+25;
  p.state[2]=45*PoseEKF::rad;
  assert(walls::WallMCL::beam(p,2,(sqrt(2.)*25-7.875)*25.4+10,b)<0);
}

int main() {
  startTests();
  tapeWallTests();
  encoderTests();
  wallTests();
  laneTests();
  filterTests();
  particleTests();
  puts("Monte Carlo, startup, encoder, wall, two-way lane reset, yaw and EKF stability tests passed");
}
