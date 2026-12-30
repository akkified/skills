// Host only: clang++ -std=c++11 -Iinclude tests/wall_test.cpp -o /tmp/wall_test
#include <initializer_list>
#include "wall_sensors.h"
#include <cassert>
#include <cstdio>

static void goalReturnTests() {
  using namespace walls;
  // Center the rear ray exactly on the corner on the diagonal to B.
  // A rear-only reading cannot tell which wall it hit.
  const double h=26*PoseEKF::rad;
  for (int paired=0;paired<=1;++paired) {
    PoseEKF p;
    LaneReset side(Lane::faceB,true);
    GoalReturn goal;
    for (int i=0;i<5;++i) {
      const double d=24+0.5*i;
      p.state[0]=toggleWallX+d*cos(h)+1;
      p.state[1]=endWallY+d*sin(h);
      p.state[2]=h;
      p.lastTracker=p.state[3]=d;
      const double mid=(d*cos(h)/sin(h))*mmPerIn-halfWidth;
      const double front=mid+spacing*cos(h)/sin(h);
      double ranges[4]={0,paired ? front+1 : 0,d*mmPerIn-halfLength+10,paired ? mid+20 : 0};
      goal.sample(p,side,ranges);
      assert(p.travel()==d && p.lastTracker==d);
      if (i==2) assert(fabs(p.state[0]-(toggleWallX+d*cos(h)+(paired ? 0 : 1)))<1e-6);
    }
    assert(goal.fixes==paired && goal.sources==(paired ? 14u : 0u));
  }
  // A frozen rear value can look plausible for several samples at low
  // speed. It cannot authorize a position correction on the return to A.
  LaneReset side(Lane::faceA,true);
  GoalReturn goal;
  PoseEKF p;
  p.state[2]=90*PoseEKF::rad;
  double ranges[4]={0,0,24*mmPerIn-halfLength+10,0};
  for (int i=0;i<12;++i) {
    p.lastTracker=i*0.3;
    p.state[1]=endWallY+23+p.lastTracker;
    goal.sample(p,side,ranges);
  }
  assert(!goal.fixes && !goal.sources);
}

int main() {
  goalReturnTests();
  PoseEKF p;
  walls::Observation obs;
  // Verify chassis-edge measurements, including the midpoint between samples.
  for (double t : {0.0, 0.5, 1.0}) {
    double edge = 200 + t*200;
    p.state[0] = edge/25.4;
    assert(walls::project(p,2,190+t*220,obs) && obs.axis==0 && fabs(obs.residual)<1e-6);
    p.state[1] = walls::endWallY + (edge+walls::halfWidth)/25.4;
    assert(walls::project(p,0,205+t*213,obs) && obs.axis==1 && fabs(obs.residual)<1e-6);
  }
  assert(walls::calibratedMM(600,205,418,15)==597);
  assert(walls::calibratedMM(100,190,410,10)==120);
  p.state[0] = 10;
  p.state[2] = -90*PoseEKF::rad;
  double edge = (10+7.875-7.125)*25.4;
  double range = 208 + (edge-200)*193/200;
  assert(walls::project(p,0,205+(edge-200)*213/200,obs) && obs.axis==0 && fabs(obs.residual)<1e-6);
  assert(!walls::project(p,0,20,obs) && !walls::project(p,0,150,obs));
  p.state[2] = 90*PoseEKF::rad;
  double e;
  for (double t : {0.0, 0.5, 1.0}) {
    double front = 208 + 193*t, middle = 220 + 200*t;
    p.state[0] = walls::toggleWallX + (200+200*t+walls::halfWidth)/25.4;
    assert(walls::project(p,1,front,obs) && obs.axis==0 && fabs(obs.residual)<1e-6);
    assert(walls::project(p,3,middle,obs) && obs.axis==0 && fabs(obs.residual)<1e-6);
    assert(walls::parallelError(front,middle,e) && fabs(e)<1e-6);
  }
  p.state[0] = 10;
  assert(walls::parallelError(385,420,e) && e < -10);
  assert(walls::parallelError(417,420,e) && e > 10);
  assert(!walls::parallelError(0,400,e) && !walls::parallelError(700,400,e));
  // Raw jumps must not snap the pose to a nearby pin.
  walls::Window w;
  double ranges[4]={0,range+25.4,0,0};
  p.P[0][0]=4;
  w.sample(p,ranges);
  w.sample(p,ranges);
  assert(p.state[0]==10);
  w.sample(p,ranges);
  assert(p.state[0]>10 && p.state[0]<=10.60001);
  double prev=p.state[0];
  w.sample(p,ranges);
  assert(p.state[0]==prev);
  // A 20-degree angled reverse. Generate ranges from a true Y one inch
  // above the estimate, including the two different mounting positions.
  PoseEKF pickup;
  pickup.state[1] = -16;
  pickup.state[2] = -160 * PoseEKF::rad;
  pickup.P[1][1] = 9;
  double pair[4] = {};
  for (int i : {1,3}) {
    auto m = walls::mounts[i];
    double h = pickup.state[2];
    pair[i] = ((walls::endWallY + 15)*25.4 - m.forwardMM*sin(h))/cos(h)
              - m.leftMM - m.inset + m.at400 - 400;
  }
  walls::Window check;
  double blocked[4] = {0,pair[1],0,pair[3]-50};
  double missing[4] = {0,0,0,pair[3]};
  for (int i=0; i<4; ++i) check.sample(pickup,blocked,true);
  for (int i=0; i<4; ++i) check.sample(pickup,missing,true);
  assert(!check.used[1] && pickup.state[1]==-16);
  for (int i=0; i<3; ++i) check.sample(pickup,pair,true);
  assert(check.used[1] && pickup.state[1]>-16 && pickup.state[1]<=-15.4);
  assert(!walls::project(pickup,1,pair[1],obs));
  pickup.state[2] = -117 * PoseEKF::rad;
  assert(!walls::project(pickup,1,pair[1],obs,true));
  // At the loader turn, 4 inches from the rear edge means a center
  // distance of 11.875 in. An angled view from B uses the beam normal.
  PoseEKF turn;
  turn.state[2]=90*PoseEKF::rad;
  assert(fabs(walls::turnClearance(turn,true,4*25.4-10)-11.875)<1e-6);
  assert(isinf(walls::turnClearance(turn,true,0)));
  assert(isinf(walls::turnClearance(turn,false,130)));
  // A frozen first reading cannot drag a later dropout past the turn.
  walls::RearApproach stopped;
  for (int i=0;i<25;++i) {
    const double travel=-0.1*i;
    turn.state[1]=walls::endWallY+14+travel;
    assert(isinf(stopped.sample(turn,200,16,travel)));
  }
  assert(stopped.fixes==0);
  walls::RearApproach moving;
  for (int i=0;i<=10;++i) {
    const double travel=-0.25*i;
    turn.state[1]=walls::endWallY+17+travel; // Tracker estimate is 3 inches off.
    const double gap=14+travel;
    const double r=(gap-7.875)*25.4-10;
    const double d=moving.sample(turn,r,walls::turnClearance(turn,true,r),travel);
    if (i>=3) assert(fabs(d-gap)<1e-6);
  }
  assert(fabs(moving.sample(turn,0,INFINITY,-3)-11)<1e-6);
  assert(isinf(moving.sample(turn,0,INFINITY,-5.2)));
  turn.state[2]=26*PoseEKF::rad;
  double raw=(12/cos(turn.state[2])-7.125)*25.4+5;
  assert(fabs(walls::turnClearance(turn,false,raw)-12)<1e-6);
  // A heading observation while stationary must not add wheel travel.
  PoseEKF q;
  q.P[2][2]=0.1;
  q.correct(2,0.1,0.01);
  q.step(0,0,0);
  assert(q.travel()==0);
  puts("Wall geometry, gating, steering sign and EKF tests passed");
}
