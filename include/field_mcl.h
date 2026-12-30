#pragma once
#include "wall_sensors.h"

// Field-map Monte Carlo localization. Runs on every pose update, on every
// drive and turn, and feeds the EKF a bounded correction each cycle instead
// of overwriting it. Unlike the gated wall resets, it keeps the evidence from
// a reading that disagrees with odometry by several inches, so a large error
// is pulled back in over about a second instead of being thrown away.
namespace field {

// The four inside wall faces, in inches, in the starting chassis frame.
// +X forward at the start, +Y left. This is the VEX drawing; tape practice
// sets its own measured map in resetPose().
struct Map { double xMin, xMax, yMin, yMax; };
constexpr Map competitionMap{walls::toggleWallX, walls::toggleWallX + walls::fieldWidth,
                          walls::endWallY, walls::endWallY + walls::fieldWidth};

struct Estimate { double x, y, h, sx, sy, sh; };

struct MCL {
  static constexpr int N = 300;
  struct Particle { double x, y, h, w; };
  Particle cloud[N], next[N];
  Map map = competitionMap;
  unsigned seed = 0x2468u;
  int updates = 0, resamples = 0;
  bool ready = false;
  // Which axes the last update's beams actually measured. A beam on a side
  // wall says nothing about how far along that wall the robot is.
  bool seesX = false, seesY = false;

  double uniform() {
    seed = 1664525u*seed + 1013904223u;
    return ((seed >> 8) + 0.5) / 16777216.0;
  }
  // Sum of four uniforms: close to a unit normal, cheap and bounded.
  double gauss() { return 1.732*(uniform()+uniform()+uniform()+uniform()-2.0); }

  void init(double x, double y, double h, double spreadIn, double spreadRad) {
    seed = 0x2468u; // Repeatable from the same sensor trace.
    updates = resamples = 0;
    for (auto &q : cloud)
      q = {x + spreadIn*gauss(), y + spreadIn*gauss(), h + spreadRad*gauss(), 1.0/N};
    ready = true;
  }

  // Body-frame motion from the wheels: ds inches of center travel, dh radians.
  void predict(double ds, double dh) {
    if (!ready || (ds == 0 && dh == 0)) return;
    const double a = fabs(ds), b = fabs(dh);
    for (auto &q : cloud) {
      const double forward = ds + (0.04*a + 0.003)*gauss();
      const double side = 0.025*a*gauss();
      const double turn = dh + (0.04*b + 0.002*a)*gauss();
      const double mid = q.h + turn/2, c = cos(mid), s = sin(mid);
      q.x += forward*c - side*s;
      q.y += forward*s + side*c;
      q.h += turn;
    }
  }

  // Distance in inches from sensor i on pose (x, y, h) to the first wall,
  // and the cosine between the beam and that wall's normal.
  double expected(double x, double y, double h, int i, double &facing) const {
    const auto &m = walls::mounts[i];
    const double c = cos(h), s = sin(h);
    const double ox = x + (m.forwardMM*c - m.leftMM*s)/walls::mmPerIn;
    const double oy = y + (m.forwardMM*s + m.leftMM*c)/walls::mmPerIn;
    const double beam = h + m.angle*PoseEKF::rad;
    const double dx = cos(beam), dy = sin(beam);
    const double tx = dx > 1e-6 ? (map.xMax-ox)/dx : dx < -1e-6 ? (map.xMin-ox)/dx : 1e9;
    const double ty = dy > 1e-6 ? (map.yMax-oy)/dy : dy < -1e-6 ? (map.yMin-oy)/dy : 1e9;
    facing = tx < ty ? fabs(dx) : fabs(dy);
    return fmin(tx, ty);
  }

  // Raw mm for ports 4, 5, 6, 7 (0 = no return). The anchor is the current
  // EKF pose; a few particles are redrawn around it after each resample so
  // the cloud can always recover. Returns the number of beams used.
  int update(const double raw[4], double ax, double ay, double ah,
             double backDs = 0, double backDh = 0) {
    if (!ready) return 0;
    Estimate mean;
    estimate(mean);
    double z[4];
    bool use[4];
    int used = 0;
    seesX = seesY = false;
    for (int i = 0; i < 4; ++i) {
      use[i] = false;
      if (!(raw[i] >= 60 && raw[i] <= 1900)) continue;
      const auto &m = walls::mounts[i];
      z[i] = walls::calibratedMM(raw[i], m.at200, m.at400, m.inset)/walls::mmPerIn;
      double facing;
      const double mh = mean.h - backDh;
      const double e = expected(mean.x - backDs*cos(mean.h - backDh/2), mean.y - backDs*sin(mean.h - backDh/2), mh, i, facing);
      // Shallow beams slide along (or through) clear walls; far walls are
      // beyond the sensor's useful range. Neither carries position.
      if (facing < 0.55 || e > 72) continue;
      use[i] = true;
      // The beam ends on an X wall (constant x) or a Y wall.
      {
        const auto &mm = walls::mounts[i];
        const double c = cos(mh), s = sin(mh);
        const double ox = mean.x + (mm.forwardMM*c - mm.leftMM*s)/walls::mmPerIn;
        const double beam = mh + mm.angle*PoseEKF::rad;
        const double hitX = ox + e*cos(beam);
        if (fabs(hitX-map.xMin) < 0.5 || fabs(hitX-map.xMax) < 0.5) seesX = true;
        else seesY = true;
      }
      ++used;
    }
    if (!used) return 0;
    double best = -1e300;
    double logw[N];
    for (int k = 0; k < N; ++k) {
      const Particle &q = cloud[k];
      double lw = log(q.w);
      for (int i = 0; i < 4; ++i) {
        if (!use[i]) continue;
        double facing;
        const double qh = q.h - backDh;
        const double e = expected(q.x - backDs*cos(q.h - backDh/2), q.y - backDs*sin(q.h - backDh/2), qh, i, facing);
        const double sigma = 0.6 + 0.03*e;
        const double r = (z[i]-e)/sigma;
        const double hit = exp(-0.5*r*r)/(sigma*2.5066);
        // Something in front of the wall (a goal, the loader, a hand).
        const double shortReturn = z[i] < e && e > 1 ? 1.0/e : 0;
        lw += log(0.75*hit + 0.15*shortReturn + 0.10/80.0);
      }
      logw[k] = lw;
      if (lw > best) best = lw;
    }
    double total = 0, squared = 0;
    for (int k = 0; k < N; ++k) {
      cloud[k].w = exp(logw[k]-best);
      total += cloud[k].w;
    }
    for (auto &q : cloud) {
      q.w /= total;
      squared += q.w*q.w;
    }
    ++updates;
    if (1.0/squared < N*0.5) resample(ax, ay, ah);
    return used;
  }

  void resample(double ax, double ay, double ah) {
    double u = uniform()/N, cumulative = cloud[0].w;
    int j = 0;
    for (int i = 0; i < N; ++i, u += 1.0/N) {
      while (j < N-1 && u > cumulative) cumulative += cloud[++j].w;
      next[i] = cloud[j];
      // Small jitter keeps copies of one particle from collapsing together.
      next[i].x += 0.05*gauss();
      next[i].y += 0.05*gauss();
      next[i].h += 0.002*gauss();
      next[i].w = 1.0/N;
    }
    // Recovery: 3% of the cloud is redrawn widely around the EKF pose.
    for (int i = 0; i < N; i += 33)
      next[i] = {ax + 5*gauss(), ay + 5*gauss(), ah + 0.05*gauss(), 1.0/N};
    for (int i = 0; i < N; ++i) cloud[i] = next[i];
    ++resamples;
  }

  bool estimate(Estimate &e) const {
    if (!ready) return false;
    double x = 0, y = 0, c = 0, s = 0;
    for (const auto &q : cloud) {
      x += q.w*q.x;
      y += q.w*q.y;
      c += q.w*cos(q.h);
      s += q.w*sin(q.h);
    }
    const double h = atan2(s, c);
    double vx = 0, vy = 0, vh = 0;
    for (const auto &q : cloud) {
      const double dh = remainder(q.h - h, 2*3.141592653589793);
      vx += q.w*(q.x-x)*(q.x-x);
      vy += q.w*(q.y-y)*(q.y-y);
      vh += q.w*dh*dh;
    }
    e = {x, y, h, sqrt(vx), sqrt(vy), sqrt(vh)};
    return true;
  }
};
}
