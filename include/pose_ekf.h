#pragma once
#include <math.h>

// Start frame: +x forward, +y left, positive turns left. Distances in inches.
// State = [x, y, yaw in radians, signed center travel].
// The wheel is 7.75 - 14.25/2 inches right of center (viewed from behind).
struct PoseEKF {
  static constexpr double rad = 3.141592653589793 / 180.0;
  static constexpr double offset = 0.625;
  double state[4] = {};
  double P[4][4] = {};
  double wheelArc = 0;
  double lastTracker = 0;

  double heading() const { return state[2] / rad; }
  double travel() const { return state[3]; }

  // Replace a wall-measured coordinate (X/Y in inches or yaw in radians).
  // Discard old correlations without changing wheel travel or tracker arc.
  void resetWallAxis(int axis, double position, double sigma) {
    if ((axis<0 || axis>2) || !isfinite(position) || !(sigma>0) || !isfinite(sigma)) return;
    state[axis]=position;
    for (int i=0;i<4;++i) P[axis][i]=P[i][axis]=0;
    P[axis][axis]=sigma*sigma;
  }

  // Scalar update. A wall fix must not change speed inferred from travel.
  // For that constrained gain, the Joseph form leaves P[3][3] unchanged
  // and gives the usual cross-covariance update everywhere else.
  void correct(int index, double residual, double variance) {
    double S = P[index][index] + variance;
    if (!(S > 0) || !isfinite(S) || !isfinite(residual)) return;
    double gain[4];
    for (int i = 0; i < 4; ++i) {
      gain[i] = P[i][index] / S;
      if (index == 3 || i != 3) state[i] += gain[i] * residual;
    }
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j)
        if (index == 3 || i != 3 || j != 3) P[i][j] -= gain[i] * S * gain[j];
  }

  // Raise measurement variance enough to bound the entire update, including
  // cross-coupled position and heading. Leave encoder travel physical.
  void observe(int index, double residual, double sigma, double maxIn, double maxDeg) {
    double variance = sigma*sigma;
    for (int i=0; i<3; ++i) {
      double limit = i == 2 ? maxDeg*rad : maxIn;
      variance = fmax(variance, fabs(P[i][index]*residual)/limit - P[index][index]);
    }
    correct(index, residual, variance);
  }

  void step(double ds, double turnDeg, double tracker) {
    if (ds == 0 && turnDeg == 0 && tracker == lastTracker) return;
    double a = turnDeg * rad;
    const double measured = tracker - lastTracker - offset*a;
    lastTracker = tracker;
    // Drive wheels can continue spinning against a guide. Treat disagreement
    // as extra motion uncertainty, with a deadband for encoder quantization.
    const double slip = fmax(0, fabs(measured-ds) - 0.08);
    double mid = state[2] + a / 2;
    const double chord = fabs(a) < 1e-6 ? 1 : sin(a/2)/(a/2);
    double c = cos(mid)*chord, s = sin(mid)*chord;
    state[0] += ds * c;
    state[1] += ds * s;
    state[2] += a;
    state[3] += ds;

    // F P F' + G Q G'. Noise values are initial estimates, not field calibration.
    double F[4][4] = {{1,0,-ds*s,0}, {0,1,ds*c,0}, {0,0,1,0}, {0,0,0,1}};
    double G[4][3] = {{c,-ds*s/2,-s}, {s,ds*c/2,c}, {0,1,0}, {1,0,0}};
    // Motion uncertainty grows with distance and rotation, not idle polls.
    double Q[3] = {0.025*fabs(ds) + 0.05*fabs(a) + 0.25*slip,
                   rad*rad*(0.12*fabs(ds) + 0.35*fabs(turnDeg) + slip),
                   0.01*fabs(ds) + 0.5*fabs(a) + 0.10*slip};
    double FP[4][4] = {};
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j)
        for (int k = 0; k < 4; ++k)
          FP[i][j] += F[i][k] * P[k][j];
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) {
        P[i][j] = 0;
        for (int k = 0; k < 4; ++k)
          P[i][j] += FP[i][k] * F[j][k];
        for (int k = 0; k < 3; ++k)
          P[i][j] += G[i][k] * Q[k] * G[j][k];
      }
    // Wall-based heading corrections do not physically turn the tracking wheel.
    wheelArc += offset * a;
    // Remove arc travel before fusing the tracker. A forward slip residual
    // alone cannot tell us which way the robot turned.
    correct(3, tracker - wheelArc - travel(), 0.03*0.03);
  }
};

inline double headingError(double target, double actual) {
  return remainder(target - actual, 360.0);
}
