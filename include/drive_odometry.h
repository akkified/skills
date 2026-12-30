#pragma once
#include <math.h>

// V5 motor_group::position returns only the first encoder. Track the three
// motors individually, with a fresh baseline whenever one reconnects.
struct DriveSide {
  double previous[3] = {};
  bool ready[3] = {};

  // Missing motors are represented by NaN. Values and deltas are in degrees.
  bool sample(double a, double b, double c, double &degrees) {
    const double values[] = {a,b,c};
    double delta[3];
    int n = 0;
    for (int i=0; i<3; ++i) {
      if (ready[i] && isfinite(values[i])) {
        double change = values[i] - previous[i];
        int j = n++;
        while (j && delta[j-1] > change) { delta[j] = delta[j-1]; --j; }
        delta[j] = change;
      }
      ready[i] = isfinite(values[i]);
      previous[i] = values[i];
    }
    if (!n) { degrees = 0; return false; }
    if (n == 3) degrees = delta[1];
    else degrees = (delta[0] + delta[n-1]) / 2;
    return true;
  }
};
