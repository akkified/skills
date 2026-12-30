#pragma once
#include "field_mcl.h"
#include <string>

// One motor drives all three rollers. Only the facing roller supplies color.
namespace matchtoggle {
enum class Side { none, left, right, rear };
enum class Color { unknown, red, yellow, blue };
enum class Command { stop, down, opposite };

inline Color target(const std::string &name) {
  if (name=="red") return Color::red;
  if (name=="yellow") return Color::yellow;
  if (name=="blue") return Color::blue;
  return Color::unknown;
}

inline Color classify(double hue, double brightness) {
  if (!isfinite(brightness) || brightness<=2 || !(hue>=0 && hue<=360)) return Color::unknown;
  if (hue<30 || hue>=305) return Color::red;
  return hue<100 ? Color::yellow : Color::blue;
}

struct Mounts {
  // Inches along the chassis, positive toward the claw for the sides,
  // positive left for the rear. These are roller centers, not range sensors.
  double leftForward, rightForward, rearLeft;
};

struct Contact {
  Side side;
  int wall;
};

// Override field, Appendix A and definition of Toggle. Each 25.8-inch
// toggle runs along the middle of its wall. Test the roller, not the axle.
inline Contact facing(const PoseEKF &p, const field::Map &map, Mounts offset) {
  const double c=cos(p.state[2]), s=sin(p.state[2]);
  const double cx=(map.xMin+map.xMax)/2, cy=(map.yMin+map.yMax)/2;
  const double halfWidth=walls::halfWidth/walls::mmPerIn;
  const double halfLength=walls::halfLength/walls::mmPerIn;
  struct Roller { Side side; double forward, left, nx, ny; };
  const Roller rollers[] = {
    {Side::left, offset.leftForward, halfWidth, -s, c},
    {Side::right, offset.rightForward, -halfWidth, s, -c},
    {Side::rear, -halfLength, offset.rearLeft, -c, -s}
  };
  const double minFacing=cos(30*PoseEKF::rad);
  for (const auto &r : rollers) {
    const double x=p.state[0]+c*r.forward-s*r.left;
    const double y=p.state[1]+s*r.forward+c*r.left;
    const bool xWall=fabs(r.nx)>=minFacing;
    if (!xWall && fabs(r.ny)<minFacing) continue;
    const int wall=xWall ? (r.nx<0 ? 0 : 1) : (r.ny<0 ? 2 : 3);
    const double gap=xWall ? (r.nx<0 ? x-map.xMin : map.xMax-x)
                           : (r.ny<0 ? y-map.yMin : map.yMax-y);
    const double along=xWall ? y-cy : x-cx;
    // Allow for pose error, an angled chassis and the roller sticking out.
    // The corresponding optical sensor must still detect a nearby face.
    if (gap>=-2.5 && gap<=3.5 && fabs(along)<=12.9) return {r.side,wall};
  }
  return {Side::none,-1};
}

// Second trigger, independent of the map: a roller counts as at a wall when
// the distance sensor on the same side puts the chassis edge within maxGap
// inches of it. Gaps are NAN with no reading. The left rail has two sensors
// (port 7 beside the roller, port 5 3.5 in ahead); when both read, they must
// agree on an angle under 30 degrees. The optical sensor must still see a
// toggle face before anything spins, exactly as with a map contact.
struct SideGaps { double left, leftFront, right, rear; };
inline Side nearWall(SideGaps g, double maxGap) {
  double left=isfinite(g.left) ? g.left : g.leftFront;
  if (isfinite(g.left) && isfinite(g.leftFront) && fabs(g.left-g.leftFront)>3.5*tan(30*PoseEKF::rad))
    left=NAN;
  Side best=Side::none;
  double closest=maxGap;
  const struct { Side side; double gap; } sides[]={{Side::left,left},{Side::right,g.right},{Side::rear,g.rear}};
  for (const auto &c : sides)
    if (isfinite(c.gap) && c.gap<=closest) { closest=c.gap; best=c.side; }
  return best;
}

// The wall a roller faces from the heading alone, numbered as in facing().
inline int wallFacing(double heading, Side side) {
  const double c=cos(heading), s=sin(heading);
  const double nx=side==Side::left ? -s : side==Side::right ? s : -c;
  const double ny=side==Side::left ? c : side==Side::right ? -c : -s;
  return fabs(nx)>=fabs(ny) ? (nx<0 ? 0 : 1) : (ny<0 ? 2 : 3);
}

// Merge the wall-sensor contact with the map contact. The wall sensors come
// first: they measure the wall directly and can't drift. The map is the
// backup, for a toggle the side sensor can't see (no reading, or the rail
// too angled). A running attempt keeps its side while either source still
// reports it, so one dropping out mid-turn doesn't stop the roller.
inline Contact combine(Contact map, Contact wall, Side watching, int station) {
  if (watching!=Side::none && (map.side==watching || wall.side==watching)) return {watching,station};
  if (wall.side!=Side::none) return wall;
  return map;
}

inline const char *label(Side s) {
  if (s==Side::left) return "LEFT";
  if (s==Side::right) return "RIGHT";
  if (s==Side::rear) return "REAR";
  return "--";
}

// No sleeps or motor access. The driver loop submits one sample every tick.
struct Assist {
  bool enabled=true;
  bool manual=false, locked=false;
  Side watching=Side::none;
  int station=-1;
  double began=0, matching=-1, wrong=-1, clearSince=-1, lost=-1;
  bool wasB=false, wasA=false, wasDown=false, waitForRelease=false;
  Command direction=Command::down;

  void stopAndLock() {
    manual=false;
    locked=true;
    watching=Side::none;
    matching=wrong=lost=clearSince=-1;
  }

  // read(side) returns unknown when absent, unplugged or too dark.
  // In automatic mode no other optical sensor can vote on the color.
  template<class Read>
  Command step(double now, Color wanted, Contact contact, bool located,
               bool down, bool b, bool a, bool cancel, Read read) {
    const bool tapB=b && !wasB;
    const bool tapDown=down && !wasDown;
    const bool switchMode=a && !wasA;
    wasB=b;
    wasA=a;
    wasDown=down;
    if (!down && !b) waitForRelease=false;
    if (cancel || (down && b) || waitForRelease || wanted==Color::unknown) {
      // Releasing just B after a two-button cancel must not restart Down.
      waitForRelease=down || b;
      stopAndLock();
      return Command::stop;
    }
    if (switchMode) {
      enabled=!enabled;
      waitForRelease=down || b;
      stopAndLock();
      // An explicit re-enable can start a fresh check at the same toggle.
      if (enabled) locked=false;
      return Command::stop;
    }

    if (tapDown || tapB) {
      // A Down tap turns the toggle to the team color: a timed, color-seeking
      // attempt in the usual direction. B does the same the opposite way.
      // Either one supersedes a running attempt and works with or without
      // a map. Holding the button longer does nothing more.
      manual=true;
      locked=false;
      direction=tapDown ? Command::down : Command::opposite;
      began=now;
      matching=wrong=lost=-1;
      watching=Side::none;
      station=contact.wall;
    }

    if (locked) {
      // A target flash or a brief pose dropout cannot retrigger the motor.
      if (located && (contact.side==Side::none || (station>=0 && contact.wall!=station))) {
        if (clearSince<0) clearSince=now;
        if (now-clearSince>=250) locked=false;
      } else clearSince=-1;
      return Command::stop;
    }

    if (!manual && watching==Side::none) {
      if (!enabled || !located || contact.side==Side::none) return Command::stop;
      if (read(contact.side)==Color::unknown) return Command::stop;
      watching=contact.side;
      station=contact.wall;
      direction=Command::down;
      began=now;
    }

    if (now-began>=2200 || (!manual && (!located || contact.side!=watching ||
                                       contact.wall!=station))) {
      stopAndLock();
      return Command::stop;
    }

    if (manual && watching==Side::none) {
      // A Down or B tap can start before contact. Prefer a mapped sensor, then
      // a single visible face. Never choose arbitrarily between two faces.
      if (located && contact.side!=Side::none && read(contact.side)!=Color::unknown)
        watching=contact.side;
      else {
        for (Side side : {Side::left,Side::right,Side::rear}) {
          if (read(side)==Color::unknown) continue;
          if (watching!=Side::none) { stopAndLock(); return Command::stop; }
          watching=side;
        }
      }
      if (watching==Side::none) return direction;
    }

    const Color seen=read(watching);
    if (seen==Color::unknown) {
      // Brake immediately through gaps between faces. Retain the same
      // sensor briefly, then require a fresh pass or another manual tap.
      matching=wrong=-1;
      if (lost<0) lost=now;
      if (now-lost>=140) stopAndLock();
      return Command::stop;
    }
    lost=-1;
    if (seen==wanted) {
      wrong=-1;
      if (matching<0) matching=now;
      if (now-matching>=120) stopAndLock();
      return Command::stop;
    }
    matching=-1;
    if (wrong<0) wrong=now;
    return manual || now-wrong>=40 ? direction : Command::stop;
  }
};
} // namespace matchtoggle
