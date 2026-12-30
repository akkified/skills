#pragma once
#include "match_toggles.h"
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdint>

// The competition callbacks only publish data. The main loop owns the LCD.
namespace brainmap {
using matchtoggle::Color;
constexpr uint32_t background=0x0d1622, tile=0x1b2b3d, grid=0x37495d,
                   muted=0xa0b4c8, white=0xf3f8fc, aqua=0x30e1cc, amber=0xffbd54;
constexpr int edge=12, pitch=36, size=6*pitch, farEdge=edge+size;
struct Team { uint32_t rgb; const char *name; };
inline Team team(Color c) {
  switch (c) {
    case Color::red:    return {0xff303d, "RED"};
    case Color::blue:   return {0x287aff, "BLUE"};
    case Color::yellow: return {0xffd224, "YELLOW"};
    default:            return {grid, "UNSET"};
  }
}

// Only the opening can be mirrored. One preset per valid combination keeps
// incompatible choices (such as a mirrored loader route) off the screen.
enum class Route : uint8_t { full, loader, preloadLeft, preloadRight, threeLeft, threeRight };
enum class Field : uint8_t { automatic, practice, competition };
struct Selection {
  Route route;
  Field field;
  bool loaderOnly() const { return route==Route::loader; }
  bool mirrored() const { return route==Route::preloadLeft || route==Route::threeLeft; }
  bool preloadOnly() const { return route==Route::preloadLeft || route==Route::preloadRight; }
  bool openingOnly() const { return preloadOnly() || route==Route::threeLeft || route==Route::threeRight; }
  int pins() const { return preloadOnly() ? 1 : openingOnly() ? 3 : loaderOnly() ? 6 : 9; }
  double width() const {
    return field==Field::practice ? 144.0 : field==Field::competition ? 140.41 : 0;
  }
};

struct Button {
  int x,y,w,h;
  bool contains(int px,int py) const {
    return px>=x && px<x+w && py>=y && py<y+h;
  }
};
struct RouteButton { Button box; Route route; const char *name; };
constexpr RouteButton routes[] = {
  {{ 12, 47,224,42}, Route::full,         "Full 9 - Right"},
  {{244, 47,224,42}, Route::loader,       "Loader only (6)"},
  {{ 12, 95,224,42}, Route::preloadLeft,  "Preload left"},
  {{244, 95,224,42}, Route::preloadRight, "Preload right"},
  {{ 12,143,224,42}, Route::threeLeft,    "3 pins left"},
  {{244,143,224,42}, Route::threeRight,   "3 pins right"}
};
struct FieldButton { Button box; Field field; const char *name; };
constexpr FieldButton fields[] = {
  {{116,193,110,40}, Field::automatic,   "Auto"},
  {{234,193,108,40}, Field::practice,    "144"},
  {{350,193,118,40}, Field::competition, "140.41"}
};
constexpr Button mapButton{328,5,140,36}, setupButton{363,8,105,43};
inline const char *routeName(Route route) {
  for (const auto &button:routes) if (button.route==route) return button.name;
  return "Unknown";
}

struct Pixel { int x,y; };
struct Marker {
  double x,y,h,span; // Chassis center in inches, heading in radians, field width.
  bool reliable;
  bool visible() const {
    return span>0 && isfinite(h) &&
           x>=walls::toggleWallX && x<=walls::toggleWallX+span &&
           y>=walls::endWallY && y<=walls::endWallY+span;
  }
  // Starting wall at the bottom. +X goes up, +Y goes left, positive turns go left.
  Pixel center() const {
    return {farEdge-int(round((y-walls::endWallY)*size/span)),
            farEdge-int(round((x-walls::toggleWallX)*size/span))};
  }
};

// Cache the original 25-pixel diagnostic rows, including partial updates like
// A1/A2/A3. Never wait for a lock held by a competition task that can be stopped.
struct Line {
  static constexpr int width=48;
  std::atomic<char> chars[width]{};
  void write(const char *s,int col=0) {
    for (int i=col; i<width; ++i) {
      if (!*s && col) break;
      chars[i].store(*s ? *s++ : ' ',std::memory_order_relaxed);
    }
  }
  void read(char (&s)[width+1]) const {
    for (int i=0; i<width; ++i) s[i]=chars[i].load(std::memory_order_relaxed);
    int n=width;
    while (n && (s[n-1]==' ' || !s[n-1])) --n;
    s[n]=0;
  }
};

class View {
  Line lines[9], driver;
  bool buffered=false;
  enum class Page { setup, map, diagnostics };
  std::atomic<Page> page{Page::setup};
  // The V5 supports native atomic integers. Store both choices in a single
  // word so a competition start can never see half a touchscreen update.
  static unsigned encode(Selection s) {
    return static_cast<unsigned>(s.route) | (static_cast<unsigned>(s.field)<<8);
  }
  std::atomic<unsigned> selected{encode({Route::full,Field::automatic})};
  std::atomic<float> x{0},y{0},h{0},span{0};
  std::atomic<bool> reliable{false};
  std::atomic<unsigned> sequence{0};
  Marker last{};
  void message(int px,int py,const char *fmt,va_list args) {
    const int row=py/25-1;
    if (row<0 || row>=9 || px<10) return;
    char s[Line::width+1];
    vsnprintf(s,sizeof(s),fmt,args);
    lines[row].write(s,(px-10)/10);
  }

  template<class Screen>
  static void button(Screen &s,Button rect,const char *label,bool active,bool compact=false) {
    const int x=rect.x, y=rect.y, mid=y+rect.h/2;
    s.setPenWidth(1);
    s.setPenColor(active ? aqua : grid);
    s.setFillColor(active ? aqua : tile);
    s.drawRectangle(x,y,rect.w,rect.h);
    s.setPenColor(active ? background : white);
    s.setFont(compact ? vex::fontType::mono15 : vex::fontType::mono20);
    if (active && !compact) {
      s.setPenWidth(3);
      s.drawLine(x+9,mid,x+14,mid+5);
      s.drawLine(x+14,mid+5,x+23,mid-6);
      s.setPenWidth(1);
    }
    const int tx=compact ? x+(rect.w-int(strlen(label))*9)/2 : x+32;
    s.printAt(tx,mid+(compact ? 5 : 7),false,"%s",label);
    s.setFillColor(background);
  }

  template<class Screen>
  static void setup(Screen &s,Selection choice,Color color) {
    const Team chosen=team(color);
    s.setPenWidth(1);
    s.setPenColor(white);
    s.setFont(vex::fontType::mono20);
    s.printAt(12,30,false,"AUTON");
    s.setPenColor(chosen.rgb);
    s.setFillColor(chosen.rgb);
    s.drawRectangle(194,14,26,17);
    s.setFillColor(background);
    s.setFont(vex::fontType::mono15);
    s.setPenColor(muted);
    s.printAt(229,29,false,"%s",chosen.name);
    button(s,mapButton,"FIELD MAP >",false,true);
    for (const auto &item:routes) button(s,item.box,item.name,item.route==choice.route);
    s.setFont(vex::fontType::mono15);
    s.setPenColor(muted);
    s.printAt(12,218,false,"FIELD (in)");
    for (const auto &item:fields) button(s,item.box,item.name,item.field==choice.field,true);
  }

  template<class Screen>
  static void field(Screen &s,const Marker &m) {
    s.setPenWidth(1);
    s.setFillColor(tile);
    s.setPenColor(muted);
    s.drawRectangle(edge,edge,size,size);
    s.setPenColor(grid);
    for (int i=1; i<6; ++i) {
      const int p=edge+pitch*i;
      s.drawLine(p,edge+1,p,farEdge-1);
      s.drawLine(edge+1,p,farEdge-1,p);
    }
    // Neutral goal rings and four wall toggles are landmarks, not sensed colors.
    s.setPenColor(muted);
    s.setPenWidth(2);
    const Pixel goals[]={{2,1},{4,1},{1,2},{5,2},{3,3},{1,4},{5,4},{2,5},{4,5}};
    for (auto g:goals) s.drawCircle(edge+pitch*g.x,edge+pitch*g.y,5);
    s.setPenWidth(4);
    s.setPenColor(amber);
    for (int p : {edge,farEdge}) {
      s.drawLine(100,p,140,p);
      s.drawLine(p,100,p,140);
    }
    if (m.visible()) {
      const Pixel c=m.center();
      const double sn=sin(m.h),cs=cos(m.h);
      const int w=round(walls::halfWidth/walls::mmPerIn*size/m.span);
      const int l=round(walls::halfLength/walls::mmPerIn*size/m.span);
      // Rotate offsets in the robot's own right/forward axes, including the arrow.
      auto stroke=[&](int r,int f,int r2,int f2) {
        s.drawLine(c.x+int(round(r*cs-f*sn)),c.y-int(round(r*sn+f*cs)),
                   c.x+int(round(r2*cs-f2*sn)),c.y-int(round(r2*sn+f2*cs)));
      };
      s.setPenWidth(2);
      s.setPenColor(m.reliable ? aqua : muted);
      for (int i=-l; i<=l; ++i) stroke(-w,i,w,i);
      s.setPenColor(white);
      stroke(-w,-l,w,-l);
      stroke(w,-l,w,l);
      stroke(w,l,-w,l);
      stroke(-w,l,-w,-l);
      s.setPenColor(background);
      s.setPenWidth(3);
      stroke(0,-6,0,7);
      stroke(-6,1,0,7);
      stroke(6,1,0,7);
    }
    s.setPenWidth(1);
    s.setFillColor(background);
  }

 public:
  Selection selection() const {
    const unsigned value=selected.load();
    return {static_cast<Route>(value&255),static_cast<Field>(value>>8)};
  }
  void showMap() { page.store(Page::map); }

  // Called once per screen press. No motor commands, blocking or screen I/O.
  void touch(int px,int py,bool editable) {
    const Page current=page.load();
    if (current==Page::diagnostics) { showMap(); return; }
    if (current==Page::map) {
      page.store(editable && setupButton.contains(px,py) ? Page::setup : Page::diagnostics);
      return;
    }
    if (!editable || mapButton.contains(px,py)) { showMap(); return; }
    Selection next=selection();
    for (const auto &item:routes) if (item.box.contains(px,py)) next.route=item.route;
    for (const auto &item:fields) if (item.box.contains(px,py)) next.field=item.field;
    selected.store(encode(next));
  }

  void printAt(int px,int py,const char *fmt,...) {
    va_list args;
    va_start(args,fmt);
    message(px,py,fmt,args);
    va_end(args);
  }
  void printAt(int px,int py,bool,const char *fmt,...) {
    va_list args;
    va_start(args,fmt);
    message(px,py,fmt,args);
    va_end(args);
  }
  void driverStatus(const char *text) { driver.write(text); }
  void clearPose() {
    span.store(0);
    // The field controller can end a callback halfway through publish().
    sequence.fetch_and(~1u);
  }
  void publish(const PoseEKF &p,const field::Map &map,bool confident=true) {
    // A frame overlapping a pose update keeps the previous complete sample.
    const unsigned start=sequence.load() & ~1u;
    sequence.store(start+1);
    x.store(p.state[0]);
    y.store(p.state[1]);
    h.store(p.state[2]);
    span.store(map.xMax-map.xMin);
    reliable.store(confident);
    sequence.store(start+2);
  }
  Marker snapshot() {
    const unsigned before=sequence.load();
    Marker m{x.load(),y.load(),h.load(),span.load(),reliable.load()};
    if (!(before&1) && before==sequence.load()) last=m;
    return last;
  }

  template<class Screen>
  void refresh(Screen &s,Color color,bool enabled,bool inAuton,bool running,bool editable) {
    if (!buffered) {
      s.render(false,false);
      buffered=true;
    }
    s.clearScreen(background);
    s.setFillColor(background);
    s.setFont(vex::fontType::mono15);
    char text[Line::width+1];
    const Selection choice=selection();
    const Page current=page.load();
    if (current==Page::setup) {
      if (editable) {
        setup(s,choice,color);
        s.render(false,false);
        return;
      }
      showMap();
    }
    if (current==Page::diagnostics) {
      s.setPenColor(white);
      for (int i=0; i<9; ++i) {
        lines[i].read(text);
        s.printAt(10,19+22*i,false,"%s",text);
      }
      s.setPenColor(aqua);
      s.printAt(10,226,false,"Tap for field map");
      s.render(false,false);
      return;
    }

    const Marker m=snapshot();
    field(s,m);
    const Team chosen=team(color);
    s.setPenColor(chosen.rgb);
    s.setFillColor(chosen.rgb);
    s.drawRectangle(251,17,44,26);
    s.setFillColor(background);
    s.setPenColor(muted);
    s.printAt(308,23,false,editable ? "TEAM" : "TEAM COLOR");
    s.setFont(editable ? vex::fontType::mono15 : vex::fontType::mono20);
    s.setPenColor(white);
    s.printAt(308,45,false,"%s",chosen.name);
    if (editable) button(s,setupButton,"AUTON",false,true);
    s.setPenColor(grid);
    s.drawLine(251,58,466,58);
    s.drawLine(251,125,466,125);
    s.drawLine(251,201,466,201);
    s.setFont(vex::fontType::mono15);
    s.setPenColor(muted);
    s.printAt(251,80,false,"X (in)");
    s.printAt(325,80,false,"Y (in)");
    s.printAt(401,80,false,"H (deg)");
    s.setFont(vex::fontType::mono20);
    s.setPenColor(white);
    if (m.visible()) {
      s.printAt(251,106,false,"%.1f",m.x);
      s.printAt(325,106,false,"%.1f",m.y);
      const int degrees=int(round(remainder(m.h/PoseEKF::rad,360.0)));
      s.printAt(401,106,false,"%d",(degrees+360)%360);
    } else {
      for (int px : {251,325,401}) s.printAt(px,106,false,"--");
    }

    const bool driving=enabled && !inAuton;
    s.setFont(vex::fontType::mono15);
    s.setPenColor(aqua);
    s.printAt(251,147,false,"%s",driving ? "DRIVER" : running ? "AUTON" :
              inAuton ? "AUTON ENDED" : m.visible() ? "LAST POSITION" : "READY");
    s.setPenColor(white);
    if (driving && !m.visible()) {
      s.printAt(251,168,false,"Rear square on toggle");
      s.printAt(251,188,false,"Hold Up for 0.6 s");
    } else {
      if (driving) driver.read(text);
      else if (running) lines[8].read(text);
      else if (m.visible() || inAuton) lines[2].read(text);
      else snprintf(text,sizeof(text),"%s",routeName(choice.route));
      s.printAt(251,168,false,"%.23s",text);
      if (m.visible() && !m.reliable) {
        s.setPenColor(amber);
        s.printAt(251,188,false,"Low confidence");
      } else if (!driving && !running && !inAuton && !m.visible()) {
        s.setPenColor(muted);
        s.printAt(251,188,false,"%s",choice.loaderOnly() ? "Start facing A" : "Start at toggle 1");
      } else if (!driving && (inAuton || m.visible())) {
        lines[running ? 6 : 8].read(text);
        s.printAt(251,188,false,"%.23s",text);
      }
    }
    s.setPenColor(muted);
    s.printAt(251,225,false,"Tap for diagnostics");
    s.render(false,false);
  }
};
} // namespace brainmap
