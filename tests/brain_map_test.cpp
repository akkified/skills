#include "vex.h"
#include "brain_map.h"
using namespace brainmap;

// Record the actual drawing calls, including the shaft of the claw arrow.
struct LCD : vex::brain::Display {
  int selectedX=0, selectedY=0, selectedFieldX=0;
  std::string text;
  int rings=0;
  uint32_t pen=0, swatch=0;
  Pixel tip{};
  void clearScreen(uint32_t) { rings=0; swatch=0; text.clear(); tip={}; }
  void setPenColor(uint32_t c) { pen=c; }
  void drawRectangle(int x,int y,int w,int h) {
    assert(x>=0 && y>=0 && x+w<=480 && y+h<=240);
    if (x==12 && y==12) assert(w==h && w==216);
    if (w==44) swatch=pen;
    if (pen==aqua && w==224) {selectedX=x; selectedY=y;}
    if (pen==aqua && h==40) selectedFieldX=x;
  }
  void drawCircle(int,int,int) { ++rings; }
  void drawLine(int,int,int x2,int y2) {
    if (pen==background) tip={x2,y2};
  }
  void printAt(int x,int y,bool,const char *fmt,...) {
    char buf[80];
    va_list args;
    va_start(args,fmt);
    vsnprintf(buf,sizeof(buf),fmt,args);
    va_end(args);
    assert(x>=0 && x+int(strlen(buf))*9<=480 && y>0 && y<240);
    text+=buf;
    text+='\n';
  }
  bool shows(const char *str) const { return text.find(str)!=std::string::npos; }
};

int main() {
  LCD lcd;
  View v;
  v.refresh(lcd,Color::red,false,false,false,true);
  assert(lcd.shows("Full 9 - Right") && lcd.shows("Preload left") && lcd.shows("140.41"));
  assert(lcd.selectedX==12 && lcd.selectedY==47 && lcd.selectedFieldX==116);
  assert(v.selection().pins()==9 && v.selection().width()==0);
  v.touch(240,100,true);  // Gap between the buttons
  assert(v.selection().route==Route::full);
  v.touch(60,112,true);
  v.touch(380,210,true);
  v.refresh(lcd,Color::red,false,false,false,true);
  assert(lcd.selectedX==12 && lcd.selectedY==95 && lcd.selectedFieldX==350);
  assert(v.selection().mirrored() && v.selection().pins()==1 && v.selection().width()==140.41);
  v.touch(400,20,true); // Field map
  v.refresh(lcd,Color::red,false,false,false,true);
  assert(!lcd.tip.x && lcd.rings==9 && lcd.shows("Start at toggle 1") && lcd.shows("Preload left"));
  assert(lcd.swatch==team(Color::red).rgb && lcd.shows("RED"));

  v.touch(400,22,true); // Reopen settings
  v.touch(290,210,true);
  v.touch(352,70,true);
  assert(v.selection().pins()==6 && v.selection().width()==144 && !v.selection().mirrored());
  v.touch(260,160,false); // Locked before the LCD has redrawn
  assert(v.selection().loaderOnly());
  v.touch(400,22,true);
  v.refresh(lcd,Color::red,true,true,true,false);
  assert(lcd.rings==9 && !lcd.shows("Preload left"));
  v.touch(90,120,false);
  v.touch(90,120,false);
  assert(v.selection().loaderOnly());

  const field::Map tape{walls::toggleWallX,walls::toggleWallX+144,
                        walls::endWallY,walls::endWallY+144};
  PoseEKF p;
  p.state[0]=16.125; p.state[1]=-21; // A, two tiles from right and one up
  v.publish(p,tape);
  Pixel a=v.snapshot().center();
  assert(a.x==156 && a.y==192);
  p.state[0]=40.125; p.state[1]=-45; // B
  v.publish(p,tape);
  Pixel b=v.snapshot().center();
  assert(b.x==192 && b.y==156);

  p.state[0]=walls::toggleWallX+walls::fieldWidth/2;
  p.state[1]=walls::endWallY+walls::fieldWidth/2;
  const Pixel tips[]={{120,113},{113,120},{120,127},{127,120}};
  for (int i=0; i<4; ++i) {
    p.state[2]=90*i*PoseEKF::rad;
    v.publish(p,field::competitionMap);
    v.refresh(lcd,Color::blue,true,true,true,false);
    assert(lcd.tip.x==tips[i].x && lcd.tip.y==tips[i].y);
    assert(lcd.swatch==team(Color::blue).rgb && lcd.shows("BLUE"));
  }
  v.publish(p,field::competitionMap,false);
  v.refresh(lcd,Color::yellow,true,false,false,false);
  assert(lcd.tip.x && lcd.shows("Low confidence"));
  assert(lcd.swatch==team(Color::yellow).rgb && lcd.shows("YELLOW"));
  v.clearPose();
  v.refresh(lcd,Color::red,true,false,false,false);
  assert(!lcd.tip.x && lcd.shows("Hold Up"));
  p.state[2]=NAN;
  v.publish(p,field::competitionMap);
  assert(!v.snapshot().visible());

  v.touch(100,100,true);
  v.printAt(10,100,"A1 %.2fs",3.21);
  v.printAt(120,100,"A2 %.2fs",6.54);
  v.printAt(10,75,true,"STOP %d",7);
  v.refresh(lcd,Color::red,false,false,false,true);
  assert(!lcd.rings && lcd.shows("A1 3.21s") && lcd.shows("A2 6.54s") && lcd.shows("STOP 7"));
  v.touch(100,100,true);
  v.refresh(lcd,Color::red,false,false,false,true);
  assert(lcd.rings==9 && !lcd.shows("A2 6.54s"));
  printf("Brain map tests passed\n");
}
