#pragma once
// Anti-aliased 2D shapes for the simulator's interface: rounded panels and
// buttons, smooth lines, circles and filled polygons. MuJoCo's overlay has
// only hard-edged rectangles, which read as blocky once scaled. Each shape is
// a convex polygon drawn solid plus a one-pixel feather that fades to clear,
// so edges stay smooth without a multisampled framebuffer. Coordinates are
// framebuffer pixels with the origin at the bottom left, like mjrRect.
#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl.h>
#include <OpenGL/glext.h>
#else
#include <GL/gl.h>
#endif
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace ui {
using Color=std::array<float,4>;
struct Point { double x, y; };

// Draws in pixel space and restores every bit of GL state MuJoCo relies on.
class Scope {
 public:
  Scope(int width,int height){
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,width,0,height,-1,1);
    glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    glViewport(0,0,width,height);
    glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);glDisable(GL_SCISSOR_TEST);
    glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
  }
  ~Scope(){
    glMatrixMode(GL_MODELVIEW);glPopMatrix();
    glMatrixMode(GL_PROJECTION);glPopMatrix();
    glPopAttrib();
  }
  Scope(const Scope&)=delete;
  Scope& operator=(const Scope&)=delete;
};

inline Color with_alpha(Color color,float alpha){color[3]*=alpha;return color;}
inline Color mix(Color a,Color b,float t){
  return {a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t,a[3]+(b[3]-a[3])*t};
}

// Outward unit normals at each vertex of a closed counter-clockwise polygon.
inline std::vector<Point> vertex_normals(const std::vector<Point>& points){
  const size_t n=points.size();std::vector<Point> normals(n);
  for(size_t i=0;i<n;++i){
    const auto& prev=points[(i+n-1)%n];const auto& here=points[i];const auto& next=points[(i+1)%n];
    auto edge=[](Point a,Point b){const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
      return len>1e-9?Point{dy/len,-dx/len}:Point{0,0};};
    const Point a=edge(prev,here),b=edge(here,next);
    Point sum{a.x+b.x,a.y+b.y};const double len=std::hypot(sum.x,sum.y);
    normals[i]=len>1e-9?Point{sum.x/len,sum.y/len}:a;
  }
  return normals;
}
inline double signed_area(const std::vector<Point>& points){
  double area=0;
  for(size_t i=0;i<points.size();++i){const auto& a=points[i];const auto& b=points[(i+1)%points.size()];
    area+=a.x*b.y-b.x*a.y;}
  return area/2;
}
// A filled convex polygon. feather is the soft edge width in pixels; 0 draws a
// hard edge, which is right where two filled regions share a border.
inline void fill(std::vector<Point> points,Color color,double feather=1){
  if(points.size()<3||color[3]<=0)return;
  if(signed_area(points)<0)std::reverse(points.begin(),points.end());
  glColor4f(color[0],color[1],color[2],color[3]);
  glBegin(GL_TRIANGLE_FAN);
  for(const auto& p:points)glVertex2d(p.x,p.y);
  glEnd();
  if(feather<=0)return;
  const auto normals=vertex_normals(points);
  glBegin(GL_QUAD_STRIP);
  for(size_t k=0;k<=points.size();++k){const size_t i=k%points.size();
    glColor4f(color[0],color[1],color[2],color[3]);glVertex2d(points[i].x,points[i].y);
    glColor4f(color[0],color[1],color[2],0);
    glVertex2d(points[i].x+normals[i].x*feather,points[i].y+normals[i].y*feather);
  }
  glEnd();
}
// A closed outline of the given width centred on the polygon's edge.
inline void stroke(std::vector<Point> points,double width,Color color,double feather=1){
  if(points.size()<2||color[3]<=0)return;
  if(signed_area(points)<0)std::reverse(points.begin(),points.end());
  const auto normals=vertex_normals(points);const double half=width/2;
  auto band=[&](double from,double to,float alpha_from,float alpha_to){
    glBegin(GL_QUAD_STRIP);
    for(size_t k=0;k<=points.size();++k){const size_t i=k%points.size();
      glColor4f(color[0],color[1],color[2],color[3]*alpha_from);
      glVertex2d(points[i].x+normals[i].x*from,points[i].y+normals[i].y*from);
      glColor4f(color[0],color[1],color[2],color[3]*alpha_to);
      glVertex2d(points[i].x+normals[i].x*to,points[i].y+normals[i].y*to);
    }
    glEnd();
  };
  band(-half,half,1,1);
  if(feather>0){band(half,half+feather,1,0);band(-half,-half-feather,1,0);}
}
inline std::vector<Point> rounded_points(double left,double bottom,double width,double height,double radius){
  radius=std::clamp(radius,0.,std::min(width,height)/2);
  const int segments=std::clamp(int(radius/1.5),2,16);
  const double pi=3.14159265358979323846;
  const std::array<Point,4> centres{{{left+width-radius,bottom+radius},{left+width-radius,bottom+height-radius},
                                      {left+radius,bottom+height-radius},{left+radius,bottom+radius}}};
  std::vector<Point> points;
  for(int corner=0;corner<4;++corner){
    const double start=-pi/2+corner*pi/2;
    for(int s=0;s<=segments;++s){const double angle=start+s*(pi/2)/segments;
      points.push_back({centres[corner].x+radius*std::cos(angle),centres[corner].y+radius*std::sin(angle)});}
  }
  return points;
}
inline void rounded_rect(double left,double bottom,double width,double height,double radius,Color color){
  fill(rounded_points(left,bottom,width,height,radius),color);
}
inline void rounded_outline(double left,double bottom,double width,double height,double radius,
                            double line,Color color){
  stroke(rounded_points(left+line/2,bottom+line/2,width-line,height-line,std::max(0.,radius-line/2)),line,color);
}
inline std::vector<Point> circle_points(double cx,double cy,double radius){
  const int segments=std::clamp(int(radius*1.6),12,64);const double pi=3.14159265358979323846;
  std::vector<Point> points;
  for(int s=0;s<segments;++s){const double angle=2*pi*s/segments;
    points.push_back({cx+radius*std::cos(angle),cy+radius*std::sin(angle)});}
  return points;
}
inline void circle(double cx,double cy,double radius,Color color){fill(circle_points(cx,cy,radius),color);}
inline void ring(double cx,double cy,double radius,double line,Color color){
  stroke(circle_points(cx,cy,radius),line,color);
}
// A straight segment with round-feathered ends.
inline void line(Point from,Point to,double width,Color color){
  const double dx=to.x-from.x,dy=to.y-from.y,len=std::hypot(dx,dy);
  if(len<1e-9)return;
  const double nx=-dy/len*width/2,ny=dx/len*width/2;
  fill({{from.x+nx,from.y+ny},{from.x-nx,from.y-ny},{to.x-nx,to.y-ny},{to.x+nx,to.y+ny}},color);
}

// Text without the shaded box mjr_overlay draws behind every line. MuJoCo's
// fonts are ASCII-only, so anything else is replaced with a space.
enum class Align { Left, Center, Right };
inline std::string ascii(const std::string& value){
  std::string out;for(unsigned char ch:value)out+=(ch>=32&&ch<127)?char(ch):' ';return out;
}
inline int text_width(const mjrContext& con,int font,const std::string& value){
  int width=0;
  for(unsigned char ch:value)if(ch<127)width+=font==mjFONT_BIG?con.charWidthBig[ch]:con.charWidth[ch];
  return width;
}
inline int line_height(const mjrContext& con,int font){return font==mjFONT_BIG?con.charHeightBig:con.charHeight;}
// MuJoCo draws text with glBitmap, one call per glyph. On the AMD driver of the
// target Mac each call uploads texture data, so ~100 strings cost 20-35 ms a frame,
// and into a multisampled window far more (Step 12 profile, 2026-11-09). Each font is
// therefore rasterised once by MuJoCo itself into an atlas through a framebuffer
// object, and text is drawn as textured quads at integer pixel positions with
// nearest sampling: the same pixels as before, at a fraction of the cost.
struct GlyphAtlas {
  GLuint texture{};
  int scale{-1}, line{}, cell_w{}, cell_h{}, base{}, width{}, height{};
  const mjrContext* con{};
  static constexpr int cols=16, rows=6, first=32, last=126;
};
inline bool build_atlas(GlyphAtlas& a,const mjrContext& con,int font){
  const int line=line_height(con,font);int widest=0;
  for(int ch=GlyphAtlas::first;ch<=GlyphAtlas::last;++ch)
    widest=std::max(widest,font==mjFONT_BIG?con.charWidthBig[ch]:con.charWidth[ch]);
  if(line<=0||widest<=0)return false;
  a.line=line;a.cell_w=widest+8;a.cell_h=2*line;a.base=line/2;
  a.width=GlyphAtlas::cols*a.cell_w;a.height=GlyphAtlas::rows*a.cell_h;
  GLint previous=0;glGetIntegerv(GL_FRAMEBUFFER_BINDING_EXT,&previous);
  GLuint target=0,fbo=0;
  glGenTextures(1,&target);glBindTexture(GL_TEXTURE_2D,target);
  glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,a.width,a.height,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
  glBindTexture(GL_TEXTURE_2D,0);
  glGenFramebuffersEXT(1,&fbo);glBindFramebufferEXT(GL_FRAMEBUFFER_EXT,fbo);
  glFramebufferTexture2DEXT(GL_FRAMEBUFFER_EXT,GL_COLOR_ATTACHMENT0_EXT,GL_TEXTURE_2D,target,0);
  const bool complete=glCheckFramebufferStatusEXT(GL_FRAMEBUFFER_EXT)==GL_FRAMEBUFFER_COMPLETE_EXT;
  std::vector<unsigned char> rgba(static_cast<size_t>(a.width)*a.height*4);
  if(complete){
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glMatrixMode(GL_MODELVIEW);glPushMatrix();
    glViewport(0,0,a.width,a.height);glDisable(GL_SCISSOR_TEST);
    glClearColor(0,0,0,0);glClear(GL_COLOR_BUFFER_BIT);
    for(int ch=GlyphAtlas::first;ch<=GlyphAtlas::last;++ch){
      const int i=ch-GlyphAtlas::first;const char glyph[2]{char(ch),0};
      const int x=(i%GlyphAtlas::cols)*a.cell_w+4,y=(GlyphAtlas::rows-1-i/GlyphAtlas::cols)*a.cell_h+a.base;
      mjr_text(font,glyph,&con,float(x)/a.width,float(y)/a.height,1,1,1);
    }
    glReadPixels(0,0,a.width,a.height,GL_RGBA,GL_UNSIGNED_BYTE,rgba.data());
    glMatrixMode(GL_MODELVIEW);glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();
    glPopAttrib();
  }
  glBindFramebufferEXT(GL_FRAMEBUFFER_EXT,static_cast<GLuint>(previous));
  glDeleteFramebuffersEXT(1,&fbo);glDeleteTextures(1,&target);
  if(!complete)return false;
  std::vector<unsigned char> alpha(static_cast<size_t>(a.width)*a.height);
  for(size_t i=0;i<alpha.size();++i)alpha[i]=std::max({rgba[4*i],rgba[4*i+1],rgba[4*i+2]});
  if(!a.texture)glGenTextures(1,&a.texture);
  glBindTexture(GL_TEXTURE_2D,a.texture);
  glPixelStorei(GL_UNPACK_ALIGNMENT,1);
  glTexImage2D(GL_TEXTURE_2D,0,GL_ALPHA8,a.width,a.height,0,GL_ALPHA,GL_UNSIGNED_BYTE,alpha.data());
  glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
  glBindTexture(GL_TEXTURE_2D,0);
  a.scale=con.fontScale;a.con=&con;
  return true;
}
// The atlas for this context and font, rebuilt when the font scale changes; null if
// the platform has no framebuffer objects (text then falls back to mjr_text).
// --bitmap-text: draw with mjr_text as before the atlas, for comparison.
inline bool& bitmap_text(){static bool value=false;return value;}
inline GlyphAtlas* atlas(const mjrContext& con,int font){
  if(bitmap_text())return nullptr;
  static GlyphAtlas atlases[2];static bool failed[2]{};
  const int k=font==mjFONT_BIG?1:0;auto& a=atlases[k];
  if(failed[k])return nullptr;
  if(a.texture&&a.scale==con.fontScale&&a.con==&con&&a.line==line_height(con,font))return &a;
  if(!build_atlas(a,con,font)){failed[k]=true;return nullptr;}
  return &a;
}
// One line with its baseline at y, in framebuffer pixels.
inline void text(const mjrContext& con,int font,const std::string& value,double x,double y,Color color,
                 int width,int height,Align align=Align::Left){
  const std::string clean=ascii(value);if(clean.empty())return;
  if(align!=Align::Left){const int w=text_width(con,font,clean);x-=align==Align::Center?w/2.:w;}
  x=std::max(0.,x);y=std::max(0.,y);
  GlyphAtlas* a=atlas(con,font);
  glPushAttrib(GL_ALL_ATTRIB_BITS);
  glMatrixMode(GL_PROJECTION);glPushMatrix();glMatrixMode(GL_MODELVIEW);glPushMatrix();
  glViewport(0,0,width,height);glDisable(GL_SCISSOR_TEST);
  if(!a){
    mjr_text(font,clean.c_str(),&con,float(std::round(x)/width),float(std::round(y)/height),color[0],color[1],color[2]);
  }else{
    glMatrixMode(GL_PROJECTION);glLoadIdentity();glOrtho(0,width,0,height,-1,1);
    glMatrixMode(GL_MODELVIEW);glLoadIdentity();
    glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,a->texture);
    glTexEnvi(GL_TEXTURE_ENV,GL_TEXTURE_ENV_MODE,GL_MODULATE);
    glColor4f(color[0],color[1],color[2],1);
    const double u=1./a->width,v=1./a->height;
    double px=std::round(x)-4;const double py=std::round(y)-a->base;
    glBegin(GL_QUADS);
    for(unsigned char ch:clean){
      const int i=ch-GlyphAtlas::first;
      const double cx=(i%GlyphAtlas::cols)*a->cell_w,cy=(GlyphAtlas::rows-1-i/GlyphAtlas::cols)*a->cell_h;
      glTexCoord2d(cx*u,cy*v);glVertex2d(px,py);
      glTexCoord2d((cx+a->cell_w)*u,cy*v);glVertex2d(px+a->cell_w,py);
      glTexCoord2d((cx+a->cell_w)*u,(cy+a->cell_h)*v);glVertex2d(px+a->cell_w,py+a->cell_h);
      glTexCoord2d(cx*u,(cy+a->cell_h)*v);glVertex2d(px,py+a->cell_h);
      px+=font==mjFONT_BIG?con.charWidthBig[ch]:con.charWidth[ch];
    }
    glEnd();
    glBindTexture(GL_TEXTURE_2D,0);
  }
  glMatrixMode(GL_MODELVIEW);glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();
  glPopAttrib();
}
// A single line centred vertically in a box.
inline void label(const mjrContext& con,int font,const std::string& value,mjrRect box,Color color,
                  int width,int height,Align align=Align::Center,double padding=0){
  const int line=line_height(con,font);
  const double baseline=box.bottom+(box.height-line)/2.+line*.02;
  const double x=align==Align::Left?box.left+padding:align==Align::Right?box.left+box.width-padding:
                 box.left+box.width/2.;
  text(con,font,value,x,baseline,color,width,height,align);
}
// Left-aligned lines from the top of a box; the first line may be coloured as a title.
inline void paragraph(const mjrContext& con,int font,const std::string& value,double left,double top,
                      Color title,Color body,int width,int height,double pitch=0){
  const int line=line_height(con,font);if(pitch<=0)pitch=line*1.18;
  double baseline=top-line*.82;size_t start=0;bool first=true;
  while(start<=value.size()){
    const size_t end=value.find('\n',start);
    const std::string row=value.substr(start,end==std::string::npos?std::string::npos:end-start);
    text(con,font,row,left,baseline,first?title:body,width,height);
    first=false;baseline-=pitch;
    if(end==std::string::npos)break;
    start=end+1;
  }
}
}
