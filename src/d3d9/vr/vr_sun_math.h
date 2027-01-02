#pragma once
#include "vr_types.h"
#include <algorithm>
#include <cmath>
#include <array>

namespace dxvk {
  struct VrSunBudget {
    // Limit sustained CPU time as well as work in an individual slice.
    unsigned next=0;
    bool allow(unsigned frame, double aoMs, bool coldStart) const {
      return coldStart || (frame>=next && (aoMs<1.5 || frame-next>=4));
    }
    void spent(unsigned frame,double ms) {
      next=frame+unsigned(std::clamp(std::ceil(ms/.55),2.,12.));
    }
  };

  // A missing glare sample must never blank an existing bake. A missing
  // clock freezes the first valid direction instead of using wall time.
  struct VrSunClock {
    int hour=-1;
    VrVector3 light={};
    bool sample(int now,VrVector3 unit) {
      if (VrSunClock::valid(light) && (now<0 || now==hour)) return false;
      if (!valid(unit)) return false;
      if (hour<0 && valid(light)) { hour=now; return false; }
      hour=now;
      light=unit;
      return true;
    }
    static bool valid(VrVector3 v) { return v.x*v.x+v.y*v.y+v.z*v.z>.99f; }
  };

  // Orthographic light camera. Rows map absolute game positions to D3D clip space.
  struct VrSunMap {
    float row[3][4] = {};
    VrVector3 centre, light;
    float radius = 0, reach = 0, texel = 0;

    static float dot3(VrVector3 a, VrVector3 b) {
      return a.x*b.x+a.y*b.y+a.z*b.z;
    }
    static VrVector3 cross3(VrVector3 a, VrVector3 b) {
      return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
    }
    static VrVector3 unit(VrVector3 a) {
      float d = std::sqrt(dot3(a,a));
      if (!std::isfinite(d) || d<1.e-5f) return {};
      return {a.x/d,a.y/d,a.z/d};
    }
    static float project(const float* r, VrVector3 p) {
      return r[0]*p.x+r[1]*p.y+r[2]*p.z+r[3];
    }
    void setup(VrVector3 head, VrVector3 sun, float extent, unsigned size) {
      centre=head;
      light=unit(sun);
      radius=extent;
      reach=std::max(4096.f,2.f*radius);
      texel=2.f*radius/size;
      // Near the north/south horizon the old cross product lost precision
      // and rolled the grid with minute changes in elevation.
      // Smooth tangent frame over the entire upper hemisphere.
      float k=1.f/(1.f+std::max(0.f,light.z));
      VrVector3 x={1.f-light.x*light.x*k,-light.x*light.y*k,-light.x};
      VrVector3 y=cross3(light,x);
      auto axis = [&](int i,VrVector3 a) {
        row[i][0]=a.x/radius;
        row[i][1]=a.y/radius;
        row[i][2]=a.z/radius;
        row[i][3]=-std::round(dot3(a,head)/texel)*texel/radius;
      };
      axis(0,x);
      axis(1,y);
      row[2][0]=-light.x/(2*reach);
      row[2][1]=-light.y/(2*reach);
      row[2][2]=-light.z/(2*reach);
      row[2][3]=.5f+std::round(dot3(light,head)/texel)*texel/(2*reach);
    }
    // A 2x2 filter reaches <1 texel on either axis. Twice the maximum
    // polygon depth slope covers the worst diagonal tap. Compute it once
    // per triangle in the light pass, independent of eye derivatives.
    static constexpr float casterSlope=2.f;
    std::array<float,3> bias() const {
      float unit=texel/(2.f*reach);
      return {std::max(.10f,.55f*texel)/(2.f*reach),0.f,2.f/unit};
    }
    bool overlaps(VrVector3 p, float r) const {
      return std::abs(project(row[0],p))<=1+r/radius
          && std::abs(project(row[1],p))<=1+r/radius
          && std::abs(project(row[2],p)-.5f)<=.5f+r/(2*reach);
    }
  };

  // Four pages in each direction, wrapped at fixed light-space coordinates.
  // The resident window follows exterior CELL streaming. A retained page
  // always has the same viewport, projection and depth quantisation.
  struct VrSunTile {
    int x=0,y=0;
    bool operator==(VrSunTile b) const { return x==b.x && y==b.y; }
    unsigned slot() const { return (unsigned(x)&3)+4*(unsigned(y)&3); }
    VrSunTile offset(int i) const { return {x+i%4,y+i/4}; }
  };

  struct VrSunLayout {
    VrSunMap basis;
    void setup(VrVector3 light,float span,unsigned size) {
      basis.setup({},light,span*.5f,size);
      basis.reach=524288.f;
      basis.row[2][0]=-basis.light.x/(2*basis.reach);
      basis.row[2][1]=-basis.light.y/(2*basis.reach);
      basis.row[2][2]=-basis.light.z/(2*basis.reach);
    }
    VrSunTile window(VrVector3 cell) const {
      return {int(std::round(.5f*basis.project(basis.row[0],cell)))-2,
              int(std::round(-.5f*basis.project(basis.row[1],cell)))-2};
    }
    // Rank pending pages by distance to their edges. This affects only
    // work order. A walk never changes the projection of a resident tile.
    unsigned nextPage(VrSunTile origin,VrVector3 point,unsigned pending) const {
      float u=.5f*basis.project(basis.row[0],point)-origin.x;
      float v=-.5f*basis.project(basis.row[1],point)-origin.y;
      unsigned best=16;
      float distance=0;
      for (unsigned i=0;i<16;++i) {
        if (!(pending&(1u<<i))) continue;
        float dx=std::max(0.f,std::abs(u-(i%4+.5f))-.5f);
        float dy=std::max(0.f,std::abs(v-(i/4+.5f))-.5f);
        float d=dx*dx+dy*dy;
        if (best==16 || d<distance) { best=i; distance=d; }
      }
      return best;
    }
    VrSunMap page(VrSunTile t) const {
      auto map=basis;
      map.row[0][3]=-2.f*t.x-1;
      map.row[1][3]= 2.f*t.y+1;
      return map;
    }
  };
}
