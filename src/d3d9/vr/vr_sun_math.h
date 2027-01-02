#pragma once
#include "vr_types.h"
#include <algorithm>
#include <cmath>
#include <array>

namespace dxvk {
  struct VrSunBudget {
    // Limit sustained CPU time as well as work in an individual slice.
    unsigned next=0;
    bool allow(unsigned frame, double aoMs, bool missingFar) const {
      return missingFar || (frame>=next && (aoMs<1.5 || frame-next>=4));
    }
    void spent(unsigned frame,double ms) {
      next=frame+unsigned(std::clamp(std::ceil(ms/.55),2.,12.));
    }
  };

  struct VrSunDirection {
    VrVector3 light={};
    unsigned missing=0;
    VrVector3 sample(VrVector3 unit) {
      // The glare node can disappear for a few frames. Only bridge
      // missing samples, never a valid below-horizon direction.
      if (unit.x==0 && unit.y==0 && unit.z==0 && missing<8) {
        ++missing;
        return light;
      }
      if (unit.x!=0 || unit.y!=0 || unit.z!=0) missing=0;
      light=unit;
      return light;
    }
  };

  // Retain a light basis through small changes of the glare node.
  // Recentring alone must not rotate the shadow texel grid.
  inline VrVector3 vrSunBasis(VrVector3 previous,VrVector3 sun) {
    float cosine=previous.x*sun.x+previous.y*sun.y+previous.z*sun.z;
    return cosine>=.999985f ? previous : sun;
  }

  // Orthographic light camera. Rows map absolute game positions to D3D clip space.
  struct VrSunMap {
    static constexpr float radii[3]={.16f,.46f,1.18f};
    static constexpr float splits[3]={.12f,.36f,1.f};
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
    // A translated eye only consumes margin along the light camera's
    // axes. Motion along the light ray has a much larger depth budget.
    float drift(VrVector3 head) const {
      VrVector3 d={head.x-centre.x,head.y-centre.y,head.z-centre.z};
      auto shift=[&](unsigned i) {
        return std::abs(row[i][0]*d.x+row[i][1]*d.y+row[i][2]*d.z);
      };
      return std::max({shift(0),shift(1),2.f*shift(2)});
    }
    // Inner maps have a parent. As the player walks, shrink only the
    // outer blend ring, retaining high resolution around both eyes.
    // 4% covers the texel snap, PCF footprint and edge fade even at 128.
    float split(VrVector3 head,unsigned i) const {
      return std::clamp((.96f-drift(head))*radii[i],0.f,splits[i]);
    }
    float weight(VrVector3 head,VrVector3 sun) const {
      float a=std::clamp((.52f-drift(head))/.12f,0.f,1.f);
      float b=std::clamp((dot3(light,sun)-.9995f)/.0003f,0.f,1.f);
      return std::min(a,b);
    }
    bool covers(VrVector3 head,VrVector3 sun,float extent,unsigned i=2) const {
      return radius==extent && drift(head)<=(i==2 ? .12f : .52f) && dot3(light,sun)>=.9995f;
    }
    bool partialFar(VrVector3 head,VrVector3 sun,float extent) const {
      return radius==extent && drift(head)<=.30f && dot3(light,sun)>=.9995f;
    }
    bool stale(VrVector3 head,VrVector3 sun,float extent,unsigned i=2) const {
      return radius!=extent || drift(head)>(i==2 ? .08f : .16f) || dot3(light,sun)<.999985f;
    }
  };
}
