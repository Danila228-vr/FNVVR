#pragma once
#include "vr_math.h"
#include "vr_occlusion_rules.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace dxvk {
  // A separate shape for each rigid mesh. Thin items must retain their
  // thickness even when the item and its support share a single voxel.
  struct VrPropBounds {
    VrVector3 centre, half;
    bool fit(const VrVector3* v,unsigned count) {
      if (!v || count<3) return false;
      auto lo=v[0],hi=v[0];
      for (unsigned i=0;i<count;++i) {
        auto p=v[i];
        if (!(std::abs(p.x)<1e5f && std::abs(p.y)<1e5f && std::abs(p.z)<1e5f)) return false;
        lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
        hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
      }
      centre=(lo+hi)*.5f;
      half=(hi-lo)*.5f;
      return vrDot(half,half)>1.e-6f;
    }
  };

  struct VrPropBox {
    VrVector3 centre;
    float reach;
    struct Axis { VrVector3 dir; float extent; } axes[3];

    bool place(const VrPropBounds& local,const std::array<float,13>& t) {
      centre={t[9],t[10],t[11]};
      float lengths[3]={local.half.x,local.half.y,local.half.z};
      float offsets[3]={local.centre.x,local.centre.y,local.centre.z};
      for (int i=0;i<3;i++) {
        VrVector3 dir={t[i],t[i+3],t[i+6]};
        if (!(std::abs(vrDot(dir,dir)-1)<.01f)) return false;
        centre=centre+dir*(t[12]*offsets[i]);
        lengths[i]*=std::abs(t[12]);
        axes[i]={dir,std::max(.08f,lengths[i])};
      }
      std::sort(lengths,lengths+3);
      if (!(lengths[2]>=.2f && lengths[2]<=120 && lengths[1]>.05f)) return false;
      reach=std::clamp(lengths[1]*1.35f,1.25f,10.f);
      return std::isfinite(vrDot(centre,centre));
    }

    // Project the expanded box, using the exact asymmetric projection of
    // this eye. The fragment program does the distance test in game units.
    bool rect(const float* view,const VrDepthProjection& ray,VrVector3 eye,float* bounds) const {
      bounds[0]=bounds[1]=1;
      bounds[2]=bounds[3]=0;
      VrVector3 corners[8];
      auto includePoint=[&](VrVector3 c) {
        float u=std::clamp((c.x/c.z-ray.left)/ray.width,0.f,1.f);
        float v=std::clamp((c.y/c.z-ray.top)/ray.height,0.f,1.f);
        bounds[0]=std::min(bounds[0],u); bounds[1]=std::min(bounds[1],v);
        bounds[2]=std::max(bounds[2],u); bounds[3]=std::max(bounds[3],v);
      };
      constexpr float nearZ=.01f;
      unsigned behind=0;
      for (int i=0;i<8;i++) {
        auto p=centre-eye;
        for (int j=0;j<3;j++)
          p=p+axes[j].dir*((i&(1<<j) ? 1.f : -1.f)*(axes[j].extent+reach));
        auto component=[&](int k) {return view[k]*p.x+view[k+4]*p.y+view[k+8]*p.z;};
        auto& c=corners[i];
        c={component(0),component(1),component(2)};
        if (c.z>=nearZ) includePoint(c);
        else ++behind;
      }
      if (behind==8) return false;
      // Clip crossing edges as well. A nearby off-axis item must never
      // turn into a fullscreen draw just because it straddles the eye.
      if (behind) for (int i=0;i<8;++i) {
        auto a=corners[i];
        if (a.z>=nearZ) continue;
        for (int j=0;j<3;++j) {
          auto b=corners[i^(1<<j)];
          if (b.z<nearZ) continue;
          auto cut=a+(b-a)*((nearZ-a.z)/(b.z-a.z));
          cut.z=nearZ;
          includePoint(cut);
        }
      }
      return bounds[0]<bounds[2] && bounds[1]<bounds[3];
    }
  };

  struct VrPropAo {
    struct Cached {
      uintptr_t data=0, vertices=0, buffer=0;
      unsigned count=0, frame=0;
      VrPropBounds bounds;
    };
    std::unordered_map<uintptr_t,Cached> cache;
    std::vector<VrVector3> scratch;
    std::vector<VrPropBox> boxes;
    unsigned nodes=0, fallback=0;
    void update(VrVector3 eye,float range,unsigned frame);
  };
}
