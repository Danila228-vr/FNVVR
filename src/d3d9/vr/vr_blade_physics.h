#pragma once

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include "vr_math.h"
#include "vr_melee.h"

namespace dxvk {

  enum class VrEdge { Blunt, Hammer, Point, Sword, Chopper, Motor };
  enum class VrStrike { Brush, Bash, Cut, Thrust, Chop };

  inline VrVector3 vrBladeUnit(VrVector3 v) {
    float n=vrLength(v);
    return n>1.e-5f && std::isfinite(n) ? v*(1.f/n) : VrVector3{};
  }
  inline VrVector3 vrBladeCross(VrVector3 a,VrVector3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
  }
  inline VrVector3 vrBladeLimit(VrVector3 v,float bound) {
    float n=vrLength(v);
    return n>bound ? v*(bound/n) : v;
  }
  inline VrVector3 vrBladeAt(const VrSegment& s,float t) {
    return s.a+(s.b-s.a)*t;
  }

  struct VrBladeProfile {
    uintptr_t form=0;
    VrEdge edge=VrEdge::Blunt;
    float weight=1, radius=.025f, heel=.23f;
    bool longGrip=false;
    static VrBladeProfile classify(uintptr_t form,const char* path,float weight,bool both,bool motor) {
      VrBladeProfile p;
      p.form=form;
      p.weight=std::isfinite(weight) ? std::clamp(weight,.25f,40.f) : 1.f;
      p.longGrip=both;
      std::string name=path ? path : "";
      for (auto& ch:name) if (ch>='A' && ch<='Z') ch=char(ch+32);
      auto has=[&](const char* s){return name.find(s)!=std::string::npos;};
      if (motor) p.edge=VrEdge::Motor;
      else if (has("hammer") || has("sledge") || has("mallet") || has("golfclub")) {
        p.edge=VrEdge::Hammer; p.radius=.055f; p.heel=.70f;
      } else if (has("axe") || has("hatchet") || has("cleaver") || has("chopper")) {
        p.edge=VrEdge::Chopper; p.radius=.037f; p.heel=.62f;
      } else if (has("sword") || has("machete") || has("katana") || has("blade") ||
                 has("bumper") || has("saber") || has("shishkebab")) {
        p.edge=VrEdge::Sword; p.radius=.018f; p.heel=.16f;
      } else if (has("knif") || has("kniv") || has("dagger") || has("spear") ||
                 has("shiv") || has("ripper") || has("bayonet") || has("switchbl")) {
        p.edge=VrEdge::Point; p.radius=.014f; p.heel=.21f;
      }
      return p;
    }
  };

  // Measure reach from the equipped, transformed mesh. Average the outer
  // cap to avoid steering the point towards just one corner of a broad head.
  struct VrBladeFit {
    VrVector3 axis={}, sum={};
    float reach=0;
    unsigned count=0;
    void sample(VrVector3 local) {
      float d=vrDot(axis,local);
      if (!(d>0 && d<2.6f*VrGameUnitsPerMetre && vrLength(local)<2.7f*VrGameUnitsPerMetre)) return;
      if (d>reach+1.f) { sum={}; count=0; }
      reach=std::max(reach,d);
      if (d>=reach-1.f) { sum=sum+local; ++count; }
    }
    bool apply(VrBlade& blade) const {
      float old=vrLength(blade.tip);
      if (!count || !(reach>.48f*old && reach<1.32f*old)) return false;
      auto end=sum*(1.f/count);
      end=end+axis*(reach-vrDot(end,axis));
      if (vrDot(vrBladeUnit(end),axis)<.89f) return false;
      blade.tip=end;
      return true;
    }
  };

  // Filter in the player's moving reference frame. Neither locomotion nor
  // snap turning should impart speed to the edge. Grip orientation preserves roll.
  struct VrBladeMotion {
    VrGameCameraPose previous={};
    bool valid=false;
    static VrVector3 localDir(const VrGameCameraPose& body,VrVector3 v) {
      return {vrDot(body.forward,v),vrDot(body.up,v),vrDot(body.right,v)};
    }
    static VrVector3 worldDir(const VrGameCameraPose& b,VrVector3 v) {
      return b.forward*v.x+b.up*v.y+b.right*v.z;
    }
    VrGameCameraPose follow(VrGameCameraPose hand,const VrGameCameraPose& body,
        const VrBladeProfile& p,bool supported,float dt,bool& reset) {
      VrGameCameraPose q={localDir(body,hand.forward),localDir(body,hand.up),
                          localDir(body,hand.right),vrPointToHand(body,hand.position)};
      reset=!valid || !(dt>0 && dt<=.085f) ||
        vrLength(q.position-previous.position)>(.09f+dt*13.f)*VrGameUnitsPerMetre ||
        vrDot(q.forward,previous.forward)<-.15f;
      if (!reset) {
        float lag=(.004f+.006f*std::sqrt(p.weight))*(supported ? .64f : 1.f);
        float a=std::exp(-dt/lag);
        q.position=q.position+vrBladeLimit((previous.position-q.position)*a,.075f*VrGameUnitsPerMetre);
        q.forward=vrBladeUnit(q.forward*(1-a)+previous.forward*a);
        q.right=vrBladeUnit(vrBladeCross(q.forward,q.up*(1-a)+previous.up*a));
        q.up=vrBladeUnit(vrBladeCross(q.right,q.forward));
        if (vrLength(q.up)<.9f) { valid=false; reset=true; return hand; }
      }
      valid=true;
      previous=q;
      return {worldDir(body,q.forward),worldDir(body,q.up),worldDir(body,q.right),vrPointFromHand(body,q.position)};
    }
  };

  struct VrBladeImpact {
    VrStrike kind=VrStrike::Brush;
    float damage=1, impulse=0, pulse=0, depth=0, speed=0;
    bool stumble=false;
    bool strikes() const { return kind!=VrStrike::Brush; }
  };

  inline VrBladeImpact vrBladeImpact(const VrBladeProfile& p,const VrSegment& blade,
      VrVector3 motion,float along,float dt,float threshold,bool supported,bool power) {
    VrBladeImpact hit;
    if (!(dt>0 && dt<=.085f && along>=0 && along<=1)) return hit;
    float speed=vrLength(motion)/(VrGameUnitsPerMetre*dt);
    if (!(speed>.01f && speed<=18.f)) return hit;
    auto direction=vrBladeUnit(motion);
    float forward=vrDot(direction,vrBladeUnit(blade.b-blade.a));
    bool pointed=p.edge==VrEdge::Point || p.edge==VrEdge::Sword;
    bool stab=pointed && along>=.78f && forward>.72f;
    float minimum=std::max(.45f,threshold)*(stab ? .55f : .84f);
    if (speed<minimum || (forward<-.70f && pointed)) return hit;
    hit.kind=stab ? VrStrike::Thrust : p.edge==VrEdge::Chopper ? VrStrike::Chop :
             pointed ? VrStrike::Cut : VrStrike::Bash;
    float swing=std::clamp(speed/std::max(1.f,threshold),.3f,3.8f);
    float leverage=stab ? 1.f : .65f+.35f*along;
    float mass=std::clamp(std::sqrt(p.weight/5.f),.55f,1.65f);
    hit.speed=speed;
    hit.damage=std::clamp((.59f+.28f*swing)*leverage*
      (stab ? 1.28f : p.edge==VrEdge::Chopper ? 1.12f : 1.f),.4f,1.85f);
    hit.impulse=std::min(5.2f,speed*mass*leverage*(stab ? .28f : .54f)*
      (supported ? 1.18f : 1.f)*(power ? 1.22f : 1.f));
    hit.pulse=std::clamp(.17f+.16f*hit.impulse+(stab ? .17f : 0.f),.22f,1.f);
    hit.stumble=hit.kind==VrStrike::Bash && hit.impulse>=3.65f && p.longGrip;
    if (stab) hit.depth=std::min(vrLength(blade.b-blade.a)*.56f,
      (.025f+.022f*swing)*VrGameUnitsPerMetre);
    return hit;
  }

  inline float vrBoneRadius(const char* name) {
    if (!name) return .085f;
    if (std::strstr(name,"Finger") || std::strstr(name,"Toe")) return .024f;
    if (std::strstr(name,"Hand") || std::strstr(name,"Foot")) return .054f;
    if (std::strstr(name,"Head")) return .107f;
    if (std::strstr(name,"Neck")) return .071f;
    if (std::strstr(name,"Spine") || std::strstr(name,"Pelvis")) return .143f;
    if (std::strstr(name,"Thigh")) return .089f;
    if (std::strstr(name,"Arm") || std::strstr(name,"Calf") || std::strstr(name,"Forearm")) return .063f;
    return .081f;
  }

  // Bounded soft joint. The point can slide along the entry direction.
  // Never teleport or parent an actor to a controller.
  struct VrBladePin {
    VrVector3 axis={}, offset={};
    float depth=0;
    bool solve(VrVector3 anchor,VrSegment desired,VrVector3& correction) const {
      auto delta=desired.b-(anchor+offset);
      float push=vrDot(delta,axis);
      auto side=delta-axis*push;
      if (!(push>-.035f*VrGameUnitsPerMetre && push<depth+.22f*VrGameUnitsPerMetre
          && vrLength(side)<.16f*VrGameUnitsPerMetre &&
          vrDot(axis,vrBladeUnit(desired.b-desired.a))>.60f)) return false;
      correction=side*(-.86f)+axis*(std::clamp(push,0.f,depth)-push);
      return true;
    }
  };

  // Closest approach of an incoming melee blow and the raised weapon.
  inline bool vrBladeParry(VrSegment blade,VrVector3 contact,VrVector3 direction) {
    auto d=vrBladeUnit(direction);
    if (!(vrLength(d)>.9f) || std::abs(vrDot(d,vrBladeUnit(blade.b-blade.a)))>.86f) return false;
    VrSegment blow={contact-d*(.92f*VrGameUnitsPerMetre),contact};
    auto c=vrSegmentClosest(blade,blow);
    return c.distance<=.075f*VrGameUnitsPerMetre && c.t<.98f && c.s>.04f;
  }
}
