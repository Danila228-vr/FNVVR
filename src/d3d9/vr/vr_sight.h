#pragma once

#include <algorithm>
#include <cmath>
#include "vr_scope_lens.h"
#include "vr_weapon_aim.h"

namespace dxvk {

  // Freeze the displayed PiP frame at trigger-down. Only the first single
  // projectile consumes the snapshot. Subsequent automatic fire sees recoil.
  struct VrSightHistory {
    struct Frame {
      const void* weapon = nullptr;
      VrGameCameraPose pose = {};

      bool accepts(const void* form,VrVector3 muzzle) const {
        VrScopeShot ray{weapon,pose.forward,pose.position};
        float length=vrDot(pose.forward,pose.forward);
        return ray.matches(form) && ray.closeTo(muzzle) && std::abs(length-1.f)<.001f;
      }
    };
    Frame displayed, pending;
    float remaining=0;
    bool held=false;

    void input(bool active,bool down,float dt) {
      if (!active || !(dt>=0 && dt<=.12f)) {
        *this={};
        held=down;
        return;
      }
      remaining-=dt;
      if (remaining<=0) pending={};
      if (down && !held) {
        pending=displayed;
        remaining=.12f;
      }
      held=down;
    }

    bool take(const void* form,VrVector3 muzzle,bool single,VrGameCameraPose& pose,bool& latched,bool currentLens=true) {
      latched=single && pending.accepts(form,muzzle);
      Frame chosen=latched ? pending : displayed;
      pending={};
      if ((!currentLens && !latched) || !chosen.accepts(form,muzzle)) return false;
      pose=chosen.pose;
      return true;
    }
  };

  // Only ordinary firearm shots. Shotguns keep their native pellet cone.
  inline bool vrPrecisionShot(int type,unsigned pellets) {
    return type>=3 && type<=8 && pellets==1;
  }

  inline bool vrScopedPrecision(bool scoped,int type,unsigned pellets) {
    return scoped && vrPrecisionShot(type,pellets);
  }

  // Optional flight for the player's normal hitscan firearms. Never change
  // a shared BGSProjectile. Already simulated bullets (including Real Lead),
  // energy weapons, thrown objects, scripted rounds and explosives stay native.
  struct VrBulletFlight {
    float initial=0, applied=0, drag=0;
    bool begin(unsigned type,unsigned count,unsigned kind,unsigned baseFlags,
               unsigned runtime,float gravity,float speed,float multiplier) {
      if (!(type==3 || type==5 || type==6 || type==8) || count!=1 || kind!=1
       || !(baseFlags&1u) || !(runtime&1u) || (baseFlags&(2u|4u|16u|64u|1024u))
       || (runtime&(8u|32u|512u|4096u|8192u|131072u|1048576u))
       || gravity!=0 || !(speed>0 && std::isfinite(speed) &&
            multiplier>0 && std::isfinite(multiplier))) return false;
      // Use the weapon data where meaningful, bounding extreme sentinel
      // speeds used by instantaneous shots. Units are game units per second.
      float v=speed*multiplier/VrGameUnitsPerMetre;
      if (!(std::isfinite(v) && v>0)) return false;
      float limit=type==3 ? 380.f : type==8 ? 660.f : 860.f;
      initial=std::clamp(v,limit*.62f,limit)*VrGameUnitsPerMetre/speed;
      if (!(initial>=.001f && initial<=100.f)) { initial=0; return false; }
      applied=initial;
      drag=type==3 ? .0012f : .00055f;
      return true;
    }

    // Integrate speed against travel, independent of render frequency.
    // Yield to other plugins that take over the multiplier mid-flight.
    bool advance(float travelled,float& multiplier) {
      if (!(initial>0 && multiplier==applied && travelled>=0 && std::isfinite(travelled)))
        return false;
      applied=initial*std::max(.45f,std::exp(-drag*travelled/VrGameUnitsPerMetre));
      multiplier=applied;
      return true;
    }
  };

  // The actual missile direction is separate from the reference angles.
  // Keep the native vector magnitude. Never restart a stationary or spent round.
  inline bool vrAlignFlight(VrVector3& movement,VrVector3 aim,float travelled,
                            bool hitscan,bool impacted) {
    if (hitscan || impacted || travelled!=0.f) return false;
    float length=vrLength(movement);
    float axis=vrLength(aim);
    if (!(length>1e-6f && std::isfinite(length) && axis>.99f && axis<1.01f
       && vrDot(movement,aim)>.90f*length)) return false;
    movement=aim*(length/axis);
    return true;
  }

  // SightingNode is the authored optical axis on iron-sight models.
  // Start the sight pick at muzzle depth, so a rear sight behind the player's
  // head cannot pick objects behind the weapon.
  struct VrIronSight {
    VrVector3 offset={}, axis={};
    const void* weapon=nullptr;
    bool set(const void* form,VrVector3 rear,VrVector3 forward,VrVector3 muzzle,VrVector3 barrel) {
      weapon=nullptr;
      float f=vrLength(forward), b=vrLength(barrel);
      if (!(f>.5f && f<1.5f && b>.5f && b<1.5f && vrDot(forward,barrel)>.996f*f*b)) return false;
      axis=forward*(1.f/f);
      float depth=vrDot(muzzle-rear,axis);
      offset=(rear-muzzle)+axis*depth;
      if (!(depth>0 && depth<2.f*VrGameUnitsPerMetre && vrLength(offset)<.16f*VrGameUnitsPerMetre)) return false;
      weapon=form;
      return weapon!=nullptr;
    }
    VrVector3 converge(float distance) const {
      // Limit parallax close to walls. This steers the existing projectile,
      // never teleports its origin or substitutes a pick for a bullet hit.
      float minDistance=std::max(.75f*VrGameUnitsPerMetre,vrLength(offset)*12.f);
      auto delta=axis*std::max(minDistance,distance)+offset;
      return delta*(1.f/vrLength(delta));
    }
  };
}
