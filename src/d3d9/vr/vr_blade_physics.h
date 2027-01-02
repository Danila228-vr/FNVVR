#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include "vr_math.h"
#include "vr_weapon_aim.h"
#include "vr_melee.h"

namespace dxvk {

  struct VrWornEdge {
    uintptr_t form=0;
    bool glove=false;
    unsigned count=0;
    struct Curve { VrVector3 p[9]; float radius=0; };
    Curve curves[5]={};
  };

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
      } else if (has("razor") || has("switchbl") || has("scalpel") || has("knif") ||
                 has("kniv") || has("dagger") || has("spear") || has("shiv") ||
                 has("ripper") || has("bayonet")) {
        p.edge=VrEdge::Point; p.radius=.014f; p.heel=.21f;
      } else if (has("sword") || has("machete") || has("katana") || has("blade") ||
                 has("bumper") || has("saber") || has("shishkebab")) {
        p.edge=VrEdge::Sword; p.radius=.018f; p.heel=.16f;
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

  // Stab controls expressed in metres, seconds and cosines. The two
  // angular tests are independent: approach cone and surface incidence.
  constexpr float VrStabSpeed=.5f;
  constexpr float VrStabCone=.64278761f;   // cos 50
  constexpr float VrStabNormal=.34202014f; // cos 70
  constexpr float VrStabPush=.02f*VrGameUnitsPerMetre;
  constexpr float VrStabSlip=.05f*VrGameUnitsPerMetre;
  constexpr float VrStabTurn=.8660254f;
  constexpr float VrStabGrace=.25f;
  constexpr float VrStabCarry=.15f;
  constexpr float VrStabTug=.4f;
  constexpr float VrNpcJelly=.02f;
  constexpr float VrNpcThrough=.05f;
  constexpr float VrHitDepth=.5f; // game units

  inline float vrClosingSpeed(VrVector3 motion,VrVector3 outward,float dt) {
    return dt>0 ? std::max(0.f,-vrDot(motion,outward)/(dt*VrGameUnitsPerMetre)) : 0.f;
  }

  // First overlap is step-size dependent. Measure the deepest point on
  // the contact trajectory, and count only travel past the capsule surface.
  struct VrBladeCrossing {
    float depth=0, push=0;
  };
  inline VrBladeCrossing vrBladeCrossing(VrSegment path,VrSegment bone,float reach,VrVector3 axis) {
    auto closest=vrSegmentClosest(path,bone);
    float depth=reach-closest.distance;
    if (!(depth>0)) return {};
    float advance=vrDot(path.b-path.a,axis);
    if (!(advance>0)) return {depth,0};
    float lo=0,hi=closest.s;
    for (unsigned i=0;i<9;++i) {
      float mid=(lo+hi)*.5f;
      auto p=vrBladeAt(path,mid);
      if (vrSegmentDistance({p,p},bone)>reach) lo=mid;
      else hi=mid;
    }
    return {depth,advance*(1.f-hi)};
  }

  struct VrBladeImpact {
    VrStrike kind=VrStrike::Brush;
    float damage=1, impulse=0, pulse=0, depth=0, speed=0;
    bool stumble=false;
    bool strikes() const { return kind!=VrStrike::Brush; }
  };

  inline VrBladeImpact vrBladeImpact(const VrBladeProfile& p,const VrSegment& blade,
      VrVector3 motion,float along,float dt,float threshold,bool supported,bool power,VrVector3 normal={},float depth=VrHitDepth) {
    VrBladeImpact hit;
    if (!(dt>0 && dt<=.085f && along>=0 && along<=1)) return hit;
    float speed=vrLength(motion)/(VrGameUnitsPerMetre*dt);
    if (!(speed>.01f && speed<=18.f)) return hit;
    auto direction=vrBladeUnit(motion);
    float forward=vrDot(direction,vrBladeUnit(blade.b-blade.a));
    bool pointed=p.edge==VrEdge::Point || p.edge==VrEdge::Sword;
    bool stab=pointed && along>=.78f && forward>=VrStabCone &&
      (vrLength(normal)<.01f || vrDot(vrBladeUnit(blade.a-blade.b),normal)>=VrStabNormal);
    if (!stab && vrLength(normal)>.01f) {
      if (!(depth>=VrHitDepth)) return hit;
      speed=vrClosingSpeed(motion,normal,dt);
    }
    float minimum=stab ? VrStabSpeed : std::max(.45f,threshold);
    if (!stab && pointed && forward>.86f) return hit;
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

  inline VrVector3 vrContactBrake(const VrBladeImpact& hit,VrVector3 motion,float time,bool injured) {
    float stop=!injured || hit.kind==VrStrike::Bash ? .93f : hit.kind==VrStrike::Chop ? .67f : .45f;
    // Include a small elastic rebound even for a hit right at frame end.
    float distance=vrLength(motion)*std::clamp(1.f-time,0.f,1.f);
    float compression=std::min(.06f,.012f*hit.impulse)*VrGameUnitsPerMetre;
    return vrBladeUnit(motion)*(-stop*std::min(distance+compression,.14f*VrGameUnitsPerMetre));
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

  struct VrStabTravel {
    unsigned id=0;
    float travel=0;
    uintptr_t limb=0; // identity only, never dereferenced
    bool advance(unsigned target,float forward,uintptr_t bone=0) {
      if (!target || !(forward>0)) { *this={}; return false; }
      if (target!=id || bone!=limb) { travel=0; id=target; limb=bone; }
      travel+=forward;
      return travel>=VrStabPush;
    }
  };

  struct VrLimbResponse {
    float health=1.f, limb=1.f;
    bool stagger=false;
  };

  // Keep the native post-armour health and limb calculation, including
  // immunity, difficulty, weapon condition and perks. Values are relative.
  inline VrLimbResponse vrLimbResponse(int part,const VrBladeImpact& hit) {
    if (!hit.strikes() || part<0 || part>13) return {};
    bool head=part==1 || part==2 || part==13;
    bool arm=part>=3 && part<=6, leg=part>=7 && part<=12;
    bool blunt=hit.kind==VrStrike::Bash;
    bool deep=hit.kind==VrStrike::Thrust;
    float health=head ? (deep ? 1.65f : 1.4f) : arm ? .78f : leg ? .86f : 1.f;
    float limb=(arm||leg) ? (blunt || hit.kind==VrStrike::Chop ? 1.6f : 1.32f)
                          : head && blunt ? 1.35f : 1.f;
    return {health,limb,hit.stumble || (blunt && (head||leg) && hit.impulse>=3.1f)};
  }

  // Secondary contacts have already passed the fist tracker or the motor
  // attack event. Never use the stationary motor's tip speed as damage.
  inline VrBladeImpact vrHandImpact(float speed,bool motor,bool claw,bool padded) {
    VrBladeImpact hit;
    hit.kind=motor || claw ? VrStrike::Cut : VrStrike::Bash;
    hit.speed=std::isfinite(speed) ? std::clamp(speed,0.f,12.f) : 0.f;
    hit.damage=motor ? 1.f : std::clamp(.65f+.095f*hit.speed,.8f,1.55f);
    hit.impulse=motor ? .68f : std::clamp(hit.speed*(padded ? .42f : .52f),.45f,4.2f);
    return hit;
  }

  // Short-lived strain per native limb and balance per actor. No scene
  // pointer is followed, and no synthetic CombatHit is ever generated.
  struct VrInjuries {
    struct Entry {
      uintptr_t actor=0;
      uint32_t id=0;
      float age=0, balance=0, cooldown=0;
      std::array<float,14> strain={};
    };
    std::array<Entry,16> entries={};
    void tick(float dt) {
      if (!(dt>0)) return;
      for (auto& e:entries) if (e.actor) {
        if ((e.age+=dt)>6.f) { e=Entry(); continue; }
        e.cooldown=std::max(0.f,e.cooldown-dt);
        e.balance=std::max(0.f,e.balance-dt*.42f);
        for (auto& v:e.strain) v=std::max(0.f,v-dt*.18f);
      }
    }
    VrLimbResponse apply(uintptr_t actor,uint32_t id,int part,const VrBladeImpact& hit,float damage) {
      if (!actor || !id || part<0 || part>=14 || !(damage>0) || !hit.strikes()) return {};
      auto* slot=&entries[0];
      for (auto& e:entries) {
        if (e.actor==actor && e.id==id) { slot=&e; break; }
        if (!e.actor || (slot->actor && e.age>slot->age)) slot=&e;
      }
      auto& e=*slot;
      if (e.actor!=actor || e.id!=id) { e=Entry(); e.actor=actor; e.id=id; }
      e.age=0;
      auto r=vrLimbResponse(part,hit);
      auto& strain=e.strain[part];
      bool head=part==1 || part==2 || part==13;
      bool leg=part>=7 && part<=12;
      float load=std::min(1.f,.14f*hit.impulse+.012f*damage);
      if (hit.kind==VrStrike::Thrust) load=std::min(1.f,load+.18f);
      r.limb*=1.f+.65f*strain;
      strain=std::min(1.f,strain+load);
      e.balance+=load*(head ? 1.36f : leg ? 1.22f : part==0 ? .92f : .57f);
      r.stagger=e.cooldown<=0 && (r.stagger || e.balance>=1.f);
      if (r.stagger) { e.balance=0; e.cooldown=1.6f; }
      if (e.cooldown>0) e.balance=0;
      return r;
    }
  };

  inline VrVector3 vrStrikeDisplacement(VrVector3 velocity,VrVector3 away,bool limbMoved) {
    float speed=vrLength(velocity)/VrGameUnitsPerMetre;
    if (!(speed>0 && std::isfinite(speed))) return {};
    away.z=0;
    auto planar=VrVector3{velocity.x,velocity.y,0};
    if (vrLength(planar)<.25f*vrLength(velocity)) planar=away;
    float distance=std::clamp(speed*.085f,limbMoved ? .025f : .095f,.35f);
    return vrBladeUnit(planar)*(distance*VrGameUnitsPerMetre);
  }

  struct VrContactResponse {
    float swing=0;
    static float smooth(float t) {
      t=std::clamp(t,0.f,1.f);
      return t*t*(3.f-2.f*t);
    }
    void update(float speed,float weight,float dt) {
      float target=smooth((speed*(weight+4.f)-20.f)/30.f);
      swing+=(target-swing)*(1.f-std::exp(-dt/(target>swing ? .02f : .2f)));
    }
    VrVector3 correction(VrVector3 normal,float depth,float radius) const {
      if (!(radius>0 && depth>0)) return {};
      float t=smooth(depth/(radius*(1.f-VrNpcThrough)));
      float resistance=(1.f-VrNpcJelly)*(1.f-std::max(t*t*t*t,swing));
      return normal*std::min(depth*resistance,.14f*VrGameUnitsPerMetre);
    }
  };

  // Bounded soft joint. The point can slide along the entry direction.
  // Never teleport or parent an actor to a controller.
  struct VrBladePin {
    VrVector3 axis={}, offset={};
    float depth=0;
    float grace=0;
    bool solve(VrVector3 anchor,VrSegment desired,VrVector3& correction,float dt=0) {
      auto delta=desired.b-(anchor+offset);
      float push=vrDot(delta,axis);
      auto side=delta-axis*push;
      float slip=vrLength(side);
      float alignment=vrDot(axis,vrBladeUnit(desired.b-desired.a));
      if (!(push>-VrStabPush && push<depth+.18f*VrGameUnitsPerMetre &&
            slip<3*VrStabSlip && alignment>.5f)) return false;
      if (slip>VrStabSlip || alignment<VrStabTurn) {
        grace+=dt;
        if (!(dt>0) || grace>=VrStabGrace) return false;
      } else grace=0;
      correction=side*(VrStabCarry-1.f)+axis*(std::clamp(push,0.f,depth)-push);
      return true;
    }
  };

  // An incoming weapon is measured at two animation samples. This only
  // qualifies a hit the game actually dispatched. It never deals a second hit.
  struct VrMeleeDefence {
    VrVector3 head={},feet={},right={},left={};
    VrSegment guard={};
    bool tracked=false,hasLeft=false;
  };

  struct VrWeaponClash {
    float time=2.f, speed=0;
    VrVector3 stop={},point={},direction={};
  };

  // Both weapons move during the frame. The first transverse contact
  // takes precedence only if it precedes the contact with the victim.
  inline VrWeaponClash vrCrossWeapons(VrSegment from,VrSegment to,VrSegment oldEnemy,
      VrSegment enemy,float radius,float dt) {
    constexpr float M=VrGameUnitsPerMetre;
    if (!(dt>0 && dt<=.085f && radius>0)) return {};
    auto travel=[](VrSegment a,VrSegment b) {
      return std::max(vrLength(a.a-b.a),vrLength(a.b-b.b));
    };
    float ours=travel(from,to), theirs=travel(oldEnemy,enemy);
    if (!(ours>=.45f*M*dt && ours<=18.f*M*dt && theirs<=22.f*M*dt)) return {};
    if (vrSegmentDistance(to,enemy)>radius+ours+theirs) return {};
    auto lerp=[](VrSegment a,VrSegment b,float t) {
      return VrSegment{a.a+(b.a-a.a)*t,a.b+(b.b-a.b)*t};
    };
    unsigned steps=std::min(64u,1u+unsigned((ours+theirs)/(.5f*radius)));
    for (unsigned i=0;i<=steps;++i) {
      float t=float(i)/steps;
      auto a=lerp(from,to,t), b=lerp(oldEnemy,enemy,t);
      auto c=vrSegmentClosest(a,b);
      if (c.distance>radius || c.t<.12f) continue;
      auto pa=vrBladeAt(a,c.s),pb=vrBladeAt(b,c.t);
      auto move=vrBladeAt(to,c.s)-vrBladeAt(from,c.s);
      auto relative=move-(vrBladeAt(enemy,c.t)-vrBladeAt(oldEnemy,c.t));
      auto normal=vrBladeUnit(pa-pb);
      if (vrLength(normal)<.9f) normal=vrBladeUnit(relative)*-1.f;
      float speed=vrClosingSpeed(relative,normal,dt);
      if (speed<.35f || vrDot(move,normal)>=0) return {};
      auto stop=vrBladeLimit(normal*(radius-c.distance-vrDot(relative,normal)*(1.f-t)),.16f*M);
      return {t,speed,stop,pb,normal*-1.f};
    }
    return {};
  }

  struct VrIncomingSweep {
    bool valid=false,blocked=false,dodged=false;
    int part=-1;
    float time=2;
    VrVector3 point={},direction={};
  };

  inline VrIncomingSweep vrIncomingSweep(const VrMeleeDefence& player,VrSegment from,VrSegment to,float dt) {
    VrIncomingSweep out;
    float travel=std::max(vrLength(to.a-from.a),vrLength(to.b-from.b));
    constexpr float M=VrGameUnitsPerMetre;
    if (!player.tracked || !(dt>0 && dt<=.085f && travel>dt*.35f*M &&
        travel<dt*22.f*M && vrLength(player.head-player.feet)>.55f*M)) return out;
    out.valid=true;
    unsigned steps=vrSweepSteps(from,to,.022f*M,64);
    auto test=[&](VrSegment target,float radius,int part) {
      auto c=vrSweptSegmentContact(from,to,target,steps,radius*M);
      if (!c.touches || c.time>=out.time) return;
      out.time=c.time;
      out.part=part;
      out.point=c.movingPoint;
      out.direction=vrBladeUnit(c.motion);
    };
    auto shoulder=player.head-VrVector3{0,0,.24f*M};
    auto hip=player.feet+(shoulder-player.feet)*.52f;
    test({player.head,player.head},.15f,1);
    test({shoulder,hip},.225f,0);
    test({hip,player.feet},.17f,7);
    test({shoulder,player.right},.095f,5);
    if (player.hasLeft) test({shoulder,player.left},.095f,3);
    // Only negate a confirmed miss through the neutral head position.
    // Unknown rigs and attacks between samples keep native protection.
    auto neutral=player.feet+VrVector3{0,0,1.64f*M};
    if (out.part<0 && vrLength(player.head-neutral)>.22f*M)
      out.dodged=vrSweptSegmentContact(from,to,{neutral,neutral},steps,.145f*M).touches;
    if (vrLength(player.guard.b-player.guard.a)>.05f*M) {
      auto g=vrSweptSegmentContact(from,to,player.guard,steps,.065f*M);
      out.blocked=g.touches && g.time<out.time && g.along>.06f &&
        std::abs(vrDot(vrBladeUnit(player.guard.b-player.guard.a),vrBladeUnit(g.motion)))<.9f;
    }
    return out;
  }

  // Closest approach of an incoming melee blow and the raised weapon.
  inline bool vrBladeParry(VrSegment blade,VrVector3 contact,VrVector3 direction) {
    auto d=vrBladeUnit(direction);
    if (!(vrLength(d)>.9f) || std::abs(vrDot(d,vrBladeUnit(blade.b-blade.a)))>.86f) return false;
    VrSegment blow={contact-d*(.92f*VrGameUnitsPerMetre),contact};
    auto c=vrSegmentClosest(blade,blow);
    return c.distance<=.075f*VrGameUnitsPerMetre && c.t<.98f && c.s>.04f;
  }
}
