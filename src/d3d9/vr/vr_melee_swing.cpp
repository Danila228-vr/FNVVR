#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "../../util/log/log.h"
#include "../../util/util_string.h"

#include "vr_game_addresses.h"
#include "vr_game_memory.h"
#include "vr_game_nodes.h"
#include "vr_math.h"
#include "vr_melee_swing.h"
#include "vr_melee_data.h"
#include "vr_physics_grab.h"

namespace dxvk {

  namespace {

    // Actor::MeleeAttack, see VrGame::MeleeAttack
    using MeleeAttackFn = void (__fastcall*)(uintptr_t actor, void* unused, uint32_t power, uint32_t inCombat);

    // Actor::CombatHit, see VrGame::CombatHit
    using CombatHitFn = void (__fastcall*)(void* attacker, void* unused,
      void* target, uint32_t power, void* projectile, uint32_t meleeEffect);

    // TESObjectREFR::Get3D and IsActor, __thiscall without arguments
    using Get3DFn   = uintptr_t (__fastcall*)(uintptr_t reference, void* unused);
    using IsActorFn = uint32_t (__fastcall*)(uintptr_t reference, void* unused);

    // Actor::IsDead(bool), __thiscall, returns a bool
    using IsDeadFn  = uint32_t (__fastcall*)(uintptr_t actor, void* unused, uint32_t unknown);

    // ActorValueOwner::GetBaseActorFloatValue and GetActorFloatValue
    using GetAvFloatFn = float (__fastcall*)(uintptr_t owner, void* unused, uint32_t index);

    // Hit limb, see findings/melee.md §10 and VrGame::SetTargetedLimb
    using SetTargetedLimbFn   = void (__fastcall*)(uintptr_t hitData, void* unused, void* projectile);
    using GetActorBaseFn      = uintptr_t (__fastcall*)(uintptr_t actor, void* unused);
    using GetBodyPartDataFn   = uintptr_t (__fastcall*)(uintptr_t actorBase, void* unused);
    using GetDamageLocationFn = int32_t (__fastcall*)(uintptr_t actor, void* unused, uintptr_t node);
    using GetDamageNodeFn     = uintptr_t (__fastcall*)(uintptr_t process, void* unused, int32_t limb);
    using GetBodyPartFn       = uintptr_t (__fastcall*)(uintptr_t bodyPartData, void* unused, int32_t limb);
    using GetPartTypeFn       = int32_t (__fastcall*)(uintptr_t bodyPart, void* unused);
    using CalcLimbDamageFn    = float (__cdecl*)(uintptr_t actorValues, uintptr_t bodyPart, float damage);
    using GetLimbDamageMultFn = float (__fastcall*)(uintptr_t weapon, void* unused);
    using SetBonusMultFn      = void (__fastcall*)(uintptr_t hitData, void* unused, float mult);

    // Radius of the capsule around each bone, about a limb's
    constexpr float BoneRadius = 0.10f * VrGameUnitsPerMetre;

    // Between two frames, no point of the blade moves more than half a
    // capsule's radius from one tested position to the next, so that the
    // tip of a long blade cannot pass through a limb unseen; a jump of more
    // than 64 positions (about 2 m) is tested coarser
    constexpr float    MaxSweepStep  = 0.5f * BoneRadius;
    constexpr uint32_t MaxSweepSteps = 64;

    // Bones further apart are not a limb, and an actor further than this
    // from the blade cannot be reached, in game units
    constexpr float MaxBoneLength = 1.5f * VrGameUnitsPerMetre;
    constexpr float MaxActorDistance = 4.0f * VrGameUnitsPerMetre;

    // The skeleton's deepest bones (fingers) are about twenty levels down
    constexpr uint32_t MaxSkeletonDepth = 32;

    // More entries than this means the list was not read correctly
    constexpr uint32_t MaxProcessActors = 4096;

    // Bones are named like this in the skeletons of characters and of most
    // creatures. Other nodes of an actor's model (armour, attached weapons)
    // are placed at the actor's origin and would join it to every bone.
    constexpr char BonePrefix[] = "Bip01";

    // A damage node further than this from the contact is not the limb hit
    constexpr float MaxDamageNodeDistance = 1.5f * VrGameUnitsPerMetre;

    constexpr uint32_t MaxLoggedHits = 200;

    // Hits the game decided for a running automatic weapon that are dealt
    // in one frame at most, the rest are dropped
    constexpr uint32_t MaxMotorHitsPerFrame = 4;

    // BGSBodyPart::LIMB_ENUM, torso to brain
    constexpr const char* LimbNames[] = {
      "torso", "head 1", "head 2", "left arm 1", "left arm 2", "right arm 1", "right arm 2",
      "left leg 1", "left leg 2", "left leg 3", "right leg 1", "right leg 2", "right leg 3", "brain" };

    static_assert(sizeof(LimbNames) / sizeof(LimbNames[0]) == size_t(VrGame::LimbWeapon),
      "One name per body part before the weapon");

    VrMeleeSwing* g_meleeSwing = nullptr;

    template<typename T>
    T readField(uintptr_t base, uintptr_t offset) {
      return *reinterpret_cast<const T*>(base + offset);
    }

    template<typename T>
    void writeField(uintptr_t base, uintptr_t offset, const T& value) {
      *reinterpret_cast<T*>(base + offset) = value;
    }

    VrVector3 readVector(uintptr_t base, uintptr_t offset) {
      VrVector3 v;
      std::memcpy(&v, reinterpret_cast<const void*>(base + offset), sizeof(v));
      return v;
    }

    void writeVector(uintptr_t base, uintptr_t offset, const VrVector3& v) {
      std::memcpy(reinterpret_cast<void*>(base + offset), &v, sizeof(v));
    }

    template<typename Fn>
    Fn virtualFunction(uintptr_t object, uintptr_t slot) {
      return reinterpret_cast<Fn>(readField<uintptr_t>(readField<uintptr_t>(object, 0), slot));
    }

    const char* nodeName(uintptr_t object) {
      auto name = readField<const char*>(object, VrGame::ObjectName);
      return name ? name : "(unnamed)";
    }

    /**
     * \brief Checks the functions the hit limb uses by their calls in SetTargetedLimb
     *
     * Nothing is written, so a plugin's hook on a call changes nothing here.
     */
    bool findLimbFunctions() {
      struct Call {
        uintptr_t site;
        uintptr_t target;
      };

      const Call calls[] = {
        { VrGame::ActorGetBaseCallSite,             VrGame::ActorGetBase },
        { VrGame::ActorGetDamageLocationCallSite,   VrGame::ActorGetDamageLocation },
        { VrGame::BodyPartDataGetPartCallSite,      VrGame::BodyPartDataGetPart },
        { VrGame::BodyPartGetTypeCallSite,          VrGame::BodyPartGetType },
        { VrGame::CalcTargetedLimbDamageCallSite,   VrGame::CalcTargetedLimbDamage },
        { VrGame::WeaponGetLimbDamageMultCallSite,  VrGame::WeaponGetLimbDamageMult },
        { VrGame::HitDataSetBonusMultCallSite,      VrGame::HitDataSetBonusMult },
      };

      for (const Call& call : calls) {
        if (!VrGameMemory::canChainCall(call.site, call.target))
          return false;
      }

      return true;
    }

    bool isBone(uintptr_t object) {
      auto name = readField<const char*>(object, VrGame::ObjectName);
      return name && !std::strncmp(name, BonePrefix, sizeof(BonePrefix) - 1);
    }

    /**
     * \brief Calls a function for each bone and its parent bone
     */
    template<typename Fn>
    bool forEachBone(uintptr_t node, uint32_t depth, const Fn& fn) {
      auto children = readField<const uintptr_t*>(node, VrGame::NodeChildren);
      auto count    = readField<uint16_t>(node, VrGame::NodeChildCount);
      bool parentIsBone = isBone(node);
      bool terminal=parentIsBone;

      for (uint32_t i = 0; children && i < count; i++) {
        uintptr_t child = children[i] ? vrGameAsNode(children[i]) : 0;

        if (!child)
          continue;

        if (parentIsBone && isBone(child)) {
          terminal=false;
          if (fn(node, child)) return true;
        }

        if (depth && forEachBone(child, depth - 1, fn))
          return true;
      }

      // Many rigs end at the head, hands or feet. A terminal joint still
      // owns a sphere even without a child to form a capsule.
      return terminal && fn(node,node);
    }

  }


  VrMeleeSwing::~VrMeleeSwing() {
    g_meleeSwing = nullptr;
  }


  std::unique_ptr<VrMeleeSwing> VrMeleeSwing::install(const VrSwingConfig& config) {
    if (g_meleeSwing)
      return nullptr;

    bool found = VrGameMemory::matches(VrGame::CombatHit, VrGame::CombatHitPrologue, sizeof(VrGame::CombatHitPrologue))
      && VrGameMemory::readable(VrGame::ProcessActors, sizeof(uintptr_t))
      && VrGameMemory::readable(VrGame::ProcessHighEnd, sizeof(uint32_t));

    if (!found)
      return nullptr;

    // Without the limb hook, the game picks the limb along the view
    bool limbFound = findLimbFunctions()
      && VrGameMemory::redirectCall(VrGame::SetTargetedLimbCallSite, VrGame::SetTargetedLimb,
           reinterpret_cast<const void*>(&VrMeleeSwing::setTargetedLimbHook));

    Logger::info(str::format("VR: Physical melee normal speed ", config.contactSpeed,
      " m/s, thrusts 0.5 m/s, fist speed ",config.hitSpeed," m/s, at most ", config.hitsPerSecond, " hits per second on a target, power attacks when charged"));

    if (!limbFound)
      Logger::warn("VR: The limb of melee hits could not be patched, the game picks it along the view");

    // Without it, automatic melee weapons are swung like the others and
    // the attack control is held back
    bool motorFound = VrGameMemory::redirectCall(VrGame::MeleeAttackCallSite, VrGame::MeleeAttack,
      reinterpret_cast<const void*>(&VrMeleeSwing::meleeAttackHook));

    if (motorFound)
      Logger::info("VR: Automatic melee weapons run while the trigger is held and hit what the blade touches");
    else
      Logger::warn("VR: The game's melee hits could not be patched, automatic melee weapons are only swung");

    // Without it, a bare fist would deal the hit of the weapon in the other
    // hand: it only punches with no weapon equipped
    std::unique_ptr<VrBareHand> bareHand = VrBareHand::install();

    if (bareHand)
      Logger::info("VR: A free bare fist punches with the game's unarmed hit, whatever the other hand holds");
    else
      Logger::warn("VR: The player's weapon could not be hidden from bare fists, they only punch unarmed");

    std::unique_ptr<VrMeleeSwing> swing(new VrMeleeSwing(config, motorFound, std::move(bareHand)));
    const auto& data=VrMeleeData::get();
    Logger::info(str::format("VR: melee data profiles=",data.shapes.size(),
      " claw curves=",data.claws.size()," gloves=",data.gloves.size(),
      " finger poses=",data.fingers[0].size()+data.fingers[1].size()));
    for (unsigned i=0;i<3;++i)
      Logger::info(str::format("VR: wound ",i, data.wounds[i] ? " pack" : data.fallback[i] ? " built-in" : " missing"));
    g_meleeSwing = swing.get();
    return swing;
  }


  void VrMeleeSwing::cancelBlade() {
    m_motion.valid=false;
    m_brake={};
    m_tugDelay=0;
    m_response={};
    m_stab={};
    m_touching=m_clashing=0;
    m_pending=m_wall=m_hasBlade=false;
    m_pinned=0;
    m_profile={};
    m_result={};
    m_offset={};
    m_pulse=0;
    m_swing.reset();
    m_guard.reset();
    std::lock_guard<std::mutex> lock(m_guardLock);
    m_raised={};
    m_parried=false;
  }

  VrGameCameraPose VrMeleeSwing::track(VrGameCameraPose target,const VrGameCameraPose& body,
      const VrBladeProfile& profile,bool supported,float dt) {
    if (profile.form!=m_profile.form) cancelBlade();
    bool reset=false;
    auto pose=m_motion.follow(target,body,profile,supported,dt,reset);
    if (reset && m_hasBlade) {
      cancelBlade();
      pose=m_motion.follow(target,body,profile,supported,dt,reset);
    }
    m_profile=profile;
    m_supported=supported;
    m_dt=dt;
    return pose;
  }

  // Runs in the player update, before the queued world strikes. Never
  // retain pointers to an actor's scene graph across animation updates.
  void VrMeleeSwing::resist(const Contact& contact) {
    auto along=vrBladeAt(m_to,contact.along);
    auto motion=along-vrBladeAt(m_from,contact.along);
    m_response.update(vrClosingSpeed(motion,contact.normal,m_dt),m_profile.weight,m_dt);
    float sink=contact.reach-contact.distance-vrDot(along-contact.point,contact.normal);
    auto push=m_response.correction(contact.normal,sink,contact.reach);
    m_offset=m_offset+(push-m_offset)*(1.f-std::exp(-85.f*m_dt));
  }

  void VrMeleeSwing::react(VrPhysicsGrab& physics,const Reaction& h,float dt) {
    bool moved=physics.bladeContact(h.actor,h.id,h.point,h.velocity,dt,false);
    auto reaction=physics.bladePush(h.actor,h.id,h.velocity,h.stagger,moved);
    if (m_loggedReactions++<MaxLoggedHits)
      Logger::info(str::format("VR: melee reaction target=",h.id," limbMoved=",moved,
        " body=",reaction==VrPhysicsGrab::BladeReaction::Fall ? "fall" :
          reaction==VrPhysicsGrab::BladeReaction::Step ? "step" : "none"));
  }

  void VrMeleeSwing::physicsStep(uint8_t* player,VrPhysicsGrab& physics,float dt) {
    m_injuries.tick(dt);
    unsigned count=m_reactionCount;
    m_reactionCount=0;
    if (count && dt>0 && dt<=.085f && !*reinterpret_cast<const uint32_t*>(VrGame::VatsCameraState)) {
      auto actors=*reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors);
      auto end=*reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd);
      if (actors && end<=MaxProcessActors) for (unsigned i=0;i<count;++i) {
        const auto& h=m_reactions[i];
        if (std::find(actors,actors+end,h.actor)==actors+end) continue;
        react(physics,h,dt);
      }
    }
    updateMarks(dt);
    sampleAttacks(player,dt);
    if (!m_pending) { m_stab={}; physics.bladeBodies(player,{},{},0); return; }
    m_pending=false;
    auto process=readField<uintptr_t>(uintptr_t(player),VrGame::ActorProcess);
    using Equipped=uintptr_t (__fastcall*)(uintptr_t,void*);
    auto entry=process ? virtualFunction<Equipped>(process,VrGame::ProcessWeaponInfoSlot)(process,nullptr) : 0;
    if (!entry || readField<uintptr_t>(entry,VrGame::InventoryEntryForm)!=m_profile.form ||
        *reinterpret_cast<const uint32_t*>(VrGame::VatsCameraState)) {
      physics.bladeBodies(player,{},{},0);
      cancelBlade();
      return;
    }
    auto actors=*reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors);
    auto end=*reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd);
    if (!actors || end>MaxProcessActors) { physics.bladeBodies(player,{},{},0); cancelBlade(); return; }
    m_offset=m_offset*std::exp(-32.f*m_dt);
    m_brake=m_brake*std::exp(-21.f*m_dt);
    bool movable=false;
    float wall=m_objectHit->barrier(player,{m_handle,m_to.b},movable);
    float time=1.f;
    VrVector3 stop={};
    for (float t : {1.f,.5f,0.f}) {
      VrSegment path={vrBladeAt(m_from,t),vrBladeAt(m_to,t)};
      if (vrLength(path.b-path.a)<.1f) continue;
      float f=m_objectHit->barrier(player,path,movable);
      if (f<time) { time=f; stop=(path.a-path.b)*(1.f-f); }
    }
    if (wall<1.f || time<1.f) {
      m_pinned=0;
      m_stab={};
      m_response={};
      if (wall<1.f) stop=(m_handle-m_to.b)*(1.f-wall);
      m_brake={};
      m_offset=vrBladeLimit(stop,.32f*VrGameUnitsPerMetre);
      physics.bladeBodies(player,{},{},0);
      if (!m_wall) {
        m_pulse=std::clamp(m_swing.speed()*.18f,.15f,1.f);
        if (m_swing.swinging()) m_objectHit->strike(0,m_from,m_to,m_power,false);
      }
      m_wall=true;
      return;
    }
    m_wall=false;
    if (movable && m_swing.swinging() && !m_pinned)
      m_objectHit->strike(0,m_from,m_to,m_power,false);
    resolveBlade(player,physics,actors,end);
    // Give the visible weapon and its collision bodies the same brief stop,
    // even when a fast swing crossed the entire capsule in a single frame.
    if (!m_pinned && vrLength(m_brake)>vrLength(m_offset)) m_offset=m_brake;
    physics.bladeBodies(player,m_to.a+m_offset,m_to.b+m_offset,m_dt);
  }

  void VrMeleeSwing::resolveBlade(uint8_t* player,VrPhysicsGrab& physics,const uintptr_t* actors,uint32_t end) {
    auto lastStab=m_stab;
    m_stab={};
    if (m_pinned) {
      for (uint32_t i=0;i<end;++i) {
        auto a=actors[i];
        if (!a || readField<uint32_t>(a,VrGame::FormId)!=m_pinned) continue;
        auto root=virtualFunction<Get3DFn>(a,VrGame::RefGet3DSlot)(a,nullptr);
        auto bone=root ? vrFindGameObject(root,m_anchor.c_str(),MaxSkeletonDepth) : 0;
        if (bone) {
          auto origin=readVector(bone,VrGame::ObjectWorldTranslation);
          auto rot=readField<VrGameRotation>(bone,VrGame::ObjectWorldRotation);
          m_pin.axis=rot*m_entryAxis;
          m_pin.offset=rot*m_entryPoint;
          if (m_pin.solve(origin,m_to,m_offset,m_dt)) {
            auto joint=origin+m_pin.offset;
            auto drag=vrBladeLimit(m_offset*(-20.f*VrStabCarry)
              +(m_to.b-m_from.b)*(VrStabTug/m_dt),1.6f*VrGameUnitsPerMetre);
            bool follows=physics.bladeContact(a,m_pinned,joint,drag,m_dt,true);
            m_tugDelay=std::max(0.f,m_tugDelay-m_dt);
            if (!follows && !m_tugDelay && vrLength(drag)>.42f*VrGameUnitsPerMetre) {
              physics.bladePush(a,m_pinned,drag,false);
              m_tugDelay=.28f;
            }
            return;
          }
        }
        auto pull=m_to.b-m_from.b;
        if (bone && vrDot(pull,m_pin.axis)<-.012f*VrGameUnitsPerMetre)
          physics.bladePush(a,m_pinned,vrBladeUnit(pull)*(.55f*VrGameUnitsPerMetre),false);
        break;
      }
      m_pinned=0;
      m_pulse=.34f;
      m_offset={};
      return;
    }
    // A continuous overlap cannot re-arm a blow, even if the speed
    // crosses the threshold repeatedly while the hand is inside a body.
    uintptr_t leaving=0;
    if (m_touching) {
      bool overlap=false;
      for (uint32_t i=0;i<end;++i) {
        auto a=actors[i];
        if (!a || readField<uint32_t>(a,VrGame::FormId)!=m_touching) continue;
        Contact held;
        overlap=findContact(a,m_to,m_to,held,true);
        if (overlap) resist(held);
        else leaving=a;
        break;
      }
      if (overlap) return;
      m_touching=0;
      m_response={};
    }
    // Slow contact still meets resistance, but cannot deal damage.
    if (m_swing.speed()<.03f && vrLength(m_offset)<.02f) { m_response={}; return; }
    Contact first;
    for (uint32_t i=0;i<end;++i) {
      auto a=actors[i];
      if (!a || a==uintptr_t(player) || !(virtualFunction<IsActorFn>(a,VrGame::RefIsActorSlot)(a,nullptr)&255)) continue;
      Contact c;
      if (a==leaving || !findContact(a,m_from,m_to,c,true)) continue;
      if (!first.actor || c.time<first.time || (c.time==first.time && c.distance<first.distance)) first=c;
    }
    VrWeaponClash clash;
    uintptr_t opponent=0;
    uint32_t opponentId=0;
    {
      std::lock_guard<std::mutex> lock(m_guardLock);
      for (auto& sample:m_attacks) {
        if (!sample.actor) break;
        auto hit=vrCrossWeapons(m_from,m_to,sample.previous,sample.last,
          (m_profile.radius+.024f)*VrGameUnitsPerMetre,m_dt);
        if (hit.time>=clash.time || (first.actor && hit.time>=first.time)) continue;
        clash=hit;
        opponent=sample.actor;
        opponentId=sample.id;
      }
    }
    if (opponent) {
      m_offset=clash.stop;
      if (m_clashing!=opponentId) {
        m_brake=clash.stop;
        m_pulse=std::clamp(.24f+.12f*clash.speed,.24f,1.f);
        auto impulse=clash.direction*(std::min(1.7f,.28f*clash.speed)*VrGameUnitsPerMetre);
        physics.bladeContact(opponent,opponentId,clash.point,impulse,m_dt,false);
        if (m_loggedReactions++<MaxLoggedHits)
          Logger::info(str::format("VR: weapon clash target=",opponentId," speed=",clash.speed));
      }
      m_clashing=opponentId;
      return;
    }
    m_clashing=0;
    auto actor=first.actor;
    if (!actor) { m_response={}; return; }
    resist(first);
    if (m_swing.hasHit(reinterpret_cast<void*>(actor))) return;
    auto impact=vrBladeImpact(m_profile,m_to,vrBladeAt(m_to,first.along)-vrBladeAt(m_from,first.along),
      first.along,m_dt,m_threshold,m_supported,m_power,first.normal,first.penetration);
    if (!impact.strikes()) return;
    uint32_t id=readField<uint32_t>(actor,VrGame::FormId);
    if (impact.kind==VrStrike::Thrust) {
      m_stab=lastStab;
      if (!m_stab.advance(id,first.push,first.bone)) return;
      m_stab={};
    }
    // Preserve the actual surface for the mark and joint. The tip may
    // already be inside on the frame the accumulated thrust qualifies.
    if (impact.depth>0) {
      auto axis=vrBladeUnit(m_to.b-m_to.a);
      auto travel=std::min(first.push+((lastStab.id==id && lastStab.limb==first.bone) ?
        lastStab.travel : 0.f),.18f*VrGameUnitsPerMetre);
      first.hit.location=m_to.b-axis*std::max(0.f,travel-m_profile.radius*VrGameUnitsPerMetre);
    }
    bool ignored=false;
    VrSegment probe={first.hit.location+first.normal*(.08f*VrGameUnitsPerMetre),
                     first.hit.location-first.normal*(.08f*VrGameUnitsPerMetre)};
    auto fraction=m_objectHit->barrier(player,probe,ignored,actor);
    if (fraction<1.f) first.hit.location=vrBladeAt(probe,fraction);
    auto origin=readVector(first.bone,VrGame::ObjectWorldTranslation);
    auto frame=vrTranspose(readField<VrGameRotation>(first.bone,VrGame::ObjectWorldRotation));
    m_touching=id;
    m_boneName=nodeName(first.bone);
    first.impact=impact;
    auto wound=mark(first,impact.kind);
    m_contact=first;
    m_dealt=Dealt();
    m_swing.addHit(reinterpret_cast<void*>(actor));
    m_dealing=true;
    reinterpret_cast<CombatHitFn>(VrGame::CombatHit)(player,nullptr,reinterpret_cast<void*>(actor),m_power?1:0,nullptr,0);
    m_dealing=false;
    m_result={1,m_power};
    m_pulse=impact.pulse;
    if (m_loggedHits<MaxLoggedHits) {
      Logger::info(str::format("VR: physical melee bone=",m_boneName," speed=",impact.speed,
        " damage=",m_dealt.healthDamage," impulse=",impact.impulse," penetration=",impact.depth,
        " part=",m_dealt.limbSet ? m_dealt.limb : "native"," limbDamage=",m_dealt.limbDamage,
        " stagger=",m_dealt.stagger));
      ++m_loggedHits;
    }
    bool injured=m_dealt.seen && m_dealt.healthDamage>0;
    if (injured) queueMark(wound);
    if (injured && impact.depth>0) {
      m_brake={};
      m_pinned=id;
      m_tugDelay=.2f;
      m_anchor=m_boneName;
      m_pin={vrBladeUnit(m_to.b-m_to.a),first.hit.location-origin,impact.depth};
      m_entryAxis=frame*m_pin.axis;
      m_entryPoint=frame*m_pin.offset;
      if (!m_pin.solve(origin,m_to,m_offset,m_dt)) m_pinned=0;
    }
    if (!m_pinned) {
      auto travel=vrBladeAt(m_to,first.along)-vrBladeAt(m_from,first.along);
      m_brake=vrContactBrake(impact,travel,first.time,injured);
    }
    float transfer=injured ? 1.f : .45f;
    auto impulse=first.hit.direction*(transfer*impact.impulse*VrGameUnitsPerMetre);
    react(physics,{actor,id,first.hit.location,impulse,injured && m_dealt.stagger},m_dt);
  }

  void VrMeleeSwing::defence(const VrMeleeDefence& pose) {
    std::lock_guard<std::mutex> lock(m_guardLock);
    if (pose.tracked!=m_defence.tracked || (pose.tracked && vrLength(m_defence.head-pose.head)>VrGameUnitsPerMetre)) {
      m_attacks={};
      m_injuries=VrInjuries();
      m_reactionCount=m_markCount=0;
      m_received=0;
      m_raised={};
    }
    m_defence=pose;
  }

  float VrMeleeSwing::incomingPulse() {
    std::lock_guard<std::mutex> lock(m_guardLock);
    float pulse=m_received;
    m_received=0;
    return pulse;
  }

  void VrMeleeSwing::sampleAttacks(uint8_t* player,float dt) {
    VrMeleeDefence pose;
    std::array<Attack,12> previous;
    {
      std::lock_guard<std::mutex> lock(m_guardLock);
      pose=m_defence;
      pose.guard=m_raised;
      previous=m_attacks;
      m_attacks={};
    }
    if (!pose.tracked || !player || !(dt>0 && dt<=.085f) ||
        *reinterpret_cast<const uint32_t*>(VrGame::VatsCameraState)) return;
    auto actors=*reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors);
    auto end=*reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd);
    if (!actors || end>MaxProcessActors) return;
    pose.feet=readVector(uintptr_t(player),VrGame::RefLocation);
    std::array<Attack,12> next={};
    unsigned used=0;
    using Equipped=uintptr_t (__fastcall*)(uintptr_t,void*);
    for (unsigned i=0;i<end && used<next.size();++i) {
      auto a=actors[i];
      if (!a || a==uintptr_t(player) ||
          vrLength(readVector(a,VrGame::RefLocation)-pose.feet)>3.5f*VrGameUnitsPerMetre ||
          !(virtualFunction<IsActorFn>(a,VrGame::RefIsActorSlot)(a,nullptr)&255)) continue;
      auto process=readField<uintptr_t>(a,VrGame::ActorProcess);
      if (!process || (virtualFunction<IsDeadFn>(a,VrGame::ActorIsDeadSlot)(a,nullptr,0)&255) ||
          !(virtualFunction<Equipped>(process,VrGame::ProcessIsWeaponOutSlot)(process,nullptr)&255)) continue;
      auto entry=virtualFunction<Equipped>(process,VrGame::ProcessWeaponInfoSlot)(process,nullptr);
      auto form=entry ? readField<uintptr_t>(entry,VrGame::InventoryEntryForm) : 0;
      if (!form) continue;
      auto type=readField<uint8_t>(form,VrGame::WeaponAnimationType);
      if (type!=1 && type!=2) continue;
      auto root=virtualFunction<Get3DFn>(a,VrGame::RefGet3DSlot)(a,nullptr);
      auto hand=root ? vrFindGameObject(root,VrGame::RightHandNodeName,MaxSkeletonDepth) : 0;
      auto node=hand ? vrFindGameObject(hand,VrGame::WeaponNodeName,8) : 0;
      if (hand && !node) node=vrFindGameObject(root,VrGame::WeaponNodeName,MaxSkeletonDepth);
      if (!node || (readField<uint32_t>(node,VrGame::ObjectFlags)&VrGame::ObjectAppCulled)) continue;
      auto bound=readField<uintptr_t>(node,VrGame::ObjectWorldBound);
      if (!bound) continue;
      auto h=readVector(hand,VrGame::ObjectWorldTranslation);
      auto d=readVector(bound,0)-h;
      float radius=readField<float>(bound,sizeof(VrVector3));
      float length=vrLength(d)+radius;
      if (!(radius>0 && vrLength(d)>.035f*VrGameUnitsPerMetre &&
            length>.12f*VrGameUnitsPerMetre && length<2.1f*VrGameUnitsPerMetre)) continue;
      auto& sample=next[used++];
      sample.actor=a;
      sample.id=readField<uint32_t>(a,VrGame::FormId);
      sample.weapon=form;
      sample.previous=sample.last={h,h+vrBladeUnit(d)*length};
      for (const auto& old:previous) {
        if (old.actor!=a || old.id!=sample.id || old.weapon!=form) continue;
        sample.previous=old.last;
        sample.hit=vrIncomingSweep(pose,old.last,sample.last,dt);
        // Keep contact until the animation dispatches the native attack.
        if (old.hit.valid && old.age+dt<.11f && !sample.hit.blocked &&
            (old.hit.blocked || ((old.hit.dodged || old.hit.part>=0) && sample.hit.part<0))) {
          sample.hit=old.hit;
          sample.age=old.age+dt;
        }
        break;
      }
    }
    std::lock_guard<std::mutex> lock(m_guardLock);
    if (m_defence.tracked) m_attacks=next;
  }

  void VrMeleeSwing::incoming(uintptr_t data) {
    if (!data || readField<uintptr_t>(data,VrGame::HitTarget)!=*reinterpret_cast<const uintptr_t*>(VrGame::Player)
       || readField<uintptr_t>(data,VrGame::HitProjectile) || readField<uintptr_t>(data,VrGame::HitVatsCommand)) return;
    auto weapon=readField<uintptr_t>(data,VrGame::HitWeapon);
    auto attacker=readField<uintptr_t>(data,VrGame::HitAggressor);
    if (!weapon || !attacker) return;
    auto type=readField<uint8_t>(weapon,VrGame::WeaponAnimationType);
    if (type!=1 && type!=2) return;
    std::lock_guard<std::mutex> lock(m_guardLock);
    if (!m_defence.tracked) return;
    VrIncomingSweep hit;
    for (auto& sample:m_attacks)
      if (sample.actor==attacker && sample.weapon==weapon && sample.id==readField<uint32_t>(attacker,VrGame::FormId)) {
        hit=sample.hit;
        sample.hit={};
        break;
      }
    bool blocked=hit.valid ? hit.blocked : vrLength(m_raised.b-m_raised.a)>1.f &&
      vrBladeParry(m_raised,readVector(data,VrGame::HitLocation),readVector(data,VrGame::HitDirection));
    float multiplier=1.f;
    if (blocked) {
      multiplier=.2f;
      m_parried=true;
    } else if (hit.valid && hit.dodged) {
      multiplier=0.f;
    } else if (hit.valid && hit.part>=0) {
      writeVector(data,VrGame::HitLocation,hit.point);
      if (vrLength(hit.direction)>.9f) writeVector(data,VrGame::HitDirection,hit.direction);
      // Retain the game's selected limb and its AV multiplier for the player.
      multiplier=hit.part==1 ? 1.35f : hit.part==0 ? 1.f : .8f;
    }
    for (auto field : {VrGame::HitHealthDamage,VrGame::HitLimbDamage})
      writeField<float>(data,field,readField<float>(data,field)*multiplier);
    float damage=readField<float>(data,VrGame::HitHealthDamage);
    if (damage>0) m_received=std::max(m_received,std::min(.9f,.22f+.017f*damage));
  }

  VrMeleeHit VrMeleeSwing::update(
    const VrGameCameraPose*     hand,
    const VrBlade*              blade,
          bool                  automatic,
          bool                  power,
    const VrGameCameraPose&     head,
    const VrGameCameraPose&     body,
          float                 dt) {
    VrMeleeHit result;

    auto player = *reinterpret_cast<uint8_t* const*>(VrGame::Player);

    if (m_profile.form && (!hand || !blade || !player || automatic)) cancelBlade();
    if (!hand || !blade || !player) {
      m_hasBlade  = false;
      m_automatic = false;
      m_motorHits = 0;
      m_swing.reset();
      m_guard.reset();
      return result;
    }

    // Where the blade was on the previous frame, moved and turned with the
    // body since
    VrSegment previous = {
      vrPointFromHand(body, m_blade.a),
      vrPointFromHand(body, m_blade.b) };
    bool hadBlade = m_hasBlade;

    VrSegment current = vrBladeInWorld(*hand, *blade);

    m_blade    = { vrPointToHand(body, current.a), vrPointToHand(body, current.b) };
    m_hasBlade = true;
    m_automatic = automatic && m_motorFound;

    bool wasGuarding = m_guard.guarding();

    m_swing.update(m_blade.b, dt);
    m_guard.update(vrIsGuardPose(head, current), m_swing.swinging(), dt);

    if (m_guard.guarding() && !wasGuarding && m_loggedGuards < MaxLoggedHits) {
      Logger::info("VR: The melee weapon is held as a guard, the game's block control is held");
      m_loggedGuards++;
    }

    // Hits the game decided since the last frame, dropped if the weapon in
    // the hand is no longer automatic
    uint32_t motorHits = std::min(m_motorHits.exchange(0), MaxMotorHitsPerFrame);

    for (uint32_t i = 0; i < motorHits && m_automatic; i++)
      result.count += hitWithMotor(player, current);

    if (!automatic && m_profile.form && m_objectHit) {
      std::lock_guard<std::mutex> lock(m_guardLock);
      m_raised=m_pinned || m_wall || !hadBlade ? VrSegment{} : VrSegment{current.a+m_offset,current.b+m_offset};
      if (m_parried) { m_pulse=1.f; m_parried=false; }
      m_handle=hand->position;
      m_pending=hadBlade;
      m_from=previous;
      m_to=current;
      m_power=power;
      result=m_result;
      m_result={};
      return result;
    }

    if (!hadBlade || !m_swing.swinging())
      return result;

    uint32_t swingHits = hitActors(player, m_swing, previous, current, false, power, false);
    result.count += swingHits;
    result.power  = swingHits && power;

    // A swing that touched no actor may still hit an object
    if (!swingHits && m_objectHit)
      m_objectHit->strike(0, previous, current, power, false);

    if (swingHits && m_loggedHits < MaxLoggedHits) {
      Logger::info(str::format("VR: Melee swing at ", m_swing.speed(), " m/s hit ", swingHits,
        swingHits > 1 ? " actors" : " actor", power ? " with a power attack" : ""));
      m_loggedHits++;
    }

    return result;
  }


  std::array<uint32_t, VrHandCount> VrMeleeSwing::updateFists(
    const std::array<VrFistInput, VrHandCount>& fists,
          bool                  out,
    const VrGameCameraPose&     body,
          float                 dt) {
    std::array<uint32_t, VrHandCount> counts = { };

    auto player = *reinterpret_cast<uint8_t* const*>(VrGame::Player);
    m_fistsOut = out && player;

    bool covered = player && m_bareHand && m_bareHand->covers(player);

    for (uint32_t i = 0; i < VrHandCount; i++) {
      const VrFistInput& fist = fists[i];

      if (fist.bare && !covered && player && fist.hand && fist.closed && !m_loggedUncovered) {
        Logger::warn("VR: The player's weapon cannot be hidden from a bare fist, it does not punch");
        m_loggedUncovered = true;
      }

      if (!player || !fist.hand || !fist.closed || (fist.bare && !covered)) {
        m_hasFist[i] = false;
        m_fistSwings[i].reset();
        m_sincePunch[i] = PunchGrace;
        continue;
      }

      // As the blade: the fist of the previous frame, moved with the body
      VrSegment previous = {
        vrPointFromHand(body, m_fists[i].a),
        vrPointFromHand(body, m_fists[i].b) };
      bool hadFist = m_hasFist[i];

      VrSegment current = vrBladeInWorld(*fist.hand, vrFistBlade());
      WornSweep edges;
      edges.bruise=!fist.worn || fist.worn->glove;
      if (i==uint32_t(VrHand::Right)) {
        if (fist.worn) edges.to=*fist.worn;
        edges.from=m_previousClaws;
        if (edges.from.form!=edges.to.form || edges.from.count!=edges.to.count) {
          hadFist=false;
          m_fistSwings[i].reset();
        }
        m_previousClaws=edges.to;
        for (unsigned j=0;j<edges.to.count;++j) for (unsigned k=0;k<9;++k) {
          auto& pt=edges.to.curves[j].p[k];
          pt=vrPointFromHand(*fist.hand,pt);
          m_previousClaws.curves[j].p[k]=vrPointToHand(body,pt);
          auto& prev=edges.from.curves[j].p[k];
          prev=vrPointFromHand(body,prev);
        }
      }

      m_fists[i]   = { vrPointToHand(body, current.a), vrPointToHand(body, current.b) };
      m_hasFist[i] = true;
      m_fistSwings[i].update(m_fists[i].b, dt);

      if (!hadFist || !m_fistSwings[i].swinging()) {
        m_sincePunch[i] = std::min(m_sincePunch[i] + dt, PunchGrace);
        continue;
      }

      m_sincePunch[i] = 0.0f;

      // The game's unarmed attack, never a power attack: the trigger is
      // the fist's index
      counts[i] = hitActors(player, m_fistSwings[i], previous, current, false, false, fist.bare,&edges);

      if (!counts[i] && m_objectHit)
        m_objectHit->strike(1 + i, previous, current, false, fist.bare);

      if (counts[i] && m_loggedPunches < MaxLoggedHits) {
        Logger::info(str::format("VR: The ", i == uint32_t(VrHand::Left) ? "left" : "right", " fist punched",
          fist.bare ? " bare" : "", " at ", m_fistSwings[i].speed(), " m/s and hit ", counts[i],
          counts[i] > 1 ? " actors" : " actor"));
        m_loggedPunches++;
      }
    }

    return counts;
  }


  uint32_t VrMeleeSwing::hitWithMotor(uint8_t* player, const VrSegment& blade) {
    // The blade where it is now, however slowly it moves
    uint32_t count = hitActors(player, m_swing, blade, blade, true, false, false);

    if (count && m_loggedMotorHits < MaxLoggedHits) {
      Logger::info(str::format("VR: The running automatic melee weapon hit ", count,
        count > 1 ? " actors" : " actor"));
      m_loggedMotorHits++;
    }

    return count;
  }


  uint32_t VrMeleeSwing::hitActors(uint8_t* player, VrSwingTracker& swing, const VrSegment& from, const VrSegment& to,
      bool motor, bool power, bool bare,const WornSweep* worn) {
    auto actors = *reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors);
    auto end    = *reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd);

    if (!actors || end > MaxProcessActors)
      return 0;

    auto combatHit = reinterpret_cast<CombatHitFn>(VrGame::CombatHit);
    uint32_t count = 0;

    for (uint32_t i = 0; i < end; i++) {
      uintptr_t actor = actors[i];

      // The running weapon hits at the game's pace, a swing once per target
      if (!actor || actor == reinterpret_cast<uintptr_t>(player)
       || (!motor && swing.hasHit(reinterpret_cast<void*>(actor))))
        continue;

      auto vtable = readField<uintptr_t>(actor, 0);

      if (!(reinterpret_cast<IsActorFn>(readField<uintptr_t>(vtable, VrGame::RefIsActorSlot))(actor, nullptr) & 0xFF))
        continue;

      Contact contact;

      bool claw=worn && worn->to.count && clawContact(actor,*worn,contact);
      if (!claw && !findContact(actor,from,to,contact)) continue;
      VrStrike kind=motor || claw ? VrStrike::Cut : VrStrike::Bash;
      auto id=readField<uint32_t>(actor,VrGame::FormId);
      contact.impact=vrHandImpact(swing.speed(),motor,claw,worn && worn->bruise);
      auto wound=mark(contact,kind);
      m_boneName=nodeName(contact.bone);

      swing.addHit(reinterpret_cast<void*>(actor));

      // The game asks for the limb while it computes the hit, see setTargetedLimb
      m_contact = contact;
      m_dealt   = Dealt();
      m_dealing = true;
      // A power attack only when charged, see findings/melee.md §12. A
      // bare fist hits as if no weapon were equipped.
      {
        VrBareHand::Strike strike(bare ? m_bareHand.get() : nullptr, player);
        combatHit(player, nullptr, reinterpret_cast<void*>(actor), power ? 1 : 0, nullptr, 0);
      }

      m_dealing = false;

      bool injured=m_dealt.seen && m_dealt.healthDamage>0;
      if (injured) queueMark(wound);
      if (m_objectHit && m_reactionCount<m_reactions.size()) {
        auto impulse=contact.hit.direction*(contact.impact.impulse*VrGameUnitsPerMetre*(injured ? 1.f : .45f));
        m_reactions[m_reactionCount++]={actor,id,contact.hit.location,impulse,injured && m_dealt.stagger};
      }
      // CombatHit may replace the actor's 3D. Only log a still-active actor.
      if (actors==*reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors) &&
          i<*reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd) && actors[i]==actor)
        logDealt(actor);
      else return count+1;

      count++;
    }

    return count;
  }


  bool VrMeleeSwing::clawContact(uintptr_t actor,const WornSweep& edges,Contact& contact) const {
    // All curves share one actor traversal and one damage event.
    if (vrLength(readVector(actor,VrGame::RefLocation)-edges.to.curves[0].p[0])>MaxActorDistance) return false;
    auto root=virtualFunction<Get3DFn>(actor,VrGame::RefGet3DSlot)(actor,nullptr);
    auto node=root ? vrGameAsNode(root) : 0;
    if (!node) return false;
    bool found=false;
    forEachBone(node,MaxSkeletonDepth,[&](uintptr_t parent,uintptr_t child) {
      auto name=nodeName(parent);
      if (!std::strcmp(name,"Bip01")) return false;
      VrSegment limb={readVector(parent,VrGame::ObjectWorldTranslation),readVector(child,VrGame::ObjectWorldTranslation)};
      if (vrLength(limb.b-limb.a)>MaxBoneLength) return false;
      float radius=vrBoneRadius(name)*VrGameUnitsPerMetre;
      for (unsigned j=0;j<edges.to.count;++j) {
        auto& a=edges.from.curves[j];
        auto& b=edges.to.curves[j];
        auto distance=vrSegmentDistance({a.p[0],b.p[0]},limb);
        float extent=std::max(vrLength(a.p[8]-a.p[0]),vrLength(b.p[8]-b.p[0]));
        if (distance>extent+radius+b.radius+4.f) continue;
        for (unsigned k=1;k<9;++k) {
          VrSegment from={a.p[k-1],a.p[k]},to={b.p[k-1],b.p[k]};
          auto c=vrSweptSegmentContact(from,to,limb,vrSweepSteps(from,to,.025f*VrGameUnitsPerMetre,32),radius+b.radius);
          if (!c.touches || (found && c.time>=contact.time)) continue;
          contact.actor=actor;
          contact.bone=parent;
          contact.time=c.time;
          contact.along=(float(k-1)+c.along)/8.f;
          contact.hit=vrComputeBladeHit(c,radius);
          contact.normal=vrBladeUnit(c.movingPoint-c.fixedPoint);
          found=true;
        }
      }
      return false;
    });
    return found;
  }

  VrMeleeSwing::Wound VrMeleeSwing::mark(const Contact& c,VrStrike kind) const {
    Wound mark;
    if (!c.bone) return mark;
    mark.type=kind==VrStrike::Bash ? 0 : kind==VrStrike::Thrust ? 1 : 2;
    const auto& data=VrMeleeData::get();
    if (!data.wounds[mark.type] && !data.fallback[mark.type]) return mark;
    float scale=readField<float>(c.bone,VrGame::ObjectWorldScale);
    if (!(scale>.1f && scale<6.f)) return mark;
    auto inverse=vrTranspose(readField<VrGameRotation>(c.bone,VrGame::ObjectWorldRotation));
    auto normal=vrLength(c.normal)>.9f ? c.normal : c.hit.direction*(-1.f);
    auto tangent=vrBladeUnit(c.hit.direction-normal*vrDot(normal,c.hit.direction));
    if (vrLength(tangent)<.9f)
      tangent=vrBladeUnit(vrBladeCross(normal,std::abs(normal.z)<.9f ? VrVector3{0,0,1} : VrVector3{1,0,0}));
    auto side=vrBladeCross(normal,tangent);
    VrGameRotation axes={{{tangent.x,side.x,normal.x},{tangent.y,side.y,normal.y},{tangent.z,side.z,normal.z}}};
    mark.id=readField<uint32_t>(c.actor,VrGame::FormId);
    mark.bone=nodeName(c.bone);
    mark.pose.rotate=inverse*axes;
    mark.pose.translate=(inverse*(c.hit.location-readVector(c.bone,VrGame::ObjectWorldTranslation)))*(1.f/scale);
    float size=std::clamp(.65f+.17f*c.impact.impulse,.7f,1.35f);
    mark.pose.scale=std::clamp(vrBoneRadius(mark.bone.c_str())*10.f*size,.45f,1.45f)/scale;
    return mark;
  }

  void VrMeleeSwing::queueMark(const Wound& wound) {
    if (wound.id && m_markCount<m_marks.size()) m_marks[m_markCount++]=wound;
  }

  void VrMeleeSwing::updateMarks(float dt) {
    // Each copy stays owned by the pool. Re-resolve the parent after the
    // combat call, which may have changed the skeleton or removed a limb.
    for (auto& scar:m_scars) if (scar.actor && (scar.age+=dt)>45.f) {
      scar.model->hide();
      scar.actor=0;
    }
    if (!m_markCount) return;
    auto actors=*reinterpret_cast<const uintptr_t* const*>(VrGame::ProcessActors);
    auto end=*reinterpret_cast<const uint32_t*>(VrGame::ProcessHighEnd);
    unsigned count=m_markCount;
    m_markCount=0;
    if (!actors || end>MaxProcessActors) return;
    for (unsigned i=0;i<count;++i) {
      const auto& wound=m_marks[i];
      uintptr_t root=0;
      for (unsigned j=0;j<end;++j) {
        auto a=actors[j];
        if (!a || readField<uint32_t>(a,VrGame::FormId)!=wound.id) continue;
        root=virtualFunction<Get3DFn>(a,VrGame::RefGet3DSlot)(a,nullptr);
        break;
      }
      auto bone=root ? vrFindGameObject(root,wound.bone.c_str(),MaxSkeletonDepth) : 0;
      if (!bone || !vrGameAsNode(bone)) continue;
      auto slot=&m_scars[wound.type*8];
      for (unsigned k=0;k<8;++k) {
        if (!slot[k].actor) { slot+=k; break; }
        if (k==7) slot=std::max_element(slot,slot+8,[](auto& a,auto& b){return a.age<b.age;});
      }
      if (slot->actor && slot->age<.12f) continue;
      const char* paths[]={"Meshes\\nvvr\\wound\\blunt0.nif","Meshes\\nvvr\\wound\\entry0.nif","Meshes\\nvvr\\wound\\slash0.nif"};
      const char* local[]={"Meshes\\fnvvr\\wound\\blunt0.nif","Meshes\\fnvvr\\wound\\entry0.nif","Meshes\\fnvvr\\wound\\slash0.nif"};
      if (!slot->model) slot->model=VrSceneModel::create(
        VrMeleeData::get().wounds[wound.type] ? paths[wound.type] : local[wound.type]);
      if (slot->model && slot->model->attach(reinterpret_cast<void*>(bone),wound.pose)) {
        slot->age=0;
        slot->actor=wound.id;
        if (m_loggedMarks++<MaxLoggedHits)
          Logger::info(str::format("VR: wound attached type=",wound.type," bone=",wound.bone));
      }
    }
  }

  bool VrMeleeSwing::findContact(uintptr_t actor, const VrSegment& from, const VrSegment& to, Contact& contact, bool physical) const {
    VrVector3 location = readVector(actor, VrGame::RefLocation);
    VrVector3 middle   = (to.a + to.b) * 0.5f;

    if (vrLength(middle - location) > MaxActorDistance)
      return false;

    auto vtable = readField<uintptr_t>(actor, 0);
    uintptr_t root = reinterpret_cast<Get3DFn>(readField<uintptr_t>(vtable, VrGame::RefGet3DSlot))(actor, nullptr);
    uintptr_t node = root ? vrGameAsNode(root) : 0;

    if (!node)
      return false;

    bool found = false;
    uint32_t steps = vrSweepSteps(from, to, physical ? .018f*VrGameUnitsPerMetre : MaxSweepStep, MaxSweepSteps);

    // Bound the entire linear sweep by a sphere before sampling each bone.
    auto centre=(from.a+from.b+to.a+to.b)*.25f;
    float extent=std::max({vrLength(from.a-centre),vrLength(from.b-centre),
                           vrLength(to.a-centre),vrLength(to.b-centre)});
    // The bone the blade reaches first in the sweep, the nearest one if
    // several are reached at once
    forEachBone(node, MaxSkeletonDepth, [&] (uintptr_t parent, uintptr_t child) {
      VrSegment bone = {
        readVector(parent, VrGame::ObjectWorldTranslation),
        readVector(child,  VrGame::ObjectWorldTranslation) };

      float length=vrLength(bone.b-bone.a);
      if (length > MaxBoneLength)
        return false;

      if (!std::strcmp(nodeName(parent),"Bip01")) return false;
      float radius=vrBoneRadius(nodeName(parent))*VrGameUnitsPerMetre;
      float reach=radius+(physical ? m_profile.radius : .025f)*VrGameUnitsPerMetre;
      if (vrLength((bone.a+bone.b)*.5f-centre)>extent+reach+.5f*length) return false;
      VrSweepContact sweep = vrSweptSegmentContact(from, to, bone, steps, reach);

      if (!sweep.touches)
        return false;

      if (found && (sweep.time > contact.time
                || (sweep.time == contact.time && sweep.distance >= contact.distance)))
        return false;

      // The capsule from a bone to its child is the bone's limb
      contact.actor    = actor;
      contact.bone     = parent;
      contact.time     = sweep.time;
      contact.distance = sweep.distance;
      contact.along    = sweep.along;
      contact.hit      = vrComputeBladeHit(sweep, radius);
      contact.normal   = vrBladeUnit(sweep.movingPoint-sweep.fixedPoint);
      if (physical) {
        if (sweep.distance<1.e-5f) contact.normal=vrBladeUnit(sweep.motion)*-1.f;
        contact.point=sweep.movingPoint;
        contact.reach=reach;
        VrSegment path={vrBladeAt(from,sweep.along),vrBladeAt(to,sweep.along)};
        auto crossing=vrBladeCrossing(path,bone,reach,vrBladeUnit(to.b-to.a));
        contact.penetration=crossing.depth;
        contact.push=crossing.push;
      }
      found = true;
      return false;
    });

    return found;
  }


  void __fastcall VrMeleeSwing::meleeAttackHook(uintptr_t actor, void* unused, uint32_t power, uint32_t inCombat) {
    auto player = *reinterpret_cast<const uintptr_t*>(VrGame::Player);

    // The player's hit with an automatic weapon in the hand lands where the
    // blade is on the next frame, not on the actor in front of the head
    if (g_meleeSwing && actor == player && g_meleeSwing->m_automatic) {
      g_meleeSwing->m_motorHits++;
      return;
    }

    reinterpret_cast<MeleeAttackFn>(VrGame::MeleeAttack)(actor, nullptr, power, inCombat);
  }


  void __fastcall VrMeleeSwing::setTargetedLimbHook(uintptr_t hitData, void* unused, void* projectile) {
    if (g_meleeSwing && g_meleeSwing->setTargetedLimb(hitData, projectile))
      return;

    reinterpret_cast<SetTargetedLimbFn>(VrGame::SetTargetedLimb)(hitData, nullptr, projectile);
    if (g_meleeSwing && !projectile) g_meleeSwing->incoming(hitData);
  }


  bool VrMeleeSwing::setTargetedLimb(uintptr_t hitData, void* projectile) {
    auto player = *reinterpret_cast<const uintptr_t*>(VrGame::Player);

    // Only the hit dealt by hitActors, not the game's own hits
    if (!m_dealing || projectile
     || readField<uintptr_t>(hitData, VrGame::HitAggressor) != player
     || readField<uintptr_t>(hitData, VrGame::HitTarget) != m_contact.actor
     || readField<uintptr_t>(hitData, VrGame::HitVatsCommand))
      return false;

    // Damage after the power bonus, critical and armour, which the game
    // computes before the limb, see findings/melee.md §10.1
    m_dealt.seen         = true;
    m_dealt.healthDamage = readField<float>(hitData, VrGame::HitHealthDamage);
    m_dealt.flags        = readField<uint32_t>(hitData, VrGame::HitFlags);

    uintptr_t actor = m_contact.actor;
    uintptr_t actorBase = reinterpret_cast<GetActorBaseFn>(VrGame::ActorGetBase)(actor, nullptr);

    if (!actorBase)
      return false;

    uintptr_t bodyParts = virtualFunction<GetBodyPartDataFn>(actorBase,
      VrGame::ActorBaseBodyPartDataSlot)(actorBase, nullptr);

    if (!bodyParts)
      return false;

    int32_t limb = limbOfContact(bodyParts);

    if (limb < 0)
      return false;

    auto getBodyPart = reinterpret_cast<GetBodyPartFn>(VrGame::BodyPartDataGetPart);
    uintptr_t bodyPart = getBodyPart(bodyParts, nullptr, limb);

    if (!bodyPart)
      return false;

    // What the game's routine does once it has picked a body part, see
    // findings/melee.md §10.1. The target is never the player, so the
    // player's limb damage multiplier does not apply.
    int32_t partType = reinterpret_cast<GetPartTypeFn>(VrGame::BodyPartGetType)(bodyPart, nullptr);

    auto response=m_injuries.apply(actor,readField<uint32_t>(actor,VrGame::FormId),partType,
      m_contact.impact,m_dealt.healthDamage);
    m_dealt.stagger=response.stagger;
    if (m_contact.impact.strikes()) {
      m_dealt.healthDamage*=m_contact.impact.damage*response.health;
      writeField<float>(hitData,VrGame::HitHealthDamage,m_dealt.healthDamage);
    }
    writeField<int32_t>(hitData, VrGame::HitDamageLimb, partType);
    writeVector(hitData, VrGame::HitLocation, m_contact.hit.location);
    writeVector(hitData, VrGame::HitDirection, m_contact.hit.direction);

    float limbDamage = reinterpret_cast<CalcLimbDamageFn>(VrGame::CalcTargetedLimbDamage)(
      actor + VrGame::ActorValueOwnerBase, bodyPart, readField<float>(hitData, VrGame::HitHealthDamage));

    uintptr_t weapon = readField<uintptr_t>(hitData, VrGame::HitWeapon);

    if (weapon)
      limbDamage *= reinterpret_cast<GetLimbDamageMultFn>(VrGame::WeaponGetLimbDamageMult)(weapon, nullptr);

    limbDamage*=response.limb;
    writeField<float>(hitData, VrGame::HitLimbDamage, limbDamage);

    // The game ignores the body part's damage multiplier for melee weapons
    reinterpret_cast<SetBonusMultFn>(VrGame::HitDataSetBonusMult)(hitData, nullptr, 1.0f);

    m_dealt.limbSet    = true;
    m_dealt.limb       = partType >= 0 && partType < VrGame::LimbWeapon ? LimbNames[partType] : "another part";
    m_dealt.limbDamage = limbDamage;
    return true;
  }


  void VrMeleeSwing::logDealt(uintptr_t actor) {
    if (m_loggedDamage >= MaxLoggedHits)
      return;

    auto vtable = readField<uintptr_t>(actor, 0);
    bool dead = reinterpret_cast<IsDeadFn>(readField<uintptr_t>(vtable, VrGame::ActorIsDeadSlot))(actor, nullptr, 0) & 0xFF;

    uintptr_t values = actor + VrGame::ActorValueOwnerBase;
    float health     = virtualFunction<GetAvFloatFn>(values, VrGame::AvOwnerFloatSlot)(values, nullptr, VrGame::AvHealth);
    float baseHealth = virtualFunction<GetAvFloatFn>(values, VrGame::AvOwnerBaseFloatSlot)(values, nullptr, VrGame::AvHealth);

    std::string limb = m_dealt.limbSet
      ? str::format("the ", m_dealt.limb, " at bone ", m_boneName,
          " with the blade at ", int32_t(std::lround(m_contact.along * 100.0f)), " % from the hand to the tip",
          ", limb damage ", m_dealt.limbDamage)
      : std::string("a limb the game picked along the view");

    std::string damage = m_dealt.seen
      ? str::format(", health damage ", m_dealt.healthDamage,
          (m_dealt.flags & VrGame::HitFlagCritical) ? ", critical" : "",
          (m_dealt.flags & VrGame::HitFlagSneakAttack) ? ", sneak attack" : "")
      : std::string();

    Logger::info(str::format("VR: The hit struck ", limb, damage,
      ", health ", health, " of ", baseHealth, " left",
      dead ? ", the target is dead" : ""));
    m_loggedDamage++;
  }


  int32_t VrMeleeSwing::limbOfContact(uintptr_t bodyParts) const {
    uintptr_t actor = m_contact.actor;
    auto getBodyPart = reinterpret_cast<GetBodyPartFn>(VrGame::BodyPartDataGetPart);

    // The game's own mapping walks up from the bone to a body part's node
    int32_t limb = reinterpret_cast<GetDamageLocationFn>(VrGame::ActorGetDamageLocation)(
      actor, nullptr, m_contact.bone);

    if (limb >= 0 && limb < VrGame::LimbWeapon && getBodyPart(bodyParts, nullptr, limb))
      return limb;

    // Bones above no body part's node, such as the pelvis and the lower
    // spine under the torso's node: the nearest body part's node instead
    uintptr_t process = readField<uintptr_t>(actor, VrGame::ActorProcess);

    if (!process)
      return -1;

    auto getDamageNode = virtualFunction<GetDamageNodeFn>(process, VrGame::ProcessDamageNodeSlot);

    int32_t nearest = -1;
    float nearestDistance = MaxDamageNodeDistance;

    for (int32_t i = 0; i < VrGame::LimbWeapon; i++) {
      uintptr_t node = getDamageNode(process, nullptr, i);

      if (!node || !getBodyPart(bodyParts, nullptr, i))
        continue;

      float distance = vrLength(readVector(node, VrGame::ObjectWorldTranslation) - m_contact.hit.location);

      if (distance < nearestDistance) {
        nearest = i;
        nearestDistance = distance;
      }
    }

    return nearest;
  }

}
