#include <cmath>

#include "test.h"

#include "../vr_melee.h"

using namespace dxvk;

namespace {

  constexpr float M = VrGameUnitsPerMetre;

  void checkVector(const VrVector3& v, float x, float y, float z) {
    CHECK_NEAR(v.x, x, 1e-3);
    CHECK_NEAR(v.y, y, 1e-3);
    CHECK_NEAR(v.z, z, 1e-3);
  }

  VrGameCameraPose northFacing(const VrVector3& position) {
    VrGameCameraPose pose;
    pose.forward  = { 0.0f, 1.0f, 0.0f };
    pose.up       = { 0.0f, 0.0f, 1.0f };
    pose.right    = { 1.0f, 0.0f, 0.0f };
    pose.position = position;
    return pose;
  }

  // A hand turned so that it points up, the back of the hand facing south
  VrGameCameraPose upPointing(const VrVector3& position) {
    VrGameCameraPose pose;
    pose.forward  = { 0.0f, 0.0f, 1.0f };
    pose.up       = { 0.0f, -1.0f, 0.0f };
    pose.right    = { 1.0f, 0.0f, 0.0f };
    pose.position = position;
    return pose;
  }

  VrSegment segment(const VrVector3& a, const VrVector3& b) {
    return { a, b };
  }

}


TEST_CASE(melee_hand_frame_round_trips) {
  VrGameCameraPose hand = upPointing({ 10.0f, 20.0f, 30.0f });
  VrVector3 local = { 1.0f, 2.0f, 3.0f };
  VrVector3 world = vrPointFromHand(hand, local);

  checkVector(world, 13.0f, 18.0f, 31.0f);
  checkVector(vrPointToHand(hand, world), 1.0f, 2.0f, 3.0f);
}


TEST_CASE(melee_blade_reaches_far_side_of_bound) {
  VrGameCameraPose hand = northFacing({ 0.0f, 0.0f, 0.0f });
  VrBlade blade;

  // A sword along the hand: bound centred 30 units ahead, radius 35
  CHECK(vrMeasureBlade(hand, { 0.0f, 30.0f, 0.0f }, 35.0f, blade));
  checkVector(blade.base, 0.0f, 0.0f, 0.0f);
  checkVector(blade.tip, 65.0f, 0.0f, 0.0f);

  // An axe whose head leans up: the blade leans with it
  CHECK(vrMeasureBlade(hand, { 0.0f, 30.0f, 40.0f }, 10.0f, blade));
  checkVector(blade.tip, 36.0f, 48.0f, 0.0f);
}


TEST_CASE(melee_blade_follows_hand) {
  VrGameCameraPose hand = northFacing({ 0.0f, 0.0f, 0.0f });
  VrBlade blade;
  CHECK(vrMeasureBlade(hand, { 0.0f, 30.0f, 0.0f }, 35.0f, blade));

  // Raised to point up, the blade points up from the new hand position
  VrSegment world = vrBladeInWorld(upPointing({ 5.0f, 5.0f, 100.0f }), blade);
  checkVector(world.a, 5.0f, 5.0f, 100.0f);
  checkVector(world.b, 5.0f, 5.0f, 165.0f);
}


TEST_CASE(melee_blade_rejects_odd_bounds) {
  VrGameCameraPose hand = northFacing({ 0.0f, 0.0f, 0.0f });
  VrBlade blade;

  CHECK(!vrMeasureBlade(hand, { 0.0f, 1.0f, 0.0f }, 0.5f, blade));
  CHECK(!vrMeasureBlade(hand, { 0.0f, 1.0f, 0.0f }, 1000.0f, blade));
  CHECK(!vrMeasureBlade(hand, { 0.0f, 1.0f, 0.0f }, std::nanf(""), blade));

  // Centred on the hand: along the hand's forward axis
  CHECK(vrMeasureBlade(hand, { 0.0f, 0.0f, 0.0f }, 20.0f, blade));
  checkVector(blade.tip, 20.0f, 0.0f, 0.0f);
}


TEST_CASE(melee_segment_distance) {
  // Crossing at right angles, one unit apart
  CHECK_NEAR(vrSegmentDistance(
    segment({ -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }),
    segment({ 0.0f, -1.0f, 1.0f }, { 0.0f, 1.0f, 1.0f })), 1.0f, 1e-5);

  // Parallel and overlapping
  CHECK_NEAR(vrSegmentDistance(
    segment({ 0.0f, 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f }),
    segment({ 1.0f, 3.0f, 0.0f }, { 3.0f, 3.0f, 0.0f })), 3.0f, 1e-5);

  // In line, end to end
  CHECK_NEAR(vrSegmentDistance(
    segment({ 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }),
    segment({ 3.0f, 0.0f, 0.0f }, { 5.0f, 0.0f, 0.0f })), 2.0f, 1e-5);

  // Closest points at an end of each
  CHECK_NEAR(vrSegmentDistance(
    segment({ 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }),
    segment({ 4.0f, 4.0f, 0.0f }, { 4.0f, 8.0f, 0.0f })), 5.0f, 1e-5);

  // A point against a segment
  CHECK_NEAR(vrSegmentDistance(
    segment({ 0.0f, 2.0f, 0.0f }, { 0.0f, 2.0f, 0.0f }),
    segment({ -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f })), 2.0f, 1e-5);
}


TEST_CASE(melee_sweep_catches_bone_between_frames) {
  // A vertical bone, and a blade that passes from one side of it to the other
  VrSegment bone = segment({ 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 50.0f });
  VrSegment from = segment({ -20.0f, -10.0f, 25.0f }, { -20.0f, 40.0f, 25.0f });
  VrSegment to   = segment({ 20.0f, -10.0f, 25.0f }, { 20.0f, 40.0f, 25.0f });

  CHECK(vrSegmentDistance(from, bone) > 19.0f);
  CHECK(vrSegmentDistance(to, bone) > 19.0f);
  CHECK(vrSweptSegmentContact(from, to, bone, 4, 1.0f).touches);
  CHECK(!vrSweptSegmentContact(from, to, bone, 1, 1.0f).touches);
}


TEST_CASE(melee_sweep_steps_follow_the_faster_end) {
  // A blade 70 units long turning about the hand: the hand stays, the tip
  // moves 50 units
  VrSegment from = segment({ 0.0f, 0.0f, 0.0f }, { 0.0f, 70.0f, 0.0f });
  VrSegment to   = segment({ 0.0f, 0.0f, 0.0f }, { 50.0f, 50.0f, 0.0f });

  float tipMove = std::sqrt(50.0f * 50.0f + 20.0f * 20.0f);

  CHECK(vrSweepSteps(from, to, 3.5f, 64) == uint32_t(std::ceil(tipMove / 3.5f)));
  CHECK(vrSweepSteps(from, to, 0.5f, 64) == 64);
  CHECK(vrSweepSteps(from, from, 3.5f, 64) == 1);
  CHECK(vrSweepSteps(from, to, 0.0f, 64) == 64);
}


TEST_CASE(melee_sweep_tip_cannot_pass_through_a_thin_bone) {
  // A blade turning about the hand, and a thin vertical bone that only its
  // outer part crosses, between two of four evenly spaced positions
  VrSegment bone = segment({ 10.0f, 60.0f, -25.0f }, { 10.0f, 60.0f, 25.0f });
  VrSegment from = segment({ 0.0f, 0.0f, 0.0f }, { -40.0f, 60.0f, 0.0f });
  VrSegment to   = segment({ 0.0f, 0.0f, 0.0f }, { 40.0f, 60.0f, 0.0f });

  CHECK(!vrSweptSegmentContact(from, to, bone, 4, 7.0f).touches);

  VrSweepContact contact = vrSweptSegmentContact(from, to, bone,
    vrSweepSteps(from, to, 3.5f, 64), 7.0f);

  // Caught by the tip, not by the part near the hand
  CHECK(contact.touches);
  CHECK(contact.along > 0.8f);
}


TEST_CASE(melee_sweep_contact_is_the_first_touch) {
  // A vertical bone at the origin, and a blade along Y that moves along X
  // from 40 units before it to 40 units past it
  VrSegment bone = segment({ 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 50.0f });
  VrSegment from = segment({ -40.0f, -10.0f, 20.0f }, { -40.0f, 30.0f, 20.0f });
  VrSegment to   = segment({ 40.0f, -10.0f, 20.0f }, { 40.0f, 30.0f, 20.0f });

  VrSweepContact contact = vrSweptSegmentContact(from, to, bone, 8, 12.0f);

  // Positions are 10 units apart: the first within 12 units is at -10
  CHECK(contact.touches);
  CHECK_NEAR(contact.time, 3.0f / 8.0f, 1e-5);
  CHECK_NEAR(contact.distance, 10.0f, 1e-4);
  checkVector(contact.fixedPoint, 0.0f, 0.0f, 20.0f);
  checkVector(contact.movingPoint, -10.0f, 0.0f, 20.0f);
  CHECK_NEAR(contact.along, 0.25f, 1e-5);
  checkVector(contact.motion, 80.0f, 0.0f, 0.0f);

  VrBladeHit hit = vrComputeBladeHit(contact, 5.0f);
  checkVector(hit.location, -5.0f, 0.0f, 20.0f);
  checkVector(hit.direction, 1.0f, 0.0f, 0.0f);

  // Within the capsule, the hit is where the blade is
  hit = vrComputeBladeHit(contact, 15.0f);
  checkVector(hit.location, -10.0f, 0.0f, 20.0f);
}


TEST_CASE(melee_blade_hit_without_motion) {
  VrSweepContact contact;
  contact.touches     = true;
  contact.fixedPoint  = { 0.0f, 0.0f, 0.0f };
  contact.movingPoint = { 0.0f, 4.0f, 0.0f };

  // A still blade hits towards the bone
  VrBladeHit hit = vrComputeBladeHit(contact, 2.0f);
  checkVector(hit.location, 0.0f, 2.0f, 0.0f);
  checkVector(hit.direction, 0.0f, -1.0f, 0.0f);

  // On the bone, downwards
  contact.movingPoint = contact.fixedPoint;
  hit = vrComputeBladeHit(contact, 2.0f);
  checkVector(hit.location, 0.0f, 0.0f, 0.0f);
  checkVector(hit.direction, 0.0f, 0.0f, -1.0f);
}


TEST_CASE(melee_swing_needs_hit_speed) {
  VrSwingConfig config;
  VrSwingTracker swing(config);

  // The first frame has no speed
  swing.update({ 0.0f, 0.0f, 0.0f }, 0.01f);
  CHECK(!swing.swinging());

  // 1 m/s
  swing.update({ 0.01f * M, 0.0f, 0.0f }, 0.01f);
  CHECK_NEAR(swing.speed(), 1.0f, 1e-3);
  CHECK(!swing.swinging());

  // 3 m/s
  swing.update({ 0.04f * M, 0.0f, 0.0f }, 0.01f);
  CHECK_NEAR(swing.speed(), 3.0f, 1e-3);
  CHECK(swing.swinging());
}


TEST_CASE(melee_swing_hits_each_target_once) {
  VrSwingConfig config;
  VrSwingTracker swing(config);
  const float T = swing.rehitTime();
  int a = 0;
  int b = 0;

  // The tip moves along X at 3 m/s while x grows by 0.03 m every 10 ms
  float x = 0.0f;
  swing.update({ x, 0.0f, 0.0f }, 0.01f);
  swing.update({ x += 0.03f * M, 0.0f, 0.0f }, 0.01f);
  swing.addHit(&a);
  CHECK(swing.hasHit(&a));
  CHECK(!swing.hasHit(&b));

  // A swing that keeps going does not hit it again, however long it lasts
  swing.update({ x += 3.0f * T * M, 0.0f, 0.0f }, T);
  CHECK(swing.swinging());
  CHECK(swing.hasHit(&a));

  // Once the swing is over, it can be hit again
  swing.update({ x, 0.0f, 0.0f }, 0.01f);
  CHECK(!swing.swinging());
  CHECK(!swing.hasHit(&a));

  // Shaking the blade against a target: the next swing comes too soon
  swing.update({ x += 0.03f * M, 0.0f, 0.0f }, 0.01f);
  swing.addHit(&b);
  swing.update({ x, 0.0f, 0.0f }, 0.01f);
  swing.update({ x -= 0.03f * M, 0.0f, 0.0f }, 0.01f);
  CHECK(swing.swinging());
  CHECK(swing.hasHit(&b));

  // A later swing can hit it again
  swing.update({ x, 0.0f, 0.0f }, T);
  swing.update({ x += 0.03f * M, 0.0f, 0.0f }, 0.01f);
  CHECK(swing.swinging());
  CHECK(!swing.hasHit(&b));

  swing.addHit(&b);
  swing.reset();
  CHECK(!swing.hasHit(&b));
  CHECK(!swing.swinging());
}


TEST_CASE(melee_swing_hit_rate_is_configurable) {
  VrSwingConfig config;
  config.hitsPerSecond = 10.0f;
  VrSwingTracker swing(config);
  int a = 0;

  // A swing hits, stops, and the next one comes 0.15 s later
  float x = 0.0f;
  swing.update({ x, 0.0f, 0.0f }, 0.01f);
  swing.update({ x += 0.03f * M, 0.0f, 0.0f }, 0.01f);
  swing.addHit(&a);
  swing.update({ x, 0.0f, 0.0f }, 0.15f);
  swing.update({ x -= 0.03f * M, 0.0f, 0.0f }, 0.01f);
  CHECK(swing.swinging());

  // At ten hits per second it lands; at the default three it would not
  CHECK(!swing.hasHit(&a));
}


TEST_CASE(melee_guard_pose) {
  VrGameCameraPose head = northFacing({ 0.0f, 0.0f, 1.7f * M });

  // Held across the face, 40 cm ahead, a little below the eyes
  VrSegment guard = segment({ -0.3f * M, 0.4f * M, 1.6f * M }, { 0.3f * M, 0.4f * M, 1.65f * M });
  CHECK(vrIsGuardPose(head, guard));

  // Pointing forward: a thrust, not a guard
  CHECK(!vrIsGuardPose(head, segment({ 0.0f, 0.2f * M, 1.6f * M }, { 0.0f, 0.8f * M, 1.6f * M })));

  // Held upright
  CHECK(!vrIsGuardPose(head, segment({ 0.0f, 0.4f * M, 1.3f * M }, { 0.1f * M, 0.4f * M, 1.9f * M })));

  // Across the body, but down at the hips
  CHECK(!vrIsGuardPose(head, segment({ -0.3f * M, 0.3f * M, 0.9f * M }, { 0.3f * M, 0.3f * M, 0.9f * M })));

  // Across, but out of reach
  CHECK(!vrIsGuardPose(head, segment({ -0.3f * M, 1.2f * M, 1.6f * M }, { 0.3f * M, 1.2f * M, 1.6f * M })));

  // Behind the head
  CHECK(!vrIsGuardPose(head, segment({ -0.3f * M, -0.2f * M, 1.6f * M }, { 0.3f * M, -0.2f * M, 1.6f * M })));

  // The same guard follows the head when it turns east
  VrGameCameraPose east = head;
  east.forward = { 1.0f, 0.0f, 0.0f };
  east.right   = { 0.0f, -1.0f, 0.0f };
  CHECK(!vrIsGuardPose(east, guard));
  CHECK(vrIsGuardPose(east, segment({ 0.4f * M, 0.3f * M, 1.6f * M }, { 0.4f * M, -0.3f * M, 1.65f * M })));
}


TEST_CASE(melee_guard_holds_through_short_exits) {
  VrGuardTracker guard;

  guard.update(true, false, 0.01f);
  CHECK(guard.guarding());

  // Left for less than the release time
  guard.update(false, false, 0.1f);
  CHECK(guard.guarding());
  guard.update(true, false, 0.01f);
  CHECK(guard.guarding());

  // Left for longer
  guard.update(false, false, 0.1f);
  guard.update(false, false, 0.1f);
  CHECK(!guard.guarding());

  // A swing ends it at once, and is no guard
  guard.update(true, false, 0.01f);
  guard.update(true, true, 0.01f);
  CHECK(!guard.guarding());
}


TEST_CASE(melee_fist_needs_four_closed_fingers) {
  CHECK(vrIsFist({ 0.0f, 0.9f, 1.0f, 1.0f, 1.0f }));
  CHECK(vrIsFist({ 1.0f, 0.7f, 0.7f, 0.7f, 0.7f }));
  CHECK(!vrIsFist({ 1.0f, 0.0f, 1.0f, 1.0f, 1.0f }));
  CHECK(!vrIsFist({ 1.0f, 1.0f, 1.0f, 0.3f, 1.0f }));
}


TEST_CASE(melee_fist_strikes_ahead_of_the_grip) {
  VrGameCameraPose hand = northFacing({ 0.0f, 0.0f, 0.0f });
  VrSegment fist = vrBladeInWorld(hand, vrFistBlade());

  checkVector(fist.a, 0.0f, 0.0f, 0.0f);
  CHECK(fist.b.y > 0.05f * M && fist.b.y < 0.15f * M);
}

#include "../vr_blade_physics.h"

TEST_CASE(blade_impact_depends_on_direction_and_contact_speed) {
  auto knife=VrBladeProfile::classify(1,"CombatKnife.nif",1,false,false);
  auto hammer=VrBladeProfile::classify(2,"SuperSledge.nif",20,true,false);
  VrSegment edge={{},{0,M,0}};
  auto strike=[&](VrBladeProfile p,VrVector3 v) {
    return vrBladeImpact(p,edge,v*(M/72),1.f,1.f/72,2,true,false);
  };
  CHECK(strike(knife,{0,2,0}).kind==VrStrike::Thrust);
  CHECK(strike(knife,{3,0,0}).kind==VrStrike::Cut);
  CHECK(!strike(knife,{0,-3,0}).strikes());
  CHECK(!strike(knife,{0,.2f,0}).strikes());
  CHECK(strike(hammer,{6,0,0}).stumble);
  CHECK(!strike(knife,{0,25,0}).strikes());
}
TEST_CASE(blade_pin_follows_anchor_and_releases) {
  VrBladePin pin={{0,1,0},{},.05f*M};
  VrVector3 out;
  CHECK(pin.solve({0,M,0},{{},{0,1.08f*M,0}},out));
  CHECK_NEAR(out.y,-.03f*M,.001f);
  CHECK(!pin.solve({0,M,0},{{},{0,.8f*M,0}},out));
  CHECK(!pin.solve({0,M,0},{{},{M,M,0}},out));
}
TEST_CASE(blade_parry_needs_intersection) {
  VrSegment blade={{-M,0,0},{M,0,0}};
  CHECK(vrBladeParry(blade,{0,.3f*M,0},{0,1,0}));
  CHECK(!vrBladeParry(blade,{0,.3f*M,M},{0,1,0}));
}
TEST_CASE(blade_motion_rejects_tracking_jump_and_follows_body) {
  VrBladeMotion motion;
  bool reset=false;
  auto body=northFacing({});
  motion.follow(body,body,{},false,.014f,reset);
  CHECK(reset);
  auto turn=upPointing({M,M,M});
  auto pose=motion.follow(turn,turn,{},false,.014f,reset);
  CHECK(!reset);
  checkVector(pose.position,M,M,M);
  checkVector(pose.right,1,0,0);
  motion.follow(body,turn,{},false,.014f,reset);
  CHECK(reset);
}

#include "../vr_melee_data.h"

TEST_CASE(melee_tables_skip_malformed_and_ambiguous_meshes) {
  std::istringstream input("M 1 -10 1 2 3 4 5 6\nM 0 0 1 2 3 4 5 6\n"
    "M 1 -5 -1 -2 -3 9 10 11\nF 1 Finger1 0 0 0 1\nF 3 Finger2 0 0 0 1\n"
    "B 00000DAD\nC 05000808 0.9 1 2 3\n");
  VrMeleeData data(input);
  CHECK(!data.match({1,2,3,4,5,6}));
  auto match=data.match({-1,-2,-3,9,10,11.1f});
  CHECK(match && match->sharp && match->grip==-5);
  CHECK(!data.match({1,2,3,4,5,28}));
  CHECK(data.fingers[0].size()==1 && data.fingers[1].empty());
  CHECK(data.gloves.size()==1 && data.gloves[0]==0xdad && data.claws.empty());
}

TEST_CASE(melee_stab_cone_and_surface_angle) {
  auto knife=VrBladeProfile::classify(1,"Knife.nif",1,false,false);
  auto stab=[&](VrVector3 v,VrVector3 n) {
    return vrBladeImpact(knife,{{},{0,M,0}},v*(M/72),1,1.f/72,2,false,false,n);
  };
  CHECK(stab({0,.6f,0},{0,-1,0}).kind==VrStrike::Thrust);
  CHECK(!stab({0,.4f,0},{0,-1,0}).strikes());
  CHECK(!stab({0,2,0},{1,0,0}).strikes());
  CHECK(stab({3,0,0},{-1,0,0}).kind==VrStrike::Cut);
}

TEST_CASE(melee_stab_travel_requires_same_target_and_forward_motion) {
  VrStabTravel t;
  CHECK(!t.advance(11,.012f*M));
  CHECK(!t.advance(12,.012f*M));
  CHECK(!t.advance(12,-.001f*M));
  CHECK(!t.advance(12,.01f*M));
  CHECK(t.advance(12,.012f*M));
}

TEST_CASE(melee_joint_grace_and_release) {
  VrBladePin pin={{0,1,0},{},.05f*M};
  VrVector3 out;
  auto side=segment({.06f*M,0,0},{.06f*M,M,0});
  CHECK(pin.solve({0,M,0},side,out,.1f));
  CHECK(pin.solve({0,M,0},side,out,.1f));
  CHECK(!pin.solve({0,M,0},side,out,.06f));
  CHECK(pin.solve({0,M,0},{{},{0,M,0}},out,.02f));
  CHECK(!pin.solve({0,M,0},{{},{0,.97f*M,0}},out,.01f));
}

TEST_CASE(melee_zone_damage_and_resistance) {
  VrBladeImpact hit;
  hit.kind=VrStrike::Bash;
  hit.impulse=3.2f;
  CHECK(vrLimbResponse(1,hit).stagger);
  CHECK(vrLimbResponse(7,hit).stagger);
  CHECK(!vrLimbResponse(3,hit).stagger);
  CHECK(vrLimbResponse(5,hit).limb>vrLimbResponse(0,hit).limb);
  CHECK(vrLimbResponse(1,hit).health>vrLimbResponse(0,hit).health);
  CHECK(vrLimbResponse(14,hit).health==1.f);
  VrContactResponse response;
  auto correction=[&](){return response.correction({1,0,0},.01f*M,.1f*M).x;};
  float initial=correction();
  CHECK_NEAR(initial,.0098f*M,.001f);
  response.update(7,8,.02f);
  CHECK(correction()<initial*.4f);
  response.update(0,8,.02f);
  CHECK(correction()>initial*.4f);
  CHECK(correction()<initial*.5f);
  CHECK_NEAR(response.correction({1,0,0},.11f*M,.1f*M).x,0,.001f);
}

TEST_CASE(melee_incoming_guard_must_intercept_before_head) {
  VrMeleeDefence p;
  p.tracked=true;
  p.head={0,0,1.7f*M};
  p.right={.25f*M,0,1.15f*M};
  auto edge=[](float y) { return segment({-.4f*M,y*M,1.73f*M},{.4f*M,y*M,1.73f*M}); };
  auto swing=[&]{return vrIncomingSweep(p,edge(.48f),edge(-.23f),.05f);};
  CHECK(swing().valid && swing().part==1 && !swing().blocked);
  p.guard=segment({0,.32f*M,1.5f*M},{0,.32f*M,2*M});
  CHECK(swing().blocked);
  p.guard=segment({0,-.12f*M,1.5f*M},{0,-.12f*M,2*M});
  CHECK(!swing().blocked);
  p.head.z=1.1f*M;
  CHECK(swing().part<0 && swing().dodged);
  p.tracked=false;
  CHECK(!swing().valid);
}

TEST_CASE(melee_contact_needs_normal_speed_and_depth) {
  VrBladeProfile hammer=VrBladeProfile::classify(1,"hammer.nif",6,true,false);
  auto hit=[&](VrVector3 v,float depth) {
    return vrBladeImpact(hammer,{{},{0,M,0}},v*(M/72),1,1.f/72,
      VrSwingConfig{}.contactSpeed,false,false,{-1,0,0},depth);
  };
  CHECK(!hit({1,10,0},2).strikes());
  CHECK(!hit({-8,0,0},2).strikes());
  CHECK(!hit({6,0,0},.49f).strikes());
  CHECK(hit({6,0,0},.5f).strikes());
  CHECK_NEAR(hit({6,7,0},2).speed,6,.001f);
}

TEST_CASE(melee_thrust_only_counts_motion_inside_same_limb) {
  VrSegment bone={{0,0,-M},{0,0,M}};
  auto crossing=[&](float a,float b) {
    return vrBladeCrossing({{a*M,0,0},{b*M,0,0}},bone,.1f*M,{1,0,0});
  };
  auto touch=crossing(-.18f,-.09f);
  CHECK_NEAR(touch.push,.01f*M,.0003f*M);
  VrStabTravel progress;
  CHECK(!progress.advance(1,touch.push,2));
  CHECK(!progress.advance(1,crossing(-.09f,-.078f).push,3));
  CHECK(progress.advance(1,crossing(-.078f,-.065f).push,3));
  CHECK_NEAR(crossing(-.065f,-.12f).push,0,.001f);
  CHECK_NEAR(crossing(-.2f,.2f).depth,.1f*M,.001f);
}

TEST_CASE(melee_stab_and_filter_across_refresh_rates) {
  for (int hz : {60,72,90,120}) {
    VrContactResponse resistance;
    VrStabTravel progress;
    bool entered=false;
    for (int i=0;i<hz/3;++i) {
      resistance.update(8,6,1.f/hz);
      if (entered) continue;
      float a=-.12f+.6f*i/hz;
      auto c=vrBladeCrossing({{a*M,0,0},{(a+.6f/hz)*M,0,0}},{{},{}},.1f*M,{1,0,0});
      entered=progress.advance(1,c.push,1);
      if (entered) CHECK(std::abs((i+1.f)/hz-.04f/.6f)<=1.01f/hz);
    }
    CHECK(entered);
    CHECK_NEAR(resistance.swing,1.f,.0001f);
  }
}

TEST_CASE(melee_wmx_edges_and_short_blades) {
  for (auto path : {"WeaponModsExpanded\\weapons\\1handmelee\\straightrazor\\straightrazor.nif",
                    "SwitchBlade.nif","CombatKnife.nif"}) {
    auto knife=VrBladeProfile::classify(1,path,1,false,false);
    CHECK(knife.edge==VrEdge::Point);
    CHECK(vrBladeImpact(knife,{{},{0,.16f*M,0}},{0,M/72,0},1,1.f/72,5,false,false).kind==VrStrike::Thrust);
  }
  CHECK(VrBladeProfile::classify(2,"machete.nif",2,false,false).edge==VrEdge::Sword);
}

TEST_CASE(melee_limb_strain_and_balance_are_per_target) {
  VrInjuries injuries;
  VrBladeImpact hit;
  hit.kind=VrStrike::Cut;
  hit.impulse=2.5f;
  auto first=injuries.apply(1,10,7,hit,15);
  CHECK(!first.stagger);
  injuries.tick(.35f);
  CHECK_NEAR(injuries.apply(2,20,7,hit,15).limb,first.limb,.001f);
  auto second=injuries.apply(1,10,7,hit,15);
  CHECK(second.limb>first.limb);
  CHECK(second.stagger);
  CHECK(!injuries.apply(1,10,7,hit,15).stagger);
  CHECK_NEAR(injuries.apply(1,10,10,hit,15).limb,first.limb,.001f);
  CHECK_NEAR(injuries.apply(1,11,7,hit,15).limb,first.limb,.001f);
  injuries.tick(7.f);
  CHECK(!injuries.apply(1,10,7,hit,0).stagger);
  CHECK_NEAR(injuries.apply(1,10,7,hit,15).limb,first.limb,.001f);
}

TEST_CASE(melee_contact_resists_and_deflects) {
  auto fist=vrHandImpact(5,false,false,true);
  auto claw=vrHandImpact(5,false,true,false);
  auto motor=vrHandImpact(0,true,false,false);
  CHECK(fist.kind==VrStrike::Bash && fist.impulse>0);
  CHECK(claw.kind==VrStrike::Cut && claw.impulse>0);
  CHECK(motor.kind==VrStrike::Cut && motor.impulse>0 && motor.damage==1.f);
  CHECK(vrHandImpact(3,false,false,true).damage<fist.damage);
  auto down=VrVector3{0,0,-M};
  auto step=vrStrikeDisplacement(down,{0,20,0},false);
  CHECK(step.y>0 && step.z==0);
  CHECK(vrStrikeDisplacement({},down,false).z==0);
  CHECK(vrStrikeDisplacement({M*15,0,0},{},true).x<=.351f*M);
  auto brake=vrContactBrake(fist,down,.2f,true);
  CHECK(brake.z>0 && brake.z<=.14f*M);
  CHECK(vrContactBrake(claw,down,.2f,true).z<brake.z);
  CHECK(vrContactBrake(claw,down,.2f,false).z>vrContactBrake(claw,down,.2f,true).z);
}

TEST_CASE(melee_weapon_clash_resolves_both_moving_edges_before_body) {
  VrSegment from={{-.08f*M,0,0},{-.08f*M,.6f*M,0}};
  VrSegment to={{.07f*M,0,0},{.07f*M,.6f*M,0}};
  VrSegment old={{.04f*M,.3f*M,-.4f*M},{.04f*M,.3f*M,.4f*M}};
  VrSegment guard={{-.04f*M,.3f*M,-.4f*M},{-.04f*M,.3f*M,.4f*M}};
  auto c=vrCrossWeapons(from,to,old,guard,.04f*M,1.f/72);
  CHECK(c.time>0 && c.time<.5f);
  CHECK(c.stop.x<0 && c.direction.x>0);
  CHECK(vrLength(c.stop)<=.161f*M);
  CHECK(vrCrossWeapons(to,to,guard,guard,.04f*M,1.f/72).time>1.f);
  CHECK(vrCrossWeapons(from,to,old,guard,.04f*M,.2f).time>1.f);
  CHECK(vrCrossWeapons(from,to,from,to,.04f*M,1.f/72).time>1.f);
}
