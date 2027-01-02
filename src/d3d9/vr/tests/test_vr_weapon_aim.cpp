#include <algorithm>
#include <cmath>

#include "test.h"

#include "../vr_weapon_aim.h"
#include "../vr_recoil.h"
#include "../vr_sight.h"
#include "../vr_game_settings.h"

using namespace dxvk;

namespace {

  constexpr float Pi = 3.14159265358979f;

  void checkVector(const VrVector3& v, float x, float y, float z) {
    CHECK_NEAR(v.x, x, 1e-4);
    CHECK_NEAR(v.y, y, 1e-4);
    CHECK_NEAR(v.z, z, 1e-4);
  }

  VrGameCameraPose northFacing(const VrVector3& position) {
    VrGameCameraPose pose;
    pose.forward  = { 0.0f, 1.0f, 0.0f };
    pose.up       = { 0.0f, 0.0f, 1.0f };
    pose.right    = { 1.0f, 0.0f, 0.0f };
    pose.position = position;
    return pose;
  }

  VrGameCameraPose eastFacing(const VrVector3& position) {
    VrGameCameraPose pose;
    pose.forward  = { 1.0f, 0.0f, 0.0f };
    pose.up       = { 0.0f, 0.0f, 1.0f };
    pose.right    = { 0.0f, -1.0f, 0.0f };
    pose.position = position;
    return pose;
  }

  VrVector3 apply(const VrGameTransform& t, const VrVector3& v) {
    return t.rotate * v + t.translate;
  }

  // The game's NiMatrix3::MakeXRotation, MakeYRotation and MakeZRotation
  VrGameRotation rotationX(float angle) {
    float c = std::cos(angle), s = std::sin(angle);
    VrGameRotation r;
    r.m[1][1] = c; r.m[1][2] = s;
    r.m[2][1] = -s; r.m[2][2] = c;
    return r;
  }

  VrGameRotation rotationY(float angle) {
    float c = std::cos(angle), s = std::sin(angle);
    VrGameRotation r;
    r.m[0][0] = c; r.m[0][2] = -s;
    r.m[2][0] = s; r.m[2][2] = c;
    return r;
  }

  VrGameRotation rotationZ(float angle) {
    float c = std::cos(angle), s = std::sin(angle);
    VrGameRotation r;
    r.m[0][0] = c; r.m[0][1] = s;
    r.m[1][0] = -s; r.m[1][1] = c;
    return r;
  }

}


TEST_CASE(camera_rotation_maps_local_axes_to_camera_axes) {
  VrGameRotation r = vrCameraRotation(eastFacing({ }));

  // The camera looks along its local +X, up is +Y and right is +Z
  checkVector(r * VrVector3 { 1.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 0.0f);
  checkVector(r * VrVector3 { 0.0f, 1.0f, 0.0f }, 0.0f, 0.0f, 1.0f);
  checkVector(r * VrVector3 { 0.0f, 0.0f, 1.0f }, 0.0f, -1.0f, 0.0f);
}


TEST_CASE(rig_moves_weapon_onto_hand) {
  VrGameCameraPose camera = northFacing({ 0.0f, 0.0f, 120.0f });
  VrGameCameraPose hand   = northFacing({ 15.0f, 30.0f, 90.0f });
  VrVector3 weapon = { 8.0f, 20.0f, 110.0f };

  VrGameTransform rig = vrComputeRigToHand(camera, weapon, hand);
  checkVector(apply(rig, weapon), 15.0f, 30.0f, 90.0f);
}


TEST_CASE(rig_turns_with_hand_relative_to_camera) {
  // The game holds the weapon pointing north; the hand points east
  VrGameCameraPose camera = northFacing({ });
  VrGameCameraPose hand   = eastFacing({ 50.0f, 0.0f, 0.0f });
  VrVector3 weapon = { 0.0f, 10.0f, 0.0f };

  VrGameTransform rig = vrComputeRigToHand(camera, weapon, hand);

  // The barrel, along the camera's forward, now points east
  checkVector(rig.rotate * VrVector3 { 0.0f, 1.0f, 0.0f }, 1.0f, 0.0f, 0.0f);
  checkVector(apply(rig, weapon), 50.0f, 0.0f, 0.0f);

  // A muzzle further along the barrel stays in front of the hand
  checkVector(apply(rig, VrVector3 { 0.0f, 30.0f, 0.0f }), 70.0f, 0.0f, 0.0f);
}


TEST_CASE(rig_holding_weapon_undoes_its_animation) {
  VrGameCameraPose camera = northFacing({ });
  VrGameCameraPose hand   = eastFacing({ 50.0f, 0.0f, 0.0f });
  VrVector3 weapon = { 0.0f, 10.0f, 0.0f };

  // Held as the game first animated it: the same as following the camera
  VrGameRotation idle = rotationZ(0.3f);
  VrGameRotation held = vrComputeHeldRotation(camera, idle);
  VrGameTransform follow = vrComputeRigToHand(camera, weapon, hand);
  VrGameTransform hold   = vrComputeRigHoldingWeapon(idle, weapon, held, hand);

  for (uint32_t i = 0; i < 3; i++) {
    for (uint32_t j = 0; j < 3; j++)
      CHECK_NEAR(hold.rotate.m[i][j], follow.rotate.m[i][j], 1e-5);
  }

  checkVector(apply(hold, weapon), 50.0f, 0.0f, 0.0f);

  // The game raises the weapon to block: it stays as it was in the hand
  VrGameRotation raised = rotationX(0.8f) * idle;
  hold = vrComputeRigHoldingWeapon(raised, weapon, held, hand);
  VrGameRotation drawn = hold.rotate * raised;
  VrGameRotation expected = follow.rotate * idle;

  for (uint32_t i = 0; i < 3; i++) {
    for (uint32_t j = 0; j < 3; j++)
      CHECK_NEAR(drawn.m[i][j], expected.m[i][j], 1e-5);
  }

  checkVector(apply(hold, weapon), 50.0f, 0.0f, 0.0f);
}


TEST_CASE(rotation_angle_between_rotations) {
  CHECK_NEAR(vrRotationAngle(rotationZ(0.3f), rotationZ(0.3f)), 0.0f, 1e-3);
  CHECK_NEAR(vrRotationAngle(rotationZ(0.3f), rotationZ(0.8f)), 0.5f, 1e-4);
  CHECK_NEAR(vrRotationAngle(rotationX(0.2f) * rotationZ(0.3f), rotationZ(0.3f)), 0.2f, 1e-4);
  CHECK_NEAR(vrRotationAngle({ }, rotationY(Pi)), Pi, 1e-3);
}


TEST_CASE(held_rotation_waits_for_the_game_to_settle) {
  constexpr float Frame = 1.0f / 72.0f;
  VrHeldRotationSettle settle;

  // The game blends the weapon from the Pip-Boy pose to its idle pose
  float angle = 1.2f;

  while (angle > 0.0f) {
    CHECK(!settle.update(rotationZ(angle), Frame));
    angle -= 0.03f;
  }

  CHECK(!settle.settled());

  // Idle, with a slow sway well within the tolerance
  bool took = false;
  float time = 0.0f;

  for (uint32_t i = 0; i < 30 && !took; i++) {
    took = settle.update(rotationX(0.001f * float(i)), Frame);
    time += Frame;
  }

  CHECK(took);
  CHECK(settle.settled());
  CHECK(!settle.timedOut());
  CHECK(time >= VrHeldRotationSettle::SettleTime);
  CHECK(vrRotationAngle(settle.rotation(), { }) < VrHeldRotationSettle::Tolerance);

  // Taken once: blocking afterwards does not change it
  VrGameRotation taken = settle.rotation();
  CHECK(!settle.update(rotationX(0.8f), Frame));
  CHECK_NEAR(vrRotationAngle(settle.rotation(), taken), 0.0f, 1e-3);

  // A new weapon waits again
  settle.reset();
  CHECK(!settle.settled());
  CHECK(!settle.update(rotationZ(0.5f), Frame));
}


TEST_CASE(held_rotation_is_taken_if_the_game_keeps_animating) {
  constexpr float Frame = 1.0f / 72.0f;
  VrHeldRotationSettle settle;

  float angle = 0.0f;
  float time  = 0.0f;

  while (!settle.update(rotationZ(angle), Frame)) {
    angle += 0.1f;
    time  += Frame;
    CHECK(time < VrHeldRotationSettle::MaxWait + Frame);
  }

  CHECK(settle.timedOut());
  CHECK_NEAR(vrRotationAngle(settle.rotation(), rotationZ(angle)), 0.0f, 1e-3);
}


TEST_CASE(draw_settle_hides_a_hand_blended_away_from_the_weapon) {
  constexpr float Frame = 1.0f / 72.0f;
  VrDrawSettle settle;

  // The game blends the hand from 60 cm away to its place on the weapon
  float distance = 0.6f;
  float blended  = 0.0f;

  while (distance > 0.05f) {
    CHECK(!settle.update({ distance, 0.0f, 0.0f }, Frame));
    CHECK(settle.away() == (distance > VrDrawSettle::NearHand));
    distance -= 0.03f;
    blended  += Frame;
  }

  CHECK(!settle.settled());
  CHECK_NEAR(settle.farthest(), 0.6f, 1e-5);

  // Idle: steady, so it settles and shows
  bool took = false;
  float time = 0.0f;

  for (uint32_t i = 0; i < 30 && !took; i++) {
    took = settle.update({ 0.05f + 0.0001f * float(i), 0.0f, 0.0f }, Frame);
    time += Frame;
  }

  CHECK(took);
  CHECK(!settle.away());
  CHECK(time >= VrDrawSettle::SettleTime);
  CHECK(settle.awayTime() > 0.0f);
  CHECK(settle.awayTime() < blended);

  // Settled once: a reload moving the hand later does not hide it
  CHECK(!settle.update({ 0.5f, 0.0f, 0.0f }, Frame));
  CHECK(!settle.away());

  // A new weapon waits again
  settle.reset();
  CHECK(!settle.update({ 0.5f, 0.0f, 0.0f }, Frame));
  CHECK(settle.away());
}


TEST_CASE(draw_settle_keeps_a_hand_on_the_weapon_shown) {
  constexpr float Frame = 1.0f / 72.0f;
  VrDrawSettle settle;

  // A hand that stays near the weapon node never shows away
  for (uint32_t i = 0; i < 5; i++) {
    settle.update({ 0.03f * float(i % 2), 0.0f, 0.0f }, Frame);
    CHECK(!settle.away());
  }

  // A hand the game keeps moving far away is shown after the longest wait
  settle.reset();
  float time = 0.0f;
  float x = 0.2f;

  while (!settle.update({ x, 0.0f, 0.0f }, Frame)) {
    x    += 0.02f;
    time += Frame;
    CHECK(time < VrDrawSettle::MaxWait + Frame);
  }

  CHECK(!settle.away());
  CHECK(settle.timedOut());
}


TEST_CASE(draw_settle_waits_for_a_hand_held_still_far_away) {
  constexpr float Frame = 1.0f / 72.0f;
  VrDrawSettle settle;

  // The game holds the hand still 1.65 m from the weapon node, then
  // blends it in: steady that far is not settled
  float time = 0.0f;

  for (uint32_t i = 0; i < 30; i++) {
    CHECK(!settle.update({ 1.65f, 0.0f, 0.0f }, Frame));
    CHECK(settle.away());
    time += Frame;
  }

  float distance = 1.65f;

  while (distance > 0.1f) {
    distance = std::max(distance - 0.1f, 0.1f);
    CHECK(!settle.update({ distance, 0.0f, 0.0f }, Frame));
    time += Frame;
  }

  bool took = false;

  for (uint32_t i = 0; i < 30 && !took; i++) {
    took = settle.update({ 0.12f, 0.0f, 0.0f }, Frame);
    time += Frame;
  }

  CHECK(took);
  CHECK(!settle.timedOut());
  CHECK(!settle.away());
  CHECK(time < VrDrawSettle::MaxWait);

  // The trace starts at the far hand
  CHECK(settle.traceCount() > 1);
  CHECK_NEAR(settle.trace()[0], 1.65f, 1e-5);
}


TEST_CASE(rotation_between_turns_one_direction_onto_another) {
  const VrVector3 directions[] = {
    { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 0.3f, -0.2f, 0.9f },
    { 0.0f, -2.0f, 0.0f }, { -1.0f, 0.0f, 0.0f },
  };

  for (const VrVector3& from : directions) {
    for (const VrVector3& to : directions) {
      VrGameRotation r = vrComputeRotationBetween(from, to);
      VrVector3 turned = r * (from * (1.0f / vrLength(from)));
      VrVector3 target = to * (1.0f / vrLength(to));

      CHECK_NEAR(turned.x, target.x, 1e-4);
      CHECK_NEAR(turned.y, target.y, 1e-4);
      CHECK_NEAR(turned.z, target.z, 1e-4);

      // A rotation: orthonormal, no mirror
      CHECK_NEAR(vrRotationAngle(r * vrTranspose(r), { }), 0.0f, 1e-2);
    }
  }

  // The smallest one: a quarter turn stays a quarter turn
  CHECK_NEAR(vrRotationAngle(vrComputeRotationBetween({ 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }), { }), Pi / 2.0f, 1e-4);

  // The axis the two share is left alone
  VrVector3 z = vrComputeRotationBetween({ 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }) * VrVector3 { 0.0f, 0.0f, 1.0f };
  CHECK_NEAR(z.z, 1.0f, 1e-5);
}


TEST_CASE(turn_transform_keeps_its_pivot) {
  // A lighter lying along x in the hand, turned to stand along y about its
  // centre
  VrGameTransform lighter;
  lighter.rotate    = rotationZ(-Pi / 2.0f);
  lighter.translate = { 2.0f, 3.0f, 0.0f };

  VrVector3 pivot = { 4.0f, 3.0f, 0.0f };
  VrVector3 axis  = lighter.rotate * VrVector3 { 0.0f, 1.0f, 0.0f };
  VrGameTransform upright = vrTurnTransform(lighter, pivot, axis, { 0.0f, 1.0f, 0.0f });

  VrVector3 up = upright.rotate * VrVector3 { 0.0f, 1.0f, 0.0f };
  CHECK_NEAR(up.x, 0.0f, 1e-5);
  CHECK_NEAR(up.y, 1.0f, 1e-5);

  // The pivot, a point of the lighter, stays where it was
  VrVector3 local = vrTranspose(lighter.rotate) * (pivot - lighter.translate);
  VrVector3 moved = upright.rotate * local + upright.translate;
  CHECK_NEAR(moved.x, pivot.x, 1e-4);
  CHECK_NEAR(moved.y, pivot.y, 1e-4);
  CHECK_NEAR(moved.z, pivot.z, 1e-4);
}


TEST_CASE(aim_angles_follow_game_convention) {
  VrHeadAngles north = vrComputeAimAngles({ 0.0f, 2.0f, 0.0f });
  CHECK_NEAR(north.yaw, 0.0f, 1e-5);
  CHECK_NEAR(north.pitch, 0.0f, 1e-5);

  VrHeadAngles east = vrComputeAimAngles({ 1.0f, 0.0f, 0.0f });
  CHECK_NEAR(east.yaw, Pi / 2.0f, 1e-5);

  VrHeadAngles west = vrComputeAimAngles({ -1.0f, 0.0f, 0.0f });
  CHECK_NEAR(west.yaw, 3.0f * Pi / 2.0f, 1e-5);

  // Positive pitch looks down
  VrHeadAngles down = vrComputeAimAngles({ 0.0f, 1.0f, -1.0f });
  CHECK_NEAR(down.pitch, Pi / 4.0f, 1e-5);
}


TEST_CASE(two_handed_pose_turns_towards_the_supporting_hand) {
  VrGameCameraPose hand = northFacing({ 5.0f, 6.0f, 7.0f });

  VrGameCameraPose turned = vrComputeTwoHandedPose(hand, { 0.0f, 20.0f, 0.0f }, { 30.0f, 0.0f, 0.0f });
  checkVector(turned.forward, 1.0f, 0.0f, 0.0f);
  checkVector(turned.up, 0.0f, 0.0f, 1.0f);
  checkVector(turned.right, 0.0f, -1.0f, 0.0f);
  checkVector(turned.position, 5.0f, 6.0f, 7.0f);

  float h = std::sqrt(0.5f);
  VrGameCameraPose raised = vrComputeTwoHandedPose(hand, { 0.0f, 20.0f, 0.0f }, { 0.0f, 10.0f, 10.0f });
  checkVector(raised.forward, 0.0f, h, h);
  checkVector(raised.up, 0.0f, -h, h);
  checkVector(raised.right, 1.0f, 0.0f, 0.0f);
}


TEST_CASE(two_handed_pose_keeps_the_hand_when_aligned) {
  VrGameCameraPose hand = northFacing({ 0.0f, 0.0f, 0.0f });

  VrGameCameraPose same = vrComputeTwoHandedPose(hand, { 0.0f, 20.0f, -5.0f }, { 0.0f, 40.0f, -10.0f });
  checkVector(same.forward, 0.0f, 1.0f, 0.0f);
  checkVector(same.up, 0.0f, 0.0f, 1.0f);

  VrGameCameraPose none = vrComputeTwoHandedPose(hand, { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f });
  checkVector(none.forward, 0.0f, 1.0f, 0.0f);
}


TEST_CASE(held_transform_follows_its_controller) {
  // Half a turn around the controller's forward axis, held 10 units in
  // front of it and 2 units to its right
  VrGameTransform local;
  local.rotate.m[1][1] = -1.0f;
  local.rotate.m[2][2] = -1.0f;
  local.translate = { 10.0f, 0.0f, 2.0f };

  VrGameTransform held = vrComputeHeldTransform(eastFacing({ 1.0f, 2.0f, 3.0f }), local);

  // Facing east, right is south: the held up axis points down
  checkVector(held.translate, 11.0f, 0.0f, 3.0f);
  checkVector(held.rotate * VrVector3 { 1.0f, 0.0f, 0.0f }, 1.0f, 0.0f, 0.0f);
  checkVector(held.rotate * VrVector3 { 0.0f, 1.0f, 0.0f }, 0.0f, 0.0f, -1.0f);
  checkVector(held.rotate * VrVector3 { 0.0f, 0.0f, 1.0f }, 0.0f, 1.0f, 0.0f);
}


TEST_CASE(forearm_point_follows_the_hand) {
  VrGameTransform hand;
  hand.translate = { 1.0f, 2.0f, 3.0f };

  VrGameRotation identity;
  checkVector(vrComputeForearmPoint(hand, identity, identity,
    { 18.0f, 0.0f, 0.0f }, { 9.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }), -8.0f, 3.0f, 3.0f);

  // Whatever the rotations, the hand bone's own position lands on the hand
  hand.rotate = vrCameraRotation(eastFacing({ }));

  VrGameRotation wrist;
  wrist.m[0][0] = 0.0f; wrist.m[0][1] = -1.0f;
  wrist.m[1][0] = 1.0f; wrist.m[1][1] =  0.0f;

  VrGameRotation twist;
  twist.m[1][1] = 0.0f; twist.m[1][2] = -1.0f;
  twist.m[2][1] = 1.0f; twist.m[2][2] =  0.0f;

  VrVector3 wristOffset = { 18.0f, 1.0f, 0.0f };
  VrVector3 twistOffset = {  9.0f, 0.0f, 0.0f };

  // twistOffset + twist * point == wristOffset
  VrVector3 point = vrTranspose(twist) * (wristOffset - twistOffset);
  checkVector(vrComputeForearmPoint(hand, wrist, twist, wristOffset, twistOffset, point), 1.0f, 2.0f, 3.0f);
}


TEST_CASE(inverse_undoes_a_transform) {
  VrGameTransform t;
  t.rotate    = vrCameraRotation(eastFacing({ }));
  t.translate = { 3.0f, -4.0f, 5.0f };

  VrVector3 v = { 1.0f, 2.0f, 3.0f };
  VrVector3 back = apply(vrInverse(t), apply(t, v));
  checkVector(back, 1.0f, 2.0f, 3.0f);
}


TEST_CASE(mirrored_hand_pose_is_a_reflection_across_the_controller) {
  // A left hand a little forward and to the right of its controller, turned
  // about the controller's forward axis
  VrGameTransform left;
  left.rotate    = {{ { 1.0f, 0.0f,  0.0f },
                      { 0.0f, 0.0f, -1.0f },
                      { 0.0f, 1.0f,  0.0f } }};
  left.translate = { 2.0f, -1.0f, 3.0f };

  VrGameTransform right = vrMirrorHandPose(left);
  checkVector(right.translate, 2.0f, -1.0f, -3.0f);

  // Each bone axis is reflected across the controller's forward-up plane,
  // then the bone's own z axis is flipped
  for (uint32_t i = 0; i < 3; i++) {
    for (uint32_t j = 0; j < 3; j++) {
      float sign = ((i == 2) != (j == 2)) ? -1.0f : 1.0f;
      CHECK_NEAR(right.rotate.m[i][j], sign * left.rotate.m[i][j], 1e-6);
    }
  }

  // Mirroring twice gives the pose back, and the result is a rotation
  VrGameTransform back = vrMirrorHandPose(right);
  checkVector(back.translate, 2.0f, -1.0f, 3.0f);
  checkVector(right.rotate * VrVector3 { 0.0f, 0.0f, 1.0f },
    0.0f, 1.0f, 0.0f);
}


TEST_CASE(barrel_direction_gives_the_node_heading_and_pitch) {
  // The game's FromEulerAnglesZXY, whose inverse it uses to fire from a
  // third-person weapon's projectile node
  float heading = 0.7f;
  float pitch   = -0.3f;

  for (float roll : { 0.0f, 1.2f, -2.5f }) {
    VrGameRotation node = rotationZ(heading) * rotationX(pitch) * rotationY(roll);
    VrHeadAngles angles = vrComputeAimAngles(vrComputeBarrelDirection(node));
    CHECK_NEAR(angles.yaw, heading, 1e-4);
    CHECK_NEAR(angles.pitch, pitch, 1e-4);
  }
}


TEST_CASE(quaternions_follow_the_game_convention) {
  // A quarter turn about Z, as NiQuaternion::ToRotation builds it: x goes to y
  VrQuaternion quarter = vrQuaternionFromAxisAngle({ 0.0f, 0.0f, 1.0f }, Pi / 2.0f);
  VrGameRotation r = vrGameRotationFromQuaternion(quarter);

  checkVector(r * VrVector3 { 1.0f, 0.0f, 0.0f }, 0.0f, 1.0f, 0.0f);
  checkVector(r * VrVector3 { 0.3f, -0.2f, 0.5f },
    vrRotate(quarter, { 0.3f, -0.2f, 0.5f }).x,
    vrRotate(quarter, { 0.3f, -0.2f, 0.5f }).y,
    vrRotate(quarter, { 0.3f, -0.2f, 0.5f }).z);
}


TEST_CASE(quaternions_round_trip_game_rotations) {
  const VrGameRotation rotations[] = {
    VrGameRotation(),
    rotationX(0.7f) * rotationY(-1.2f),
    rotationZ(Pi) * rotationX(0.1f),
    rotationY(Pi * 0.9f) * rotationZ(2.5f) * rotationX(-2.0f),
  };

  for (const VrGameRotation& r : rotations) {
    VrGameRotation back = vrGameRotationFromQuaternion(vrQuaternionFromGameRotation(r));

    for (uint32_t i = 0; i < 3; i++) {
      for (uint32_t j = 0; j < 3; j++)
        CHECK_NEAR(back.m[i][j], r.m[i][j], 1e-4);
    }
  }
}

TEST_CASE(recoil_filters_non_guns_and_resets_on_switch) {
  VrRecoil r;
  int gun, other;
  for (int type = 0; type <= 13; ++type) {
    r.fire(&gun, {type, false, 1, 4, 25, 0, 0, 0, 0}, false);
    auto pulse = r.step(&gun, 1.f/72);
    CHECK((pulse.right > 0) == (type >= 3 && type <= 9));
    CHECK(pulse.left == 0);
    CHECK(r.step(&other, 1.f/72).right == 0);
    CHECK(!r.active(&gun));
  }
}

TEST_CASE(recoil_bracing_and_weapon_intensity) {
  VrRecoil a, b, c;
  VrShotData rifle {5, false, 1, 20, 110, 0, .85f, 1, .2f};
  VrShotData light {3, false, 1, 3, 10, 0, .1f, 0, .02f};
  a.fire(&rifle, rifle, false);
  b.fire(&rifle, rifle, true);
  c.fire(&light, light, false);
  auto p = a.step(&rifle, .03f);
  auto q = b.step(&rifle, .03f);
  auto s = c.step(&light, .03f);
  CHECK(p.right > s.right && p.ns > s.ns && p.right <= 1);
  CHECK(q.left > 0 && q.left < q.right && p.left == 0);
  CHECK(b.pitch.x < a.pitch.x && b.back.x < a.back.x);
  CHECK(a.step(&rifle, .01f).right == 0);
}

TEST_CASE(recoil_one_impulse_per_shell) {
  VrRecoil a,b;
  VrShotData shell {5, false, 7, 8, 70, 0, 0, .8f, .1f};
  for (int i=0; i<7; ++i) a.fire(&shell, shell, true);
  b.fire(&shell, shell, true);
  a.step(&shell, .025f);
  b.step(&shell, .025f);
  CHECK_NEAR(a.pitch.x,b.pitch.x,1e-6f);
  CHECK_NEAR(a.back.x,b.back.x,1e-6f);
  a.fire(&shell, shell, true);
  CHECK(a.step(&shell,.01f).right > 0);
}

TEST_CASE(recoil_stereo_pose_and_frame_rate_independence) {
  VrShotData d {5, false, 1, 9, 60, 0, 0, .5f, .2f};
  VrRecoil a,b;
  a.fire(&d,d,true);
  b.fire(&d,d,true);
  for(int i=0;i<4;i++) a.step(&d,1.f/72);
  for(int i=0;i<5;i++) b.step(&d,1.f/90);
  CHECK_NEAR(a.pitch.x,b.pitch.x,1e-6f);
  auto first = northFacing({});
  auto second = first;
  a.apply(first);
  a.apply(second);
  CHECK(first.forward.z > 0 && first.position.y < 0);
  CHECK_NEAR(vrLength(first.forward-second.forward),0.f,1e-6f);
  CHECK_NEAR(vrDot(first.forward, first.up),0.f,1e-6f);
  CHECK_NEAR(vrLength(first.right),1.f,1e-6f);
}

TEST_CASE(recoil_climbs_through_multiple_turns_and_settles_after_release) {
  VrRecoil a;
  VrShotData d {6,true,1,1,180,30,1,1,.4f};
  float previous=0;
  for(int i=0;i<360;i++) {
    if (i%2 == 0) a.fire(&d,d,false);
    auto p = a.step(&d,1.f/72);
    CHECK((p.right>0)==(i%2 == 0));
    CHECK(p.ns <= 22000000);
    CHECK(a.pitch.x>previous && a.back.x <= .065f);
    previous=a.pitch.x;
  }
  CHECK(previous>4*Pi);
  for(int i=0;i<144;i++) a.step(&d,1.f/72);
  CHECK(!a.active(&d));
}

TEST_CASE(scoped_travel_preserves_special_and_longer_projectiles) {
  CHECK_NEAR(vrScopedTravel(4000.f,1,1),300.f*VrGameUnitsPerMetre,1e-4);
  CHECK(vrScopedTravel(4000.f,1,0)>4000.f);
  CHECK(vrScopedTravel(0,1,0)==0);
  CHECK(vrScopedTravel(-1,1,0)==-1);
  CHECK(vrScopedTravel(40000,1,0)==40000);
  for(unsigned flag : {2u,4u,1024u}) CHECK(vrScopedTravel(3000,1,flag)==3000);
  for(unsigned kind : {2u,4u,8u,16u}) CHECK(vrScopedTravel(3000,kind,0)==3000);
}

TEST_CASE(recoil_gra_rifle_has_visible_first_frame_and_recovery) {
  VrShotData rifle {5,false,1,20,110,1,1,1,.4f};
  VrRecoil r;
  r.fire(&rifle,rifle,true);
  r.step(&rifle,1.f/72);
  CHECK(r.pitch.x > 1.f*Pi/180.f);
  CHECK(r.back.x > .01f);
  for(int i=1;i<5;i++) r.step(&rifle,1.f/72);
  CHECK(r.pitch.x > 3.f*Pi/180.f);
  CHECK(r.back.x > .015f);
  for(int i=0;i<144;i++) r.step(&rifle,1.f/72);
  CHECK(!r.active(&rifle));
}

TEST_CASE(scope_flight_uses_world_origin_and_reticle_axes) {
  auto pose=northFacing({200,-300,400});
  checkVector(vrShotInScope(pose,pose.position),0,0,0);
  auto point=pose.position+VrVector3{1,100,-2}*VrGameUnitsPerMetre;
  checkVector(vrShotInScope(pose,point),1,-2,100);
  pose.right={0,0,1};
  pose.up={-1,0,0};
  checkVector(vrShotInScope(pose,point),-2,-1,100);
}

TEST_CASE(scope_flight_handles_pitched_reticle) {
  VrGameCameraPose pose={{0,.8f,.6f},{0,-.6f,.8f},{1,0,0},{-30,10,50}};
  auto point=pose.position+pose.forward*(50*VrGameUnitsPerMetre);
  checkVector(vrShotInScope(pose,point),0,0,50);
}

TEST_CASE(scope_trigger_consumes_the_visible_frame_once_even_on_quick_taps) {
  VrSightHistory h;
  int gun=0;
  auto seen=northFacing({101,200,30});
  h.displayed={&gun,seen};
  h.input(true,true,1.f/72);
  auto later=seen;
  later.forward={.6f,.8f,0};
  later.position.x+=1.f;
  h.displayed={&gun,later};
  h.input(true,false,1.f/72);
  VrGameCameraPose chosen;
  bool latched=false;
  CHECK(h.take(&gun,later.position,true,chosen,latched));
  CHECK(latched);
  checkVector(chosen.forward,0,1,0);
  checkVector(chosen.position,101,200,30);
  CHECK(h.take(&gun,later.position,true,chosen,latched));
  CHECK(!latched);
  checkVector(chosen.forward,.6f,.8f,0);
}

TEST_CASE(scope_trigger_rejects_warps_menus_age_and_other_weapons) {
  int gun=0,other=0;
  VrGameCameraPose chosen;
  bool latched=false;
  VrSightHistory h;
  h.displayed={&gun,northFacing({})};
  h.input(true,true,.01f);
  CHECK(!h.take(&other,{},true,chosen,latched));
  CHECK(!h.take(&gun,{50,0,0},true,chosen,latched));
  h.input(true,false,.01f);
  h.input(true,true,.01f);
  h.displayed={};
  h.input(true,true,.07f);
  h.input(true,true,.07f);
  CHECK(!h.take(&gun,{},true,chosen,latched));
  h.displayed={&gun,northFacing({})};
  h.input(false,false,.01f);
  CHECK(!h.take(&gun,{},true,chosen,latched));
}

TEST_CASE(scope_flight_corrects_off_axis_motion_and_preserves_speed) {
  VrVector3 movement={-2,50,3};
  float speed=vrLength(movement);
  CHECK(vrAlignFlight(movement,{0,1,0},0,false,false));
  checkVector(movement,0,speed,0);
  for (auto distance:{2.f,50.f,300.f}) {
    auto scope=northFacing({5521,886,10});
    auto p=scope.position+movement*(distance*VrGameUnitsPerMetre/speed);
    auto hit=vrShotInScope(scope,p);
    CHECK_NEAR(hit.x,0.f,.001f);
    CHECK_NEAR(hit.y,0.f,.001f);
    CHECK_NEAR(hit.z,distance,.001f);
  }
  CHECK(!vrAlignFlight(movement,{0,1,0},1,false,false));
  CHECK(!vrAlignFlight(movement,{0,1,0},0,true,false));
  CHECK(!vrAlignFlight(movement,{0,1,0},0,false,true));
  CHECK(!vrAlignFlight(movement,{0,-1,0},0,false,false));
  CHECK(!vrAlignFlight(movement,{0,NAN,0},0,false,false));
  movement={};
  CHECK(!vrAlignFlight(movement,{0,1,0},0,false,false));
  CHECK(!vrPrecisionShot(5,7));
  CHECK(!vrPrecisionShot(9,1));
  CHECK(!vrPrecisionShot(10,1));
  CHECK(vrPrecisionShot(5,1));
}

TEST_CASE(iron_sight_converges_only_on_the_authored_axis) {
  VrIronSight sight;
  int gun=0;
  VrVector3 muzzle={0,70,0};
  CHECK(sight.set(&gun,{0,0,3.5f},{0,1,0},muzzle,{0,1,0}));
  checkVector(sight.offset,0,0,3.5f);
  for (float distance : {100.f,500.f,5500.f}) {
    auto aim=sight.converge(distance);
    CHECK_NEAR(aim.z*distance/aim.y,3.5f,.0001f);
  }
  CHECK(sight.converge(0).z<.09f);
  CHECK(!sight.set(&gun,{0,0,30},{0,1,0},muzzle,{0,1,0}));
  CHECK(!sight.set(&gun,{0,0,3},{1,0,0},muzzle,{0,1,0}));
  CHECK(!sight.set(&gun,{0,0,3},{0,NAN,0},muzzle,{0,1,0}));
  CHECK(!sight.weapon);
}

TEST_CASE(long_gun_triples_only_the_prior_support_gap) {
  for (int type=3;type<=9;++type) {
    VrShotData d{type,false,1,10,40,0,.4f,.3f,.1f};
    VrRecoil a,b;
    a.fire(&d,d,false);
    b.fire(&d,d,true);
    float pitchRatio=type>=5 ? 1.f+3.f*(1.f/.68f-1.f) : 1.f/.72f;
    float backRatio=type>=5 ? 1.f+3.f*(1.f/.84f-1.f) : 1.f/.84f;
    CHECK_NEAR(a.pitch.v,b.pitch.v*pitchRatio,.00001f);
    CHECK_NEAR(a.yaw.v,b.yaw.v*pitchRatio,.00001f);
    CHECK_NEAR(a.back.v,b.back.v*backRatio,.00001f);
    a.step(&d,1.f/72);
    auto model=northFacing({});
    a.apply(model);
    CHECK(model.position.y<0);
    if(type>=5) CHECK(model.position.z>0);
  }
}

TEST_CASE(shot_effect_distances_scale_positive_finite_values_only) {
  CHECK(VrGameSettings::shotDistance(1500.f)==6000.f);
  CHECK(VrGameSettings::shotDistance(-1.f)==-1.f);
  CHECK(VrGameSettings::shotDistance(0.f)==0.f);
  CHECK(std::isnan(VrGameSettings::shotDistance(NAN)));
}

TEST_CASE(only_a_scoped_single_bullet_suppresses_spread) {
  for (int type=0;type<=13;++type) {
    CHECK(!vrScopedPrecision(false,type,1));
    CHECK(!vrScopedPrecision(true,type,8));
    CHECK(vrScopedPrecision(true,type,1)==(type>=3 && type<=8));
  }
}

TEST_CASE(scope_snapshot_survives_transient_animation_only_once) {
  VrSightHistory h;
  int gun=0;
  auto seen=northFacing({101,200,30});
  h.displayed={&gun,seen};
  h.input(true,true,1.f/72);
  VrGameCameraPose chosen;
  bool latched=false;
  CHECK(h.take(&gun,seen.position,true,chosen,latched,false));
  CHECK(latched);
  CHECK(!h.take(&gun,seen.position,true,chosen,latched,false));
  h.input(true,false,.01f);
  h.input(true,true,.01f);
  h.input(true,true,.2f);
  CHECK(!h.take(&gun,seen.position,true,chosen,latched));
}

TEST_CASE(physical_bullets_exclude_already_simulated_and_special_ammo) {
  VrBulletFlight f;
  for (unsigned type:{0u,2u,4u,7u,9u,11u})
    CHECK(!f.begin(type,1,1,1,1,0,50000,1));
  for (unsigned flag:{2u,4u,16u,64u,1024u})
    CHECK(!f.begin(5,1,1,1|flag,1,0,50000,1));
  CHECK(!f.begin(5,1,1,0,1,0,50000,1));
  CHECK(!f.begin(5,1,1,1,0,0,50000,1));
  CHECK(!f.begin(5,1,1,1,1,.1f,50000,1));
  CHECK(!f.begin(5,1,1,1,1,0,NAN,1));
  CHECK(!f.begin(5,8,1,1,1,0,50000,1));
  CHECK(!f.begin(5,1,4,1,1,0,50000,1));
  CHECK(f.begin(5,1,1,1,1,0,50000,1));
}

TEST_CASE(bullet_drag_uses_travel_and_yields_to_external_speed_edits) {
  VrBulletFlight a,b;
  CHECK(a.begin(6,1,1,1,1,0,40000,1));
  b=a;
  float v=a.initial,w=b.initial;
  for (int i=0;i<300;++i) CHECK(a.advance(i*VrGameUnitsPerMetre,v));
  CHECK(b.advance(299.f*VrGameUnitsPerMetre,w));
  CHECK_NEAR(v,w,1e-6f);
  CHECK(v<a.initial);
  CHECK(!a.advance(-1,v));
  v=.21f;
  CHECK(!a.advance(300.f*VrGameUnitsPerMetre,v));
  CHECK(v==.21f);
}

TEST_CASE(recoil_automatic_ramp_is_per_shot_and_resets_after_pause) {
  VrShotData d{6,true,1,8,24,12,0,.4f,.02f};
  VrRecoil a,b;
  for(int j=0;j<7;j++) {
    a.fire(&d,d,true);
    b.fire(&d,d,true);
    if (!j) CHECK(a.burst==0);
    for(int i=0;i<6;i++) a.step(&d,1.f/72);
    for(int i=0;i<10;i++) b.step(&d,1.f/120);
    CHECK_NEAR(a.burst,b.burst,1e-5f);
  }
  CHECK(a.burst>.95f);
  for(int i=0;i<48;i++) a.step(&d,1.f/72);
  a.fire(&d,d,true);
  CHECK(a.burst==0);
}

TEST_CASE(automatic_second_round_tracks_elevated_scope_and_iron_sights) {
  VrShotData d{6,true,1,5,36,6,.5f,.5f,.1f};
  for (int hz : {72,90,120}) {
    VrRecoil r;
    VrSightHistory h;
    auto rest=northFacing({});
    h.displayed={&d,rest};
    h.input(true,true,1.f/hz);
    VrGameCameraPose shot;
    bool latched=false;
    CHECK(h.take(&d,{},true,shot,latched));
    CHECK(latched && shot.forward.z==0);
    r.fire(&d,d,true);
    auto displayed=rest;
    for (int i=0;i<hz/6;i++) {
      r.step(&d,1.f/hz);
      displayed=rest;
      r.apply(displayed);
      h.input(true,true,1.f/hz);
      h.displayed={&d,displayed};
    }
    CHECK(h.take(&d,displayed.position,true,shot,latched));
    CHECK(!latched);
    CHECK(shot.forward.z>std::sin(Pi/180.f));
    CHECK_NEAR(vrComputeAimAngles(shot.forward).pitch,-r.pitch.x,1.e-5f);
    VrIronSight iron;
    CHECK(iron.set(&d,displayed.position-displayed.forward*20.f,
                   displayed.forward,displayed.position,displayed.forward));
    CHECK_NEAR(vrLength(iron.converge(3000.f)-shot.forward),0.f,.00001f);
    for (int i=0;i<2*hz;++i) r.step(&d,1.f/hz);
    CHECK(!r.active(&d));
  }
}

TEST_CASE(held_fire_keeps_barrel_and_shot_aligned_without_leveling) {
  VrShotData d{5,true,1,8,40,5,.3f,.3f,.1f};
  for(int hz:{72,90,120}) {
    VrRecoil r;
    float last=0;
    for(int i=0;i<hz*5;i++) {
      if(i%(hz/5)==0) r.fire(&d,d,false);
      r.step(&d,1.f/hz,true);
      CHECK(r.pitch.x>=last);
      last=r.pitch.x;
      auto pose=northFacing({});
      r.apply(pose);
      VrSightHistory history;
      history.displayed={&d,pose};
      VrGameCameraPose shot;
      bool latched=false;
      CHECK(history.take(&d,pose.position,true,shot,latched));
      CHECK_NEAR(shot.forward.z,std::sin(last),1.e-5f);
      CHECK_NEAR(vrLength(shot.forward),1.f,1.e-5f);
    }
    CHECK(last>Pi/2);
    for(int i=0;i<hz*2;i++) r.step(&d,1.f/hz,false);
    CHECK(!r.active(&d));
  }
}

TEST_CASE(pistols_and_braced_rifles_keep_normal_recovery) {
  for (int type:{3,4,5,6,7,8,9}) {
    VrShotData d{type,true,1,7,50,10,.5f,.5f,.1f};
    VrRecoil r;
    for (int i=0;i<360;i++) {
      if (!(i%9)) r.fire(&d,d,type>=5);
      r.step(&d,1.f/90,true);
      CHECK(!r.climbing && r.pitch.x<=.24f);
    }
    for (int i=0;i<180;i++) r.step(&d,1.f/90,true);
    CHECK(!r.active(&d));
  }
}
