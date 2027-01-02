#include "test.h"
#include "../vr_sun_math.h"
#include "../vr_shadow_material.h"

using namespace dxvk;

TEST_CASE(sun_wall_casts_onto_ground_outside_eye_frustum) {
  VrSunMap m;
  m.setup({0,0,0},{1,0,1},500.f,1024);
  VrVector3 roof={500,0,500},ground={0,0,0};
  CHECK(m.overlaps(roof,5));
  CHECK(!m.overlaps({0,800,0},5));
  for (int i=0;i<2;++i)
    CHECK_NEAR(m.project(m.row[i],roof),m.project(m.row[i],ground),1e-5f);
  CHECK(m.project(m.row[2],roof)<m.project(m.row[2],ground));
  m.setup({},{-1,0,1},500.f,1024);
  CHECK(!m.overlaps(roof,5));
}

TEST_CASE(sun_each_eye_reconstructs_same_light_coordinates) {
  VrSunMap m;
  VrVector3 centre={38550,-30000,620};
  m.setup(centre,{-.35f,.2f,.9f},160.f,2048);
  VrVector3 wall={38560,-29950,645};
  for (float offset:{-2.f,2.f}) {
    VrVector3 eye={centre.x+offset,centre.y,centre.z};
    VrVector3 delta={wall.x-eye.x,wall.y-eye.y,wall.z-eye.z};
    for (auto& row:m.row) {
      float result=m.project(row,eye)+delta.x*row[0]+delta.y*row[1]+delta.z*row[2];
      CHECK_NEAR(result,m.project(row,wall),.00005f);
    }
  }
}

TEST_CASE(sun_world_tile_matches_shader_across_negative_coordinates) {
  VrSunLayout layout;
  for (auto size:{256u,512u,768u}) {
    layout.setup({-.4f,.1f,.8f},5266,size);
    const auto& m=layout.basis;
    for (int i=-24;i<=24;++i) {
      VrVector3 p={4096.f*i+33.f,10500.f-i*4400.f,800.f};
      float qx=.5f*m.project(m.row[0],p), qy=-.5f*m.project(m.row[1],p);
      VrSunTile tile={int(std::floor(qx)),int(std::floor(qy))};
      auto page=layout.page(tile);
      CHECK(page.overlaps(p,0));
      auto slot=tile.slot();
      float u=(slot%4+.5f+.5f*page.project(page.row[0],p))*.25f;
      float v=(slot/4+.5f-.5f*page.project(page.row[1],p))*.25f;
      CHECK_NEAR(u,qx*.25f-std::floor(qx*.25f),.00001f);
      CHECK_NEAR(v,qy*.25f-std::floor(qy*.25f),.00001f);
      CHECK_NEAR(page.project(page.row[2],p),m.project(m.row[2],p),1e-7f);
    }
  }
}

TEST_CASE(sun_clock_holds_across_camera_motion_and_missing_glare) {
  VrSunClock clock;
  CHECK(!clock.sample(12,{}));
  CHECK(clock.sample(12,{0,0,1}));
  for (unsigned frame=0;frame<10000;frame++) {
    CHECK(!clock.sample(12,frame%2 ? VrVector3{1,0,0} : VrVector3{}));
    CHECK(clock.light.z==1);
  }
  CHECK(!clock.sample(13,{}));
  CHECK(!clock.sample(-1,{1,0,0}));
  CHECK(clock.light.z==1);
  CHECK(clock.sample(13,{0,0,-1}));
  CHECK(clock.light.z==-1);
  CHECK(clock.sample(37,{0,0,1}));
  CHECK(clock.sample(12,{0,1,0}));
  CHECK(clock.light.y==1);
}

TEST_CASE(sun_missing_clock_does_not_trigger_continuous_bakes) {
  VrSunClock clock;
  CHECK(clock.sample(-1,{0,0,1}));
  CHECK(!clock.sample(-1,{0,1,0}));
  CHECK(!clock.sample(10,{0,1,0}));
  CHECK(clock.light.z==1);
  CHECK(clock.sample(11,{0,1,0}));
}

TEST_CASE(sun_budget_defers_optional_updates_but_keeps_coverage) {
  VrSunBudget b;
  b.spent(20,3.2);
  CHECK(!b.allow(21,0,false));
  CHECK(b.allow(21,3,true));
  CHECK(!b.allow(26,3,false));
  CHECK(b.allow(26,0,false));
  CHECK(b.allow(30,4,false));
  b.spent(31,80.);
  CHECK(b.allow(43,0,false));
}

TEST_CASE(shadow_collectors_reject_cutout_and_vegetation_cards) {
  for (auto type : {4u,6u,11u,24u}) CHECK(!vrOpaqueCaster(type,0));
  for (auto type : {0u,1u,8u,10u,12u}) {
    CHECK(vrOpaqueCaster(type,0));
    CHECK(!vrOpaqueCaster(type,1));
    CHECK(!vrOpaqueCaster(type,0x200));
  }
}

TEST_CASE(sun_cell_prefetch_retains_all_overlapping_pages) {
  VrSunLayout layout;
  layout.setup({0,0,1},4096,512);
  auto origin=layout.window({-4096,8192,0});
  auto next=layout.window({0,8192,0});
  unsigned retained=0,mask=0;
  for (int i=0;i<16;++i) {
    auto t=origin.offset(i);
    mask|=1u<<t.slot();
    for (int j=0;j<16;++j) if (t==next.offset(j)) {
      ++retained;
      CHECK(t.slot()==next.offset(j).slot());
      auto a=layout.page(t), b=layout.page(next.offset(j));
      for (int r=0;r<3;r++) for (int c=0;c<4;c++)
        CHECK(a.row[r][c]==b.row[r][c]);
    }
  }
  CHECK(mask==65535 && retained==12);
}

TEST_CASE(sun_receiver_bias_scales_with_texel_and_slope) {
  for (auto size : {512u,1024u,2048u}) for (auto r : {.16f,.46f,1.18f}) {
    VrSunMap m;
    m.setup({},{0,0,1},960*r,size);
    auto bias=m.bias();
    auto depth=m.texel/(2*m.reach);
    CHECK_NEAR(depth*bias[2],2.f,1e-5f);
    CHECK(bias[1]==0.f);
    CHECK(bias[0]>.5f*depth && bias[0]<depth);
    for (float dx : {-8.f,-1.f,0.f,.5f,4.f})
      for (float dy : {-4.f,0.f,.25f,1.f,8.f}) {
        float caster=VrSunMap::casterSlope*std::max(std::abs(dx),std::abs(dy))*depth;
        // The diagonal of the PCF footprint is the worst case.
        CHECK(caster+bias[0]>(std::abs(dx)+std::abs(dy))*depth);
      }
  }
}

TEST_CASE(shadow_replacers_ignore_leaf_cards_without_dropping_trunks) {
  CHECK(vrLeafGeometry("Bush_Leaves01"));
  CHECK(vrLeafGeometry("LOD:LeafCards"));
  CHECK(vrLeafGeometry("FOLIAGE.002"));
  CHECK(!vrLeafGeometry(nullptr));
  CHECK(!vrLeafGeometry("Tree_Trunk"));
  CHECK(!vrLeafGeometry("LeavesHouse"));
  CHECK(!vrLeafGeometry("deadwood"));
}

TEST_CASE(sun_tangent_frame_is_continuous_across_the_horizon_pole) {
  VrSunMap a,b;
  a.setup({},VrSunMap::unit({-.0001f,1,.03f}),480,1024);
  b.setup({},VrSunMap::unit({.0001f,1,.03f}),480,1024);
  for(int i=0;i<2;++i) {
    float norm=0;
    for(int j=0;j<3;++j) {
      CHECK_NEAR(a.row[i][j],b.row[i][j],.001f/480.f);
      norm+=a.row[i][j]*a.row[i][j]*480*480;
    }
    CHECK_NEAR(norm,1.f,.00001f);
  }
}

TEST_CASE(sun_paging_has_no_depth_seam_at_world_edges) {
  VrSunLayout layout;
  layout.setup({0,0,1},4096,512);
  auto a=layout.page({-1,0}),b=layout.page({0,0});
  VrVector3 edge={0,-1024,512};
  CHECK(a.overlaps(edge,1) && b.overlaps(edge,1));
  CHECK_NEAR(a.project(a.row[0],edge),1,1e-6f);
  CHECK_NEAR(b.project(b.row[0],edge),-1,1e-6f);
  CHECK_NEAR(a.project(a.row[2],edge),b.project(b.row[2],edge),1e-7f);
}

TEST_CASE(glass_clutter_does_not_enable_foliage_or_glass_panes) {
  CHECK(vrGlassProp("NukaCola01:0"));
  CHECK(vrGlassProp("SunsetSarsaparilla"));
  CHECK(vrGlassProp("EmptyBeerBOTTLE:1"));
  CHECK(!vrGlassProp("WindowGlass"));
  CHECK(!vrGlassProp("LeafCards"));
  CHECK(!vrGlassProp(nullptr));
}

TEST_CASE(sun_streaming_prioritises_the_current_page_in_every_quadrant) {
  VrSunLayout layout;
  layout.setup({0,0,1},4096,768);
  VrSunTile origin={-2,-2};
  for(unsigned i=0;i<16;i++) {
    auto t=origin.offset(i);
    VrVector3 p={(t.x+.25f)*4096,-(t.y+.75f)*4096,80};
    CHECK(layout.nextPage(origin,p,0xffff)==i);
    auto next=layout.nextPage(origin,p,0xffff^(1u<<i));
    CHECK(next<16 && next!=i);
    CHECK(layout.nextPage(origin,p,1u<<next)==next);
  }
  CHECK(layout.nextPage(origin,{},0)==16);
}
