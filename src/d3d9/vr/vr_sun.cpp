#include "vr_sun.h"
#include "vr_sky_anchor.h"
#include "vr_mesh_reader.h"
#include "../../util/log/log.h"
#include "../../util/util_string.h"
#include <cstring>
#include <chrono>

namespace dxvk {
  namespace {
    int readHour() {
      // GameTimeGlobals (1.4.0.525), TESGlobal::data. Reacquire on every
      // poll so no form pointer survives loading a save.
      auto globals=VrGame::GameTimeGlobals;
      if (!VrGameMemory::readable(globals,16)) return -1;
      int key=0;
      for (unsigned i=0;i<4;i++) {
        auto form=vrMeshRead<uintptr_t>(globals,4*i);
        if (!form || !VrGameMemory::readable(form,0x28) ||
            vrMeshRead<uint8_t>(form,VrGame::FormType)!=6) return -1;
        float value=vrMeshRead<float>(form,0x24);
        constexpr int limits[]={10000,13,32,24};
        if (!(value>=0 && value<limits[i])) return -1;
        key=key*limits[i]+int(value);
      }
      return key;
    }

    uint64_t groupKey(uintptr_t node) {
      return (uint64_t(node)<<32) | vrMeshRead<uint16_t>(node,VrGame::NodeChildCount);
    }
  }

  void VrSun::scan(Atlas& atlas) {
    auto origin=atlas.layout.window(m_anchor);
    if (!(origin==atlas.origin)) {
      atlas.origin=origin;
      m_build=16;
      m_pending=0xffff;
    }
    // Newly attached groups can only add depth. Leaving a cell never
    // erases its contribution to any still-resident page.
    std::unordered_set<uint64_t> stream;
    vrVisitCells(false,[&](uintptr_t node,bool) {
      auto key=groupKey(node);
      if (!m_stream.count(key)) {
        // If a group appeared after sorting started, revisit the current
        // page too. Groups already committed to it are skipped in gather.
        if (m_build!=16) m_revisit=true;
        m_pending=0xffff;
      }
      stream.insert(key);
    },true);
    m_stream.swap(stream);
  }

  void VrSun::visit(uintptr_t obj, const VrSunMap& map, unsigned level) {
    if (!obj || obj==m_hands || obj==m_sky || obj==m_weather || level>48 || m_nodes>=40000) return;
    ++m_nodes;
    if (level && (vrMeshRead<uint32_t>(obj,VrGame::ObjectFlags)&VrGame::ObjectAppCulled)) return;
    auto bound=vrMeshRead<uintptr_t>(obj,VrGame::ObjectWorldBound);
    float radius=bound ? vrMeshRead<float>(bound,12) : 0;
    if (level && radius>0 && !map.overlaps(vrMeshRead<VrVector3>(bound,0),radius)) return;
    if (vrMeshKind(obj,VrGame::NiNodeRtti)) {
      auto node=obj;
      auto name=vrMeshRead<const char*>(node,VrGame::ObjectName);
      if (name && !std::strncmp(name,"Bip01",5)) return;
      auto children=vrMeshRead<const uintptr_t*>(node,VrGame::NodeChildren);
      auto count=vrMeshRead<uint16_t>(node,VrGame::NodeChildCount);
      if (level<m_path.size()) {
        for (unsigned i=0; children && i<count && m_nodes<40000; ++i) {
          m_path[level]=uint16_t(i);
          visit(children[i],map,level+1);
        }
      }
      return;
    }
    if (!(radius>=std::max(3.f,map.texel))) return;
    if (!vrMeshKind(obj,VrGame::NiGeometryRtti)) return;
    auto geom=obj;
    if (!geom || vrMeshRead<uintptr_t>(geom,VrGame::GeometrySkinInstance)) return;
    if (!vrMeshCasts(geom)) return;
    m_candidates.push_back({geom,m_group,radius,unsigned(m_paths.size()),level});
    m_paths.insert(m_paths.end(),m_path.begin(),m_path.begin()+level);
  }

  uintptr_t VrSun::resolve(const Candidate& item) const {
    // A group can unload, a slot can be reused and a material can change
    // while we wait. Never look up the object from a cached address alone.
    auto key=m_keys.find(item.group);
    if (!m_live.count(item.group) || key==m_keys.end() || key->second!=groupKey(item.group)) return 0;
    auto obj=item.group;
    for (unsigned i=0;i<item.depth;++i) {
      if (!vrMeshKind(obj,VrGame::NiNodeRtti)) return 0;
      auto slot=m_paths[item.path+i];
      auto children=vrMeshRead<const uintptr_t*>(obj,VrGame::NodeChildren);
      if (!children || slot>=vrMeshRead<uint16_t>(obj,VrGame::NodeChildCount)) return 0;
      obj=children[slot];
      if (!obj || (vrMeshRead<uint32_t>(obj,VrGame::ObjectFlags)&VrGame::ObjectAppCulled)) return 0;
    }
    return obj==item.object && vrMeshKind(obj,VrGame::NiGeometryRtti)
      && !vrMeshRead<uintptr_t>(obj,VrGame::GeometrySkinInstance) && vrMeshCasts(obj) ? obj : 0;
  }

  bool VrSun::gather(const VrSunMap& map) {
    auto start=std::chrono::steady_clock::now();
    auto expired=[&] {
      return std::chrono::steady_clock::now()-start>=std::chrono::microseconds(1100);
    };
    m_live.clear();
    m_groups.clear();
    vrVisitCells(false,[&](uintptr_t node,bool){
      if (node && m_live.insert(node).second) m_groups.push_back(node);
    },true); // Never bake movable clutter into a long-lived static map.
    auto& page=m_atlas[m_target].pages[m_tile.slot()];
    if (!m_sorted) {
      for (auto group:m_groups) {
        if (!m_visited.insert(group).second) continue;
        auto key=groupKey(group);
        if (page.ready && page.key==m_tile && page.baked.count(key)) continue;
        m_keys[group]=key;
        m_group=group;
        visit(group,map,0);
        if (expired()) return false;
      }
      // A new current cell changes traversal order. Break equal-radius
      // ties by identity so repeated meshes keep the same budget priority.
      std::sort(m_candidates.begin(),m_candidates.end(),
        [](const Candidate& a,const Candidate& b) {
          return a.radius!=b.radius ? a.radius>b.radius : a.object<b.object;
        });
      // Avoid repeatedly copying the growing triangle stream during
      // a slice. Cap the reservation at the actual triangle budget.
      m_vertices.reserve(std::min<size_t>(3u*m_remaining,m_candidates.size()*384u));
      m_sorted=true;
      for (auto it=m_cache.begin();it!=m_cache.end();) {
        if (m_frame-it->second.stamp>800) {
          m_cachedVertices-=it->second.vertices.size();
          it=m_cache.erase(it);
        } else ++it;
      }
      if (expired()) return false;
    }
    auto& budget=m_remaining;
    unsigned processed=0;
    while (m_cursor<m_candidates.size() && budget) {
      if (processed && (processed>=512 || (processed%4==0 && expired()))) return false;
      ++processed;
      auto item=m_candidates[m_cursor++];
      if (m_seen.count(item.object)) continue;
      item.object=resolve(item);
      if (!item.object) continue;
      auto data=vrMeshRead<uintptr_t>(item.object,VrGame::GeometryModelData);
      if (!data) continue;
      auto type=vrMeshType(data);
      if (type!=VrGame::TriShapeDataVtable && type!=VrGame::TriStripsDataVtable) continue;
      auto count=vrMeshRead<uint16_t>(data,VrGame::GeometryDataVertexCount);
      auto points=vrMeshRead<uintptr_t>(data,VrGame::GeometryDataVertices);
      auto triangles=vrMeshRead<uint16_t>(data,VrGame::GeometryTriangleCount);
      auto indices=vrMeshIndices(data,type,triangles);
      if (!triangles || count<3) continue;
      // Split large towns across submissions without permanently losing
      // the smaller meshes at the end of the page's candidate list.
      if (triangles>budget) {
        --m_cursor;
        break;
      }
      m_seen.insert(item.object);
      auto t=vrMeshRead<std::array<float,13>>(item.object,VrGame::ObjectWorldRotation);
      auto it=m_cache.find(item.object);
      if (it!=m_cache.end()) {
        auto& mesh=it->second;
        if (mesh.data==data && mesh.points==points && mesh.indices==indices &&
            mesh.count==count && mesh.triangles==triangles && mesh.transform==t) {
          m_vertices.insert(m_vertices.end(),mesh.vertices.begin(),mesh.vertices.end());
          mesh.stamp=m_frame;
          budget-=triangles;
          if (!budget) break;
          continue;
        }
        m_cachedVertices-=mesh.vertices.size();
        m_cache.erase(it);
      }
      size_t first=m_vertices.size();
      if (vrReadTriangles(data,type,count,points,triangles,indices,t,m_points,[](VrVector3){},
          [&](unsigned a,unsigned b,unsigned c) {
            m_vertices.push_back(m_points[a]);
            m_vertices.push_back(m_points[b]);
            m_vertices.push_back(m_points[c]);
          })) {
        budget-=triangles;
        size_t length=m_vertices.size()-first;
        if (length && m_cachedVertices+length<=720000 && m_cache.size()<4096) {
          auto& mesh=m_cache[item.object];
          mesh.data=data;
          mesh.points=points;
          mesh.indices=indices;
          mesh.count=count;
          mesh.triangles=triangles;
          mesh.transform=t;
          mesh.stamp=m_frame;
          mesh.vertices.assign(m_vertices.begin()+first,m_vertices.end());
          m_cachedVertices+=length;
        }
      }
      if (!budget) break;
    }
    return true;
  }

  bool VrSun::render(IDirect3DDevice9* d, Atlas& c, bool clear) {
    unsigned size=4*m_edge;
    constexpr auto format=D3DFORMAT(MAKEFOURCC('I','N','T','Z'));
    if (!m_dummy && FAILED(d->CreateRenderTarget(size,size,D3DFMT_X8R8G8B8,D3DMULTISAMPLE_NONE,
        0,FALSE,&m_dummy,nullptr))) return false;
    if (!c.texture && (FAILED(d->CreateTexture(size,size,1,D3DUSAGE_DEPTHSTENCIL,format,
        D3DPOOL_DEFAULT,&c.texture,nullptr)) || FAILED(c.texture->GetSurfaceLevel(0,&c.depth)))) return false;
    D3DMATRIX identity={}, projection={};
    for (int i=0;i<4;i++) {
      identity.m[i][i]=1;
      for (int j=0;j<3;j++) projection.m[i][j]=m_buildMap.row[j][i];
    }
    projection.m[3][3]=1;
    auto slot=m_tile.slot();
    D3DVIEWPORT9 vp={slot%4*m_edge,slot/4*m_edge,m_edge,m_edge,0,1};
    D3DRECT rect={LONG(vp.X),LONG(vp.Y),LONG(vp.X+m_edge),LONG(vp.Y+m_edge)};
    for (DWORD i=3;i<6;i++) d->SetTexture(i,nullptr);
    if (FAILED(d->SetRenderTarget(0,m_dummy.ptr())) || FAILED(d->SetDepthStencilSurface(c.depth.ptr()))
     || FAILED(d->SetViewport(&vp)) || (clear && FAILED(d->Clear(1,&rect,D3DCLEAR_ZBUFFER,0,1.f,0)))
     || FAILED(d->SetVertexShader(nullptr)) || FAILED(d->SetPixelShader(nullptr))
     || FAILED(d->SetFVF(D3DFVF_XYZ)) || FAILED(d->SetTransform(D3DTS_WORLD,&identity))
     || FAILED(d->SetTransform(D3DTS_VIEW,&identity)) || FAILED(d->SetTransform(D3DTS_PROJECTION,&projection))) return false;
    d->SetTextureStageState(0,D3DTSS_COLOROP,D3DTOP_SELECTARG1);
    d->SetTextureStageState(0,D3DTSS_COLORARG1,D3DTA_DIFFUSE);
    d->SetTextureStageState(0,D3DTSS_ALPHAOP,D3DTOP_DISABLE);
    d->SetTextureStageState(1,D3DTSS_COLOROP,D3DTOP_DISABLE);
    d->SetRenderState(D3DRS_VERTEXBLEND,D3DVBF_DISABLE);
    d->SetRenderState(D3DRS_INDEXEDVERTEXBLENDENABLE,FALSE);
    d->SetRenderState(D3DRS_CLIPPING,TRUE);
    d->SetRenderState(D3DRS_COLORWRITEENABLE,0);
    d->SetRenderState(D3DRS_ZENABLE,D3DZB_TRUE);
    d->SetRenderState(D3DRS_ZWRITEENABLE,TRUE);
    d->SetRenderState(D3DRS_ZFUNC,D3DCMP_LESS);
    d->SetRenderState(D3DRS_DEPTHBIAS,0);
    float slope=VrSunMap::casterSlope;
    DWORD bits;
    std::memcpy(&bits,&slope,sizeof(bits));
    d->SetRenderState(D3DRS_SLOPESCALEDEPTHBIAS,bits);
    for (size_t i=0;i<m_vertices.size();) {
      auto n=std::min<size_t>(60000,m_vertices.size()-i);
      if (FAILED(d->DrawPrimitiveUP(D3DPT_TRIANGLELIST,UINT(n/3),m_vertices.data()+i,sizeof(VrVector3)))) return false;
      i+=n;
    }
    return true;
  }

  void VrSun::update(IDirect3DDevice9* d, unsigned frame, float range, UINT size, double aoMs) {
    if (m_failed || frame==m_frame) return;
    m_frame=frame;
    m_strength=0;
    if (frame==90 || frame%900==0) {
      Logger::info(str::format("VR: sun size ",size,", map rebuilds ",m_rebuilds,
        ", active frames ",m_rendered,", CPU ms/rebuild ",m_rebuildMs/std::max(1u,m_rebuilds),
        ", slices ",m_slices,", CPU peak ms/slice ",m_peakMs));
      m_slices=0; m_peakMs=0;
      m_rebuilds=m_rendered=0;
      m_rebuildMs=0;
    }
    auto root=vrMeshRead<uintptr_t>(VrGame::ShadowSceneNodes,0);
    auto player=vrMeshRead<uintptr_t>(VrGame::Player,0);
    auto cell=player ? vrMeshRead<uintptr_t>(player,0x40) : 0; // TESObjectREFR::parentCell
    // TESObjectCELL::cellFlags bit 0 is interior. Preserve the outdoor cache inside.
    auto world=cell && !(vrMeshRead<uint8_t>(cell,0x24)&1) ? vrMeshRead<uintptr_t>(cell,0xC0) : 0;
    if (!world || !root || !size || !std::isfinite(range)) {
      m_cell=0;
      return;
    }
    bool reset=root!=m_root || world!=m_world;
    if (reset) {
      m_world=world;
      m_root=root;
      m_cell=0;
      m_clock={};
      m_build=16;
      m_pending=0;
      m_front=m_target=0;
      for (auto& atlas:m_atlas) atlas.populated=false;
      m_cache.clear();
      m_stream.clear();
      m_cachedVertices=0;
      m_budget={};
    }
    bool streamed=cell!=m_cell;
    if (streamed) {
      m_cell=cell;
      // Anchor the prefetch window to the exterior CELL, never the HMD.
      auto centre=vrMeshRead<VrVector3>(player,0x30); // TESObjectREFR::pos
      if (!std::isfinite(centre.x) || !std::isfinite(centre.y) || !std::isfinite(centre.z)) centre={};
      auto coords=vrMeshRead<uintptr_t>(cell,0x48);
      auto axis=[&](unsigned off,float fallback) {
        float index=coords ? float(vrMeshRead<int32_t>(coords,off)) : std::floor(fallback/4096.f);
        return (index+.5f)*4096.f;
      };
      m_anchor={axis(0,centre.x),axis(4,centre.y),std::round(centre.z/4096.f)*4096.f};
    }
    if (reset || streamed || frame%32==0) {
      m_hour=readHour();
      if (reset && m_hour<0) Logger::warn("VR: GameHour unavailable, holding sunlight pending clock");
    }
    bool tick=m_clock.sample(m_hour,VrSunMap::unit(VrSkyAnchor::sunVector()));
    if (m_clock.light.z<=.025f) {
      if (tick) {
        m_atlas[m_front].populated=false;
        m_build=16;
        m_pending=0;
      }
      return;
    }
    // Distance sizes the fixed coverage, never the receiver opacity.
    float span=std::clamp(4096.f+.75f*range,4096.f,12288.f);
    unsigned edge=std::clamp(size*3/4,384u,1024u);
    if (edge!=m_edge) {
      m_edge=edge;
      m_dummy=nullptr;
      for (auto& a:m_atlas) {
        a.depth=nullptr;
        a.texture=nullptr;
        a.populated=false;
      }
      tick=true;
    }
    if (span!=m_span) tick=true;
    if (tick) {
      m_span=span;
      m_target=m_atlas[m_front].populated ? 1-m_front : m_front;
      auto& back=m_atlas[m_target];
      back.layout.setup(m_clock.light,span,edge);
      back.strength=std::clamp((m_clock.light.z-.025f)/.14f,0.f,1.f);
      back.populated=false;
      for (auto& page:back.pages) page={};
      m_build=16;
      m_pending=0xffff;
      Logger::info(str::format("VR: sun bake hour ",m_clock.hour%24," page size ",edge," span ",span));
    }
    auto& atlas=m_atlas[m_target];
    if (streamed || tick || !(frame%64) || (m_pending && m_stream.empty())) scan(atlas);
    auto position=vrMeshRead<VrVector3>(player,0x30);
    auto nearest=atlas.layout.nextPage(atlas.origin,position,0xffff);
    // Keep a tight per-frame time slice but do not insert idle frames
    // while filling the local neighbourhood. Background pages stay paced.
    bool urgent=!m_atlas[m_front].populated || (m_pending&((1u<<nearest)|0x0660u));
    if (m_pending && !m_stream.empty() && m_budget.allow(frame,aoMs,urgent)) {
      auto start=std::chrono::steady_clock::now();
      if (m_build==16) {
        m_build=atlas.layout.nextPage(atlas.origin,position,m_pending);
        m_tile=atlas.origin.offset(m_build);
        m_revisit=false;
        m_buildMap=atlas.layout.page(m_tile);
        m_vertices.clear();
        m_seen.clear();
        m_visited.clear();
        m_keys.clear();
        m_paths.clear();
        m_candidates.clear();
        m_cursor=m_nodes=0;
        m_sorted=false;
        m_remaining=65535;
      }
      m_hands=vrMeshRead<uintptr_t>(player,VrGame::PlayerFirstPersonRoot);
      m_sky=vrMeshRead<uintptr_t>(VrGame::SkyRoot,0);
      m_weather=vrMeshRead<uintptr_t>(VrGame::WeatherRoot,0);
      if (gather(m_buildMap)) {
        auto& page=atlas.pages[m_tile.slot()];
        bool clear=!page.ready || !(page.key==m_tile);
        if (clear || !m_vertices.empty()) {
          bool ok=render(d,atlas,clear);
          d->SetDepthStencilSurface(nullptr);
          d->SetRenderState(D3DRS_ZENABLE,FALSE);
          d->SetRenderState(D3DRS_ZWRITEENABLE,FALSE);
          d->SetRenderState(D3DRS_SLOPESCALEDEPTHBIAS,0);
          d->SetRenderState(D3DRS_COLORWRITEENABLE,7);
          if (!ok) {
            Logger::warn("VR: sun atlas pass failed, continuing with AO only");
            m_failed=true;
            return;
          }
          ++m_rebuilds;
        }
        if (clear) page.baked.clear();
        page.key=m_tile;
        page.ready=true;
        atlas.populated|=!m_vertices.empty();
        if (m_cursor<m_candidates.size()) {
          m_vertices.clear();
          m_remaining=65535;
        } else {
          for (auto& entry:m_keys)
            if (m_live.count(entry.first) && groupKey(entry.first)==entry.second)
              page.baked.insert(entry.second);
          if (!m_revisit) m_pending&=~(1u<<m_build);
          m_build=16;
          if (!m_pending && atlas.populated) m_front=m_target;
        }
      }
      double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
      m_budget.spent(frame,ms);
      m_peakMs=std::max(m_peakMs,ms);
      m_rebuildMs+=ms;
      ++m_slices;
    }
    if (m_atlas[m_front].populated) {
      ++m_rendered;
      m_strength=m_atlas[m_front].strength;
    }
  }

  bool VrSun::bind(IDirect3DDevice9* d, VrVector3 eye, float opacity) {
    if (!m_strength) return true;
    const auto& atlas=m_atlas[m_front];
    const auto& map=atlas.layout.basis;
    float params[]={m_strength*opacity,.25f/m_edge,float(atlas.origin.x),float(atlas.origin.y)};
    float rows[8][4]={};
    for (unsigned j=0;j<3;j++) {
      std::copy_n(map.row[j],3,rows[j]);
      rows[j][3]=VrSunMap::project(map.row[j],eye);
    }
    auto bias=map.bias();
    std::copy(bias.begin(),bias.end(),rows[3]);
    for (int i=0;i<16;++i) {
      auto tile=atlas.origin.offset(i);
      auto& page=atlas.pages[tile.slot()];
      rows[4+i/4][i%4]=page.ready && page.key==tile ? 1.f : 0.f;
    }
    d->SetSamplerState(3,D3DSAMP_MINFILTER,D3DTEXF_POINT);
    d->SetSamplerState(3,D3DSAMP_MAGFILTER,D3DTEXF_POINT);
    d->SetSamplerState(3,D3DSAMP_MIPFILTER,D3DTEXF_NONE);
    d->SetSamplerState(3,D3DSAMP_ADDRESSU,D3DTADDRESS_WRAP);
    d->SetSamplerState(3,D3DSAMP_ADDRESSV,D3DTADDRESS_WRAP);
    d->SetSamplerState(3,D3DSAMP_SRGBTEXTURE,FALSE);
    d->SetSamplerState(3,D3DSAMP_MAXMIPLEVEL,0);
    return SUCCEEDED(d->SetTexture(3,atlas.texture.ptr()))
        && SUCCEEDED(d->SetPixelShaderConstantF(10,params,1))
        && SUCCEEDED(d->SetPixelShaderConstantF(11,rows[0],8));
  }
}
