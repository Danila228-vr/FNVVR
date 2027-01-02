#include "vr_mesh_reader.h"
#include "vr_ao_scene.h"
#include "vr_game_nodes.h"
#include "vr_game_memory.h"
#include <algorithm>
#include <cstring>
#include <cmath>

namespace dxvk {
  namespace {
    template<class T> T read(uintptr_t object, uintptr_t offset) {
      return *reinterpret_cast<const T*>(object+offset);
    }


    float boneRadius(const char* name) {
      if (!name || std::strncmp(name,"Bip01 ",6)) return 0;
      name += 6;
      if (!std::strcmp(name,"Head")) return 6;
      if (!std::strcmp(name,"Pelvis") || !std::strcmp(name,"Spine")
       || !std::strcmp(name,"Spine1") || !std::strcmp(name,"Spine2")) return 9;
      if ((*name=='L' || *name=='R') && name[1]==' ') {
        name+=2;
        if (!std::strcmp(name,"Foot") || !std::strcmp(name,"Calf")) return 5;
        if (!std::strcmp(name,"Thigh")) return 6;
        if (!std::strcmp(name,"Toe0")) return 3.5f;
      if (!std::strcmp(name,"Hand") || !std::strcmp(name,"Forearm")
         || !std::strcmp(name,"UpperArm")) return 4;
      }
      return 0;
    }
  }

  void VrAoScene::update(VrVector3 eye, int resolution, float farEnd) {
    if (pending) return;
    auto& batch=m_worker.job;
    batch.bones.clear();
    batch.shapes.clear();
    m_budget = farEnd > 0 ? 8000 : 16000;
    auto root = read<uintptr_t>(VrGame::ShadowSceneNodes,0);
    batch.oldOrigin=grid.origin;
    batch.grid.begin(eye,resolution,farEnd,false,&grid);
    batch.moved=batch.grid.origin.x!=grid.origin.x || batch.grid.origin.y!=grid.origin.y
             || batch.grid.origin.z!=grid.origin.z;
    auto player = read<uintptr_t>(VrGame::Player,0);
    auto cell=player ? read<uintptr_t>(player,VrGame::RefParentCellOffset) : 0;
    const bool reset=grid.pitch!=batch.grid.pitch || grid.side!=batch.grid.side
                  || root!=m_root || cell!=m_cell || grid.density.empty();
    const auto previousShapes=m_cache.size();
    const bool hadOverlay=stats.actors || stats.proxies;
    if (reset) {
      m_cache.clear();
      m_knownGroups.clear();
      m_scan=0;
    }
    m_root=root;
    m_cell=cell;
    m_hands = player ? read<uintptr_t>(player,VrGame::PlayerFirstPersonRoot) : 0;
    m_nodes = m_triangles = 0;
    stats={};
    // Both volumes inspect live clutter. Only fixed groups can skip a scan.
    // Static cell groups can reuse their sparse stamps between inspections.
    // Always read actors and moving objects fresh. Never follow cached pointers.
    // Slow volume already runs at a lower frequency. Inspect it every
    // second snapshot, always immediately on shifts and new cell groups.
    bool rescan=batch.moved || m_incomplete || reset;
    unsigned period=farEnd>0 ? 2u : 6u;
    unsigned groupIndex=0;
    ++m_scan;
    m_incomplete=false;
    m_reusedGroups.clear();
    m_liveGroups.clear();
    stats.groups=vrVisitCells(true,[&](uintptr_t node,bool fixed){
      // Spread the periodic refresh across groups, including empty rooms.
      // New groups and streamed changes to child arrays bypass this schedule.
      auto count=fixed ? vrMeshRead<uint16_t>(node,VrGame::NodeChildCount) : 0u;
      auto children=fixed ? vrMeshRead<uintptr_t>(node,VrGame::NodeChildren) : 0;
      if (fixed) m_liveGroups[node]={children,count};
      auto prev=m_knownGroups.find(node);
      if (fixed && (++groupIndex%period)!=m_scan%period && !rescan &&
          prev!=m_knownGroups.end() && prev->second.children==children && prev->second.count==count) {
        m_reusedGroups.insert(node);
        return;
      }
      m_staticGroup=fixed ? node : 0;
      visit(node,0);
    });
    m_staticGroup=0;
    m_liveGroups.swap(m_knownGroups);
    if (!m_reusedGroups.empty()) for (auto& pair:m_cache) {
      auto& shape=pair.second;
      if (!shape.seen && shape.group && m_reusedGroups.count(shape.group)) {
        batch.shapes.push_back(&shape);
        shape.seen=true;
        ++stats.shapes;
        ++stats.decoded;
      }
    }
    if (!stats.shapes && stats.groups==0) {
      m_nodes=0;
      visit(root,0);
    }
    for (auto it=m_cache.begin(); it!=m_cache.end();) {
      if (!it->second.seen) it=m_cache.erase(it);
      else {
        it->second.seen=false;
        ++it;
      }
    }
    pending=true;
    // Every new/replaced mesh increments m_triangles. With zero new
    // triangles, a smaller stamp list means geometry was removed.
    m_reuse=batch.canReuse(reset,hadOverlay,m_triangles,previousShapes);
    if (reset || batch.moved || m_triangles || previousShapes!=batch.shapes.size())
      ++batch.version;
    if (!m_reuse) m_worker.submit(grid);
  }

  void VrAoScene::visit(uintptr_t obj, unsigned depth) {
    if (!obj || obj==m_hands || depth>48 || m_nodes>=20000) return;
    ++m_nodes;
    if (depth && (read<uint32_t>(obj,VrGame::ObjectFlags)&VrGame::ObjectAppCulled)) return;
    auto bound=read<uintptr_t>(obj,VrGame::ObjectWorldBound);
    // Group bounds may be stale before the visibility traversal. Only
    // individual objects and their descendants can prune this group.
    if (depth && bound) {
      float radius=read<float>(bound,12);
      if (radius>0 && !m_worker.job.grid.overlaps(read<VrVector3>(bound,0),radius)) return;
    }
    if (vrMeshKind(obj,VrGame::NiNodeRtti)) {
      auto node=obj;
      float radius=boneRadius(read<const char*>(node,VrGame::ObjectName));
      if (radius>0) {
        auto joint=read<VrVector3>(node,VrGame::ObjectWorldTranslation);
        stats.actors=true;
        m_worker.job.bones.push_back({joint,{},radius,0});
        // Link neighbouring joints without bridging unrelated attachments.
        auto parent=read<uintptr_t>(node,VrGame::ObjectParent);
        if (parent) {
          float other=boneRadius(read<const char*>(parent,VrGame::ObjectName));
          auto start=read<VrVector3>(parent,VrGame::ObjectWorldTranslation);
          if (other>0) {
            auto& bone=m_worker.job.bones.back();
            bone.parent=start;
            bone.link=std::min(other,radius);
          }
        }
      }
      auto children=read<const uintptr_t*>(node,VrGame::NodeChildren);
      auto count=read<uint16_t>(node,VrGame::NodeChildCount);
      for (unsigned i=0; children && i<count && m_nodes<20000; ++i)
        visit(children[i],depth+1);
      return;
    }
    if (!vrMeshKind(obj,VrGame::NiGeometryRtti)) return;
    auto geom=obj;
    if (!geom || read<uintptr_t>(geom,VrGame::GeometrySkinInstance)) return;
    float radius=bound ? read<float>(bound,12) : 0;
    if (!vrMeshCasts(geom)) {
      if (!(radius>0 && radius<=24)) return;
      auto shader=read<uintptr_t>(geom,VrGame::GeometryShaderProperty);
      if (shader && !vrOpaqueCaster(read<uint32_t>(shader,VrGame::BsShaderType),0)) return;
      auto name=read<const char*>(geom,VrGame::ObjectName);
      if (vrLeafGeometry(name)) return;
      auto parent=read<uintptr_t>(geom,VrGame::ObjectParent);
      if (!vrGlassProp(name) && !(parent && vrGlassProp(read<const char*>(parent,VrGame::ObjectName)))) return;
    }
    auto data=read<uintptr_t>(geom,VrGame::GeometryModelData);
    if (data && collect(geom,data)) return;
    // Small clutter may lack a CPU-readable mesh or wait for the next
    // triangle budget. Use a disposable stamp, never fill large bounds
    // such as entire rooms, shelves, bridges or open doors.
    if (radius>0 && radius<=32 && m_worker.job.bones.size()<4096) {
      m_worker.job.bones.push_back({read<VrVector3>(bound,0),{},radius*.70f,0});
      ++stats.proxies;
      if (m_staticGroup) m_liveGroups.erase(m_staticGroup);
    }
  }

  bool VrAoScene::collect(uintptr_t obj, uintptr_t data) {
    ++stats.shapes;
    auto type=vrMeshType(data);
    if (!type) { ++stats.unsupported; return false; }
    auto count=read<uint16_t>(data,VrGame::GeometryDataVertexCount);
    auto points=read<uintptr_t>(data,VrGame::GeometryDataVertices);
    auto triangles=read<uint16_t>(data,VrGame::GeometryTriangleCount);
    auto indices=vrMeshIndices(data,type,triangles);
    if (!triangles || count<3) { ++stats.missing; return false; }
    auto t=read<std::array<float,13>>(obj,VrGame::ObjectWorldRotation);
    auto& entry=m_cache[obj];
    if (entry.seen) return true;
    entry.group=m_staticGroup;
    bool same = entry.data==data && entry.points==points && entry.indices==indices
             && entry.vertices==count && entry.count==triangles && entry.transform==t;
    if (same && ((!entry.refresh && !(m_worker.job.moved && entry.clipped)) || m_triangles>=m_budget)) {
      ++stats.decoded;
      if (entry.refresh || (m_worker.job.moved && entry.clipped)) m_incomplete=true;
      m_worker.job.shapes.push_back(&entry);
      entry.seen=true;
      return true;
    }

    // Budget new or moved geometry only. Never reuse stale positions.
    if (m_triangles>=m_budget) { m_incomplete=true; return false; }
    m_triangles+=triangles;
    bool clipped=false;
    auto& pointsCopy=entry.triangles;
    pointsCopy.clear();
    pointsCopy.reserve(size_t(triangles)*3);
    if (!vrReadTriangles(data,type,count,points,triangles,indices,t,m_positions,
      [&](VrVector3 p) { clipped |= !m_worker.job.grid.overlaps(p,0); },
      [&](unsigned a,unsigned b,unsigned c) {
        pointsCopy.push_back(m_positions[a]);
        pointsCopy.push_back(m_positions[b]);
        pointsCopy.push_back(m_positions[c]);
      })) { ++stats.missing; return false; }
    ++stats.decoded;
    entry.vertices=count;
    entry.clipped=clipped;
    entry.transform=t;
    entry.data=data;
    entry.points=points;
    entry.indices=indices;
    entry.count=triangles;
    entry.seen=true;
    m_worker.job.shapes.push_back(&entry);
    return true;
  }
}
