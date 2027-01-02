#pragma once
#include "../d3d9_include.h"
#include "../../util/com/com_pointer.h"
#include "vr_sun_math.h"
#include <vector>
#include <unordered_map>
#include <unordered_set>

namespace dxvk {
  class VrSun {
    struct Page {
      VrSunTile key;
      bool ready=false;
      std::unordered_set<uint64_t> baked;
    };
    struct Atlas {
      Com<IDirect3DTexture9> texture;
      Com<IDirect3DSurface9> depth;
      VrSunLayout layout;
      VrSunTile origin;
      Page pages[16];
      float strength=0;
      bool populated=false;
    };
    struct CachedMesh {
      uintptr_t data=0, points=0, indices=0;
      uint16_t count=0, triangles=0;
      std::array<float,13> transform={};
      unsigned stamp=0;
      std::vector<VrVector3> vertices;
    };
    std::unordered_map<uintptr_t,CachedMesh> m_cache;
    size_t m_cachedVertices=0;
    struct Candidate {
      uintptr_t object, group;
      float radius;
      unsigned path, depth;
    };
    // Persist indices only. Resolve through the newly acquired cell roots
    // each slice. Numeric addresses are used only for identity checks.
    std::vector<uint16_t> m_paths;
    std::array<uint16_t,48> m_path={};
    std::vector<uintptr_t> m_groups;
    std::unordered_set<uintptr_t> m_live, m_visited;
    uintptr_t m_group=0;
    size_t m_cursor=0;
    bool m_sorted=false, m_revisit=false;
    uintptr_t resolve(const Candidate& item) const;
    Atlas m_atlas[2];
    VrSunClock m_clock;
    unsigned m_front=0, m_target=0, m_pending=0;
    int m_hour=-1;
    uintptr_t m_cell=0;
    VrVector3 m_anchor;
    VrSunTile m_tile;
    std::unordered_map<uintptr_t,uint64_t> m_keys;
    std::unordered_set<uint64_t> m_stream;
    unsigned m_edge=0;
    float m_span=0;
    void scan(Atlas& atlas);
    unsigned m_rebuilds=0, m_rendered=0;
    double m_rebuildMs=0;
    Com<IDirect3DSurface9> m_dummy;
    std::vector<Candidate> m_candidates;
    std::vector<VrVector3> m_points, m_vertices;
    uintptr_t m_root=0, m_world=0, m_hands=0, m_sky=0, m_weather=0;
    unsigned m_nodes=0, m_frame=0;
    bool m_failed=false;
    float m_strength=0;
    void visit(uintptr_t object, const VrSunMap& map, unsigned level);
    bool gather(const VrSunMap& map);
    VrSunBudget m_budget;
    VrSunMap m_buildMap;
    std::unordered_set<uintptr_t> m_seen;
    unsigned m_build=16, m_remaining=0, m_slices=0;
    double m_peakMs=0;
    bool render(IDirect3DDevice9* device, Atlas& atlas, bool clear);
  public:
    // Called within the opaque pass state block. Only the first eye updates maps.
    void update(IDirect3DDevice9* device, unsigned frame, float range, UINT size, double aoMs);
    bool active() const { return m_strength>0; }
    bool inactiveFor(unsigned frame) const {
      return m_failed || (m_frame==frame && !active());
    }
    bool bind(IDirect3DDevice9* device, VrVector3 eye, float opacity);
  };
}
