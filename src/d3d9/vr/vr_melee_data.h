#pragma once

#include <array>
#include <fstream>
#include <sstream>
#include <vector>
#include "vr_blade_physics.h"

namespace dxvk {

  // Optional data-only pack. No donor plugin or runtime hooks are needed.
  struct VrMeleeData {
    struct Shape {
      bool sharp=false;
      float grip=0;
      std::array<float,6> box={};
    };
    struct Finger {
      std::string name;
      VrQuaternion rotation;
    };
    struct Claw {
      unsigned id=0;
      float radius=0;
      std::array<VrVector3,9> points={};
    };
    std::vector<Shape> shapes;
    std::vector<Claw> claws;
    std::vector<unsigned> gloves;
    std::array<std::vector<Finger>,2> fingers;

    // Parsed once at install, never opened during a swing.
    static const VrMeleeData& get() {
      static const VrMeleeData data=[]{
        std::ifstream in("Data/meshes/nvvr/wound/melee.txt");
        return VrMeleeData(in);
      }();
      return data;
    }

    explicit VrMeleeData(std::istream& in) {
      std::string line;
      for (unsigned i=0;i<512 && std::getline(in,line);++i) {
        if (line.size()>512) continue;
        std::istringstream row(line);
        char kind;
        if (!(row>>kind)) continue;
        if (kind=='M') {
          Shape s;
          row>>s.sharp>>s.grip;
          for (auto& f:s.box) row>>f;
          if (row && s.grip<=0 && s.grip>=-35) shapes.push_back(s);
        } else if (kind=='F') {
          unsigned group;
          Finger f;
          auto& q=f.rotation;
          if (row>>group>>f.name>>q.x>>q.y>>q.z>>q.w && group>=1 && group<=2 &&
              f.name.find("Finger")==0 && std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01f) {
            f.name="Bip01 R "+f.name;
            fingers[group-1].push_back(f);
          }
        } else if (kind=='C') {
          Claw c;
          row>>std::hex>>c.id>>c.radius;
          bool ok=true;
          for (auto& p:c.points) {
            row>>p.x>>p.y>>p.z;
            ok &= vrLength(p)<60;
          }
          if (ok && row && c.radius>0 && c.radius<5) claws.push_back(c);
        } else if (kind=='B') {
          unsigned id;
          if (row>>std::hex>>id) gloves.push_back(id);
        }
      }
    }

    // Match all six local bounds rather than relying on translated names
    // or load-order-dependent IDs. Ambiguous replacement meshes fall back.
    const Shape* match(const std::array<float,6>& box) const {
      float best=1.5f;
      const Shape* found=nullptr;
      bool ambiguous=false;
      for (auto& s:shapes) {
        float score=0;
        for (unsigned j=0;j<6;++j) score+=std::abs(box[j]-s.box[j]);
        if (score<best) { best=score; found=&s; ambiguous=false; }
        else if (found && score==best && (found->sharp!=s.sharp || found->grip!=s.grip)) ambiguous=true;
      }
      return ambiguous ? nullptr : found;
    }
  };
}
