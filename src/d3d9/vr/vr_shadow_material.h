#pragma once
#include <cstdint>

namespace dxvk {
  // Replacers sometimes tag vegetation cards as opaque lighting meshes.
  // Limit fallback matching to leaf mesh names, never the entire tree root.
  inline bool vrLeafGeometry(const char* name) {
    if (!name) return false;
    auto word=[](const char* s,const char* token) {
      while (*token) {
        char c=*s++;
        if (c>='A' && c<='Z') c=char(c+32);
        if (c!=*token++) return false;
      }
      return !*s || *s==' ' || *s=='_' || *s=='-' || *s=='.' || *s==':' ||
             (*s>='0' && *s<='9');
    };
    for (unsigned i=0;i<64 && name[i];++i) {
      if (i && name[i-1]!=' ' && name[i-1]!='_' && name[i-1]!='-'
          && name[i-1]!=':' && name[i-1]!='\\') continue;
      auto p=name+i;
      if (word(p,"leaves") || word(p,"leafcard") || word(p,"leafcards") ||
          word(p,"grasscard") || word(p,"grasscards") || word(p,"foliage")) return true;
    }
    return false;
  }

  // A leaf card has no usable coverage without its texture. A solid
  // SpeedTree branch (0x0a) can still cast when no alpha test is active.
  constexpr bool vrOpaqueCaster(uint32_t shaderType, uint16_t alphaFlags) {
    if (alphaFlags & 0x201) return false;
    switch (shaderType) {
      case 4:    // TallGrass
      case 6:    // SpeedTreeLeaf
      case 0x0b: // SpeedTreeBillboard
      case 0x18: // DistantTree
        return false;
      default:
        return true;
    }
  }

  // Glass clutter may use blending or an alpha test. Require a small solid
  // model and a matching mesh/parent name. Never admit a whole cutout sheet.
  inline bool vrGlassProp(const char* name) {
    if (!name) return false;
    for (unsigned i=0;i<96 && name[i];++i) {
      auto matches=[&](const char* token) {
        for (auto s=name+i;*token;++s,++token) {
          char c=*s;
          if (c>='A' && c<='Z') c=char(c+32);
          if (c!=*token) return false;
        }
        return true;
      };
      if (matches("bottle") || matches("nukacola") || matches("sarsaparilla") ||
          matches("whiskey") || matches("wineglass") || matches("vodka")) return true;
    }
    return false;
  }
}
