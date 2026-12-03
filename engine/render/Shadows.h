#pragma once
// Shadow mapping (Stage 3.2): one depth atlas, power-of-two tiles allocated per frame.
//  - Directional: cascaded shadow maps (practical split scheme), bounding-sphere fitting + texel snapping (no shimmering
//    when the camera moves/rotates), depth range extended to the scene bounds so off-screen casters still cast.
//  - Spot: one perspective tile. Point: 6 perspective tiles (cube faces), selected per pixel by the major axis.
// Acne prevention: raster depth bias (constant + slope) + normal offset scaled by the world size of a texel.
#include "Camera.h"
#include "Lighting.h"
#include "RenderSettings.h"
#include <vector>
namespace nx {
struct AtlasRect { uint32_t x=0,y=0,size=0; };
// Buddy (quad-tree) allocator for square power-of-two tiles inside a square power-of-two atlas.
class ShadowAtlasAllocator {
public:
  void reset(uint32_t atlasSize);
  bool allocate(uint32_t size,AtlasRect& out);          // size is rounded up to a power of two
  uint32_t atlasSize()const{ return size_; }
  uint64_t usedTexels()const{ return used_; }
private:
  uint32_t size_=0; uint64_t used_=0; std::vector<std::vector<AtlasRect>> free_;   // free_[k]: blocks of size_>>k
};

struct ShadowView {
  Mat4 view, proj, viewProj; AtlasRect rect; float texelWorld=0;   // world size of one shadow texel at the view's depth
  float splitFar=0;                                                  // directional: camera view distance where this cascade ends
  Frustum frustum; uint32_t lightIndex=0; int face=-1;              // face: 0..5 for point lights
};
namespace shadows {
// Camera-space distances of the cascade far planes (count entries, last == maxDistance).
std::vector<float> cascadeSplits(float nearZ,float maxDistance,uint32_t count,float lambda);
// Fits `count` cascades of `resolution` texels for a directional light travelling along `lightDir`.
void directionalCascades(const Camera& cam,float aspect,Vec3 lightDir,const AABB& sceneBounds,const ShadowSettings& s,
                         uint32_t resolution,std::vector<ShadowView>& out);
ShadowView spotView(const LightDesc& l,uint32_t resolution);
void pointViews(const LightDesc& l,uint32_t resolution,ShadowView out[6]);
// Slice corners of the camera frustum between two view distances (world space).
void frustumSliceCorners(const Camera& cam,float aspect,float d0,float d1,Vec3 out[8]);
}
}
