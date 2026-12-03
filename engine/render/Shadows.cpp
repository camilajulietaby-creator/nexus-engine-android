#include "Shadows.h"
#include <algorithm>
namespace nx {
static uint32_t nextPow2(uint32_t v){ uint32_t p=1; while(p<v&&p<(1u<<30)) p<<=1; return p; }
void ShadowAtlasAllocator::reset(uint32_t atlasSize){
  size_=nextPow2(std::max(1u,atlasSize)); used_=0; free_.assign(1,{});
  for(uint32_t s=size_;s>1;s>>=1) free_.push_back({});
  free_[0].push_back({0,0,size_});
}
bool ShadowAtlasAllocator::allocate(uint32_t size,AtlasRect& out){
  if(!size_||!size) return false;
  size=nextPow2(size); if(size>size_) return false;
  uint32_t want=0; for(uint32_t s=size_;s>size;s>>=1) want++;
  int k=(int)want; while(k>=0&&free_[k].empty()) k--;            // smallest free block that is large enough
  if(k<0) return false;
  AtlasRect b=free_[k].back(); free_[k].pop_back();
  while((uint32_t)k<want){                                        // split: keep one quarter, free the other three
    uint32_t h=b.size/2; k++;
    // pushed in reverse so the next allocation takes the block nearest the origin (deterministic packing)
    free_[k].push_back({b.x+h,b.y+h,h}); free_[k].push_back({b.x,b.y+h,h}); free_[k].push_back({b.x+h,b.y,h});
    b={b.x,b.y,h};
  }
  out=b; used_+=(uint64_t)b.size*b.size; return true;
}

namespace shadows {
std::vector<float> cascadeSplits(float n,float f,uint32_t count,float lambda){
  std::vector<float> s; count=std::max(1u,std::min(4u,count)); n=std::max(n,1e-3f); f=std::max(f,n*1.01f);
  for(uint32_t i=1;i<=count;i++){ float t=(float)i/count;
    float lg=n*std::pow(f/n,t), un=n+(f-n)*t; s.push_back(lambda*lg+(1.f-lambda)*un); }
  s.back()=f; return s;
}
void frustumSliceCorners(const Camera& cam,float aspect,float d0,float d1,Vec3 out[8]){
  Vec3 f=cam.forward(), r=cam.right(); r=normalize(r-f*dot(f,r)); Vec3 u=cross(r,f);
  float th=std::tan(cam.fovY*.5f); int k=0;
  for(float d:{d0,d1}){ Vec3 c=cam.position+f*d; float h=d*th, w=h*aspect;
    for(int i=0;i<4;i++) out[k++]=c+r*((i&1)?w:-w)+u*((i&2)?h:-h); }
}
static Vec3 stableUp(Vec3 dir){ return std::fabs(dir.y)>.99f?Vec3{0,0,1}:Vec3{0,1,0}; }
void directionalCascades(const Camera& cam,float aspect,Vec3 lightDir,const AABB& scene,const ShadowSettings& s,uint32_t res,std::vector<ShadowView>& out){
  out.clear(); Vec3 L=normalize(lightDir); if(length(L)==0) return;
  float far=std::min(s.maxDistance,cam.farZ);
  std::vector<float> splits=cascadeSplits(cam.nearZ,far,s.cascadeCount,s.splitLambda);
  float prev=cam.nearZ;
  Vec3 sc[8]; for(int i=0;i<8;i++) sc[i]={(i&1)?scene.max.x:scene.min.x,(i&2)?scene.max.y:scene.min.y,(i&4)?scene.max.z:scene.min.z};
  for(float d1:splits){
    Vec3 c[8]; frustumSliceCorners(cam,aspect,prev,d1,c);
    // bounding sphere of the slice: centre on the view axis where it is equidistant to near/far corners -> rotation invariant
    float th=std::tan(cam.fovY*.5f), k2=th*th*(1+aspect*aspect);
    float zc=std::min(d1,.5f*(prev+d1)*(1+k2));
    Vec3 center=cam.position+cam.forward()*zc;
    float radius=0; for(auto& p:c) radius=std::max(radius,length(p-center));
    radius=std::ceil(radius*16.f)/16.f;                             // quantised so it does not change every frame
    // pull the eye back far enough to include every scene caster between the sphere and the light
    float back=radius; for(auto& p:sc) back=std::max(back,dot(p-center,L*-1.f));
    Vec3 eye=center-L*(back+1.f);
    ShadowView v; v.view=Mat4::lookAt(eye,center,stableUp(L));
    float depth=back+1.f+radius;
    v.proj=Mat4::orthographic(-radius,radius,-radius,radius,.05f,depth);
    // texel snapping: move the projection so the world origin lands on a texel centre
    Mat4 vp=v.proj*v.view; Vec3 o=vp.transformPoint({0,0,0}); float half=res*.5f;
    float ox=std::round(o.x*half)/half-o.x, oy=std::round(o.y*half)/half-o.y;
    v.proj.at(0,3)+=ox; v.proj.at(1,3)+=oy;
    v.viewProj=v.proj*v.view; v.frustum=Frustum::fromViewProj(v.viewProj);
    v.texelWorld=2.f*radius/res; v.splitFar=d1; out.push_back(v); prev=d1;
  }
}
ShadowView spotView(const LightDesc& l,uint32_t res){
  ShadowView v; Vec3 d=normalize(l.direction);
  v.view=Mat4::lookAt(l.position,l.position+d,stableUp(d));
  float fov=std::min(2.f*l.outerConeDeg*kPi/180.f+.05f,kPi*.95f), n=std::max(.05f,l.range*.002f);
  v.proj=Mat4::perspective(fov,1.f,n,l.range); v.viewProj=v.proj*v.view; v.frustum=Frustum::fromViewProj(v.viewProj);
  v.texelWorld=2.f*std::tan(fov*.5f)*l.range*.5f/res;              // texel size at half range (bias scale)
  return v;
}
void pointViews(const LightDesc& l,uint32_t res,ShadowView out[6]){
  static const Vec3 dirs[6]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
  static const Vec3 ups[6]={{0,-1,0},{0,-1,0},{0,0,1},{0,0,-1},{0,-1,0},{0,-1,0}};
  // slightly wider than 90 degrees so PCF taps near a face edge stay inside the tile's rendered area
  float fov=2.f*std::atan(1.f+4.f/(float)std::max(8u,res)), n=std::max(.05f,l.range*.002f);
  for(int f=0;f<6;f++){ ShadowView& v=out[f]; v.view=Mat4::lookAt(l.position,l.position+dirs[f],ups[f]);
    v.proj=Mat4::perspective(fov,1.f,n,l.range); v.viewProj=v.proj*v.view; v.frustum=Frustum::fromViewProj(v.viewProj);
    v.texelWorld=2.f*l.range*.5f/res; v.face=f; }
}
}
}
