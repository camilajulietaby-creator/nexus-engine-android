// Property schemas of the Stage 9.2 components (Inspector + scene file + undo all go through these).
#include "World.h"
#include <algorithm>
#include <cmath>
namespace nx {
namespace {
Json v3(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }
bool fromV3(const Json& j,Vec3& o){ if(!j.isArray()||j.size()!=3) return false; for(int i=0;i<3;i++) if(!j.at(i).isNumber()||!std::isfinite(j.at(i).asNumber())) return false; o={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; return true; }
}
#define F_PROP(KEY,LABEL,LO,HI,MEMBER) { PropDef p; p.key=KEY; p.label=LABEL; p.type=PropType::Float; p.min=LO; p.max=HI; \
  p.get=[](const Object& o){ return Json(o.particles->MEMBER); }; \
  p.set=[](Object& o,const Json& v){ if(!v.isNumber()||!std::isfinite(v.asNumber())) return false; float f=v.asFloat(); f=std::max((float)LO,std::min((float)HI,f)); o.particles->MEMBER=f; return true; }; c.props.push_back(std::move(p)); }
#define B_PROP(KEY,LABEL,MEMBER) { PropDef p; p.key=KEY; p.label=LABEL; p.type=PropType::Bool; p.get=[](const Object& o){ return Json(o.particles->MEMBER); }; \
  p.set=[](Object& o,const Json& v){ if(!v.isBool()) return false; o.particles->MEMBER=v.asBool(); return true; }; c.props.push_back(std::move(p)); }
#define I_PROP(KEY,LABEL,LO,HI,MEMBER) { PropDef p; p.key=KEY; p.label=LABEL; p.type=PropType::Int; p.min=LO; p.max=HI; p.get=[](const Object& o){ return Json(o.particles->MEMBER); }; \
  p.set=[](Object& o,const Json& v){ if(!v.isNumber()||!std::isfinite(v.asNumber())||v.asNumber()!=std::floor(v.asNumber())) return false; o.particles->MEMBER=(int)std::max<double>(LO,std::min<double>(HI,v.asNumber())); return true; }; c.props.push_back(std::move(p)); }
#define V_PROP(KEY,LABEL,TYPE,MEMBER) { PropDef p; p.key=KEY; p.label=LABEL; p.type=TYPE; p.get=[](const Object& o){ return v3(o.particles->MEMBER); }; \
  p.set=[](Object& o,const Json& v){ Vec3 x; if(!fromV3(v,x)) return false; if(TYPE==PropType::Color3) x={std::max(0.f,std::min(1.f,x.x)),std::max(0.f,std::min(1.f,x.y)),std::max(0.f,std::min(1.f,x.z))}; else x={std::max(-1e4f,std::min(1e4f,x.x)),std::max(-1e4f,std::min(1e4f,x.y)),std::max(-1e4f,std::min(1e4f,x.z))}; o.particles->MEMBER=x; return true; }; c.props.push_back(std::move(p)); }
void appendStage9Schemas(std::vector<ComponentSchema>& v){
  { ComponentSchema c; c.name="ParticleEmitter";
    c.has=[](const Object& o){ return o.particles.has_value(); }; c.add=[](Object& o){ if(!o.particles) o.particles=ParticleEmitterC{}; }; c.remove=[](Object& o){ o.particles.reset(); };
    { PropDef p; p.key="texture"; p.label="Texture"; p.type=PropType::Path; p.pathKind="texture"; p.get=[](const Object& o){ return Json(o.particles->texture); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; std::string x=j.asString(); std::replace(x.begin(),x.end(),'\\','/'); o.particles->texture=x; return true; }; c.props.push_back(std::move(p)); }
    auto enumProp=[&](const char* key,const char* label,std::vector<std::string> opts,std::function<int(const Object&)> g,std::function<void(Object&,int)> s){
      PropDef p; p.key=key; p.label=label; p.type=PropType::Enum; p.options=opts; p.get=[g,opts](const Object& o){ return Json(opts[(size_t)g(o)]); };
      p.set=[s,opts](Object& o,const Json& j){ if(!j.isString()) return false; for(size_t i=0;i<opts.size();i++) if(opts[i]==j.asString()){ s(o,(int)i); return true; } return false; }; c.props.push_back(std::move(p)); };
    enumProp("blend","Blend",{"alpha","additive"},[](const Object& o){ return (int)o.particles->blend; },[](Object& o,int i){ o.particles->blend=(ParticleBlend)i; });
    enumProp("space","Simulation space",{"world","local"},[](const Object& o){ return (int)o.particles->space; },[](Object& o,int i){ o.particles->space=(ParticleSpace)i; });
    enumProp("shape","Emitter shape",{"point","sphere","box","cone","circle"},[](const Object& o){ return (int)o.particles->shape; },[](Object& o,int i){ o.particles->shape=(EmitShape)i; });
    I_PROP("maxParticles","Max particles",1,20000,maxParticles) F_PROP("rate","Emission rate (/s)",0.f,5000.f,rate) I_PROP("burstCount","Burst on start",0,5000,burstCount)
    F_PROP("duration","Duration (s)",.05f,3600.f,duration) B_PROP("loop","Loop",loop) B_PROP("playOnStart","Play on start",playOnStart) B_PROP("autoDestroy","Destroy when finished",autoDestroy) B_PROP("prewarm","Prewarm",prewarm)
    F_PROP("lifeMin","Lifetime min (s)",.02f,120.f,lifeMin) F_PROP("lifeMax","Lifetime max (s)",.02f,120.f,lifeMax) F_PROP("speedMin","Speed min",0.f,1000.f,speedMin) F_PROP("speedMax","Speed max",0.f,1000.f,speedMax)
    F_PROP("shapeSize","Shape size",0.f,1000.f,shapeSize) F_PROP("coneAngle","Cone angle (deg)",0.f,90.f,coneAngle)
    F_PROP("gravity","Gravity (x scene gravity)",-20.f,20.f,gravity) F_PROP("drag","Drag",0.f,50.f,drag) F_PROP("turbulence","Turbulence",0.f,100.f,turbulence) V_PROP("force","Constant force",PropType::Vec3,force)
    F_PROP("sizeStart","Size start",0.f,1000.f,sizeStart) F_PROP("sizeEnd","Size end",0.f,1000.f,sizeEnd) F_PROP("sizeVariance","Size variance",0.f,1.f,sizeVariance)
    F_PROP("rotationMin","Start rotation min (deg)",-360.f,360.f,rotationMin) F_PROP("rotationMax","Start rotation max (deg)",-360.f,360.f,rotationMax) F_PROP("rotationSpeed","Rotation speed (deg/s)",-3600.f,3600.f,rotationSpeed)
    V_PROP("colorStart","Color start",PropType::Color3,colorStart) V_PROP("colorEnd","Color end",PropType::Color3,colorEnd)
    F_PROP("alphaStart","Alpha start",0.f,1.f,alphaStart) F_PROP("alphaEnd","Alpha end",0.f,1.f,alphaEnd) F_PROP("fadeIn","Fade-in (fraction of life)",0.f,1.f,fadeIn) F_PROP("intensity","Intensity (HDR)",0.f,100.f,intensity)
    I_PROP("sheetCols","Sprite sheet columns",1,16,sheetCols) I_PROP("sheetRows","Sprite sheet rows",1,16,sheetRows) F_PROP("sheetFps","Sprite sheet fps (0 = over life)",0.f,120.f,sheetFps) B_PROP("gpu","Simulate on GPU (compute)",gpu)
    { PropDef p; p.key="seed"; p.label="Random seed"; p.type=PropType::Int; p.min=0; p.max=2147483647.f; p.get=[](const Object& o){ return Json((double)o.particles->seed); };
      p.set=[](Object& o,const Json& j){ if(!j.isNumber()||!std::isfinite(j.asNumber())) return false; double d=std::max(0.0,std::min(2147483647.0,std::floor(j.asNumber()))); o.particles->seed=(uint32_t)d; return true; }; c.props.push_back(std::move(p)); }
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Terrain";
    c.has=[](const Object& o){ return o.terrain.has_value(); }; c.add=[](Object& o){ if(!o.terrain) o.terrain=TerrainC{}; }; c.remove=[](Object& o){ o.terrain.reset(); };
    auto F=[&](const char* key,const char* label,float lo,float hi,float TerrainC::*m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Float; p.min=lo; p.max=hi; p.get=[m](const Object& o){ return Json(o.terrain.value().*m); };
      p.set=[m,lo,hi](Object& o,const Json& j){ if(!j.isNumber()||!std::isfinite(j.asNumber())) return false; o.terrain.value().*m=std::max(lo,std::min(hi,j.asFloat())); return true; }; c.props.push_back(std::move(p)); };
    auto I=[&](const char* key,const char* label,int lo,int hi,int TerrainC::*m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Int; p.min=(float)lo; p.max=(float)hi; p.get=[m](const Object& o){ return Json(o.terrain.value().*m); };
      p.set=[m,lo,hi](Object& o,const Json& j){ if(!j.isNumber()||!std::isfinite(j.asNumber())||j.asNumber()!=std::floor(j.asNumber())) return false; o.terrain.value().*m=(int)std::max<double>(lo,std::min<double>(hi,j.asNumber())); return true; }; c.props.push_back(std::move(p)); };
    { PropDef p; p.key="asset"; p.label="Terrain asset (.nxterrain)"; p.type=PropType::Path; p.pathKind="terrain"; p.get=[](const Object& o){ return Json(o.terrain->asset); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; std::string x=j.asString(); std::replace(x.begin(),x.end(),'\\','/'); o.terrain->asset=x; return true; }; c.props.push_back(std::move(p)); }
    { PropDef p; p.key="chunkCells"; p.label="Chunk size (cells)"; p.type=PropType::Enum; p.options={"16","32","64"}; p.get=[](const Object& o){ return Json(std::to_string(o.terrain->chunkCells)); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; const std::string s=j.asString(); if(s!="16"&&s!="32"&&s!="64") return false; o.terrain->chunkCells=std::stoi(s); return true; }; c.props.push_back(std::move(p)); }
    I("lodCount","LOD levels",1,5,&TerrainC::lodCount); F("lodDistance","LOD 0 distance (m)",1.f,1e5f,&TerrainC::lodDistance); F("drawDistance","Draw distance (m)",10.f,1e6f,&TerrainC::drawDistance);
    I("bakeResolution","Splat texture per chunk (px)",16,256,&TerrainC::bakeResolution); I("maxBuildsPerFrame","Chunk builds per frame",1,32,&TerrainC::maxBuildsPerFrame);
    { PropDef p; p.key="castShadows"; p.label="Cast shadows"; p.type=PropType::Bool; p.get=[](const Object& o){ return Json(o.terrain->castShadows); }; p.set=[](Object& o,const Json& j){ if(!j.isBool()) return false; o.terrain->castShadows=j.asBool(); return true; }; c.props.push_back(std::move(p)); }
    v.push_back(std::move(c)); }
}
}
