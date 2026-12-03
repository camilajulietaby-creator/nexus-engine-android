#include "MaterialAsset.h"
#include "../core/FileIO.h"
#include <cstdio>
#include <filesystem>
namespace nx {
static const char* kSlotKeys[kTextureSlotCount]={"baseColor","normal","metallic","roughness","ao","emissive"};
const char* textureSlotKey(TextureSlot s){ return kSlotKeys[(size_t)s<kTextureSlotCount?(size_t)s:0]; }
static Json arr3(const float* v){ Json a=Json::array(); for(int i=0;i<3;i++) a.push(v[i]); return a; }
static Json arr2(const float* v){ Json a=Json::array(); for(int i=0;i<2;i++) a.push(v[i]); return a; }
static void rd(const Json& j,float* out,int n){ if(j.isArray()&&(int)j.size()>=n) for(int i=0;i<n;i++) out[i]=j.at(i).asFloat(out[i]); }
static float clampf(float v,float lo,float hi){ return v<lo?lo:(v>hi?hi:v); }
Json MaterialAsset::toJson()const{
  Json j=Json::object(); j.set("format","nexus-material"); j.set("version",1); j.set("name",name);
  Json p=Json::object(); p.set("baseColor",arr3(baseColor)); p.set("opacity",opacity); p.set("metallic",metallic); p.set("roughness",roughness);
  p.set("specular",specular); p.set("emissiveColor",arr3(emissive)); p.set("emissiveIntensity",emissiveIntensity);
  p.set("normalStrength",normalStrength); p.set("aoStrength",aoStrength); p.set("alphaCutoff",alphaCutoff);
  p.set("uvTiling",arr2(uvTiling)); p.set("uvOffset",arr2(uvOffset)); j.set("parameters",p);
  Json t=Json::object(); for(uint32_t i=0;i<kTextureSlotCount;i++) if(!textures[i].empty()) t.set(kSlotKeys[i],textures[i]); j.set("textures",t);
  j.set("blend",blend==BlendMode::Opaque?"opaque":(blend==BlendMode::Masked?"masked":"translucent")); j.set("twoSided",twoSided);
  return j;
}
bool MaterialAsset::fromJson(const Json& j,MaterialAsset& out,std::string* err){
  if(!j.isObject()||j["format"].asString()!="nexus-material"){ if(err)*err="not a nexus-material file"; return false; }
  int ver=j["version"].asInt(0); if(ver<1||ver>1){ if(err)*err="unsupported material version "+std::to_string(ver); return false; }
  MaterialAsset m; m.name=j["name"].asString("Material");
  const Json& p=j["parameters"];
  rd(p["baseColor"],m.baseColor,3); rd(p["emissiveColor"],m.emissive,3); rd(p["uvTiling"],m.uvTiling,2); rd(p["uvOffset"],m.uvOffset,2);
  m.opacity=clampf(p["opacity"].asFloat(m.opacity),0,1); m.metallic=clampf(p["metallic"].asFloat(m.metallic),0,1);
  m.roughness=clampf(p["roughness"].asFloat(m.roughness),0,1); m.specular=clampf(p["specular"].asFloat(m.specular),0,1);
  m.emissiveIntensity=clampf(p["emissiveIntensity"].asFloat(m.emissiveIntensity),0,1000.f);
  m.normalStrength=clampf(p["normalStrength"].asFloat(1),0,4); m.aoStrength=clampf(p["aoStrength"].asFloat(1),0,1); m.alphaCutoff=clampf(p["alphaCutoff"].asFloat(.5f),0,1);
  for(int i=0;i<3;i++){ m.baseColor[i]=clampf(m.baseColor[i],0,1); m.emissive[i]=clampf(m.emissive[i],0,1); }
  const Json& t=j["textures"]; for(uint32_t i=0;i<kTextureSlotCount;i++) m.textures[i]=t[kSlotKeys[i]].asString();
  std::string b=j["blend"].asString("opaque"); m.blend=b=="masked"?BlendMode::Masked:(b=="translucent"?BlendMode::Translucent:BlendMode::Opaque);
  m.twoSided=j["twoSided"].asBool(false); out=m; return true;
}
bool MaterialAsset::operator==(const MaterialAsset& o)const{ return toJson()==o.toJson(); }
bool saveMaterialAsset(const std::string& absPath,const MaterialAsset& m,std::string* err){
  namespace fs=std::filesystem; std::error_code ec; fs::path p(absPath);
  if(p.has_parent_path()) fs::create_directories(p.parent_path(),ec);
  std::string tmp=absPath+".tmp"; std::string text=m.toJson().dump(2)+"\n";
  FILE* f=std::fopen(tmp.c_str(),"wb"); if(!f){ if(err)*err="cannot write "+tmp; return false; }
  bool ok=std::fwrite(text.data(),1,text.size(),f)==text.size(); ok=(std::fclose(f)==0)&&ok;
  if(ok){ fs::rename(tmp,p,ec); ok=!ec; }
  if(!ok){ fs::remove(tmp,ec); if(err)*err="cannot save "+absPath; }
  return ok;
}
bool loadMaterialAsset(const std::string& absPath,MaterialAsset& out,std::string* err){
  std::string text; if(!readWholeFile(absPath,text,err)) return false;
  Json j; std::string e; if(!Json::parse(text,j,&e)){ if(err)*err=absPath+": "+e; return false; }
  if(!MaterialAsset::fromJson(j,out,&e)){ if(err)*err=absPath+": "+e; return false; }
  return true;
}
}
