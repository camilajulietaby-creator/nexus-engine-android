// Property schemas of the Stage 9.3 components (Vegetation, Water). Same contract as Schemas9.cpp: Inspector, scene file, undo and play snapshots all go through these.
#include "World.h"
#include <algorithm>
#include <cmath>
namespace nx {
namespace {
Json v3(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }
bool fromV3(const Json& j,Vec3& o){ if(!j.isArray()||j.size()!=3) return false; for(int i=0;i<3;i++) if(!j.at(i).isNumber()||!std::isfinite(j.at(i).asNumber())) return false; o={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; return true; }
// Generic property builders over an optional component accessor A: (Object&)->T&.
template<class T,class A> struct B {
  ComponentSchema& c; A acc;
  void F(const char* key,const char* label,float lo,float hi,std::function<float&(T&)> m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Float; p.min=lo; p.max=hi;
    p.get=[m,this](const Object& o){ return Json(m(const_cast<T&>(acc(const_cast<Object&>(o))))); }; auto a=acc;
    p.set=[m,a,lo,hi](Object& o,const Json& j){ if(!j.isNumber()||!std::isfinite(j.asNumber())) return false; m(a(o))=std::max(lo,std::min(hi,j.asFloat())); return true; }; c.props.push_back(std::move(p)); }
  void I(const char* key,const char* label,int lo,int hi,std::function<int&(T&)> m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Int; p.min=(float)lo; p.max=(float)hi; auto a=acc;
    p.get=[m,a](const Object& o){ return Json(m(const_cast<T&>(a(const_cast<Object&>(o))))); };
    p.set=[m,a,lo,hi](Object& o,const Json& j){ if(!j.isNumber()||!std::isfinite(j.asNumber())||j.asNumber()!=std::floor(j.asNumber())) return false; m(a(o))=(int)std::max<double>(lo,std::min<double>(hi,j.asNumber())); return true; }; c.props.push_back(std::move(p)); }
  void Bo(const char* key,const char* label,std::function<bool&(T&)> m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Bool; auto a=acc;
    p.get=[m,a](const Object& o){ return Json(m(const_cast<T&>(a(const_cast<Object&>(o))))); };
    p.set=[m,a](Object& o,const Json& j){ if(!j.isBool()) return false; m(a(o))=j.asBool(); return true; }; c.props.push_back(std::move(p)); }
  void C(const char* key,const char* label,std::function<Vec3&(T&)> m){ PropDef p; p.key=key; p.label=label; p.type=PropType::Color3; auto a=acc;
    p.get=[m,a](const Object& o){ return v3(m(const_cast<T&>(a(const_cast<Object&>(o))))); };
    p.set=[m,a](Object& o,const Json& j){ Vec3 x; if(!fromV3(j,x)) return false; m(a(o))={std::max(0.f,std::min(1.f,x.x)),std::max(0.f,std::min(1.f,x.y)),std::max(0.f,std::min(1.f,x.z))}; return true; }; c.props.push_back(std::move(p)); }
};
}
void appendStage93Schemas(std::vector<ComponentSchema>& v){
  { ComponentSchema c; c.name="Vegetation";
    c.has=[](const Object& o){ return o.vegetation.has_value(); }; c.add=[](Object& o){ if(!o.vegetation) o.vegetation=VegetationC{}; }; c.remove=[](Object& o){ o.vegetation.reset(); };
    auto acc=[](Object& o)->VegetationC&{ return *o.vegetation; }; B<VegetationC,decltype(acc)> b{c,acc};
    { PropDef p; p.key="kind"; p.label="Kind"; p.type=PropType::Enum; p.options={"conifer","broadleaf","bush","grass","flower"}; p.get=[](const Object& o){ static const char* n[]={"conifer","broadleaf","bush","grass","flower"}; return Json(n[(int)o.vegetation->kind]); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; static const char* n[]={"conifer","broadleaf","bush","grass","flower"}; for(int i=0;i<5;i++) if(j.asString()==n[i]){ o.vegetation->kind=(VegKind)i; return true; } return false; }; c.props.push_back(std::move(p)); }
    b.I("seed","Seed",0,2000000000,[](VegetationC& x)->int&{ return x.seed; });
    b.F("areaX","Area X (m)",1.f,20000.f,[](VegetationC& x)->float&{ return x.areaX; }); b.F("areaZ","Area Z (m)",1.f,20000.f,[](VegetationC& x)->float&{ return x.areaZ; });
    b.F("density","Density (per 100 m2)",0.f,5000.f,[](VegetationC& x)->float&{ return x.density; }); b.I("maxInstances","Max instances",1,200000,[](VegetationC& x)->int&{ return x.maxInstances; });
    b.F("minScale","Min scale",.05f,50.f,[](VegetationC& x)->float&{ return x.minScale; }); b.F("maxScale","Max scale",.05f,50.f,[](VegetationC& x)->float&{ return x.maxScale; });
    b.F("maxSlope","Max slope (deg)",0.f,90.f,[](VegetationC& x)->float&{ return x.maxSlope; }); b.F("minHeight","Min height (world Y)",-1e5f,1e5f,[](VegetationC& x)->float&{ return x.minHeight; }); b.F("maxHeight","Max height (world Y)",-1e5f,1e5f,[](VegetationC& x)->float&{ return x.maxHeight; });
    b.F("alignToNormal","Align to ground normal",0.f,1.f,[](VegetationC& x)->float&{ return x.alignToNormal; }); b.F("clumping","Clumping",0.f,1.f,[](VegetationC& x)->float&{ return x.clumping; });
    b.I("terrainLayer","Only on terrain layer (-1 any)",-1,7,[](VegetationC& x)->int&{ return x.terrainLayer; }); b.F("layerMinWeight","Min layer weight",0.f,1.f,[](VegetationC& x)->float&{ return x.layerMinWeight; });
    b.C("colorA","Colour A",[](VegetationC& x)->Vec3&{ return x.colorA; }); b.C("colorB","Colour B (variation)",[](VegetationC& x)->Vec3&{ return x.colorB; }); b.C("trunkColor","Trunk / stem colour",[](VegetationC& x)->Vec3&{ return x.trunkColor; });
    b.F("drawDistance","Draw distance (m)",1.f,5000.f,[](VegetationC& x)->float&{ return x.drawDistance; }); b.F("lodDistance","LOD 1 distance (m)",1.f,5000.f,[](VegetationC& x)->float&{ return x.lodDistance; });
    b.I("maxVisible","Max visible instances",4,8000,[](VegetationC& x)->int&{ return x.maxVisible; }); b.Bo("castShadows","Cast shadows",[](VegetationC& x)->bool&{ return x.castShadows; }); b.F("windStrength","Wind strength",0.f,4.f,[](VegetationC& x)->float&{ return x.windStrength; });
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Water";
    c.has=[](const Object& o){ return o.water.has_value(); }; c.add=[](Object& o){ if(!o.water) o.water=WaterC{}; }; c.remove=[](Object& o){ o.water.reset(); };
    auto acc=[](Object& o)->WaterC&{ return *o.water; }; B<WaterC,decltype(acc)> b{c,acc};
    b.F("sizeX","Size X (m)",1.f,20000.f,[](WaterC& x)->float&{ return x.sizeX; }); b.F("sizeZ","Size Z (m)",1.f,20000.f,[](WaterC& x)->float&{ return x.sizeZ; }); b.I("gridCells","Grid cells per side",4,200,[](WaterC& x)->int&{ return x.gridCells; });
    b.F("choppiness","Choppiness",0.f,1.f,[](WaterC& x)->float&{ return x.choppiness; });
    for(int i=0;i<3;i++){ static const char* K[3][4]={{"wave1Amplitude","wave1Wavelength","wave1Direction","wave1Speed"},{"wave2Amplitude","wave2Wavelength","wave2Direction","wave2Speed"},{"wave3Amplitude","wave3Wavelength","wave3Direction","wave3Speed"}};
      static const char* L[3][4]={{"Wave 1 amplitude (m)","Wave 1 wavelength (m)","Wave 1 direction (deg)","Wave 1 speed (m/s)"},{"Wave 2 amplitude (m)","Wave 2 wavelength (m)","Wave 2 direction (deg)","Wave 2 speed (m/s)"},{"Wave 3 amplitude (m)","Wave 3 wavelength (m)","Wave 3 direction (deg)","Wave 3 speed (m/s)"}};
      b.F(K[i][0],L[i][0],0.f,10.f,[i](WaterC& x)->float&{ return x.waves[i].amplitude; }); b.F(K[i][1],L[i][1],.1f,500.f,[i](WaterC& x)->float&{ return x.waves[i].wavelength; });
      b.F(K[i][2],L[i][2],-360.f,360.f,[i](WaterC& x)->float&{ return x.waves[i].direction; }); b.F(K[i][3],L[i][3],0.f,50.f,[i](WaterC& x)->float&{ return x.waves[i].speed; }); }
    b.C("shallowColor","Shallow colour",[](WaterC& x)->Vec3&{ return x.shallowColor; }); b.C("deepColor","Deep colour",[](WaterC& x)->Vec3&{ return x.deepColor; }); b.C("foamColor","Foam colour",[](WaterC& x)->Vec3&{ return x.foamColor; });
    b.F("depthFade","Depth for full deep colour (m)",.05f,1000.f,[](WaterC& x)->float&{ return x.depthFade; }); b.F("shallowOpacity","Opacity (shallow)",0.f,1.f,[](WaterC& x)->float&{ return x.shallowOpacity; }); b.F("deepOpacity","Opacity (deep)",0.f,1.f,[](WaterC& x)->float&{ return x.deepOpacity; });
    b.F("roughness","Roughness",0.f,1.f,[](WaterC& x)->float&{ return x.roughness; }); b.F("specular","Specular",0.f,1.f,[](WaterC& x)->float&{ return x.specular; });
    b.F("foamWidth","Shore foam width (m of depth)",0.f,50.f,[](WaterC& x)->float&{ return x.foamWidth; }); b.F("foamAmount","Foam amount",0.f,1.f,[](WaterC& x)->float&{ return x.foamAmount; });
    b.I("bakeResolution","Colour texture (px)",16,512,[](WaterC& x)->int&{ return x.bakeResolution; }); b.Bo("animate","Animate waves",[](WaterC& x)->bool&{ return x.animate; }); b.F("animDistance","Animate within (m)",1.f,100000.f,[](WaterC& x)->float&{ return x.animDistance; }); b.Bo("castShadows","Cast shadows",[](WaterC& x)->bool&{ return x.castShadows; });
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Environment";
    c.has=[](const Object& o){ return o.environment.has_value(); }; c.add=[](Object& o){ if(!o.environment) o.environment=EnvironmentC{}; }; c.remove=[](Object& o){ o.environment.reset(); };
    auto acc=[](Object& o)->EnvironmentC&{ return *o.environment; }; B<EnvironmentC,decltype(acc)> b{c,acc};
    static const char* W[]={"clear","cloudy","overcast","rain","storm","snow","fog"};
    { PropDef p; p.key="weather"; p.label="Weather"; p.type=PropType::Enum; p.options={"clear","cloudy","overcast","rain","storm","snow","fog"}; p.get=[](const Object& o){ return Json(W[(int)o.environment->weather]); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; for(int i=0;i<7;i++) if(j.asString()==W[i]){ o.environment->weather=(WeatherKind)i; return true; } return false; }; c.props.push_back(std::move(p)); }
    b.Bo("enabled","Enabled",[](EnvironmentC& x)->bool&{ return x.enabled; }); b.Bo("autoAdvance","Advance time",[](EnvironmentC& x)->bool&{ return x.autoAdvance; }); b.Bo("lightning","Lightning in storms",[](EnvironmentC& x)->bool&{ return x.lightning; });
    b.F("timeOfDay","Time of day (h)",0.f,24.f,[](EnvironmentC& x)->float&{ return x.timeOfDay; }); b.F("dayLengthMinutes","Day length (real min, 0 = frozen)",0.f,1440.f,[](EnvironmentC& x)->float&{ return x.dayLengthMinutes; });
    b.F("latitude","Latitude (deg)",-90.f,90.f,[](EnvironmentC& x)->float&{ return x.latitude; }); b.F("dayOfYear","Day of year",1.f,365.f,[](EnvironmentC& x)->float&{ return x.dayOfYear; }); b.F("northDeg","North (deg)",-360.f,360.f,[](EnvironmentC& x)->float&{ return x.northDeg; });
    b.F("transitionSeconds","Weather transition (s)",0.f,600.f,[](EnvironmentC& x)->float&{ return x.transitionSeconds; });
    b.F("windDirection","Wind direction (deg)",-360.f,360.f,[](EnvironmentC& x)->float&{ return x.windDirection; }); b.F("windStrength","Wind strength",0.f,4.f,[](EnvironmentC& x)->float&{ return x.windStrength; });
    b.F("precipitationScale","Precipitation amount",0.f,2.f,[](EnvironmentC& x)->float&{ return x.precipitationScale; }); b.F("fogScale","Fog amount",0.f,4.f,[](EnvironmentC& x)->float&{ return x.fogScale; });
    b.F("lightningInterval","Mean time between strikes (s)",1.f,300.f,[](EnvironmentC& x)->float&{ return x.lightningInterval; }); b.F("thunderVolume","Thunder volume",0.f,2.f,[](EnvironmentC& x)->float&{ return x.thunderVolume; });
    b.F("nightAmbient","Night ambient",0.f,1.f,[](EnvironmentC& x)->float&{ return x.nightAmbient; }); b.F("moonPhase","Moon phase (0 new, .5 full)",0.f,1.f,[](EnvironmentC& x)->float&{ return x.moonPhase; }); b.F("sunIntensity","Sun intensity",0.f,20.f,[](EnvironmentC& x)->float&{ return x.sunIntensity; });
    b.I("maxPrecipParticles","Max precipitation particles",100,10000,[](EnvironmentC& x)->int&{ return x.maxPrecipParticles; });
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Buoyancy";
    c.has=[](const Object& o){ return o.buoyancy.has_value(); }; c.add=[](Object& o){ if(!o.buoyancy) o.buoyancy=BuoyancyC{}; }; c.remove=[](Object& o){ o.buoyancy.reset(); };
    auto acc=[](Object& o)->BuoyancyC&{ return *o.buoyancy; }; B<BuoyancyC,decltype(acc)> b{c,acc};
    b.Bo("enabled","Enabled",[](BuoyancyC& x)->bool&{ return x.enabled; });
    b.F("density","Object density (kg/m3)",10.f,20000.f,[](BuoyancyC& x)->float&{ return x.density; }); b.F("fluidDensity","Fluid density (kg/m3)",100.f,5000.f,[](BuoyancyC& x)->float&{ return x.fluidDensity; });
    b.F("sizeX","Volume size X",.05f,200.f,[](BuoyancyC& x)->float&{ return x.sizeX; }); b.F("sizeY","Volume size Y",.05f,200.f,[](BuoyancyC& x)->float&{ return x.sizeY; }); b.F("sizeZ","Volume size Z",.05f,200.f,[](BuoyancyC& x)->float&{ return x.sizeZ; });
    b.I("samples","Samples per axis",2,5,[](BuoyancyC& x)->int&{ return x.samples; });
    b.F("linearDrag","Water drag",0.f,50.f,[](BuoyancyC& x)->float&{ return x.linearDrag; }); b.F("angularDrag","Water angular drag",0.f,50.f,[](BuoyancyC& x)->float&{ return x.angularDrag; });
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="LodGroup";
    c.has=[](const Object& o){ return o.lod.has_value(); }; c.add=[](Object& o){ if(!o.lod) o.lod=LodGroupC{}; }; c.remove=[](Object& o){ o.lod.reset(); };
    auto acc=[](Object& o)->LodGroupC&{ return *o.lod; }; B<LodGroupC,decltype(acc)> b{c,acc};
    b.Bo("enabled","Enabled",[](LodGroupC& x)->bool&{ return x.enabled; });
    b.F("bias","LOD bias (>1 keeps detail longer)",.05f,20.f,[](LodGroupC& x)->float&{ return x.bias; });
    { PropDef p; p.key="mode"; p.label="Switch by"; p.type=PropType::Enum; p.options={"inherit","screenSize","distance"};
      p.get=[](const Object& o){ static const char* n[]={"inherit","screenSize","distance"}; return Json(n[(int)o.lod->mode]); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; static const char* n[]={"inherit","screenSize","distance"}; for(int i=0;i<3;i++) if(j.asString()==n[i]){ o.lod->mode=(LodModeC)i; return true; } return false; }; c.props.push_back(p); }
    b.Bo("customThresholds","Custom thresholds",[](LodGroupC& x)->bool&{ return x.customThresholds; });
    b.F("screen1","Screen size: LOD1 below",0.f,1.f,[](LodGroupC& x)->float&{ return x.screen1; }); b.F("screen2","Screen size: LOD2 below",0.f,1.f,[](LodGroupC& x)->float&{ return x.screen2; }); b.F("screen3","Screen size: LOD3 below",0.f,1.f,[](LodGroupC& x)->float&{ return x.screen3; });
    b.F("dist1","Distance: LOD1 beyond (m)",0.f,1e5f,[](LodGroupC& x)->float&{ return x.dist1; }); b.F("dist2","Distance: LOD2 beyond (m)",0.f,1e5f,[](LodGroupC& x)->float&{ return x.dist2; }); b.F("dist3","Distance: LOD3 beyond (m)",0.f,1e5f,[](LodGroupC& x)->float&{ return x.dist3; });
    { PropDef p; p.key="crossFade"; p.label="Cross-fade"; p.type=PropType::Enum; p.options={"inherit","on","off"};
      p.get=[](const Object& o){ static const char* n[]={"inherit","on","off"}; return Json(n[(int)o.lod->crossFade]); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; static const char* n[]={"inherit","on","off"}; for(int i=0;i<3;i++) if(j.asString()==n[i]){ o.lod->crossFade=(LodFadeC)i; return true; } return false; }; c.props.push_back(p); }
    b.I("shadowOffset","Shadow LOD offset (-1 inherit)",-1,3,[](LodGroupC& x)->int&{ return x.shadowOffset; });
    b.F("cullScreenSize","Cull below screen size (0 inherit/off)",0.f,1.f,[](LodGroupC& x)->float&{ return x.cullScreenSize; });
    v.push_back(std::move(c)); }
}
}
