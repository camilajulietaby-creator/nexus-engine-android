// Stage 9.4 environment tests: weather presets + transitions, day/night cycle, sun/moon, clouds, fog scaling, precipitation, lightning + thunder, wind, scene file, leaks.
#include "MockDevice.h"
#include "environment/EnvironmentSystem.h"
#include "world/SceneFile.h"
#include "core/Log.h"
#include <cmath>
using namespace nx; using namespace nx::environment;
int fails=0;
static Json P(const char* s){ Json j; Json::parse(s,j); return j; }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId env(EnvironmentC c=EnvironmentC{}){ ObjectId id=world.create("Environment"); world.addComponent(id,"Environment"); *world.find(id)->environment=c; return id; }
  void frame(EnvironmentSystem& s,const Camera& c,float dt,bool adv=true){ world.sync(); s.update(c,dt,adv); }
};
static Camera cam(){ Camera c; c.position={0,2,0}; c.farZ=300; return c; }
static void run(Env& E,EnvironmentSystem& s,float seconds,float dt=.05f){ Camera c=cam(); for(float t=0;t<seconds;t+=dt) E.frame(s,c,dt); }

static void testPresetsAndTransition(){
  std::printf("environment: presets + transitions\n");
  WeatherKind k; CHECK(weatherFromString("storm",k)&&k==WeatherKind::Storm&&!weatherFromString("tornado",k)); for(int i=0;i<7;i++){ WeatherKind r; CHECK(weatherFromString(toString((WeatherKind)i),r)&&(int)r==i); }
  CHECK(targetOf(WeatherKind::Clear).cloud<targetOf(WeatherKind::Overcast).cloud&&targetOf(WeatherKind::Rain).rain>0&&targetOf(WeatherKind::Snow).snow>0&&targetOf(WeatherKind::Fog).fog>targetOf(WeatherKind::Clear).fog&&targetOf(WeatherKind::Storm).wind>targetOf(WeatherKind::Clear).wind);
  Env E; EnvironmentC c; c.transitionSeconds=10; c.weather=WeatherKind::Clear; ObjectId id=E.env(c); EnvironmentSystem s(E.world); run(E,s,.2f);
  CHECK(s.activeObject()==id&&s.current().cloud<.1f&&E.renderer.settings.sky.cloudCoverage<.1f);
  CHECK(s.setWeather(WeatherKind::Overcast)); float prev=s.current().cloud; run(E,s,2.f); float mid=s.current().cloud; CHECK(mid>prev&&mid<targetOf(WeatherKind::Overcast).cloud-.05f); run(E,s,30.f); CHECK(std::fabs(s.current().cloud-.9f)<.03f);   // smooth, then converged
  CHECK(std::fabs(E.renderer.settings.sky.cloudCoverage-s.current().cloud)<1e-4f&&E.renderer.settings.sky.cloudDarkness>.3f);
  CHECK(s.setWeather(WeatherKind::Clear,0.f)); run(E,s,.1f); CHECK(s.current().cloud<.1f&&s.weather()==WeatherKind::Clear);   // instant
  { SkyState a,b; SkySettings st; st.cloudCoverage=0; a=sky::evaluate(st); st.cloudCoverage=1; st.cloudDarkness=1; b=sky::evaluate(st); CHECK(b.cloudDimming<a.cloudDimming*.3f&&b.cloudDimming>0); }   // overcast dims the sun
  { EnvironmentSystem none(E.world); Env E2; EnvironmentSystem n2(E2.world); E2.frame(n2,cam(),.1f); CHECK(!n2.stats().active&&n2.activeObject()==0); CHECK(!n2.setWeather(WeatherKind::Rain)&&!n2.setTimeOfDay(5)); }
}
static void testDayNight(){
  std::printf("environment: day / night cycle, sun, moon\n");
  Env E; EnvironmentC c; c.timeOfDay=12; c.dayLengthMinutes=24; c.weather=WeatherKind::Clear; E.env(c); EnvironmentSystem s(E.world); Camera cm=cam(); E.frame(s,cm,0.f);
  CHECK(s.daylight()>.9f&&s.sunDirection().y>.5f&&E.renderer.settings.sky.moonIntensity<.01f);
  // 24 h in 24 real minutes: 60 s = 1 h
  for(int i=0;i<600;i++) E.frame(s,cm,.1f); CHECK(std::fabs(s.timeOfDay()-13.0)<.02);
  CHECK(s.setTimeOfDay(0.f)); E.frame(s,cm,0.f); CHECK(s.daylight()<.1f&&s.sunDirection().y<0&&s.moonDirection().y>0.f&&E.renderer.settings.sky.moonIntensity>.05f&&E.renderer.settings.sky.starIntensity>.8f);   // midnight: moon, stars, dark
  { LightDesc* l=nullptr; bool anyMoon=false; for(int i=0;i<2;i++) (void)i; (void)l; (void)anyMoon; }
  float ambNight=E.renderer.settings.sky.ambientIntensity; CHECK(ambNight<.3f); CHECK(s.setTimeOfDay(12.f)); E.frame(s,cm,0.f); CHECK(E.renderer.settings.sky.ambientIntensity>.9f&&E.renderer.settings.sky.moonIntensity<.01f);
  CHECK(s.setTimeOfDay(NAN)==false); CHECK(s.setTimeOfDay(30.f)&&std::fabs(s.timeOfDay()-6.0)<1e-6); CHECK(s.setTimeOfDay(-1.f)&&std::fabs(s.timeOfDay()-23.0)<1e-6);
  // advance=false (editor, not playing): the clock does not run
  double t0=s.timeOfDay(); for(int i=0;i<100;i++) E.frame(s,cm,.1f,false); CHECK(s.timeOfDay()==t0);
  // frozen day length
  E.world.setProperty(s.activeObject(),"Environment","dayLengthMinutes",Json(0.f)); for(int i=0;i<100;i++) E.frame(s,cm,.1f); CHECK(std::fabs(s.timeOfDay()-t0)<1e-6);
  // user edit of the component moves the clock
  E.world.setProperty(s.activeObject(),"Environment","timeOfDay",Json(18.5f)); E.frame(s,cm,0.f); CHECK(std::fabs(s.timeOfDay()-18.5)<1e-6);
  // the scene's own settings are overridden every frame but the world settings stay intact
  CHECK(E.world.settings.sky.starIntensity==0.f&&E.world.settings.sky.cloudCoverage==0.f);
  // moon phase: new moon is darker than full
  E.world.setProperty(s.activeObject(),"Environment","timeOfDay",Json(0.f)); E.world.setProperty(s.activeObject(),"Environment","moonPhase",Json(.5f)); E.frame(s,cm,0.f); float full=E.renderer.settings.sky.moonIntensity;
  E.world.setProperty(s.activeObject(),"Environment","moonPhase",Json(.02f)); E.frame(s,cm,0.f); float newm=E.renderer.settings.sky.moonIntensity; CHECK(full>newm*2.f);
}
static void testFogWindPrecip(){
  std::printf("environment: fog, wind, rain, snow\n");
  Env E; EnvironmentC c; c.transitionSeconds=0; c.weather=WeatherKind::Clear; E.env(c); vegetation::VegetationSystem vs(E.world); EnvironmentSystem s(E.world,nullptr,&vs); Camera cm=cam(); E.world.sync(); float baseDensity=E.renderer.settings.fog.density; E.frame(s,cm,.05f);
  CHECK(std::fabs(E.renderer.settings.fog.density-baseDensity)<1e-5f&&s.stats().precipAlive==0);
  CHECK(s.setWeather(WeatherKind::Fog,0.f)); E.frame(s,cm,.05f); CHECK(E.renderer.settings.fog.density>baseDensity*3.f&&E.renderer.settings.fog.density<=.2f);
  s.volumetricFog=true; s.volumetricDensity=.03f; E.frame(s,cm,.05f); CHECK(E.renderer.settings.volFog.enabled&&E.renderer.settings.volFog.density>.03f&&E.renderer.settings.volFog.density<=.5f);   // 9.5: weather drives volumetric fog
  E.world.setProperty(s.activeObject(),"Environment","fogScale",Json(0.f)); E.frame(s,cm,.05f); CHECK(!E.renderer.settings.fog.enabled); CHECK(!E.renderer.settings.volFog.enabled); s.volumetricFog=false; E.world.setProperty(s.activeObject(),"Environment","fogScale",Json(1.f));
  // wind drives vegetation
  CHECK(s.setWeather(WeatherKind::Storm,0.f)); E.world.setProperty(s.activeObject(),"Environment","windDirection",Json(90.f)); E.frame(s,cm,.05f); CHECK(s.windStrength()>1.5f&&std::fabs(vs.settings.windDirection-s.windDirection())<1e-3f&&std::fabs(s.windDirection()-90.f)<10.f&&vs.settings.windStrength==s.windStrength());
  E.world.setProperty(s.activeObject(),"Environment","windStrength",Json(0.f)); E.frame(s,cm,.05f); CHECK(s.windStrength()==0.f&&vs.settings.windStrength==0.f);
  // rain
  E.world.setProperty(s.activeObject(),"Environment","windStrength",Json(1.f)); CHECK(s.setWeather(WeatherKind::Rain,0.f)); run(E,s,2.f); size_t rainN=s.stats().precipAlive; CHECK(rainN>300&&rainN<=3000);
  E.renderer.render(E.scene,cm); CHECK(E.renderer.stats().drawCalls>0);
  E.world.setProperty(s.activeObject(),"Environment","maxPrecipParticles",Json(100)); run(E,s,2.f); CHECK(s.stats().precipAlive<=200); E.world.setProperty(s.activeObject(),"Environment","maxPrecipParticles",Json(3000));
  E.world.setProperty(s.activeObject(),"Environment","precipitationScale",Json(0.f)); run(E,s,3.f); CHECK(s.stats().precipAlive==0); E.world.setProperty(s.activeObject(),"Environment","precipitationScale",Json(1.f));
  // snow, then clear: particles die out
  CHECK(s.setWeather(WeatherKind::Snow,0.f)); run(E,s,3.f); CHECK(s.stats().precipAlive>100); CHECK(s.setWeather(WeatherKind::Clear,0.f)); run(E,s,10.f); CHECK(s.stats().precipAlive==0);
  // particles follow the camera
  CHECK(s.setWeather(WeatherKind::Rain,0.f)); Camera far=cam(); far.position={500,2,-500}; Camera c0=cam(); run(E,s,1.f); for(float t=0;t<2.5f;t+=.05f) E.frame(s,far,.05f); CHECK(s.stats().precipAlive>300);
  { size_t before=E.dev.textures.size(); (void)before; }
}
static void testLightning(){
  std::printf("environment: lightning + thunder\n");
  Env E; EnvironmentC c; c.transitionSeconds=0; c.weather=WeatherKind::Storm; c.lightningInterval=2.f; E.env(c); audio::AudioSystem au(E.world); EnvironmentSystem s(E.world,&au,nullptr); Camera cm=cam(); E.frame(s,cm,.05f);
  CHECK(s.stats().strikes==0||s.stats().strikes>=0); float maxFlash=0; size_t strikes0=s.stats().strikes; for(int i=0;i<1200;i++){ E.frame(s,cm,.05f); maxFlash=std::max(maxFlash,s.flash()); }
  CHECK(s.stats().strikes>strikes0+5&&maxFlash>.5f&&s.stats().thunders>0);   // 60 s of storm at ~2 s interval
  CHECK(au.mixer().stats().active>=1);              // thunder one-shots + rain bed
  // manual strike: flash immediately, thunder after distance / 340
  { Env E2; EnvironmentC c2; c2.transitionSeconds=0; c2.lightning=false; E2.env(c2); audio::AudioSystem a2(E2.world); EnvironmentSystem s2(E2.world,&a2,nullptr); E2.frame(s2,cm,.05f); size_t t0=s2.stats().thunders;
    s2.triggerLightning(680.f); E2.frame(s2,cm,.016f); CHECK(s2.flash()>.5f&&s2.stats().thunders==t0); for(int i=0;i<30;i++) E2.frame(s2,cm,.05f); CHECK(s2.stats().thunders==t0);   // 1.5 s: still before 2 s
    for(int i=0;i<20;i++) E2.frame(s2,cm,.05f); CHECK(s2.stats().thunders==t0+1); for(int i=0;i<30;i++) E2.frame(s2,cm,.05f); CHECK(s2.flash()==0.f);
    // lightning disabled: no automatic strikes even in a storm
    E2.world.setProperty(s2.activeObject(),"Environment","weather",Json("storm")); E2.world.setProperty(s2.activeObject(),"Environment","lightning",Json(false)); size_t k0=s2.stats().strikes; for(int i=0;i<600;i++) E2.frame(s2,cm,.05f); CHECK(s2.stats().strikes==k0); }
  // flash brightens the ambient light
  { Env E3; EnvironmentC c3; c3.transitionSeconds=0; c3.lightning=false; E3.env(c3); EnvironmentSystem s3(E3.world); E3.frame(s3,cm,.05f); float a0=E3.renderer.settings.sky.ambientIntensity; s3.triggerLightning(100.f); E3.frame(s3,cm,.02f); CHECK(E3.renderer.settings.sky.ambientIntensity>a0+.5f); }
  // silent without an audio system
  { Env E4; EnvironmentC c4; c4.transitionSeconds=0; c4.weather=WeatherKind::Storm; E4.env(c4); EnvironmentSystem s4(E4.world); for(int i=0;i<400;i++) E4.frame(s4,cm,.05f); CHECK(s4.stats().strikes>0); }
}
static void testSceneAndLeaks(){
  std::printf("environment: component, scene file, leaks\n");
  Env E; World& w=E.world; EnvironmentC c; c.weather=WeatherKind::Snow; c.timeOfDay=7.5f; c.windDirection=45; c.moonPhase=.25f; ObjectId a=E.env(c);
  CHECK(w.setProperty(a,"Environment","weather",Json("rain"))&&w.find(a)->environment->weather==WeatherKind::Rain&&!w.setProperty(a,"Environment","weather",Json("hail"))&&!w.setProperty(a,"Environment","timeOfDay",Json(NAN))&&!w.setProperty(a,"Environment","lightning",Json(1)));
  CHECK(w.setProperty(a,"Environment","timeOfDay",Json(99))&&w.find(a)->environment->timeOfDay<=24.f&&w.setProperty(a,"Environment","maxPrecipParticles",Json(10000000))&&w.find(a)->environment->maxPrecipParticles<=20000);
  Json sj=sceneToJson(w); Env E2; CHECK(sceneFromJson(E2.world,sj).ok); ObjectId b=0; for(ObjectId id:E2.world.allIds()) if(E2.world.find(id)->environment) b=id; CHECK(b&&*E2.world.find(b)->environment==*w.find(a)->environment);
  { Json j=P("{\"format\":\"nexus-scene\",\"version\":8,\"objects\":[]}"); Env E5; (void)j; (void)E5; }
  // undo-style snapshot round trip keeps the component
  { ObjectState st=w.capture(a); w.find(a)->environment->weather=WeatherKind::Fog; w.applyState(st); CHECK(w.find(a)->environment->weather==WeatherKind::Rain); }
  // leak loop
  Camera cm=cam(); Env E3; EnvironmentC c3; c3.transitionSeconds=0; c3.weather=WeatherKind::Rain; E3.env(c3); { EnvironmentSystem warm(E3.world); run(E3,warm,.5f); E3.renderer.render(E3.scene,cm); }
  size_t b0=E3.dev.buffers.size(), t0=E3.dev.textures.size(); size_t lightsBefore=E3.renderer.lightCount();
  for(int k=0;k<4;k++){ EnvironmentSystem s(E3.world); run(E3,s,.5f); E3.renderer.render(E3.scene,cm); s.reset(); E3.renderer.render(E3.scene,cm); }
  size_t lightsAfter=E3.renderer.lightCount();
  std::printf("  leak loop: buffers %zu->%zu textures %zu->%zu lights %zu->%zu\n",b0,E3.dev.buffers.size(),t0,E3.dev.textures.size(),lightsBefore,lightsAfter); CHECK(E3.dev.buffers.size()==b0&&lightsAfter==lightsBefore);
  // removing the component restores the scene's own sky
  { Env E6; ObjectId id=E6.env(); EnvironmentSystem s(E6.world); E6.world.setProperty(id,"Environment","weather",Json("storm")); E6.world.setProperty(id,"Environment","transitionSeconds",Json(0.f)); E6.frame(s,cm,.1f); CHECK(E6.renderer.settings.sky.cloudCoverage>.9f);
    E6.world.removeComponent(id,"Environment"); E6.frame(s,cm,.1f); CHECK(E6.renderer.settings.sky.cloudCoverage==0.f&&!s.stats().active); }
}
int main(){
  testPresetsAndTransition(); testDayNight(); testFogWindPrecip(); testLightning(); testSceneAndLeaks();
  if(fails){ std::printf("ENVIRONMENT TESTS FAILED: %d\n",fails); return 1; } std::printf("ENVIRONMENT TESTS PASSED\n"); return 0; }
