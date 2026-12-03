// Stage 9.1 audio tests: WAV decoding (valid + hostile), attenuation / panning maths, mixer (pitch, loop, voices, stealing, ramps, clipping, threads), AudioSystem on a World.
#include "MockDevice.h"
#include "audio/AudioSystem.h"
#include "core/Log.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <thread>
using namespace nx; using namespace nx::audio; namespace fs=std::filesystem;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static std::shared_ptr<AudioClip> dc(float v,size_t n=48000,int rate=48000,int ch=1){ auto c=std::make_shared<AudioClip>(); c->channels=ch; c->sampleRate=rate; c->data.assign(n*ch,v); return c; }
static float rms(const std::vector<float>& v,size_t ch=0){ double s=0; size_t n=0; for(size_t i=ch;i<v.size();i+=2){ s+=v[i]*v[i]; n++; } return n?(float)std::sqrt(s/n):0.f; }
static bool logHas(const std::string& n,LogLevel l=LogLevel::Error){ for(auto& e:Log::instance().snapshot(l)) if(e.message.find(n)!=std::string::npos) return true; return false; }

static void testWav(){
  std::printf("wav decoding\n");
  AudioClip c=makeTone(440,.5f,44100); CHECK(c.frames()==22050&&c.sampleRate==44100&&near((float)c.duration(),.5f)); auto b=encodeWav16(c); AudioClip d; std::string e; CHECK(loadWav(b.data(),b.size(),d,&e)&&d.frames()==c.frames()&&d.sampleRate==44100&&d.channels==1);
  float maxErr=0; for(size_t i=0;i<c.data.size();i++) maxErr=std::max(maxErr,std::fabs(c.data[i]-d.data[i])); CHECK(maxErr<1e-3f);
  AudioClip st; st.channels=2; st.sampleRate=22050; st.data={.5f,-.5f,.25f,-.25f}; b=encodeWav16(st); CHECK(loadWav(b.data(),b.size(),d,&e)&&d.channels==2&&d.frames()==2&&near(d.data[0],.5f,1e-3f)&&near(d.data[1],-.5f,1e-3f));
  // other encodings by patching the header: 8-bit, 24-bit, float32
  auto mk=[&](uint16_t fmt,uint16_t bits,const std::vector<uint8_t>& payload,uint16_t ch=1){ std::vector<uint8_t> o; auto w32=[&](uint32_t v){ for(int i=0;i<4;i++) o.push_back((uint8_t)(v>>(8*i))); }; auto w16=[&](uint16_t v){ o.push_back((uint8_t)v); o.push_back((uint8_t)(v>>8)); };
    o.insert(o.end(),{'R','I','F','F'}); w32(36+(uint32_t)payload.size()); o.insert(o.end(),{'W','A','V','E','f','m','t',' '}); w32(16); w16(fmt); w16(ch); w32(8000); w32(8000u*ch*bits/8); w16((uint16_t)(ch*bits/8)); w16(bits); o.insert(o.end(),{'d','a','t','a'}); w32((uint32_t)payload.size()); o.insert(o.end(),payload.begin(),payload.end()); return o; };
  auto w8=mk(1,8,{0,128,255}); CHECK(loadWav(w8.data(),w8.size(),d,&e)&&d.frames()==3&&near(d.data[0],-1)&&near(d.data[1],0)&&near(d.data[2],.992f,.01f));
  auto w24=mk(1,24,{0,0,0x40, 0,0,0xC0}); CHECK(loadWav(w24.data(),w24.size(),d,&e)&&near(d.data[0],.5f)&&near(d.data[1],-.5f));
  float f[2]={.25f,2.f}; std::vector<uint8_t> fb((uint8_t*)f,(uint8_t*)f+8); auto wf=mk(3,32,fb); CHECK(loadWav(wf.data(),wf.size(),d,&e)&&near(d.data[0],.25f)&&near(d.data[1],1.f));              // float clamped
  float nanv[1]={NAN}; std::vector<uint8_t> nb((uint8_t*)nanv,(uint8_t*)nanv+4); auto wn=mk(3,32,nb); CHECK(loadWav(wn.data(),wn.size(),d,&e)&&d.data[0]==0.f);
  // hostile input
  CHECK(!loadWav(nullptr,0,d,&e)&&!loadWav(b.data(),5,d,&e)&&e.find("RIFF")!=std::string::npos); auto bad=b; bad[8]='X'; CHECK(!loadWav(bad.data(),bad.size(),d,&e));
  CHECK(!loadWav(mk(2,16,{0,0}).data(),mk(2,16,{0,0}).size(),d,&e)&&e.find("encoding")!=std::string::npos); { auto v=mk(1,12,{0,0}); CHECK(!loadWav(v.data(),v.size(),d,&e)&&e.find("bit depth")!=std::string::npos); }
  { auto v=mk(1,16,{0,0,0,0},3); CHECK(!loadWav(v.data(),v.size(),d,&e)&&e.find("mono and stereo")!=std::string::npos); } { auto v=mk(1,16,{}); CHECK(!loadWav(v.data(),v.size(),d,&e)&&e.find("no audio")!=std::string::npos); }
  { auto v=encodeWav16(c); v.resize(v.size()-100); CHECK(loadWav(v.data(),v.size(),d,&e)&&d.frames()==c.frames()-50); }                                   // truncated data chunk: clamped, not read past the end
  { auto v=encodeWav16(c); v[24]=0; v[25]=0; v[26]=0; v[27]=0; CHECK(!loadWav(v.data(),v.size(),d,&e)&&e.find("sample rate")!=std::string::npos); }
  { auto v=encodeWav16(c); v[40]=0xFF; v[41]=0xFF; v[42]=0xFF; v[43]=0x7F; CHECK(loadWav(v.data(),v.size(),d,&e)&&d.frames()==c.frames()); }   // data size field lies (huge): clamped to the file
  std::mt19937 rng(3); for(int i=0;i<4000;i++){ auto v=encodeWav16(makeTone(300,.01f,8000)); int k=1+(int)(rng()%6); for(int j=0;j<k;j++) v[rng()%std::min<size_t>(v.size(),64)]=(uint8_t)rng(); if(rng()%4==0) v.resize(rng()%v.size()); AudioClip o; std::string er; loadWav(v.data(),v.size(),o,&er); CHECK(o.channels>=0); }   // mutation fuzz: no crash / UB
}
static void testMath(){
  std::printf("attenuation, panning\n");
  for(Rolloff r:{Rolloff::Linear,Rolloff::Inverse,Rolloff::Logarithmic}){ CHECK(attenuation(r,0,1,50)==1.f&&attenuation(r,1,1,50)==1.f&&attenuation(r,50,1,50)==0.f&&attenuation(r,500,1,50)==0.f&&attenuation(r,NAN,1,50)==0.f);
    float prev=1.f; for(float d=1;d<=50;d+=.5f){ float a=attenuation(r,d,1,50); CHECK(a<=prev+1e-6f&&a>=0&&a<=1); prev=a; } }
  CHECK(near(attenuation(Rolloff::Linear,25.5f,1,50),.5f)&&near(attenuation(Rolloff::Inverse,4,1,50),.25f)&&near(attenuation(Rolloff::Logarithmic,std::sqrt(50.f),1,50),.5f,.01f));
  CHECK(attenuation(Rolloff::Linear,5,10,2)>=0);                                                                                              // min > max does not blow up
  VoiceParams p; p.position={5,0,0}; Quat id{}; Spatial s=spatialize(p,{0,0,0},id); CHECK(s.right>s.left&&near(s.left*s.left+s.right*s.right,1.f,1e-4f)&&s.gain>0);              // source to the right of a listener looking down -z
  p.position={-5,0,0}; s=spatialize(p,{0,0,0},id); CHECK(s.left>s.right); p.position={0,0,-5}; s=spatialize(p,{0,0,0},id); CHECK(near(s.left,s.right,1e-3f)); p.position={0,0,5}; s=spatialize(p,{0,0,0},id); CHECK(near(s.left,s.right,1e-3f));
  Quat turn=Quat::fromAxisAngle({0,1,0},-1.5707963f); p.position={5,0,0}; s=spatialize(p,{0,0,0},turn);                                                         // listener turned: the source is now in front / behind
  p.position={0,0,0}; s=spatialize(p,{0,0,0},id); CHECK(near(s.left,s.right,1e-3f)&&s.gain==1.f); p.spatial=false; p.position={500,0,0}; p.volume=.3f; s=spatialize(p,{0,0,0},id); CHECK(s.gain==.3f&&s.left==1.f&&s.right==1.f);
  p.spatial=true; p.volume=1; p.position={1e30f,0,0}; s=spatialize(p,{0,0,0},id); CHECK(s.gain==0.f);
}
static void testMixer(){
  std::printf("mixer\n");
  { AudioMixer m(48000,8); std::vector<float> o(512*2); m.render(o.data(),512); CHECK(rms(o)==0.f);                                              // idle = silence
    VoiceParams p; p.spatial=false; p.volume=.5f; VoiceId v=m.play(dc(1.f,1000),p); CHECK(v&&m.isPlaying(v)); m.render(o.data(),512); CHECK(near(o[0],.5f)&&near(o[1022],.5f)&&near(o[1023],.5f)&&m.isActive(v));
    m.render(o.data(),512); CHECK(!m.isActive(v)&&near(o[(1000-512)*2-2],.5f)&&o[(1000-512)*2+2]==0.f); CHECK(!m.pause(v)&&!m.stop(v)&&!m.setParams(v,p)&&!m.isPlaying(v)&&m.timeOf(v)<0); }                    // one-shot ends and its id goes stale
  { AudioMixer m(48000,8); std::vector<float> o(256*2); VoiceParams p; p.spatial=false; p.loop=true; VoiceId v=m.play(dc(.25f,100),p); for(int i=0;i<5;i++){ m.render(o.data(),256); CHECK(near(o[0],.25f)&&near(o[511],.25f)); } CHECK(m.isActive(v)); m.stop(v); m.render(o.data(),256); CHECK(rms(o)==0); }
  { AudioMixer m(48000,8); VoiceParams p; p.spatial=false; std::vector<float> o(100*2); auto ramp=std::make_shared<AudioClip>(); ramp->sampleRate=48000; for(int i=0;i<1000;i++) ramp->data.push_back((float)i/1000.f);
    VoiceId v=m.play(ramp,p); m.render(o.data(),100); CHECK(near(o[198],.099f,2e-3f)); m.stop(v); p.pitch=2; v=m.play(ramp,p); m.render(o.data(),100); CHECK(near(o[198],.198f,3e-3f));   // pitch 2 = twice as fast
    m.stop(v); p.pitch=1; auto half=std::make_shared<AudioClip>(*ramp); half->sampleRate=24000; v=m.play(half,p); m.render(o.data(),100); CHECK(near(o[198],.0495f,2e-3f)); }                              // clip rate != device rate is resampled
  { AudioMixer m(48000,8); std::vector<float> o(256*2); VoiceParams p; p.spatial=false; p.mute=true; VoiceId v=m.play(dc(1.f,48000),p); m.render(o.data(),256); CHECK(rms(o)==0&&m.timeOf(v)>0);   // muted voices keep time
    p.mute=false; m.setParams(v,p); m.render(o.data(),256); CHECK(o[0]>0&&o[0]<1.f&&near(o[510],1.f,1e-2f)); m.pause(v); double t=m.timeOf(v); m.render(o.data(),256); CHECK(rms(o)==0&&m.timeOf(v)==t&&m.resume(v)); }   // un-mute ramps (no click), pause holds the position
  { AudioMixer m(48000,4); std::vector<float> o(64*2); VoiceParams p; p.spatial=true; p.position={7,0,-7}; p.minDistance=1; p.maxDistance=100; m.setListener({0,0,0},Quat{}); VoiceId v=m.play(dc(1.f,48000),p); m.render(o.data(),64);
    float r0=o[126]; CHECK(o[127]>o[126]&&r0>0); m.setPosition(v,{-10,0,0}); m.render(o.data(),64); m.render(o.data(),64); CHECK(o[126]>o[127]); m.setListener({-10,0,0},Quat{},1.f); m.render(o.data(),64); m.render(o.data(),64); CHECK(o[126]>.5f&&o[127]>.5f);
    m.setListener({0,0,0},Quat{},0.f); m.render(o.data(),64); m.render(o.data(),64); CHECK(rms(o)<1e-4f); m.setListener({NAN,0,0},Quat{0,0,0,0},NAN); m.render(o.data(),64); CHECK(!std::isnan(o[0])); }                // bad listener data is ignored
  { AudioMixer m(48000,3); VoiceParams p; p.spatial=false; p.priority=0; std::vector<float> o(32*2); VoiceId a=m.play(dc(1,48000),p),b=m.play(dc(1,48000),p),c=m.play(dc(1,48000),p); CHECK(a&&b&&c&&m.stats().active==3);
    VoiceId d=m.play(dc(1,48000),p); CHECK(d&&m.stats().stolen==1&&m.stats().active==3&&!m.isActive(a)); p.priority=5; VoiceId hi=m.play(dc(1,48000),p); CHECK(hi&&m.stats().stolen==2);
    p.priority=-1; VoiceId lo=m.play(dc(1,48000),p); CHECK(lo==0&&m.stats().rejected==1);                                                                  // a lower priority sound never evicts a higher one
    p.priority=10; m.play(dc(1,48000),p); m.play(dc(1,48000),p); VoiceId top=m.play(dc(1,48000),p); p.priority=1; CHECK(m.play(dc(1,48000),p)==0&&top); }
  { AudioMixer m(48000,8); VoiceParams p; p.spatial=false; p.volume=4.f; std::vector<float> o(64*2); m.play(dc(1,48000),p); m.play(dc(1,48000),p); m.render(o.data(),64); CHECK(o[0]==1.f&&m.stats().clipped>0&&m.stats().peak>1.f); }       // hard limit, counted
  { AudioMixer m(48000,8); VoiceParams p; CHECK(m.play(nullptr,p)==0&&m.play(std::make_shared<AudioClip>(),p)==0); auto bad=dc(1,10); bad->channels=3; CHECK(m.play(bad,p)==0); p.volume=NAN; p.pitch=INFINITY; p.position={NAN,0,0}; p.minDistance=-4; VoiceId v=m.play(dc(.5f,4800),p); CHECK(v);
    std::vector<float> o(64*2,9.f); m.render(o.data(),64); for(float x:o) CHECK(std::isfinite(x)&&std::fabs(x)<=1.f); m.render(nullptr,10); m.render(o.data(),0); m.render(o.data(),-5); CHECK(!m.setPosition(v,{INFINITY,0,0})); m.stopAll(); CHECK(m.stats().active==0); }
  { AudioMixer m(48000,8); auto stereo=std::make_shared<AudioClip>(); stereo->channels=2; stereo->sampleRate=48000; for(int i=0;i<4800;i++){ stereo->data.push_back(1.f); stereo->data.push_back(0.f); } VoiceParams p; p.spatial=false; std::vector<float> o(64*2); m.play(stereo,p); m.render(o.data(),64); CHECK(near(o[100],1.f)&&near(o[101],0.f)); }   // 2D stereo clips keep their channels
  // render thread + control thread hammering the same mixer (run under TSan / ASan in the test script)
  { AudioMixer m(48000,16); std::atomic<bool> go{true}; std::thread rt([&]{ std::vector<float> o(128*2); while(go) m.render(o.data(),128); }); VoiceParams p; p.spatial=true; auto clipA=dc(.1f,3000);
    for(int i=0;i<3000;i++){ VoiceId v=m.play(clipA,p); m.setPosition(v,{(float)(i%20),0,0}); if(i%3==0) m.pause(v); if(i%5==0) m.stop(v); m.setListener({(float)(i%7),0,0},Quat{},1.f); m.stats(); } for(int k=0;k<2000&&m.stats().blocks==0;k++) std::this_thread::sleep_for(std::chrono::milliseconds(1)); go=false; rt.join(); CHECK(m.stats().blocks>0); }   // the render thread may not have been scheduled yet on a loaded machine
  { AudioMixer m(48000,32); VoiceParams p; p.spatial=true; for(int i=0;i<32;i++){ p.position={(float)i,0,-3}; m.play(dc(.1f,480000),p); } std::vector<float> o(512*2); m.render(o.data(),512); auto t0=std::chrono::steady_clock::now(); for(int i=0;i<200;i++) m.render(o.data(),512); double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/200;
    std::printf("  32 spatial voices, 512-frame block (10.7 ms of audio): %.3f ms (%.1f%% of real time)\n",ms,ms/10.667*100); CHECK(ms<10.0); }
}
struct Env { MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am}; Env(){ renderer.resize(320,240); Log::instance().clear(); } };
static void testSystem(){
  std::printf("AudioSystem: components, listener, backend, lifetime\n");
  Env E; World& w=E.world; std::string root=std::string(NX_TEST_TMP)+"/audio_proj"; std::error_code ec; fs::remove_all(root,ec); fs::create_directories(root+"/Assets/Audio",ec); w.setAssetRoot(root);
  { auto b=encodeWav16(makeTone(220,2.f,22050)); std::ofstream f(root+"/Assets/Audio/tone.wav",std::ios::binary); f.write((const char*)b.data(),(std::streamsize)b.size()); std::ofstream g(root+"/Assets/Audio/broken.wav",std::ios::binary); g<<"RIFFxxxxWAVEjunk"; }
  ObjectId lis=w.create("Listener"); w.addComponent(lis,"AudioListener"); ObjectId src=w.create("Src"); w.addComponent(src,"AudioSource"); w.setProperty(src,"AudioSource","clip",Json("Assets/Audio/tone.wav")); w.setWorldTransform(src,Transform{{8,0,0},Quat{},{1,1,1}});
  w.setProperty(src,"AudioSource","loop",Json(true)); w.setProperty(src,"AudioSource","maxDistance",Json(30));
  CHECK(!w.setProperty(src,"AudioSource","rolloff",Json("bogus"))&&w.setProperty(src,"AudioSource","rolloff",Json("linear"))&&w.getProperty(src,"AudioSource","rolloff").asString()=="linear"&&w.setProperty(src,"AudioSource","minDistance",Json(40))&&near(w.getProperty(src,"AudioSource","maxDistance").asFloat(),40));   // min raises max
  w.setProperty(src,"AudioSource","minDistance",Json(1)); w.setProperty(src,"AudioSource","maxDistance",Json(30));
  AudioSystem a(w,22050,16); auto nb=std::make_unique<NullAudioBackend>(); NullAudioBackend* nul=nb.get(); std::string err; CHECK(a.attachBackend(std::move(nb),&err)&&nul->running()); CHECK(a.backend()&&std::string(a.backend()->name())=="null");
  a.start(); CHECK(a.running()&&a.isPlaying(src)&&a.stats().clips==1&&a.stats().playing==1);
  auto pump=[&](int frames){ return static_cast<NullAudioBackend*>(a.backend())->pump(frames); }; auto out=pump(2205); CHECK(rms(out,1)>rms(out,0)&&rms(out,0)>0);                  // source on the right side
  w.setWorldTransform(src,Transform{{-8,0,0},Quat{},{1,1,1}}); a.update(.016f); pump(2205); out=pump(2205); CHECK(rms(out,0)>rms(out,1));                                      // moved: follows the object transform
  w.setWorldTransform(src,Transform{{100,0,0},Quat{},{1,1,1}}); a.update(.016f); pump(2205); out=pump(2205); CHECK(rms(out,0)==0.f&&rms(out,1)==0.f&&a.isPlaying(src));          // beyond max distance: silent but alive
  w.setWorldTransform(src,Transform{{2,0,0},Quat{},{1,1,1}}); a.update(.016f); a.pause(src); CHECK(!a.isPlaying(src)); a.update(.016f); out=pump(512); CHECK(rms(out)==0); CHECK(a.resume(src)&&a.isPlaying(src)); a.setMasterVolume(0.f); pump(2205); out=pump(2205); CHECK(rms(out)==0); a.setMasterVolume(1.f);
  w.setProperty(lis,"AudioListener","volume",Json(0)); a.update(.016f); pump(2205); out=pump(2205); CHECK(rms(out)<1e-4f); w.setProperty(lis,"AudioListener","volume",Json(1)); a.update(.016f); pump(2205);
  w.find(src)->visible=false; a.update(.016f); out=pump(1024); CHECK(rms(out)==0&&!a.isPlaying(src)); w.find(src)->visible=true; CHECK(a.resume(src)); a.update(.016f); CHECK(a.isPlaying(src));
  // stopping / restarting / one shot
  CHECK(a.stopSource(src)&&!a.isPlaying(src)&&!a.stopSource(src)&&!a.pause(src)&&a.play(src)&&a.isPlaying(src)); CHECK(a.playOneShot("Assets/Audio/tone.wav",{1,0,0},.5f,1.5f)&&a.stats().mixer.active==2);
  // errors: missing / broken files are reported once, no crash, nothing plays
  ObjectId bad=w.create("Bad"); w.addComponent(bad,"AudioSource"); w.setProperty(bad,"AudioSource","clip",Json("Assets/Audio/broken.wav")); ObjectId miss=w.create("Missing"); w.addComponent(miss,"AudioSource"); w.setProperty(miss,"AudioSource","clip",Json("Assets/Audio/nope.wav"));
  Log::instance().clear(); CHECK(!a.play(bad)&&!a.play(bad)&&!a.play(miss)&&!a.play(w.create("Plain"))&&!a.play(99999)&&!a.playOneShot("x.wav",{0,0,0})); CHECK(logHas("broken.wav")&&logHas("nope.wav")); size_t errs=Log::instance().errorCount(); a.play(bad); CHECK(Log::instance().errorCount()==errs);
  // destroying the object stops its voice (no dangling voice / id)
  size_t before=a.stats().mixer.active; w.destroy(src); a.update(.016f); CHECK(!a.isPlaying(src)&&a.stats().mixer.active<before);
  // in-memory clips + listener fallback to the active camera
  a.registerClip("mem://beep",std::make_shared<AudioClip>(makeTone(880,.1f,22050))); CHECK(a.playOneShot("mem://beep",{0,0,0},1.f,1.f,false)); a.stop(); CHECK(!a.running()&&a.stats().mixer.active==0&&a.stats().sources==0);
  w.destroy(lis); ObjectId cam=w.create("Cam"); w.addComponent(cam,"Camera"); w.activeCamera=cam; a.start(); a.update(.016f); a.stop(); CHECK(!a.attachBackend(nullptr,&err)&&a.backend()==nullptr);
  // start with playOnStart=false does not play; component round trip through ObjectState
  ObjectId q=w.create("Quiet"); w.addComponent(q,"AudioSource"); w.setProperty(q,"AudioSource","clip",Json("mem://beep")); w.setProperty(q,"AudioSource","playOnStart",Json(false)); w.setProperty(q,"AudioSource","pitch",Json(1.25f)); a.start(); CHECK(!a.isPlaying(q)); ObjectState st=w.capture(q); w.destroy(q); CHECK(w.restore(st)&&near(w.getProperty(q,"AudioSource","pitch").asFloat(),1.25f)&&!w.find(q)->audioSource->playOnStart); a.stop();
}
int main(){ testWav(); testMath(); testMixer(); testSystem(); if(fails){ std::printf("AUDIO TESTS FAILED: %d\n",fails); return 1; } std::printf("AUDIO TESTS PASSED\n"); return 0; }
