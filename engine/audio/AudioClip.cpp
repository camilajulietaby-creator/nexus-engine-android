#include "AudioClip.h"
#include <algorithm>
#include <cmath>
#include <cstring>
namespace nx::audio {
static uint32_t rd32(const uint8_t* p){ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint16_t rd16(const uint8_t* p){ return (uint16_t)(p[0]|(p[1]<<8)); }
bool loadWav(const uint8_t* b,size_t n,AudioClip& out,std::string* err){
  auto fail=[&](const char* m){ if(err)*err=m; out=AudioClip{}; return false; };
  if(!b||n<12||std::memcmp(b,"RIFF",4)||std::memcmp(b+8,"WAVE",4)) return fail("not a RIFF/WAVE file");
  size_t pos=12; bool haveFmt=false; uint16_t fmt=0, ch=0, bits=0; uint32_t rate=0; const uint8_t* data=nullptr; size_t dataSize=0;
  while(pos+8<=n){ uint32_t sz=rd32(b+pos+4); const uint8_t* c=b+pos+8; size_t avail=n-(pos+8); size_t csz=std::min<size_t>(sz,avail);
    if(!std::memcmp(b+pos,"fmt ",4)){ if(csz<16) return fail("fmt chunk too small"); fmt=rd16(c); ch=rd16(c+2); rate=rd32(c+4); bits=rd16(c+14);
      if(fmt==0xFFFE){ if(csz<26) return fail("extensible fmt chunk too small"); fmt=rd16(c+24); } haveFmt=true; }
    else if(!std::memcmp(b+pos,"data",4)){ data=c; dataSize=csz; break; }
    size_t adv=(size_t)sz+(sz&1); if(adv>avail) break; pos+=8+adv; }
  if(!haveFmt) return fail("missing fmt chunk"); if(!data) return fail("missing data chunk");
  if(ch<1||ch>2) return fail("only mono and stereo are supported"); if(rate<1||rate>384000) return fail("invalid sample rate");
  const bool isFloat=fmt==3; if(!(fmt==1||fmt==3)) return fail("unsupported WAV encoding (only PCM and IEEE float)");
  if(isFloat?(bits!=32&&bits!=64):(bits!=8&&bits!=16&&bits!=24&&bits!=32)) return fail("unsupported bit depth");
  const size_t bytesPerSample=bits/8, frameBytes=bytesPerSample*ch, frames=dataSize/frameBytes; if(frames==0) return fail("no audio data"); if(frames>kMaxClipFrames) return fail("clip too long");
  AudioClip c; c.channels=ch; c.sampleRate=(int)rate; c.data.resize(frames*ch);
  for(size_t i=0;i<frames*ch;i++){ const uint8_t* p=data+i*bytesPerSample; float v;
    if(isFloat){ if(bits==32){ float f; std::memcpy(&f,p,4); v=f; } else { double d; std::memcpy(&d,p,8); v=(float)d; } if(!std::isfinite(v)) v=0.f; v=std::max(-1.f,std::min(1.f,v)); }
    else if(bits==8) v=((int)p[0]-128)/128.f; else if(bits==16) v=(int16_t)rd16(p)/32768.f;
    else if(bits==24){ int32_t x=(int32_t)((uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)); if(x&0x800000) x|=~0xFFFFFF; v=x/8388608.f; } else v=(int32_t)rd32(p)/2147483648.f;
    c.data[i]=v; }
  out=std::move(c); return true; }
AudioClip makeTone(float hz,float seconds,int rate,float amp){
  AudioClip c; c.channels=1; c.sampleRate=std::max(1,rate); size_t n=(size_t)std::max(0.f,seconds*(float)c.sampleRate); n=std::min(n,kMaxClipFrames); c.data.resize(n);
  for(size_t i=0;i<n;i++) c.data[i]=amp*std::sin(6.2831853f*hz*(float)i/(float)c.sampleRate); return c; }
std::vector<uint8_t> encodeWav16(const AudioClip& c){
  std::vector<uint8_t> o; auto w32=[&](uint32_t v){ for(int i=0;i<4;i++) o.push_back((uint8_t)(v>>(8*i))); }; auto w16=[&](uint16_t v){ o.push_back((uint8_t)v); o.push_back((uint8_t)(v>>8)); };
  const uint32_t dataBytes=(uint32_t)(c.data.size()*2); o.insert(o.end(),{'R','I','F','F'}); w32(36+dataBytes); o.insert(o.end(),{'W','A','V','E','f','m','t',' '}); w32(16); w16(1); w16((uint16_t)c.channels); w32((uint32_t)c.sampleRate);
  w32((uint32_t)(c.sampleRate*c.channels*2)); w16((uint16_t)(c.channels*2)); w16(16); o.insert(o.end(),{'d','a','t','a'}); w32(dataBytes);
  for(float f:c.data){ float v=std::max(-1.f,std::min(1.f,f)); w16((uint16_t)(int16_t)std::lround(v*32767.f)); } return o; }
}
