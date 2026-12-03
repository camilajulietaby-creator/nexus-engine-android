#pragma once
// AudioClip (Stage 9.1): decoded PCM (float, interleaved, mono or stereo) + a hardened WAV reader. Compressed formats (mp3 / aac / ogg) are NOT decoded by the engine:
// on iOS they would go through AudioToolbox (ExtAudioFile) in a platform decoder, like ImageIODecoder for textures — not implemented yet.
#include <cstdint>
#include <string>
#include <vector>
namespace nx::audio {
struct AudioClip {
  std::string name; int channels=1, sampleRate=48000; std::vector<float> data;          // interleaved
  size_t frames()const{ return channels>0?data.size()/(size_t)channels:0; }
  double duration()const{ return sampleRate>0?(double)frames()/sampleRate:0.0; }
};
constexpr size_t kMaxClipFrames=48000u*60u*10u;                                        // 10 minutes @ 48 kHz per clip (decoded floats: ~110 MB mono) — hard cap
// RIFF/WAVE: PCM 8/16/24/32-bit, IEEE float 32/64, WAVE_FORMAT_EXTENSIBLE, mono or stereo, 1..384000 Hz. Truncated data chunks are clamped; anything inconsistent is rejected with *err.
bool loadWav(const uint8_t* bytes,size_t size,AudioClip& out,std::string* err=nullptr);
AudioClip makeTone(float hz,float seconds,int sampleRate=48000,float amplitude=.5f);   // sine, mono (tests, placeholder sounds)
std::vector<uint8_t> encodeWav16(const AudioClip& c);                                  // PCM16 writer (tests, tools)
}
