# 3D audio (Stage 9.1)
Code: `engine/audio/`. Tests: `tests/audio_tests.cpp` (ctest `audio`, includes a thread stress test).

* `AudioClip` + hardened WAV loader (PCM 8/16/24/32, float 32/64, extensible; truncated / lying headers clamped; size caps; fuzzed).
* `AudioMixer`: up to N voices (default 32), equal-power pan from the listener-relative direction, attenuation Linear / Inverse / Logarithmic with min/max distance (exactly 0 at max), pitch + sample-rate conversion (linear interpolation), loop, per-block gain ramps, priority voice stealing, hard clip counter. Control thread and render thread share one mutex with short sections.
* `AudioSystem`: `AudioSource` / `AudioListener` components (listener falls back to the active camera), playOnStart, visibility pauses, destroyed objects stop their voice, clip cache, missing clips reported once, `playOneShot`, in-memory clips via `registerClip("mem://name", clip)`.
* Backends: `NullAudioBackend` (tests / headless, manual `pump`). `platform/ios/App/AppleAudioBackend.mm` (AVAudioEngine + AVAudioSourceNode, AVAudioSession Ambient) is **written but never compiled or run** (no macOS).

Measured: 32 spatial voices, 512-frame block = 0.161 ms (Debug, g++, sandbox CPU; not an iPhone).

Not implemented: Doppler, HRTF / binaural, occlusion, reverb zones, compressed formats (mp3/aac/ogg; on iOS this would use AudioToolbox), streaming of long clips (clips are decoded fully into memory), audio device route changes / interruptions handling on iOS.
