#pragma once
// Stage 10.2 memory budget. One total limit (derived from the device's RAM) split into per-category limits; subsystems report usage as running totals
// (reserve/release) or as gauges (set). Thread-safe (atomics). pressure() = used/limit of the total; level() maps it to Normal / Warning / Critical so
// systems can shrink caches before iOS kills the app (jetsam). All numbers are what the engine itself accounted for; the OS' view of the process is the
// `availableBytes` input of forDevice() (os_proc_available_memory on iOS).
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
namespace nx {
enum class MemCategory:uint8_t { Textures, Meshes, RenderTargets, Audio, Particles, Other, Count };
const char* toString(MemCategory c);
enum class MemoryPressure:uint8_t { Normal, Warning, Critical };

struct MemoryBudgetConfig {
  size_t totalBytes=1024u<<20; float fraction[(int)MemCategory::Count]={.45f,.15f,.20f,.08f,.04f,.08f};   // categories may overlap in practice: each limit is a cap, not a reservation
  float warningAt=.80f, criticalAt=.95f;
  uint32_t maxTextureDim=4096;                                // advice for TextureManager::setMaxDimension at this tier
  // Policy: total = 45 % of physical RAM clamped to [256 MB, 3 GB] (iOS jetsam limits are roughly 50-65 % of RAM depending on the model and the foreground app);
  // when the OS reports how much more the process may allocate (availableBytes > 0) the total never exceeds usedByEngine + 80 % of it.
  static MemoryBudgetConfig forDevice(uint64_t physicalBytes,uint64_t availableBytes=0,uint64_t currentlyUsedBytes=0);
};
class MemoryBudget {
public:
  MemoryBudget(){ configure(MemoryBudgetConfig{}); }
  explicit MemoryBudget(const MemoryBudgetConfig& c){ configure(c); }
  void configure(const MemoryBudgetConfig& c);
  const MemoryBudgetConfig& config()const{ return cfg_; }
  size_t limit(MemCategory c)const{ return limit_[(int)c]; }
  size_t used(MemCategory c)const{ return used_[(int)c].load(std::memory_order_relaxed); }
  size_t usedTotal()const;
  size_t totalLimit()const{ return cfg_.totalBytes; }
  size_t peakTotal()const{ return peak_.load(std::memory_order_relaxed); }
  // tryReserve refuses (false, nothing counted) when the category limit or the total would be exceeded; reserve always counts (use for memory that is already allocated).
  bool tryReserve(MemCategory c,size_t bytes);
  void reserve(MemCategory c,size_t bytes);
  void release(MemCategory c,size_t bytes);                   // never goes below zero; over-releases are counted in underflows()
  void set(MemCategory c,size_t bytes);                       // gauge: replaces the running total (for subsystems that already track their own size)
  size_t headroom(MemCategory c)const;                        // bytes still available in the category (and in the total)
  float pressure()const;                                      // usedTotal / totalLimit
  MemoryPressure level()const;
  uint64_t underflows()const{ return underflows_.load(); }
  uint64_t refused()const{ return refused_.load(); }
  std::string toJson()const;
private:
  void bumpPeak();
  MemoryBudgetConfig cfg_; std::array<size_t,(int)MemCategory::Count> limit_{}; std::array<std::atomic<size_t>,(int)MemCategory::Count> used_{}; std::atomic<size_t> peak_{0}; std::atomic<uint64_t> underflows_{0}, refused_{0};
};
}
