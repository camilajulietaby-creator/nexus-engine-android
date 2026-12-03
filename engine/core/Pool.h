#pragma once
// Stage 10.2 memory pools. PoolAllocator: fixed-size blocks carved from large chunks, O(1) allocate through an intrusive free list, O(log chunks) free,
// no per-block malloc and no fragmentation inside the pool. Foreign pointers, misaligned pointers and double frees are rejected (deallocate returns false)
// instead of corrupting the free list. ObjectPool<T>: typed wrapper (constructs on acquire, destroys on release and on teardown, so nothing leaks).
// ConcurrentObjectPool<T>: the same behind a mutex. Memory goes back to the OS on destruction or trim() (chunks whose blocks are all free).
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <new>
#include <utility>
#include <vector>
namespace nx {
struct PoolStats { size_t blockSize=0, blocksPerChunk=0, chunks=0, live=0, peakLive=0, capacity=0, bytesReserved=0; uint64_t allocations=0, frees=0, rejected=0; };

class PoolAllocator {
public:
  // blockSize is rounded up to a multiple of `alignment` (power of two). maxBlocks 0 = unlimited; otherwise allocate() returns nullptr when the cap is reached.
  PoolAllocator(size_t blockSize,size_t blocksPerChunk=256,size_t alignment=alignof(std::max_align_t),size_t maxBlocks=0)
    :align_(alignment<sizeof(void*)?sizeof(void*):alignment),block_(((blockSize<sizeof(void*)?sizeof(void*):blockSize)+align_-1)/align_*align_),perChunk_(blocksPerChunk?blocksPerChunk:1),max_(maxBlocks){
    stats_.blockSize=block_; stats_.blocksPerChunk=perChunk_; }
  ~PoolAllocator(){ for(Chunk& c:chunks_) std::free(c.raw); }
  PoolAllocator(const PoolAllocator&)=delete; PoolAllocator& operator=(const PoolAllocator&)=delete;

  void* allocate(){
    if(!free_){ if((max_&&stats_.capacity>=max_)||!grow()){ stats_.rejected++; return nullptr; } }
    Node* n=free_; free_=n->next; Chunk* c=chunkOf(n); c->used[((uint8_t*)n-c->base)/block_]=1; c->live++;
    stats_.live++; stats_.allocations++; stats_.peakLive=std::max(stats_.peakLive,stats_.live); return n; }
  bool deallocate(void* p){
    Chunk* c=chunkOf(p); if(!c) return false; const size_t off=(size_t)((uint8_t*)p-c->base); if(off%block_) return false;
    const size_t idx=off/block_; if(!c->used[idx]) return false;                       // double free
    c->used[idx]=0; c->live--; free_=new(p) Node{free_}; stats_.live--; stats_.frees++; return true; }
  bool owns(const void* p)const{ return chunkOf(p)!=nullptr; }
  bool isLive(const void* p)const{ const Chunk* c=chunkOf(p); if(!c) return false; const size_t off=(size_t)((const uint8_t*)p-c->base); return off%block_==0&&c->used[off/block_]; }
  size_t liveCount()const{ return stats_.live; }
  const PoolStats& stats()const{ return stats_; }
  template<class F> void forEachLive(F&& f){ for(Chunk& c:chunks_) for(size_t i=0;i<perChunk_;i++) if(c.used[i]) f(c.base+i*block_); }
  // Frees chunks with no live block and rebuilds the free list. Returns the bytes released.
  size_t trim(){
    size_t freed=0; std::vector<Chunk> keep;
    for(Chunk& c:chunks_){ if(c.live==0){ freed+=c.bytes; stats_.capacity-=perChunk_; std::free(c.raw); } else keep.push_back(std::move(c)); }
    if(!freed) { chunks_.swap(keep); return 0; }
    chunks_.swap(keep); free_=nullptr;
    for(Chunk& c:chunks_) for(size_t i=perChunk_;i-->0;) if(!c.used[i]) free_=new(c.base+i*block_) Node{free_};
    stats_.chunks=chunks_.size(); stats_.bytesReserved-=freed; return freed; }
private:
  struct Node { Node* next; };
  struct Chunk { void* raw=nullptr; uint8_t* base=nullptr; size_t bytes=0, live=0; std::vector<uint8_t> used; };
  bool grow(){
    const size_t bytes=block_*perChunk_+align_; void* raw=std::malloc(bytes); if(!raw) return false;
    Chunk c; c.raw=raw; c.base=(uint8_t*)(((uintptr_t)raw+align_-1)&~(uintptr_t)(align_-1)); c.bytes=bytes; c.used.assign(perChunk_,0);
    for(size_t i=perChunk_;i-->0;) free_=new(c.base+i*block_) Node{free_};
    auto it=std::lower_bound(chunks_.begin(),chunks_.end(),c.base,[](const Chunk& a,const uint8_t* b){ return a.base<b; }); chunks_.insert(it,std::move(c));   // sorted by address
    stats_.chunks=chunks_.size(); stats_.capacity+=perChunk_; stats_.bytesReserved+=bytes; return true; }
  Chunk* chunkOf(const void* p)const{
    const uint8_t* b=(const uint8_t*)p; auto it=std::upper_bound(chunks_.begin(),chunks_.end(),b,[](const uint8_t* x,const Chunk& c){ return x<c.base; });
    if(it==chunks_.begin()) return nullptr; --it; return (b>=it->base&&b<it->base+block_*perChunk_)?const_cast<Chunk*>(&*it):nullptr; }
  size_t align_, block_, perChunk_, max_; Node* free_=nullptr; std::vector<Chunk> chunks_; PoolStats stats_;
};

template<class T> class ObjectPool {
public:
  explicit ObjectPool(size_t perChunk=128,size_t maxObjects=0):pool_(sizeof(T),perChunk,alignof(T)<alignof(std::max_align_t)?alignof(std::max_align_t):alignof(T),maxObjects){}
  ~ObjectPool(){ destroyAll(); }
  ObjectPool(const ObjectPool&)=delete; ObjectPool& operator=(const ObjectPool&)=delete;
  template<class... A> T* acquire(A&&... a){ void* m=pool_.allocate(); if(!m) return nullptr; try { return new(m) T(std::forward<A>(a)...); } catch(...){ pool_.deallocate(m); throw; } }
  bool release(T* t){ if(!t||!pool_.isLive(t)) return false; t->~T(); return pool_.deallocate(t); }     // foreign pointers and double releases are refused without running the destructor
  size_t live()const{ return pool_.liveCount(); }
  const PoolStats& stats()const{ return pool_.stats(); }
  size_t trim(){ return pool_.trim(); }
  void destroyAll(){ std::vector<void*> v; pool_.forEachLive([&](void* p){ v.push_back(p); }); for(void* p:v){ static_cast<T*>(p)->~T(); pool_.deallocate(p); } }
private:
  PoolAllocator pool_;
};
template<class T> class ConcurrentObjectPool {
public:
  explicit ConcurrentObjectPool(size_t perChunk=128,size_t maxObjects=0):pool_(perChunk,maxObjects){}
  template<class... A> T* acquire(A&&... a){ std::lock_guard<std::mutex> g(m_); return pool_.acquire(std::forward<A>(a)...); }
  bool release(T* t){ std::lock_guard<std::mutex> g(m_); return pool_.release(t); }
  size_t live()const{ std::lock_guard<std::mutex> g(m_); return pool_.live(); }
  PoolStats stats()const{ std::lock_guard<std::mutex> g(m_); return pool_.stats(); }
private:
  mutable std::mutex m_; ObjectPool<T> pool_;
};
}
