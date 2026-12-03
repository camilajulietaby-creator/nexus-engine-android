#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
namespace nx {
// Linear (bump) allocator for per-frame data. Not thread-safe by design: use one arena per thread.
class Arena {
public:
  explicit Arena(size_t bytes):cap_(bytes),buf_(static_cast<uint8_t*>(std::malloc(bytes))){ if(!buf_) throw std::bad_alloc(); }
  ~Arena(){std::free(buf_);}
  Arena(const Arena&)=delete; Arena& operator=(const Arena&)=delete;
  void* alloc(size_t size,size_t align=16){
    // Align the absolute address (malloc only guarantees alignof(max_align_t)); align must be a power of two.
    uintptr_t base=reinterpret_cast<uintptr_t>(buf_);
    size_t cur=((base+off_+align-1)&~(uintptr_t)(align-1))-base;
    if(cur+size>cap_) return nullptr;
    off_=cur+size; return buf_+cur;
  }
  void reset(){off_=0;}
  size_t used()const{return off_;}
  size_t capacity()const{return cap_;}
private:
  size_t cap_,off_=0; uint8_t* buf_;
};
}
