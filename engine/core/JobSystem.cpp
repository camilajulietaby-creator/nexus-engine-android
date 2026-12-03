#include "JobSystem.h"
#include <algorithm>
namespace nx {
JobSystem::JobSystem(unsigned n){
  if(n==0){
    n=std::thread::hardware_concurrency();
    if(n>1) n-=1;
    if(n==0) n=1;
  }
  for(unsigned i=0;i<n;i++) workers_.emplace_back([this]{loop();});
}
JobSystem::~JobSystem(){
  { std::lock_guard<std::mutex> l(mu_); stop_=true; }
  cv_.notify_all(); for(auto&t:workers_) t.join();
}
void JobSystem::work(Task& t){
  for(;;){
    size_t c=t.next.fetch_add(1,std::memory_order_relaxed); if(c>=t.chunks) return;
    size_t b=c*t.grain, e=std::min(t.count,b+t.grain); (*t.fn)(b,e);
    t.remaining.fetch_sub(1,std::memory_order_acq_rel);
  }
}
void JobSystem::loop(){
  for(;;){
    Task* t;
    { std::unique_lock<std::mutex> l(mu_);
      cv_.wait(l,[this]{return stop_||!q_.empty();});
      if(q_.empty()) return;                                   // stop_ and nothing left
      t=q_.front(); t->active++; }
    work(*t);
    { std::lock_guard<std::mutex> l(mu_);                      // exhausted: unlink (the first lane to get here does it), then report
      auto it=std::find(q_.begin(),q_.end(),t); if(it!=q_.end()) q_.erase(it);
      if(--t->active==0&&t->remaining.load(std::memory_order_acquire)==0) done_cv_.notify_all(); }
  }
}
void JobSystem::parallelFor(size_t count,size_t grain,const std::function<void(size_t,size_t)>& fn){
  if(count==0) return;
  if(grain==0) grain=std::max<size_t>(1,count/((size_t)laneCount()*4));
  const size_t chunks=(count+grain-1)/grain; calls_.fetch_add(1,std::memory_order_relaxed); chunks_.fetch_add(chunks,std::memory_order_relaxed);
  if(chunks==1){ inline_.fetch_add(1,std::memory_order_relaxed); fn(0,count); return; }
  Task t; t.fn=&fn; t.count=count; t.grain=grain; t.chunks=chunks; t.remaining.store(chunks,std::memory_order_relaxed);
  { std::lock_guard<std::mutex> l(mu_); q_.push_back(&t); }
  const size_t wake=std::min<size_t>(chunks-1,workers_.size()); for(size_t i=0;i<wake;i++) cv_.notify_one();
  work(t);                                                     // the caller is a lane too
  std::unique_lock<std::mutex> l(mu_);
  auto it=std::find(q_.begin(),q_.end(),&t); if(it!=q_.end()) q_.erase(it);
  done_cv_.wait(l,[&]{return t.active==0&&t.remaining.load(std::memory_order_acquire)==0;});
}
}
