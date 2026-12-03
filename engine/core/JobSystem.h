#pragma once
#include <functional>
#include <vector>
#include <deque>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
namespace nx {
// Fork-join worker pool. Stage 10 rewrite of the internals (same API):
//  - one lightweight Task per parallelFor call; workers and the CALLING thread claim chunks from an atomic counter (dynamic scheduling = automatic load balancing,
//    no per-chunk allocation or lock, no std::function copy);
//  - the caller works instead of sleeping, so a pool of N workers gives N+1 lanes and a nested parallelFor (called from inside a job) can never deadlock;
//  - only as many workers as there are chunks are woken; a single chunk runs inline without touching any lock.
class JobSystem {
public:
  explicit JobSystem(unsigned threads=0); // 0 = hardware_concurrency-1 (min 1)
  ~JobSystem();
  JobSystem(const JobSystem&)=delete; JobSystem& operator=(const JobSystem&)=delete;
  // Splits [0,count) into chunks of `grain` and blocks until all are done. grain==0 picks a grain that gives each lane ~4 chunks.
  void parallelFor(size_t count,size_t grain,const std::function<void(size_t begin,size_t end)>& fn);
  unsigned workerCount()const{return (unsigned)workers_.size();}
  unsigned laneCount()const{return (unsigned)workers_.size()+1;}     // workers + the calling thread
  struct Stats { uint64_t calls=0, inlineCalls=0, chunks=0; };
  Stats stats()const{ return {calls_.load(std::memory_order_relaxed),inline_.load(std::memory_order_relaxed),chunks_.load(std::memory_order_relaxed)}; }
private:
  struct Task { const std::function<void(size_t,size_t)>* fn; size_t count, grain, chunks; std::atomic<size_t> next{0}, remaining{0}; int active=0; };   // `active` is guarded by mu_
  void loop();
  static void work(Task& t);
  std::vector<std::thread> workers_;
  std::deque<Task*> q_;
  std::mutex mu_; std::condition_variable cv_, done_cv_; bool stop_=false;      // both condition variables are members: completion is signalled through objects that outlive every call
  std::atomic<uint64_t> calls_{0}, inline_{0}, chunks_{0};
};
}
