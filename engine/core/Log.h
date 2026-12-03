#pragma once
// Process-wide log: bounded ring buffer + optional sinks. Thread-safe. The editor console panel reads it.
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <vector>
namespace nx {
enum class LogLevel:uint8_t { Info, Warning, Error };
struct LogEntry { uint64_t serial=0; LogLevel level=LogLevel::Info; std::string category, message; };
class Log {
public:
  static Log& instance(){ static Log l; return l; }
  void write(LogLevel lv,const std::string& cat,const std::string& msg){
    std::lock_guard<std::mutex> g(mu_);
    LogEntry e; e.serial=++serial_; e.level=lv; e.category=cat; e.message=msg; ring_.push_back(e); if(ring_.size()>capacity_) ring_.pop_front();
    if(lv==LogLevel::Error) errors_++; else if(lv==LogLevel::Warning) warnings_++;
    for(auto& s:sinks_) s(e);
  }
  void writef(LogLevel lv,const char* cat,const char* fmt,...){
    char b[1024]; va_list a; va_start(a,fmt); std::vsnprintf(b,sizeof b,fmt,a); va_end(a); write(lv,cat,b); }
  std::vector<LogEntry> snapshot(LogLevel minLevel=LogLevel::Info,const std::string& filter={})const{
    std::lock_guard<std::mutex> g(mu_); std::vector<LogEntry> out;
    for(auto& e:ring_) if(e.level>=minLevel&&(filter.empty()||e.message.find(filter)!=std::string::npos||e.category.find(filter)!=std::string::npos)) out.push_back(e);
    return out; }
  void clear(){ std::lock_guard<std::mutex> g(mu_); ring_.clear(); errors_=warnings_=0; }
  uint64_t errorCount()const{ std::lock_guard<std::mutex> g(mu_); return errors_; }
  uint64_t warningCount()const{ std::lock_guard<std::mutex> g(mu_); return warnings_; }
  void addSink(std::function<void(const LogEntry&)> s){ std::lock_guard<std::mutex> g(mu_); sinks_.push_back(std::move(s)); }
  void setCapacity(size_t n){ std::lock_guard<std::mutex> g(mu_); capacity_=n?n:1; while(ring_.size()>capacity_) ring_.pop_front(); }
private:
  mutable std::mutex mu_; std::deque<LogEntry> ring_; size_t capacity_=2000; uint64_t serial_=0, errors_=0, warnings_=0;
  std::vector<std::function<void(const LogEntry&)>> sinks_;
};
inline void logInfo(const std::string& cat,const std::string& m){ Log::instance().write(LogLevel::Info,cat,m); }
inline void logWarn(const std::string& cat,const std::string& m){ Log::instance().write(LogLevel::Warning,cat,m); }
inline void logError(const std::string& cat,const std::string& m){ Log::instance().write(LogLevel::Error,cat,m); }
}
