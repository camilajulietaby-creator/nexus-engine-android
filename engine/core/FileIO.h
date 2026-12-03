#pragma once
// Exception-free whole-file read used by every loader. Rejects directories and other non-regular files
// (std::ifstream "opens" a directory on POSIX and then throws from underflow on read).
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
namespace nx {
template<class Container>
inline bool readWholeFile(const std::string& path,Container& out,std::string* err=nullptr){
  out.clear(); std::error_code ec;
  if(path.empty()||!std::filesystem::is_regular_file(std::filesystem::path(path),ec)){ if(err)*err="cannot open "+path; return false; }
  try{
    std::ifstream f(path,std::ios::binary); if(!f){ if(err)*err="cannot open "+path; return false; }
    f.seekg(0,std::ios::end); std::streamoff n=f.tellg(); f.seekg(0,std::ios::beg);
    if(n<0){ if(err)*err="cannot read "+path; return false; }
    out.resize((size_t)n);
    if(n>0&&!f.read(reinterpret_cast<char*>(&out[0]),n)){ out.clear(); if(err)*err="cannot read "+path; return false; }
  }catch(const std::exception&){ out.clear(); if(err)*err="cannot read "+path; return false; }
  return true;
}
}
