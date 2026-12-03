#pragma once
// Minimal JSON value + strict parser + writer (RFC 8259). Used by scene files, material assets and the editor panels.
//  - Objects keep insertion order (deterministic files, stable diffs).
//  - Parser: depth limit, rejects trailing garbage / duplicate-free not required (last key wins on lookup via find()).
//  - Numbers are doubles; the writer prints the shortest text that round-trips (float-exact values use <=9 digits).
#include <cstdint>
#include <string>
#include <utility>
#include <vector>
namespace nx {
class Json {
public:
  enum class Type:uint8_t { Null, Bool, Number, String, Array, Object };
  using Member=std::pair<std::string,Json>;
  Json():t_(Type::Null){}
  Json(std::nullptr_t):t_(Type::Null){}
  Json(bool b):t_(Type::Bool),b_(b){}
  Json(int v):t_(Type::Number),n_(v){}
  Json(unsigned v):t_(Type::Number),n_(v){}
  Json(int64_t v):t_(Type::Number),n_((double)v){}
  Json(uint64_t v):t_(Type::Number),n_((double)v){}
  Json(float v):t_(Type::Number),n_(v){}
  Json(double v):t_(Type::Number),n_(v){}
  Json(const char* s):t_(Type::String),s_(s?s:""){}
  Json(std::string s):t_(Type::String),s_(std::move(s)){}
  static Json array(){ Json j; j.t_=Type::Array; return j; }
  static Json object(){ Json j; j.t_=Type::Object; return j; }

  Type type()const{ return t_; }
  bool isNull()const{ return t_==Type::Null; } bool isBool()const{ return t_==Type::Bool; } bool isNumber()const{ return t_==Type::Number; }
  bool isString()const{ return t_==Type::String; } bool isArray()const{ return t_==Type::Array; } bool isObject()const{ return t_==Type::Object; }
  // Lenient getters: wrong type -> fallback.
  bool asBool(bool d=false)const{ return t_==Type::Bool?b_:d; }
  double asNumber(double d=0)const{ return t_==Type::Number?n_:d; }
  float asFloat(float d=0)const{ return t_==Type::Number?(float)n_:d; }
  int asInt(int d=0)const{ return t_==Type::Number?(int)n_:d; }
  uint64_t asU64(uint64_t d=0)const{ return t_==Type::Number&&n_>=0?(uint64_t)n_:d; }
  const std::string& asString()const{ static const std::string e; return t_==Type::String?s_:e; }
  std::string asString(const std::string& d)const{ return t_==Type::String?s_:d; }
  // Array
  size_t size()const{ return t_==Type::Array?a_.size():(t_==Type::Object?o_.size():0); }
  const Json& at(size_t i)const{ static const Json n; return t_==Type::Array&&i<a_.size()?a_[i]:n; }
  Json& push(Json v){ if(t_!=Type::Array){ *this=array(); } a_.push_back(std::move(v)); return a_.back(); }
  const std::vector<Json>& items()const{ return a_; }
  // Object
  const Json* find(const std::string& k)const;
  const Json& operator[](const std::string& k)const{ static const Json n; const Json* p=find(k); return p?*p:n; }
  Json& set(const std::string& k,Json v);                 // replaces an existing key (keeps position)
  bool erase(const std::string& k);
  bool has(const std::string& k)const{ return find(k)!=nullptr; }
  const std::vector<Member>& members()const{ return o_; }

  std::string dump(int indent=-1)const;                   // indent<0: compact
  static bool parse(const std::string& text,Json& out,std::string* err=nullptr);
  bool operator==(const Json& o)const;
  bool operator!=(const Json& o)const{ return !(*this==o); }
private:
  void write(std::string& out,int indent,int depth)const;
  Type t_; bool b_=false; double n_=0; std::string s_; std::vector<Json> a_; std::vector<Member> o_;
};
}
