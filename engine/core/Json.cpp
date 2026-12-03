#include "Json.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
namespace nx {
const Json* Json::find(const std::string& k)const{
  if(t_!=Type::Object) return nullptr;
  for(size_t i=o_.size();i-->0;) if(o_[i].first==k) return &o_[i].second;   // last duplicate wins
  return nullptr;
}
Json& Json::set(const std::string& k,Json v){
  if(t_!=Type::Object){ *this=object(); }
  for(auto& m:o_) if(m.first==k){ m.second=std::move(v); return m.second; }
  o_.emplace_back(k,std::move(v)); return o_.back().second;
}
bool Json::erase(const std::string& k){
  if(t_!=Type::Object) return false;
  for(size_t i=0;i<o_.size();i++) if(o_[i].first==k){ o_.erase(o_.begin()+i); return true; }
  return false;
}
bool Json::operator==(const Json& o)const{
  if(t_!=o.t_) return false;
  switch(t_){ case Type::Null: return true; case Type::Bool: return b_==o.b_; case Type::Number: return n_==o.n_;
    case Type::String: return s_==o.s_; case Type::Array: return a_==o.a_;
    case Type::Object: return o_.size()==o.o_.size()&&o_==o.o_; }
  return false;
}
// ---- writer ----
static void writeString(std::string& out,const std::string& s){
  out+='"';
  for(unsigned char c:s){
    switch(c){ case '"': out+="\\\""; break; case '\\': out+="\\\\"; break; case '\n': out+="\\n"; break; case '\r': out+="\\r"; break;
      case '\t': out+="\\t"; break; case '\b': out+="\\b"; break; case '\f': out+="\\f"; break;
      default: if(c<0x20){ char b[8]; std::snprintf(b,sizeof b,"\\u%04x",c); out+=b; } else out+=(char)c; }
  }
  out+='"';
}
static void writeNumber(std::string& out,double v){
  if(!std::isfinite(v)){ out+="null"; return; }          // JSON has no NaN/Inf
  char b[40];
  if(v==std::floor(v)&&std::fabs(v)<9e15){ std::snprintf(b,sizeof b,"%lld",(long long)v); out+=b; return; }
  if((double)(float)v==v){                                 // float-exact: shortest text that parses back to the same float
    for(int p=1;p<=9;p++){ std::snprintf(b,sizeof b,"%.*g",p,v); if(std::strtof(b,nullptr)==(float)v) break; }
  } else for(int p=15;p<=17;p++){ std::snprintf(b,sizeof b,"%.*g",p,v); if(std::strtod(b,nullptr)==v) break; }   // shortest round-trip text
  out+=b;
}
void Json::write(std::string& out,int indent,int depth)const{
  auto nl=[&](int d){ if(indent>=0){ out+='\n'; out.append((size_t)(indent*d),' '); } };
  switch(t_){
    case Type::Null: out+="null"; break;
    case Type::Bool: out+=b_?"true":"false"; break;
    case Type::Number: writeNumber(out,n_); break;
    case Type::String: writeString(out,s_); break;
    case Type::Array:
      if(a_.empty()){ out+="[]"; break; }
      out+='['; for(size_t i=0;i<a_.size();i++){ if(i) out+=','; nl(depth+1); a_[i].write(out,indent,depth+1); } nl(depth); out+=']'; break;
    case Type::Object:
      if(o_.empty()){ out+="{}"; break; }
      out+='{'; for(size_t i=0;i<o_.size();i++){ if(i) out+=','; nl(depth+1); writeString(out,o_[i].first); out+=indent>=0?": ":":"; o_[i].second.write(out,indent,depth+1); }
      nl(depth); out+='}'; break;
  }
}
std::string Json::dump(int indent)const{ std::string s; write(s,indent,0); return s; }
// ---- parser ----
namespace {
struct Parser {
  const char* p; const char* end; const char* begin; std::string err; int depth=0;
  bool fail(const char* m){ if(err.empty()) err=std::string(m)+" at offset "+std::to_string(p-begin); return false; }
  void ws(){ while(p<end&&(*p==' '||*p=='\t'||*p=='\n'||*p=='\r')) p++; }
  bool lit(const char* s,size_t n){ if((size_t)(end-p)>=n&&!std::memcmp(p,s,n)){ p+=n; return true; } return false; }
  static void utf8(std::string& o,uint32_t c){
    if(c<0x80) o+=(char)c; else if(c<0x800){ o+=(char)(0xC0|(c>>6)); o+=(char)(0x80|(c&63)); }
    else if(c<0x10000){ o+=(char)(0xE0|(c>>12)); o+=(char)(0x80|((c>>6)&63)); o+=(char)(0x80|(c&63)); }
    else { o+=(char)(0xF0|(c>>18)); o+=(char)(0x80|((c>>12)&63)); o+=(char)(0x80|((c>>6)&63)); o+=(char)(0x80|(c&63)); }
  }
  bool hex4(uint32_t& v){ if(end-p<4) return fail("bad \\u escape"); v=0;
    for(int i=0;i<4;i++){ char c=*p++; v<<=4; if(c>='0'&&c<='9') v|=c-'0'; else if(c>='a'&&c<='f') v|=c-'a'+10; else if(c>='A'&&c<='F') v|=c-'A'+10; else return fail("bad \\u escape"); }
    return true; }
  bool str(std::string& out){
    p++;                                                   // opening quote
    while(true){
      if(p>=end) return fail("unterminated string");
      unsigned char c=(unsigned char)*p++;
      if(c=='"') return true;
      if(c<0x20) return fail("control character in string");
      if(c!='\\'){ out+=(char)c; continue; }
      if(p>=end) return fail("unterminated escape");
      char e=*p++;
      switch(e){ case '"': out+='"'; break; case '\\': out+='\\'; break; case '/': out+='/'; break; case 'b': out+='\b'; break;
        case 'f': out+='\f'; break; case 'n': out+='\n'; break; case 'r': out+='\r'; break; case 't': out+='\t'; break;
        case 'u': { uint32_t u=0; if(!hex4(u)) return false;
          if(u>=0xD800&&u<0xDC00){ uint32_t lo=0; if(!lit("\\u",2)||!hex4(lo)||lo<0xDC00||lo>0xDFFF) return fail("bad surrogate pair"); u=0x10000+((u-0xD800)<<10)+(lo-0xDC00); }
          else if(u>=0xDC00&&u<=0xDFFF) return fail("lone surrogate");
          utf8(out,u); break; }
        default: return fail("bad escape"); }
    }
  }
  bool num(Json& out){
    const char* s=p; if(p<end&&*p=='-') p++;
    if(p>=end) return fail("bad number");
    if(*p=='0') p++; else if(*p>='1'&&*p<='9'){ while(p<end&&*p>='0'&&*p<='9') p++; } else return fail("bad number");
    if(p<end&&*p=='.'){ p++; if(p>=end||*p<'0'||*p>'9') return fail("bad number"); while(p<end&&*p>='0'&&*p<='9') p++; }
    if(p<end&&(*p=='e'||*p=='E')){ p++; if(p<end&&(*p=='+'||*p=='-')) p++; if(p>=end||*p<'0'||*p>'9') return fail("bad number"); while(p<end&&*p>='0'&&*p<='9') p++; }
    std::string t(s,p); double v=std::strtod(t.c_str(),nullptr); if(!std::isfinite(v)) return fail("number out of range"); out=Json(v); return true;
  }
  bool value(Json& out){
    ws(); if(p>=end) return fail("unexpected end");
    if(++depth>128) return fail("nesting too deep");
    bool ok=false; char c=*p;
    if(c=='{'){
      p++; out=Json::object(); ws();
      if(p<end&&*p=='}'){ p++; ok=true; }
      else while(true){
        ws(); if(p>=end||*p!='"'){ ok=fail("expected string key"); break; }
        std::string k; if(!str(k)) break; ws();
        if(p>=end||*p!=':'){ ok=fail("expected ':'"); break; } p++;
        Json v; if(!value(v)) break; out.set(k,std::move(v)); ws();
        if(p<end&&*p==','){ p++; continue; }
        if(p<end&&*p=='}'){ p++; ok=true; break; }
        ok=fail("expected ',' or '}'"); break;
      }
    } else if(c=='['){
      p++; out=Json::array(); ws();
      if(p<end&&*p==']'){ p++; ok=true; }
      else while(true){
        Json v; if(!value(v)) break; out.push(std::move(v)); ws();
        if(p<end&&*p==','){ p++; continue; }
        if(p<end&&*p==']'){ p++; ok=true; break; }
        ok=fail("expected ',' or ']'"); break;
      }
    } else if(c=='"'){ std::string s; ok=str(s); if(ok) out=Json(std::move(s)); }
    else if(c=='t') ok=lit("true",4)?(out=Json(true),true):fail("bad literal");
    else if(c=='f') ok=lit("false",5)?(out=Json(false),true):fail("bad literal");
    else if(c=='n') ok=lit("null",4)?(out=Json(),true):fail("bad literal");
    else ok=num(out);
    depth--; return ok;
  }
};
}
bool Json::parse(const std::string& text,Json& out,std::string* err){
  Parser ps; ps.begin=text.data(); ps.p=text.data(); ps.end=text.data()+text.size();
  if(text.size()>=3&&(unsigned char)text[0]==0xEF&&(unsigned char)text[1]==0xBB&&(unsigned char)text[2]==0xBF) ps.p+=3;   // UTF-8 BOM
  Json v; bool ok=ps.value(v);
  if(ok){ ps.ws(); if(ps.p!=ps.end) ok=ps.fail("trailing characters"); }
  if(!ok){ if(err)*err=ps.err; out=Json(); return false; }
  out=std::move(v); return true;
}
}
