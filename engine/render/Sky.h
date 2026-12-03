#pragma once
// Dynamic sky (Stage 3.2): solar position from time of day / latitude / day of year, sun colour from a simple
// Rayleigh+Mie transmittance through the air mass, and zenith/horizon colours for the analytic sky model evaluated in
// Sky.metal (gradient + Mie halo + sun disk). The same values feed the directional sun light, fog tint and the sky
// reflection probe that provides ambient / image-based lighting.
#include "RenderSettings.h"
namespace nx {
struct SkyState {
  Vec3 sunDirection{0,1,0};     // unit vector TOWARD the sun (y = sin(elevation))
  Vec3 sunColor{1,1,1};         // linear, includes atmospheric transmittance (multiply by intensity)
  Vec3 zenith{.25f,.45f,.9f}, horizon{.7f,.8f,.95f}, ground{.12f,.11f,.1f};
  float sunElevationDeg=45.f, nightFactor=0.f;
  float cloudDimming=1.f;       // multiplier applied to sun light by the cloud layer (1 = clear)
};
namespace sky {
// Solar elevation/azimuth (NOAA-style approximation, accurate to ~1 degree). x = east, y = up, z = south (north = -z).
inline Vec3 sunDirection(float hours,float latitudeDeg,float dayOfYear){
  const float d2r=kPi/180.f;
  float decl=-23.44f*d2r*std::cos(2.f*kPi/365.f*(dayOfYear+10.f));
  float hourAngle=(hours-12.f)*15.f*d2r, lat=latitudeDeg*d2r;
  float sinEl=std::sin(lat)*std::sin(decl)+std::cos(lat)*std::cos(decl)*std::cos(hourAngle);
  float el=std::asin(std::max(-1.f,std::min(1.f,sinEl)));
  float cosAz=(std::sin(decl)-std::sin(el)*std::sin(lat))/std::max(1e-4f,std::cos(el)*std::cos(lat));
  float az=std::acos(std::max(-1.f,std::min(1.f,cosAz)));          // from north, towards east
  if(hourAngle>0) az=2.f*kPi-az;
  return normalize(Vec3{std::sin(az)*std::cos(el),std::sin(el),-std::cos(az)*std::cos(el)});
}
inline SkyState evaluate(const SkySettings& s){
  SkyState o;
  Vec3 d=s.dynamic?sunDirection(s.timeOfDay,s.latitudeDeg,s.dayOfYear):normalize(s.sunDirectionOverride*-1.f);
  if(s.northDeg!=0){ float a=s.northDeg*kPi/180.f, c=std::cos(a), sn=std::sin(a); d={c*d.x+sn*d.z,d.y,-sn*d.x+c*d.z}; }
  o.sunDirection=d; float sinEl=d.y; o.sunElevationDeg=std::asin(std::max(-1.f,std::min(1.f,sinEl)))*180.f/kPi;
  // relative air mass (Kasten-Young), transmittance with per-channel Rayleigh + grey Mie optical depth
  float el=std::max(o.sunElevationDeg,-2.f);
  float am=1.f/(std::max(0.f,std::sin(el*kPi/180.f))+.50572f*std::pow(std::max(1e-3f,el+6.07995f),-1.6364f));
  const float tauR[3]={.0596f,.1027f,.2348f}, tauM=.035f; float t[3];
  for(int i=0;i<3;i++) t[i]=std::exp(-(tauR[i]+tauM)*am);
  float horizonFade=std::max(0.f,std::min(1.f,(o.sunElevationDeg+3.f)/6.f));     // sun disappears below the horizon
  // clouds (Stage 9.4): thick / dark cloud cover removes most of the direct sun and greys + darkens the sky dome
  const float cov=std::max(0.f,std::min(1.f,s.cloudCoverage)), dark=std::max(0.f,std::min(1.f,s.cloudDarkness));
  o.cloudDimming=std::max(.03f,1.f-.85f*std::pow(cov,1.3f))*(1.f-.5f*dark*cov);
  o.sunColor={t[0]*horizonFade*o.cloudDimming,t[1]*horizonFade*o.cloudDimming,t[2]*horizonFade*o.cloudDimming};
  float day=std::max(0.f,std::min(1.f,(o.sunElevationDeg+6.f)/18.f));            // civil twilight -> full day
  o.nightFactor=1.f-day;
  Vec3 dayZenith{.16f,.34f,.78f}, dayHorizon{.62f,.74f,.9f}, sunsetHorizon{.95f,.52f,.28f}, night{.012f,.018f,.035f};
  float low=1.f-std::max(0.f,std::min(1.f,o.sunElevationDeg/20.f));             // warm horizon when the sun is low
  Vec3 hz=dayHorizon+(sunsetHorizon-dayHorizon)*(low*day);
  o.zenith=(night+(dayZenith-night)*day)*s.skyIntensity; o.horizon=(night+(hz-night)*day)*s.skyIntensity;
  { const float grey=.55f*cov, dim=1.f-.55f*dark*cov-.25f*cov; auto cloudy=[&](Vec3 c){ float l=(c.x+c.y+c.z)/3.f; Vec3 g{l,l,l}; Vec3 r=c+(g-c)*grey; return r*dim; }; o.zenith=cloudy(o.zenith); o.horizon=cloudy(o.horizon); }
  o.ground=Vec3{.1f,.09f,.08f}*(.15f+.85f*day)*s.skyIntensity;
  return o;
}
}
}
