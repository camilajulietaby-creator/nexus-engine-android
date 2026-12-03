#pragma once
// Stage 10: 4x4 matrix kernels with three implementations selected at compile time:
//   NX_NEON (AArch64 / Apple Silicon: vmulq_laneq_f32 + vfmaq_laneq_f32),  NX_SSE2 (x86-64 hosts: what the unit tests and benchmarks execute),  scalar (everything else).
// Define NX_FORCE_SCALAR to disable the vector paths. All three compute exactly the same sums in the same order, so results agree to the last bit when FMA is not contracted
// (NEON uses a fused multiply-add, which can differ from the scalar result in the last ulp). The NEON branch is compiled-checked with clang --target=arm64-apple-ios but could not be
// RUN in the development sandbox (no ARM hardware / emulator): see docs/PERFORMANCE.md.
#if defined(NX_FORCE_SCALAR)
#elif defined(__aarch64__)   // AArch64 only: the laneq intrinsics do not exist on 32-bit ARM (armeabi-v7a falls back to scalar)
  #include <arm_neon.h>
  #define NX_NEON 1
#elif defined(__SSE2__)
  #include <emmintrin.h>
  #define NX_SSE2 1
#endif
namespace nx { namespace simd {
// o = a * b, all column-major 4x4. `o` may alias `a` or `b`.
inline void mul4x4Scalar(const float* a,const float* b,float* o){
  float r[16]; for(int c=0;c<4;c++) for(int row=0;row<4;row++){ float s=0; for(int k=0;k<4;k++) s+=a[k*4+row]*b[c*4+k]; r[c*4+row]=s; }
  for(int i=0;i<16;i++) o[i]=r[i]; }
inline void mul4x4(const float* a,const float* b,float* o){
#if defined(NX_NEON)
  const float32x4_t a0=vld1q_f32(a), a1=vld1q_f32(a+4), a2=vld1q_f32(a+8), a3=vld1q_f32(a+12);
  float32x4_t r[4]; for(int c=0;c<4;c++){ const float32x4_t bc=vld1q_f32(b+c*4);
    float32x4_t s=vmulq_laneq_f32(a0,bc,0); s=vfmaq_laneq_f32(s,a1,bc,1); s=vfmaq_laneq_f32(s,a2,bc,2); s=vfmaq_laneq_f32(s,a3,bc,3); r[c]=s; }
  for(int c=0;c<4;c++) vst1q_f32(o+c*4,r[c]);
#elif defined(NX_SSE2)
  const __m128 a0=_mm_loadu_ps(a), a1=_mm_loadu_ps(a+4), a2=_mm_loadu_ps(a+8), a3=_mm_loadu_ps(a+12);
  __m128 r[4]; for(int c=0;c<4;c++){ const float* bc=b+c*4;
    __m128 s=_mm_mul_ps(a0,_mm_set1_ps(bc[0])); s=_mm_add_ps(s,_mm_mul_ps(a1,_mm_set1_ps(bc[1]))); s=_mm_add_ps(s,_mm_mul_ps(a2,_mm_set1_ps(bc[2]))); s=_mm_add_ps(s,_mm_mul_ps(a3,_mm_set1_ps(bc[3]))); r[c]=s; }
  for(int c=0;c<4;c++) _mm_storeu_ps(o+c*4,r[c]);
#else
  mul4x4Scalar(a,b,o);
#endif
}
constexpr const char* backend(){
#if defined(NX_NEON)
  return "neon";
#elif defined(NX_SSE2)
  return "sse2";
#else
  return "scalar";
#endif
}
}}
