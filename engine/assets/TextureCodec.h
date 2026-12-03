#pragma once
// Stage 10.2 texture compression. ETC2 RGB8 / EAC-alpha encoder (individual + differential modes, i.e. the ETC1-compatible subset, valid ETC2 for every GPU decoder)
// and a CPU decoder for the same subset (used for tests, tooling and as fallback on devices without ETC2). KTX1 and ARM .astc container readers; a KTX1 writer.
// ASTC is only *loaded* (encoding needs an offline tool such as astcenc); an unsupported device falls back to a sibling uncompressed image.
// The encoder/decoder pair is verified against each other on the host and against hand-computed blocks; bit layouts follow the Khronos Data Format Specification
// but have NOT been checked against GPU hardware here (no Metal in the build sandbox).
#include "../rhi/RHI.h"
#include <cstdint>
#include <string>
#include <vector>
namespace nx {
struct EtcEncodeOptions { bool fast=false; /* only the flip orientation with lower variance */ bool alpha=false; /* emit EAC alpha blocks (16 B/block) */ };
// rgba: width*height*4 (edge blocks replicate the border). out: ceil(w/4)*ceil(h/4) blocks of 8 (RGB) or 16 (RGBA) bytes.
void encodeETC2(const uint8_t* rgba,uint32_t width,uint32_t height,const EtcEncodeOptions& opt,std::vector<uint8_t>& out);
// Decodes individual/differential RGB blocks (+ EAC alpha). Returns the number of blocks it could not decode (T/H/planar modes: filled with magenta), 0 on success.
size_t decodeETC2(const uint8_t* data,size_t size,uint32_t width,uint32_t height,bool alpha,std::vector<uint8_t>& rgba);
double psnrRGBA(const uint8_t* a,const uint8_t* b,size_t pixels,bool includeAlpha=false);

// A compressed mip chain on the CPU (level 0 first, tightly packed block rows).
struct CompressedImage { rhi::PixelFormat format=rhi::PixelFormat::Invalid; uint32_t width=0, height=0; std::vector<std::vector<uint8_t>> levels; bool valid()const{ return format!=rhi::PixelFormat::Invalid&&!levels.empty(); } };
bool parseKTX1(const uint8_t* data,size_t size,CompressedImage& out,std::string* err=nullptr,bool srgb=false);   // ETC2 / EAC / ASTC LDR 4x4,6x6,8x8; srgb selects the sRGB variant of the GL format when it is ambiguous
bool parseASTC(const uint8_t* data,size_t size,CompressedImage& out,std::string* err=nullptr,bool srgb=false);   // ARM .astc (single level, 2D, square 4x4 / 6x6 / 8x8)
bool writeKTX1(const CompressedImage& img,std::vector<uint8_t>& out);                                           // ETC2 / EAC / ASTC formats only
// Whole pipeline: builds the mip chain (colour-space aware) and compresses every level. alpha=true uses EAC blocks.
}
