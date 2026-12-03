#pragma once
// CPU image decoding + mip chain generation. Output is always RGBA8 (4 bytes/pixel, rows tightly packed).
// Built-in portable decoders (no third-party code):
//   PNG : all colour types, bit depths 1..16, palette + tRNS, Adam7 interlace, CRC + Adler-32 verified.
//   JPEG: baseline / extended sequential Huffman (SOF0/SOF1), 8-bit, gray or YCbCr, any sampling factors,
//         restart markers, non-interleaved scans. Progressive / arithmetic / CMYK are rejected with an error.
// A platform decoder (iOS: ImageIO) can be registered as fallback for anything the built-ins reject
// (progressive JPEG, HEIC, ...).
// Thread safety: all decode functions are re-entrant and may run concurrently on loader threads.
#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
namespace nx {
struct Image {
  uint32_t width=0, height=0;
  std::vector<uint8_t> pixels;              // RGBA8, width*height*4
  bool empty()const{ return pixels.empty(); }
  size_t byteSize()const{ return pixels.size(); }
};
enum class ImageFormat:uint8_t { Unknown, PNG, JPEG };
ImageFormat detectImageFormat(const uint8_t* data,size_t size);

bool decodePNG (const uint8_t* data,size_t size,Image& out,std::string* err=nullptr);
bool decodeJPEG(const uint8_t* data,size_t size,Image& out,std::string* err=nullptr);
// Dispatches by magic bytes; on failure tries the registered platform decoder (if any).
bool decodeImage(const uint8_t* data,size_t size,Image& out,std::string* err=nullptr);
bool loadImageFile(const std::string& path,Image& out,std::string* err=nullptr);

using PlatformImageDecoder = bool(*)(const uint8_t* data,size_t size,Image& out,std::string* err);
void setPlatformImageDecoder(PlatformImageDecoder fn);   // nullptr to unregister

// How mip levels are filtered. sRGB: averaged in linear light. Normal: decoded to [-1,1], averaged, renormalised.
enum class MipFilter:uint8_t { Linear, SRGB, NormalMap };
inline uint32_t mipCountFor(uint32_t w,uint32_t h){ uint32_t n=1; while(w>1||h>1){ w=w>1?w/2:1; h=h>1?h/2:1; n++; } return n; }
// Returns levels 1..N-1 (level 0 is `base` itself). 2x2 box filter; odd edges clamp.
std::vector<Image> buildMipChain(const Image& base,MipFilter filter,uint32_t maxLevels=0);
}
