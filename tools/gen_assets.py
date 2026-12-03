#!/usr/bin/env python3
"""Regenerates NEXUS ENGINE image test fixtures (tests/data) and sample PBR textures (assets/textures).

Requires Python 3 + numpy + Pillow.  Run from the repo root:  python3 tools/gen_assets.py
PNG fixtures are written by a small hand-rolled encoder so every filter type, Adam7 interlacing,
low bit depths, palettes and tRNS are exercised. Each fixture gets a .rgba file with the exact
expected decode (8-byte header: width, height as little-endian uint32, then RGBA8 rows).
"""
import os, struct, zlib, io
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "tests", "data")
TEX = os.path.join(ROOT, "assets", "textures")


# ----------------------------------------------------------------------------- PNG encoder
def chunk(t, d):
    return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)


def paeth(a, b, c):
    p = a + b - c
    pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
    return a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)


def filter_rows(rows, bpp, first_filter=0):
    """rows: list of bytes. Cycles filter types 0..4 per row."""
    out = bytearray()
    prev = bytes(len(rows[0])) if rows else b""
    for i, r in enumerate(rows):
        f = (first_filter + i) % 5
        o = bytearray(len(r))
        for x in range(len(r)):
            a = r[x - bpp] if x >= bpp else 0
            b = prev[x]
            c = prev[x - bpp] if x >= bpp else 0
            pred = (0, a, b, (a + b) >> 1, paeth(a, b, c))[f]
            o[x] = (r[x] - pred) & 255
        out.append(f)
        out += o
        prev = r
    return bytes(out)


def pack_row(samples, depth):
    if depth == 8:
        return bytes(samples)
    if depth == 16:
        return b"".join(struct.pack(">H", s) for s in samples)
    out, acc, n = bytearray(), 0, 0
    for s in samples:
        acc = (acc << depth) | s
        n += depth
        if n == 8:
            out.append(acc); acc, n = 0, 0
    if n:
        out.append(acc << (8 - n))
    return bytes(out)


ADAM7 = [(0, 0, 8, 8), (4, 0, 8, 8), (0, 4, 4, 8), (2, 0, 4, 4), (0, 2, 2, 4), (1, 0, 2, 2), (0, 1, 1, 2)]


def encode_png(samples, ctype, depth, plte=None, trns=None, interlace=False, level=9):
    """samples: array (h, w, channels) of raw sample values."""
    h, w, ch = samples.shape
    bpp = max(1, ch * depth // 8)
    if not interlace:
        rows = [pack_row(samples[y].reshape(-1).tolist(), depth) for y in range(h)]
        raw = filter_rows(rows, bpp)
    else:
        raw = b""
        for k, (ax, ay, sx, sy) in enumerate(ADAM7):
            sub = samples[ay::sy, ax::sx]
            if sub.size == 0:
                continue
            rows = [pack_row(sub[y].reshape(-1).tolist(), depth) for y in range(sub.shape[0])]
            raw += filter_rows(rows, bpp, first_filter=k)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, depth, ctype, 0, 0, 1 if interlace else 0))
    if plte is not None:
        png += chunk(b"PLTE", bytes(np.asarray(plte, np.uint8).reshape(-1)))
    if trns is not None:
        png += chunk(b"tRNS", trns)
    png += chunk(b"tEXt", b"Comment\x00NEXUS test fixture")      # ancillary chunk must be skipped
    comp = zlib.compress(raw, level)
    png += chunk(b"IDAT", comp[: len(comp) // 2]) + chunk(b"IDAT", comp[len(comp) // 2:])   # split IDAT
    return png + chunk(b"IEND", b"")


def write_expected(path, rgba):
    h, w, _ = rgba.shape
    with open(path, "wb") as f:
        f.write(struct.pack("<II", w, h))
        f.write(np.ascontiguousarray(rgba, np.uint8).tobytes())


def pattern(w, h):
    y, x = np.mgrid[0:h, 0:w]
    r = (x * 7 + y * 3) & 255
    g = (x * y) & 255
    b = (255 - x * 5) & 255
    a = (x + y * 11) & 255
    return np.stack([r, g, b, a], -1).astype(np.int64)


def gen_png_fixtures():
    fx = {}
    p = pattern(37, 23)
    fx["rgba8_filters"] = (encode_png(p, 6, 8), p)
    p = pattern(33, 19); rgb = p[..., :3]
    fx["rgb8_interlaced"] = (encode_png(rgb, 2, 8, interlace=True), np.dstack([rgb, np.full(rgb.shape[:2], 255)]))
    p16 = np.clip(pattern(13, 9) * 257 + (np.arange(13) % 3)[None, :, None] - 1, 0, 65535)   # low-byte noise
    exp16 = (p16 * 255 + 32767) // 65535
    fx["rgba16"] = (encode_png(p16, 6, 16), exp16)
    for d in (1, 2, 4):
        y, x = np.mgrid[0:7, 0:13]
        g = (x + y * 3) % (1 << d)
        v = g * 255 // ((1 << d) - 1)
        exp = np.stack([v, v, v, np.full_like(v, 255)], -1)
        fx["gray%d" % d] = (encode_png(g[..., None], 0, d), exp)
        fx["gray%d_interlaced" % d] = (encode_png(g[..., None], 0, d, interlace=True), exp)
    y, x = np.mgrid[0:11, 0:17]
    g = (x * 15 + y * 7) & 255; g[3, 4] = 77; g[5, 9] = 77
    exp = np.stack([g, g, g, np.where(g == 77, 0, 255)], -1)
    fx["gray8_trns"] = (encode_png(g[..., None], 0, 8, trns=struct.pack(">H", 77)), exp)
    ga = np.stack([g, 255 - g], -1)
    fx["graya8"] = (encode_png(ga, 4, 8), np.stack([g, g, g, 255 - g], -1))
    pal = np.array([[i * 16, 255 - i * 16, (i * 37) & 255] for i in range(16)])
    alpha = bytes([(i * 17) & 255 for i in range(12)])                              # shorter than palette: rest opaque
    idx = (x + y) % 16
    pa = np.array([alpha[i] if i < 12 else 255 for i in range(16)])
    fx["palette4_trns"] = (encode_png(idx[..., None], 3, 4, plte=pal, trns=alpha), np.dstack([pal[idx], pa[idx]]))
    p = pattern(64, 40)
    fx["rgba8_stored"] = (encode_png(p, 6, 8, level=0), p)
    # PIL-written file (zlib dynamic Huffman, PIL's own filter choice)
    p = pattern(96, 64); buf = io.BytesIO(); Image.fromarray(p.astype(np.uint8), "RGBA").save(buf, "PNG")
    fx["rgba8_pil"] = (buf.getvalue(), p)
    for name, (data, exp) in fx.items():
        open(os.path.join(DATA, name + ".png"), "wb").write(data)
        write_expected(os.path.join(DATA, name + ".png.rgba"), exp)
    bad = bytearray(fx["rgba8_filters"][0]); bad[40] ^= 0x55
    open(os.path.join(DATA, "corrupt_crc.png"), "wb").write(bytes(bad))


def smooth_rgb(w, h):
    y, x = np.mgrid[0:h, 0:w].astype(np.float64)
    r = 128 + 100 * np.sin(x / 9.0) * np.cos(y / 13.0)
    g = 128 + 90 * np.cos((x + y) / 17.0)
    b = 60 + 150 * (x / w) * (y / h)
    return np.clip(np.stack([r, g, b], -1), 0, 255).astype(np.uint8)


def gen_jpeg_fixtures():
    src = smooth_rgb(67, 45)                                    # odd size: partial MCUs on both axes
    variants = {
        "jpeg444": dict(subsampling=0, quality=92),
        "jpeg420": dict(subsampling=2, quality=92),
        "jpeg422": dict(subsampling=1, quality=92),
        "jpeg420_restart": dict(subsampling=2, quality=90, restart_marker_blocks=3),
    }
    for name, kw in variants.items():
        buf = io.BytesIO(); Image.fromarray(src, "RGB").save(buf, "JPEG", **kw)
        data = buf.getvalue()
        if "restart" in name:
            assert b"\xff\xdd" in data, "Pillow did not write a DRI segment"
        open(os.path.join(DATA, name + ".jpg"), "wb").write(data)
        dec = np.asarray(Image.open(io.BytesIO(data)).convert("RGB"))
        write_expected(os.path.join(DATA, name + ".jpg.rgba"), np.dstack([dec, np.full(dec.shape[:2], 255)]))
    gray = src[..., 1]
    buf = io.BytesIO(); Image.fromarray(gray, "L").save(buf, "JPEG", quality=92)
    open(os.path.join(DATA, "jpeg_gray.jpg"), "wb").write(buf.getvalue())
    dec = np.asarray(Image.open(io.BytesIO(buf.getvalue())).convert("L"))
    write_expected(os.path.join(DATA, "jpeg_gray.jpg.rgba"), np.dstack([dec, dec, dec, np.full(dec.shape, 255)]))
    buf = io.BytesIO(); Image.fromarray(src, "RGB").save(buf, "JPEG", progressive=True, quality=90)
    open(os.path.join(DATA, "jpeg_progressive.jpg"), "wb").write(buf.getvalue())


# ----------------------------------------------------------------------------- sample PBR textures
def value_noise(size, cells, seed):
    rng = np.random.default_rng(seed)
    g = rng.random((cells + 1, cells + 1))
    g[-1, :] = g[0, :]; g[:, -1] = g[:, 0]                      # tileable
    t = np.linspace(0, cells, size, endpoint=False)
    i = t.astype(int); f = t - i; f = f * f * (3 - 2 * f)
    a = g[i][:, i]; b = g[i][:, i + 1]; c = g[i + 1][:, i]; d = g[i + 1][:, i + 1]
    fx = f[None, :]; fy = f[:, None]
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy


def gen_textures():
    N, tiles = 512, 4
    y, x = np.mgrid[0:N, 0:N].astype(np.float64)
    cell = N / tiles
    u = (x % cell) / cell; v = (y % cell) / cell
    edge = np.minimum(np.minimum(u, 1 - u), np.minimum(v, 1 - v))   # distance to tile border in [0, .5]
    grout = 0.035; bevel = 0.05
    height = np.clip((edge - grout) / bevel, 0, 1)
    height = height * height * (3 - 2 * height)
    n1 = value_noise(N, 16, 1); n2 = value_noise(N, 64, 2)
    height = height * (0.92 + 0.08 * n1) + 0.015 * n2
    tile_id = (x // cell) + (y // cell) * tiles
    tint = 0.85 + 0.15 * np.sin(tile_id * 12.9898) ** 2
    is_grout = (edge < grout)
    base = np.stack([0.62, 0.58, 0.52]) * (tint * (0.85 + 0.15 * n1))[..., None]
    base = np.where(is_grout[..., None], np.array([0.25, 0.24, 0.23]) * (0.8 + 0.2 * n2)[..., None], base)
    Image.fromarray((np.clip(base, 0, 1) * 255).astype(np.uint8), "RGB").save(os.path.join(TEX, "tiles_albedo.jpg"), quality=90, subsampling=2)
    # Tangent-space normal map, OpenGL convention (+Y = image up). Height gradient in pixels -> slope.
    strength = 6.0
    dhdx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) * 0.5 * strength
    dhdy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) * 0.5 * strength   # +image-y = down
    n = np.stack([-dhdx, dhdy, np.ones_like(dhdx)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    Image.fromarray(np.round((n * 0.5 + 0.5) * 255).astype(np.uint8), "RGB").save(os.path.join(TEX, "tiles_normal.png"), optimize=True)
    rough = np.where(is_grout, 0.92, 0.38 + 0.25 * n2 + 0.1 * n1)
    Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8), "L").save(os.path.join(TEX, "tiles_roughness.png"), optimize=True)
    ao = np.clip(0.35 + 0.65 * np.clip(edge / (grout + bevel), 0, 1) ** 0.6, 0, 1)
    Image.fromarray((ao * 255).astype(np.uint8), "L").save(os.path.join(TEX, "tiles_ao.png"), optimize=True)
    # Grate: metal bars with square holes (alpha = 0) for the masked material.
    G = 256; gy, gx = np.mgrid[0:G, 0:G]
    bar = ((gx % 32) < 7) | ((gy % 32) < 7)
    nz = value_noise(G, 8, 3)
    col = np.stack([0.55 + 0.1 * nz, 0.5 + 0.1 * nz, 0.45 + 0.08 * nz], -1)
    rgba = np.dstack([np.clip(col, 0, 1) * 255, np.where(bar, 255, 0)]).astype(np.uint8)
    Image.fromarray(rgba, "RGBA").save(os.path.join(TEX, "grate_albedo.png"), optimize=True)
    # Emissive panel: horizontal light strips.
    E = 128; ey, ex = np.mgrid[0:E, 0:E]
    strip = (((ey // 16) % 2) == 0) & ((ex % 64) > 6) & ((ex % 64) < 58)
    em = np.stack([np.where(strip, 255, 8), np.where(strip, 190, 8), np.where(strip, 90, 10)], -1).astype(np.uint8)
    Image.fromarray(em, "RGB").save(os.path.join(TEX, "panel_emissive.png"), optimize=True)


if __name__ == "__main__":
    os.makedirs(DATA, exist_ok=True); os.makedirs(TEX, exist_ok=True)
    gen_png_fixtures(); gen_jpeg_fixtures(); gen_textures()
    print("fixtures:", sorted(os.listdir(DATA)))
    print("textures:", sorted(os.listdir(TEX)))
