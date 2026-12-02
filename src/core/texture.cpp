#include "core/texture.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace rl {

namespace {

// ---------------------------------------------------------------- 位流 / Huffman（puff 风格）
struct BitReader {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;
    uint32_t buf = 0;
    int cnt = 0;

    int bit() {
        if (cnt == 0) {
            if (pos >= size) return -1;
            buf = data[pos++];
            cnt = 8;
        }
        int b = static_cast<int>(buf & 1u);
        buf >>= 1;
        --cnt;
        return b;
    }

    int bits(int need) {
        int v = 0;
        for (int i = 0; i < need; ++i) {
            int b = bit();
            if (b < 0) return -1;
            v |= b << i;
        }
        return v;
    }
};

struct Huffman {
    uint16_t count[16] = {};
    uint16_t symbol[288] = {};

    bool build(const uint8_t* lens, int n) {
        std::memset(count, 0, sizeof(count));
        for (int i = 0; i < n; ++i) ++count[lens[i]];
        if (count[0] == n) return true; // 全零 = 空表，合法
        int left = 1;
        for (int len = 1; len < 16; ++len) {
            left <<= 1;
            left -= count[len];
            if (left < 0) return false; // 过完备
        }
        uint16_t offs[16];
        offs[1] = 0;
        for (int len = 1; len < 15; ++len) offs[len + 1] = static_cast<uint16_t>(offs[len] + count[len]);
        for (int i = 0; i < n; ++i)
            if (lens[i]) symbol[offs[lens[i]]++] = static_cast<uint16_t>(i);
        return true;
    }

    int decode(BitReader& br) const {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len < 16; ++len) {
            int b = br.bit();
            if (b < 0) return -1;
            code |= b;
            int c = count[len];
            if (code - first < c) return symbol[index + (code - first)];
            index += c;
            first = (first + c) << 1;
            code <<= 1;
        }
        return -1;
    }
};

const uint16_t kLenBase[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                               31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
const uint8_t kLenExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                               2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
const uint16_t kDistBase[30] = {1,    2,    3,    4,    5,    7,     9,     13,    17,    25,
                                33,   49,   65,   97,   129,  193,   257,   385,   513,   769,
                                1025, 1537, 2049, 3073, 4097, 6145,  8193,  12289, 16385, 24577};
const uint8_t kDistExtra[30] = {0, 0, 0,  0,  1,  1,  2,  2,  3,  3,  4,  4,  5,  5,  6,
                                6, 7, 7,  8,  8,  9,  9,  10, 10, 11, 11, 12, 12, 13, 13};

bool inflateRaw(const uint8_t* in, size_t inSize, std::vector<uint8_t>& out) {
    BitReader br;
    br.data = in;
    br.size = inSize;
    out.clear();

    bool last = false;
    while (!last) {
        int f = br.bits(1);
        if (f < 0) return false;
        last = f != 0;
        int type = br.bits(2);
        if (type < 0) return false;

        if (type == 0) { // 存储块
            br.buf = 0;
            br.cnt = 0; // 丢到字节边界
            if (br.pos + 4 > inSize) return false;
            size_t len = static_cast<size_t>(in[br.pos] | (in[br.pos + 1] << 8));
            size_t nlen = static_cast<size_t>(in[br.pos + 2] | (in[br.pos + 3] << 8));
            br.pos += 4;
            if ((len ^ 0xFFFFu) != nlen) return false;
            if (br.pos + len > inSize) return false;
            out.insert(out.end(), in + br.pos, in + br.pos + len);
            br.pos += len;
            continue;
        }
        if (type != 1 && type != 2) return false;

        Huffman lit, dist;
        if (type == 1) { // 固定 Huffman
            uint8_t l[288];
            for (int i = 0; i < 144; ++i) l[i] = 8;
            for (int i = 144; i < 256; ++i) l[i] = 9;
            for (int i = 256; i < 280; ++i) l[i] = 7;
            for (int i = 280; i < 288; ++i) l[i] = 8;
            if (!lit.build(l, 288)) return false;
            uint8_t d[30];
            for (int i = 0; i < 30; ++i) d[i] = 5;
            if (!dist.build(d, 30)) return false;
        } else { // 动态 Huffman
            int hlit = br.bits(5);
            int hdist = br.bits(5);
            int hclen = br.bits(4);
            if (hlit < 0 || hdist < 0 || hclen < 0) return false;
            hlit += 257;
            hdist += 1;
            hclen += 4;
            if (hlit > 286 || hdist > 30) return false;

            static const uint8_t kOrder[19] = {16, 17, 18, 0, 8,  7, 9,  6, 10, 5,
                                               11, 4,  12, 3, 13, 2, 14, 1, 15};
            uint8_t codeLens[320];
            std::memset(codeLens, 0, sizeof(codeLens));
            for (int i = 0; i < hclen; ++i) {
                int v = br.bits(3);
                if (v < 0) return false;
                codeLens[kOrder[i]] = static_cast<uint8_t>(v);
            }
            Huffman clen;
            if (!clen.build(codeLens, 19)) return false;

            uint8_t all[320];
            std::memset(all, 0, sizeof(all));
            int n = 0;
            while (n < hlit + hdist) {
                int sym = clen.decode(br);
                if (sym < 0) return false;
                if (sym < 16) {
                    all[n++] = static_cast<uint8_t>(sym);
                } else {
                    int rep = 0;
                    uint8_t val = 0;
                    if (sym == 16) {
                        if (n == 0) return false;
                        val = all[n - 1];
                        int e = br.bits(2);
                        if (e < 0) return false;
                        rep = 3 + e;
                    } else if (sym == 17) {
                        int e = br.bits(3);
                        if (e < 0) return false;
                        rep = 3 + e;
                    } else {
                        int e = br.bits(7);
                        if (e < 0) return false;
                        rep = 11 + e;
                    }
                    if (n + rep > hlit + hdist) return false;
                    while (rep-- > 0) all[n++] = val;
                }
            }
            if (!lit.build(all, hlit)) return false;
            if (!dist.build(all + hlit, hdist)) return false;
        }

        for (;;) {
            int sym = lit.decode(br);
            if (sym < 0) return false;
            if (sym < 256) {
                out.push_back(static_cast<uint8_t>(sym));
            } else if (sym == 256) {
                break;
            } else {
                sym -= 257;
                if (sym >= 29) return false;
                int e = br.bits(kLenExtra[sym]);
                if (e < 0) return false;
                size_t len = kLenBase[sym] + static_cast<size_t>(e);

                int dsym = dist.decode(br);
                if (dsym < 0 || dsym >= 30) return false;
                int de = br.bits(kDistExtra[dsym]);
                if (de < 0) return false;
                size_t back = kDistBase[dsym] + static_cast<size_t>(de);
                if (back > out.size()) return false;

                size_t src = out.size() - back;
                for (size_t i = 0; i < len; ++i) {
                    uint8_t v = out[src + i]; // 先取值，避免扩容后引用失效
                    out.push_back(v);
                }
            }
        }
    }
    return true;
}

inline uint32_t be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline float srgbToLinear(float c) {
    if (c <= 0.0f) return 0.0f;
    return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

} // namespace

static bool gTexTrace = std::getenv("RENDERLAB_TEXTRACE") != nullptr;
#define TLOG(...) do { if (gTexTrace) std::printf(__VA_ARGS__); } while (0)

bool Texture::loadPNG(const std::string& path) {
    std::FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) { TLOG("tex: open fail\n"); return false; }
    std::fseek(fp, 0, SEEK_END);
    long sz = std::ftell(fp);
    std::fseek(fp, 0, SEEK_SET);
    if (sz <= 0) {
        std::fclose(fp);
        return false;
    }
    std::vector<uint8_t> file(static_cast<size_t>(sz));
    size_t got = std::fread(file.data(), 1, file.size(), fp);
    std::fclose(fp);
    if (got != file.size()) { TLOG("tex: read fail\n"); return false; }

    static const uint8_t kSig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (file.size() < 8 || std::memcmp(file.data(), kSig, 8) != 0) return false;

    int W = 0, H = 0, bitDepth = 0, colorType = -1, interlace = 0;
    std::vector<uint8_t> idat;
    size_t p = 8;
    while (p + 8 <= file.size()) {
        uint32_t len = be32(&file[p]);
        const uint8_t* type = &file[p + 4];
        const uint8_t* data = &file[p + 8];
        if (p + 12 + len > file.size()) break;
        if (std::memcmp(type, "IHDR", 4) == 0 && len >= 13) {
            W = static_cast<int>(be32(data));
            H = static_cast<int>(be32(data + 4));
            bitDepth = data[8];
            colorType = data[9];
            interlace = data[12];
        } else if (std::memcmp(type, "IDAT", 4) == 0) {
            idat.insert(idat.end(), data, data + len);
        } else if (std::memcmp(type, "IEND", 4) == 0) {
            break;
        }
        p += 12 + len;
    }
    TLOG("tex: %dx%d depth=%d ctype=%d interlace=%d idat=%zu\n", W, H, bitDepth, colorType, interlace,
         idat.size());
    if (W <= 0 || H <= 0 || bitDepth != 8 || interlace != 0) return false;
    if (colorType != 0 && colorType != 2 && colorType != 4 && colorType != 6) return false;
    if (idat.empty()) return false;

    int channels = (colorType == 0 || colorType == 4) ? 1 : 0;
    if (colorType == 2) channels = 3;
    if (colorType == 6) channels = 4;
    const bool hasAlpha = (colorType == 4 || colorType == 6);

    // IDAT 是 zlib 包装的 deflate 流：跳过 2 字节头（CMF/FLG），尾部 adler32 由 inflate 自然忽略
    size_t zoff = 0;
    if (idat.size() >= 2 && (idat[0] & 0x0Fu) == 8 && ((idat[0] << 8) | idat[1]) % 31 == 0) zoff = 2;
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(W) * H * (channels + 1) + 64);
    if (!inflateRaw(idat.data() + zoff, idat.size() - zoff, raw)) {
        TLOG("tex: inflate fail\n");
        return false;
    }
    TLOG("tex: inflated %zu (need %zu)\n", raw.size(), static_cast<size_t>(W) * H * (channels + 1));

    const size_t stride = static_cast<size_t>(W) * channels;
    if (raw.size() < stride * H + H) { TLOG("tex: size mismatch\n"); return false; }

    // 反滤波（就地）
    const int bpp = channels;
    for (int y = 0; y < H; ++y) {
        uint8_t* row = &raw[static_cast<size_t>(y) * (stride + 1)];
        int ft = row[0];
        uint8_t* cur = row + 1;
        uint8_t* prev = y > 0 ? &raw[static_cast<size_t>(y - 1) * (stride + 1) + 1] : nullptr;
        switch (ft) {
        case 0:
            break;
        case 1:
            for (size_t x = static_cast<size_t>(bpp); x < stride; ++x) cur[x] = static_cast<uint8_t>(cur[x] + cur[x - bpp]);
            break;
        case 2:
            if (prev)
                for (size_t x = 0; x < stride; ++x) cur[x] = static_cast<uint8_t>(cur[x] + prev[x]);
            break;
        case 3:
            for (size_t x = 0; x < stride; ++x) {
                int a = x >= static_cast<size_t>(bpp) ? cur[x - bpp] : 0;
                int b = prev ? prev[x] : 0;
                cur[x] = static_cast<uint8_t>(cur[x] + ((a + b) >> 1));
            }
            break;
        case 4:
            for (size_t x = 0; x < stride; ++x) {
                int a = x >= static_cast<size_t>(bpp) ? cur[x - bpp] : 0;
                int b = prev ? prev[x] : 0;
                int c = (prev && x >= static_cast<size_t>(bpp)) ? prev[x - bpp] : 0;
                int pp = a + b - c;
                int pa = std::abs(pp - a), pb = std::abs(pp - b), pc = std::abs(pp - c);
                int pr = (pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c);
                cur[x] = static_cast<uint8_t>(cur[x] + pr);
            }
            break;
        default:
            return false;
        }
    }

    w = W;
    h = H;
    rgb.resize(static_cast<size_t>(W) * H);
    alpha.assign(static_cast<size_t>(W) * H, 1.0f);
    for (int y = 0; y < H; ++y) {
        const uint8_t* row = &raw[static_cast<size_t>(y) * (stride + 1) + 1];
        for (int x = 0; x < W; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            const uint8_t* s = row + static_cast<size_t>(x) * channels;
            float r, g, b, a = 1.0f;
            if (channels == 1) {
                r = g = b = s[0] / 255.0f;
            } else {
                r = s[0] / 255.0f;
                g = s[1] / 255.0f;
                b = s[2] / 255.0f;
                if (channels == 4) a = s[3] / 255.0f;
            }
            if (hasAlpha) a = s[channels - 1] / 255.0f;
            rgb[i] = Vec3(srgbToLinear(r), srgbToLinear(g), srgbToLinear(b));
            alpha[i] = a;
        }
    }
    return true;
}

Vec3 Texture::sample(const Vec2& uv, float* outAlpha) const {
    if (empty()) {
        if (outAlpha) *outAlpha = 1.0f;
        return Vec3(1.0f);
    }
    float fx = uv.x * static_cast<float>(w) - 0.5f;
    float fy = uv.y * static_cast<float>(h) - 0.5f;
    int x0 = static_cast<int>(std::floor(fx));
    int y0 = static_cast<int>(std::floor(fy));
    float tx = fx - static_cast<float>(x0);
    float ty = fy - static_cast<float>(y0);
    int x1 = x0 + 1, y1 = y0 + 1;
    x0 = std::min(std::max(x0, 0), w - 1);
    x1 = std::min(std::max(x1, 0), w - 1);
    y0 = std::min(std::max(y0, 0), h - 1);
    y1 = std::min(std::max(y1, 0), h - 1);

    auto idx = [&](int x, int y) { return static_cast<size_t>(y) * w + x; };
    const Vec3 c00 = rgb[idx(x0, y0)], c10 = rgb[idx(x1, y0)];
    const Vec3 c01 = rgb[idx(x0, y1)], c11 = rgb[idx(x1, y1)];
    Vec3 top = c00 * (1.0f - tx) + c10 * tx;
    Vec3 bot = c01 * (1.0f - tx) + c11 * tx;
    if (outAlpha) {
        float a00 = alpha[idx(x0, y0)], a10 = alpha[idx(x1, y0)];
        float a01 = alpha[idx(x0, y1)], a11 = alpha[idx(x1, y1)];
        float at = a00 * (1.0f - tx) + a10 * tx;
        float ab = a01 * (1.0f - tx) + a11 * tx;
        *outAlpha = at * (1.0f - ty) + ab * ty;
    }
    return top * (1.0f - ty) + bot * ty;
}

bool findAsset(const std::string& relPath, std::string& outPath) {
    static const char* kPrefix[] = {"", "./", "../", "../../"};
    for (const char* pre : kPrefix) {
        std::string p = std::string(pre) + relPath;
        std::FILE* fp = std::fopen(p.c_str(), "rb");
        if (fp) {
            std::fclose(fp);
            outPath = p;
            return true;
        }
    }
    return false;
}

} // namespace rl
