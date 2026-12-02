"""把截图里右下角那个圆形按钮（截图 UI 残留）从旗面贴图上抹掉。

思路：这张图是「白底 + 一个圆形徽章」，按钮正好压在徽章边缘。所以不做通用修补，
而是直接用徽章的解析几何重建这一小块：
  s = |p - C| - R
  s > 0  -> 白底；s < 0 -> 用同一角度、半径 R-16 处的徽章底色径向延伸；
  |s| ~ 0 -> 补回徽章那圈浅蓝灰描边。
"""
import math
import struct
import sys
import zlib

SRC = sys.argv[1] if len(sys.argv) > 1 else "assets/flag_raw.png"
DST = sys.argv[2] if len(sys.argv) > 2 else "assets/flag.png"

# 徽章圆（由非白像素包围盒拟合得到）
CX, CY, R = 186.5, 153.5, 148.5
# 待修补的按钮圆
BX, BY, BR = 313.5, 250.0, 20.5


def decode(path):
    d = open(path, "rb").read()
    p, idat, w, h = 8, b"", 0, 0
    while p < len(d):
        ln = struct.unpack(">I", d[p:p + 4])[0]
        typ = d[p + 4:p + 8]
        if typ == b"IHDR":
            w, h = struct.unpack(">II", d[p + 8:p + 16])
        elif typ == b"IDAT":
            idat += d[p + 8:p + 8 + ln]
        elif typ == b"IEND":
            break
        p += 12 + ln
    raw = zlib.decompress(idat)
    stride = w * 3
    out = bytearray(stride * h)
    for y in range(h):
        ft = raw[y * (stride + 1)]
        cur = bytearray(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
        prev = out[(y - 1) * stride:y * stride] if y > 0 else None
        for x in range(stride):
            a = cur[x - 3] if x >= 3 else 0
            b = prev[x] if prev else 0
            c = prev[x - 3] if (prev and x >= 3) else 0
            v = cur[x]
            if ft == 1:
                v += a
            elif ft == 2:
                v += b
            elif ft == 3:
                v += (a + b) // 2
            elif ft == 4:
                pp = a + b - c
                pa, pb, pc = abs(pp - a), abs(pp - b), abs(pp - c)
                v += a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
            cur[x] = v & 0xFF
        out[y * stride:(y + 1) * stride] = cur
    return w, h, out


def save_png(path, w, h, rgb):
    def chunk(t, data):
        c = t + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)

    raw = b"".join(b"\x00" + bytes(rgb[y * w * 3:(y + 1) * w * 3]) for y in range(h))
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9))
    png += chunk(b"IEND", b"")
    open(path, "wb").write(png)


def main():
    w, h, px = decode(SRC)

    def get(x, y):
        x = min(max(x, 0), w - 1)
        y = min(max(y, 0), h - 1)
        i = (y * w + x) * 3
        return float(px[i]), float(px[i + 1]), float(px[i + 2])

    def bilinear(fx, fy):
        x0, y0 = int(fx), int(fy)
        tx, ty = fx - x0, fy - y0
        c00, c10, c01, c11 = get(x0, y0), get(x0 + 1, y0), get(x0, y0 + 1), get(x0 + 1, y0 + 1)
        res = []
        for k in range(3):
            top = c00[k] * (1 - tx) + c10[k] * tx
            bot = c01[k] * (1 - tx) + c11[k] * tx
            res.append(top * (1 - ty) + bot * ty)
        return res

    def smoothstep(e0, e1, x):
        t = min(max((x - e0) / (e1 - e0), 0.0), 1.0)
        return t * t * (3 - 2 * t)

    white = (255.0, 255.0, 255.0)
    hits = 0
    for y in range(int(BY - BR) - 2, int(BY + BR) + 3):
        for x in range(int(BX - BR) - 2, int(BX + BR) + 3):
            if not (0 <= x < w and 0 <= y < h):
                continue
            dx, dy = x - BX, y - BY
            if dx * dx + dy * dy > BR * BR:
                continue

            # 相对徽章圆心的极坐标
            ex, ey = x - CX, y - CY
            dist = math.hypot(ex, ey)
            if dist < 1e-3:
                ex, ey, dist = 1.0, 0.0, 1.0
            ux, uy = ex / dist, ey / dist
            s = dist - R

            # 徽章底色：沿同一角度向内延伸（避开按钮）
            inner = bilinear(CX + ux * (R - 16.0), CY + uy * (R - 16.0))
            t = smoothstep(-3.0, 3.0, s)
            col = [inner[k] * (1 - t) + white[k] * t for k in range(3)]

            # 徽章描边（浅蓝灰圆环）
            ring = math.exp(-(s * s) / (2.0 * 1.6 * 1.6))
            rim = (inner[0] * 0.42 + 198 * 0.58, inner[1] * 0.42 + 208 * 0.58,
                   inner[2] * 0.42 + 220 * 0.58)
            col = [col[k] * (1 - ring * 0.9) + rim[k] * (ring * 0.9) for k in range(3)]

            i = (y * w + x) * 3
            for k in range(3):
                px[i + k] = int(min(max(col[k], 0.0), 255.0) + 0.5)
            hits += 1

    save_png(DST, w, h, px)
    print(f"patched {hits} px -> {DST}")


main()
