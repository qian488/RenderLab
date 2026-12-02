import struct, zlib, sys
def load_bmp(p):
    d=open(p,'rb').read(); off=struct.unpack('<I',d[10:14])[0]
    w,h=struct.unpack('<ii',d[18:26]); row=(w*3+3)//4*4
    rows=[]
    for y in range(abs(h)):
        r=d[off+y*row:off+y*row+w*3]
        rows.append([(r[i*3+2],r[i*3+1],r[i*3]) for i in range(w)])
    return w,abs(h),rows[::-1] if h>0 else rows
def save_png(p,w,h,rows):
    raw=b''.join(b'\x00'+bytes([c for px in row for c in px]) for row in rows)
    def chunk(t,data):
        c=t+data
        return struct.pack('>I',len(data))+c+struct.pack('>I',zlib.crc32(c)&0xffffffff)
    open(p,'wb').write(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(raw,6))+chunk(b'IEND',b''))
src,dst=sys.argv[1],sys.argv[2]
w,h,r=load_bmp(src); save_png(dst,w,h,r); print(dst,w,h)
