"""Losslessly decode a scoped X11 TrueColor XWD client image."""
import argparse
from pathlib import Path
import struct
import sys

import numpy as np
from PIL import Image


def decode(blob):
    if len(blob)<100:
        raise ValueError(f"Incomplete XWD header: {len(blob)} bytes")
    h=struct.unpack_from(">25I",blob)
    header,version,fmt,depth,width,height,xoffset,order,_,_,_,bpp,stride,visual,red,green,blue,_,_,colors,*_=h
    if version!=7 or header<100 or fmt!=2 or xoffset or order not in (0,1) or bpp not in (16,24,32) or visual not in (4,5):
        raise ValueError(f"Unsupported XWD header: {h}")
    start=header+colors*12
    line_bytes=width*(bpp//8)
    if not 0<width<=16384 or not 0<height<=16384 or line_bytes>stride or start+stride*height>len(blob):
        raise ValueError("Missing XWD pixel payload")
    buffer=np.frombuffer(blob,dtype=np.uint8,count=stride*height,offset=start).reshape(height,stride)
    channels=buffer[:,:line_bytes].reshape(height,width,bpp//8)
    if order:
        channels=channels[...,::-1]
    values=np.zeros((height,width),dtype=np.uint32)
    for n in range(bpp//8):
        values |= channels[...,n].astype(np.uint32) << (8*n)
    rgb=[]
    for mask in (red,green,blue):
        if not mask:
            raise ValueError("Empty XWD color mask")
        shift=(mask & -mask).bit_length()-1
        limit=mask >> shift
        rgb.append((((values & mask) >> shift)*255+limit//2)//limit)
    return Image.fromarray(np.stack(rgb,axis=-1).astype(np.uint8),"RGB")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    args=p.parse_args()
    image=decode(sys.stdin.buffer.read())
    with args.out.open("xb") as stream:
        image.save(stream,format="PNG")


if __name__=="__main__":
    main()
