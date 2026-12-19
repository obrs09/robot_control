"""Single-planar RG10 capture on the 64-bit Pi, preserving V4L2 buffer timestamps."""
import ctypes as C
import fcntl
import mmap
import os
import select
import struct
import time
from contextlib import ExitStack


class Buffer(C.Structure):
    _fields_ = [("index", C.c_uint32), ("type", C.c_uint32), ("used", C.c_uint32),
                ("flags", C.c_uint32), ("field", C.c_uint32), ("sec", C.c_long),
                ("usec", C.c_long), ("timecode", C.c_uint8*16), ("sequence", C.c_uint32),
                ("memory", C.c_uint32), ("offset", C.c_ulong), ("length", C.c_uint32),
                ("reserved2", C.c_uint32), ("request_fd", C.c_int32)]


def timestamp(buf, now, frame_period):
    # For end-of-frame timestamps, the start of this frame is bounded by
    # one sensor frame period. Follow control needs the earlier bound.
    source = buf.flags & 0x70000  # V4L2_BUF_FLAG_TSTAMP_SRC_MASK
    if buf.flags & 0xe000 != 0x2000 or buf.flags & 0x40 or source not in (0, 0x10000):
        return None
    end = buf.sec + buf.usec/1_000_000
    capture = end if source == 0x10000 else end-frame_period
    return capture if end<=now and 0<=now-capture<=.95 else None


class RawCapture(ExitStack):
    def __init__(self, node, width, height, frame_period):
        super().__init__()
        if C.sizeof(Buffer)!=88 or C.sizeof(C.c_long)!=8:
            raise RuntimeError("Camera capture requires the Linux 64-bit V4L2 ABI")
        self.height, self.period = height, frame_period
        self.last_stamp = -float("inf")
        try:
            self.fd = os.open(node,os.O_RDWR|os.O_NONBLOCK)
            self.callback(os.close,self.fd)
            fmt = bytearray(208)
            struct.pack_into("=I",fmt,0,1)
            fcntl.ioctl(self.fd,0xc0d05604,fmt)  # G_FMT
            w,h,fourcc,_,self.stride = struct.unpack_from("=II4sII",fmt,8)
            if (w,h,fourcc)!=(width,height,b"RG10") or self.stride<width*2 or self.stride%2:
                raise ValueError("Unexpected IMX708 dimensions, pixel format or stride")
            request = bytearray(struct.pack("=IIIII",3,1,1,0,0))
            fcntl.ioctl(self.fd,0xc0145608,request)  # REQBUFS
            count = struct.unpack_from("=I",request)[0]
            if count<1: raise OSError("No V4L2 capture buffers")
            self.maps = []
            for i in range(count):
                buf = Buffer(index=i,type=1,memory=1)
                fcntl.ioctl(self.fd,0xc0585609,buf)  # QUERYBUF
                self.maps.append(self.enter_context(mmap.mmap(self.fd,buf.length,offset=buf.offset & 0xffffffff)))
                fcntl.ioctl(self.fd,0xc058560f,buf)  # QBUF
            kind = struct.pack("=I",1)
            fcntl.ioctl(self.fd,0x40045612,kind)  # STREAMON
            self.callback(fcntl.ioctl,self.fd,0x40045613,kind)  # STREAMOFF before unmapping
        except BaseException:
            self.close()
            raise

    def latest(self):
        if not select.select([self.fd],[],[],.30)[0]: return None
        dequeued = []
        selected = None
        try:
            for _ in self.maps:
                buf = Buffer(type=1,memory=1)
                try: fcntl.ioctl(self.fd,0xc0585611,buf)  # DQBUF
                except BlockingIOError: break
                dequeued.append(buf)
                stamp = timestamp(buf,time.monotonic(),self.period)
                if stamp is not None and stamp>self.last_stamp and buf.used>=self.stride*self.height:
                    if selected is None or stamp>selected[0]: selected = stamp,buf
            if selected is None: return None
            stamp,buf = selected
            frame = self.maps[buf.index][:self.stride*self.height]
            self.last_stamp = stamp
            return stamp,frame
        finally:
            for buf in dequeued: fcntl.ioctl(self.fd,0xc058560f,buf)
