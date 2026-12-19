"""One private BGR slot on tmpfs. Never queue frames or block the CSI producer."""
import fcntl
import math
import mmap
import os
from pathlib import Path
import struct
import tempfile
import time

import numpy as np


HEADER = struct.Struct("<QdII")


class FrameWriter:
    def __init__(self, path):
        self.path = Path(path)
        self.stream = self.buf = None

    def _open(self, size):
        self.close()
        fd, tmp = tempfile.mkstemp(dir=self.path.parent)
        try:
            self.stream = os.fdopen(fd, "w+b")
            self.stream.truncate(size)
            self.buf = mmap.mmap(fd, size)
            os.replace(tmp, self.path)
        finally:
            Path(tmp).unlink(missing_ok=True)

    def publish(self, seq, stamp, image):
        h,w,c = image.shape
        if image.dtype != np.uint8 or c != 3 or not image.flags.c_contiguous:
            raise ValueError("Expected contiguous BGR8")
        size = HEADER.size+image.nbytes
        if self.buf is None or len(self.buf)!=size:
            self._open(size)
        try:
            fcntl.flock(self.stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        try:
            self.buf[HEADER.size:] = memoryview(image).cast("B")
            HEADER.pack_into(self.buf,0,seq,stamp,w,h)
        finally:
            fcntl.flock(self.stream,fcntl.LOCK_UN)
        return True

    def close(self):
        if self.buf is not None:
            self.buf.close()
            self.buf = None
        if self.stream is not None:
            try:
                if self.path.exists() and os.path.samestat(self.path.stat(),os.fstat(self.stream.fileno())):
                    self.path.unlink(missing_ok=True)
            finally:
                self.stream.close()
                self.stream = None


def read_frame(path, previous=None):
    # Reopen by name so a camera restart cannot strand a reader on a dead inode.
    with open(path,"rb") as stream:
        fcntl.flock(stream,fcntl.LOCK_SH|fcntl.LOCK_NB)
        with mmap.mmap(stream.fileno(),0,access=mmap.ACCESS_READ) as buf:
            if len(buf)<HEADER.size:
                raise ValueError("Short frame")
            seq,stamp,w,h = HEADER.unpack_from(buf)
            if (not seq or not math.isfinite(stamp) or not 0<=time.monotonic()-stamp<.4
                    or not w or not h or HEADER.size+w*h*3!=len(buf)):
                raise ValueError("Invalid or stale camera frame")
            if previous == (seq,stamp):
                return seq,stamp,None
            return seq,stamp,np.ndarray((h,w,3),np.uint8,buffer=buf,offset=HEADER.size).copy()
