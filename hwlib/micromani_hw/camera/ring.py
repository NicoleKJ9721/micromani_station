"""相机帧环：/dev/shm 下的内存映射文件，一个写者（相机采集）、多个读者（录制、网页预览、LeRobot 写入进程）。

为什么不用 ROS 图像话题：显微 4K（3840×2160×3 ≈ 25 MB/帧）30 Hz 约 750 MB/s，Python 节点经 DDS 发不动；
旧平台同样用“独立进程采集 + 共享内存原始帧”。帧时刻用主机 CLOCK_MONOTONIC（Linux 上跨进程一致），
与滑台 / 夹爪 / 力的收包时刻同一时基，录制按时刻对齐。

布局（小端）：
  文件头 64 B：magic "MMCAMRNG"、version u32、width u32、height u32、channels u32、slots u32、pad、
              write_seq u64（最新完整帧序号，0 = 还没有帧）
  每槽头 32 B：seq u64（0 = 写入中 / 空）、t_mono f64、t_wall f64、pad
  每槽数据 width×height×channels 字节（RGB，HWC，uint8）
写入：槽 seq 置 0 → 写数据与时刻 → 槽 seq = n → 文件头 write_seq = n。
读取：读槽 seq s1 → 拷贝数据 → 再读槽 seq s2，s1 == s2 == 期望序号才算有效（seqlock，读到被覆盖的槽就丢弃）。
只依赖 numpy / mmap，Python 3.10（ROS 节点）与 3.12（LeRobot 写入进程）都能用。
"""
from __future__ import annotations

import mmap
import os
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

MAGIC = b"MMCAMRNG"
VERSION = 1
HEADER = struct.Struct("<8sIIIII4xQ")         # magic, version, w, h, c, slots, write_seq
HEADER_SIZE = 64
SLOT_HEADER = struct.Struct("<Qdd8x")          # seq, t_mono, t_wall
SLOT_HEADER_SIZE = 32
WRITE_SEQ_OFFSET = HEADER.size - 8
SHM_DIR = Path("/dev/shm")


def ring_path(key: str) -> Path:
    return SHM_DIR / f"micromani_cam_{key}"


@dataclass
class Frame:
    seq: int
    t_mono: float
    t_wall: float
    image: np.ndarray            # (H, W, C) uint8，读者拿到的是自己的拷贝


class _Ring:
    def __init__(self, path: Path, mm: mmap.mmap, width: int, height: int, channels: int, slots: int) -> None:
        self.path, self._mm = path, mm
        self.width, self.height, self.channels, self.slots = width, height, channels, slots
        self.frame_bytes = width * height * channels
        self.slot_size = SLOT_HEADER_SIZE + self.frame_bytes
        self.shape = (height, width, channels)

    def _slot_off(self, seq: int) -> int:
        return HEADER_SIZE + ((seq - 1) % self.slots) * self.slot_size

    def close(self) -> None:
        try:
            self._mm.close()
        except (BufferError, ValueError):
            pass


class RingWriter(_Ring):
    """相机采集进程持有；创建（或重建）环文件，退出时删除。"""

    def __init__(self, key: str, width: int, height: int, channels: int = 3, slots: int = 32,
                 path: Path | None = None) -> None:
        path = path or ring_path(key)
        size = HEADER_SIZE + slots * (SLOT_HEADER_SIZE + width * height * channels)
        tmp = path.with_name(path.name + f".tmp{os.getpid()}")
        fd = os.open(tmp, os.O_CREAT | os.O_RDWR | os.O_TRUNC, 0o644)
        try:
            os.ftruncate(fd, size)
            mm = mmap.mmap(fd, size)
            ino = os.fstat(fd).st_ino              # os.replace 不改 inode：用来判断路径上还是不是自己的文件
        finally:
            os.close(fd)
        mm[:HEADER.size] = HEADER.pack(MAGIC, VERSION, width, height, channels, slots, 0)
        os.replace(tmp, path)                     # 读者只会看到完整初始化过的文件
        super().__init__(path, mm, width, height, channels, slots)
        self.seq = 0
        self._ino = ino

    def write(self, image: np.ndarray, t_mono: float, t_wall: float) -> int:
        if image.shape != self.shape or image.dtype != np.uint8:
            raise ValueError(f"帧尺寸 {image.shape}/{image.dtype} 与环 {self.shape}/uint8 不符")
        n = self.seq + 1
        off = self._slot_off(n)
        mm = self._mm
        mm[off:off + SLOT_HEADER_SIZE] = SLOT_HEADER.pack(0, 0.0, 0.0)
        dst = np.ndarray(self.shape, np.uint8, mm, off + SLOT_HEADER_SIZE)
        np.copyto(dst, image)
        mm[off:off + SLOT_HEADER_SIZE] = SLOT_HEADER.pack(n, t_mono, t_wall)
        mm[WRITE_SEQ_OFFSET:WRITE_SEQ_OFFSET + 8] = struct.pack("<Q", n)
        self.seq = n
        return n

    def write_with(self, fill, t_mono: float, t_wall: float) -> int:
        """T-05：零拷贝写入。fill(dst) 直接把图像写进本槽（dst 是共享内存上的视图，形状 = self.shape）；
        省掉“先生成一张 RGB 再整帧拷贝进槽”的一次 25 MB（4K）拷贝。fill 抛异常时本帧作废、序号不前进。"""
        n = self.seq + 1
        off = self._slot_off(n)
        mm = self._mm
        mm[off:off + SLOT_HEADER_SIZE] = SLOT_HEADER.pack(0, 0.0, 0.0)
        dst = np.ndarray(self.shape, np.uint8, mm, off + SLOT_HEADER_SIZE)
        fill(dst)
        mm[off:off + SLOT_HEADER_SIZE] = SLOT_HEADER.pack(n, t_mono, t_wall)
        mm[WRITE_SEQ_OFFSET:WRITE_SEQ_OFFSET + 8] = struct.pack("<Q", n)
        self.seq = n
        return n

    def unlink(self) -> None:
        """只删自己建的文件（R-07）：新写者（相机重连）已在同一路径重建时不能误删它的环。"""
        self.close()
        try:
            if os.stat(self.path).st_ino == self._ino:
                self.path.unlink()
        except OSError:
            pass


class RingReader(_Ring):
    """只读打开；文件被写者重建（相机重连、改分辨率）后 reopen() 即可。"""

    def __init__(self, key: str, path: Path | None = None) -> None:
        path = path or ring_path(key)
        fd = os.open(path, os.O_RDONLY)
        try:
            st = os.fstat(fd)                      # R-07：inode 取自实际映射的那个文件，不再关 fd 后按路径二次 stat
            size, ino = st.st_size, st.st_ino
            mm = mmap.mmap(fd, size, prot=mmap.PROT_READ)
        finally:
            os.close(fd)
        magic, version, w, h, c, slots, _ = HEADER.unpack(mm[:HEADER.size])
        if magic != MAGIC or version != VERSION:
            mm.close()
            raise ValueError(f"{path} 不是相机帧环（magic={magic!r} version={version}）")
        super().__init__(path, mm, w, h, c, slots)
        self.key = key
        self._ino = ino

    def stale(self) -> bool:
        """写者已重建环文件（或已退出删除）。"""
        try:
            return os.stat(self.path).st_ino != self._ino
        except FileNotFoundError:
            return True

    def latest_seq(self) -> int:
        return struct.unpack("<Q", self._mm[WRITE_SEQ_OFFSET:WRITE_SEQ_OFFSET + 8])[0]

    def _header(self, seq: int) -> tuple[int, float, float]:
        off = self._slot_off(seq)
        return SLOT_HEADER.unpack(self._mm[off:off + SLOT_HEADER_SIZE])

    def read(self, seq: int) -> Frame | None:
        """读指定序号的帧；已被覆盖 / 尚未写入时返回 None。"""
        if seq <= 0:
            return None
        s1, t_mono, t_wall = self._header(seq)
        if s1 != seq:
            return None
        off = self._slot_off(seq) + SLOT_HEADER_SIZE
        img = np.frombuffer(self._mm, np.uint8, self.frame_bytes, off).reshape(self.shape).copy()
        s2, _, _ = self._header(seq)
        return Frame(seq, t_mono, t_wall, img) if s2 == seq else None

    def latest(self) -> Frame | None:
        for _ in range(3):
            f = self.read(self.latest_seq())
            if f is not None:
                return f
        return None

    def times(self) -> list[tuple[int, float]]:
        """环内所有有效帧的 (序号, 单调时刻)，按序号升序；只读槽头，不拷贝图像。"""
        latest = self.latest_seq()
        out = []
        for seq in range(max(1, latest - self.slots + 1), latest + 1):
            s, t, _ = self._header(seq)
            if s == seq:
                out.append((seq, t))
        return out

    def nearest(self, t: float, max_skew: float) -> tuple[int, float] | None:
        """|帧时刻 − t| ≤ max_skew 的最近帧 (序号, 时刻)。"""
        best = None
        for seq, ft in self.times():
            d = abs(ft - t)
            if d <= max_skew and (best is None or d < best[0]):
                best = (d, seq, ft)
        return None if best is None else (best[1], best[2])

    def at_or_before(self, t: float, stale_s: float) -> tuple[int, float] | None:
        best = None
        for seq, ft in self.times():
            if t - stale_s <= ft <= t and (best is None or ft > best[1]):
                best = (seq, ft)
        return best


def open_reader(key: str, path: Path | None = None) -> RingReader | None:
    try:
        return RingReader(key, path)
    except (FileNotFoundError, ValueError, OSError):
        return None
