"""recorder 侧：拉起并驱动 tools/lerobot_writer.py（.venv-lerobot 的 Python 3.12）。"""
from __future__ import annotations

import os
import selectors
import subprocess
import threading
from pathlib import Path
from typing import Any

from micromani_hw.recording.protocol import read_msg, write_msg


class WriterError(RuntimeError):
    pass


class SubprocessWriter:
    def __init__(self, python: str, script: str, log_path: str, start_timeout_s: float = 180.0) -> None:
        if not Path(python).exists():
            raise WriterError(f"找不到 LeRobot 环境的 Python：{python}（用 uv 建 .venv-lerobot，见 COLLAB 五-B）")
        Path(log_path).parent.mkdir(parents=True, exist_ok=True)
        self._log = open(log_path, "ab")             # 进程存活期间一直持有，close / _abort 时关
        # 不继承 PYTHONPATH：launch 给 ROS 节点加了 .venv（Python 3.10）的 site-packages，其中的二进制包
        # （pyarrow 等）会遮住 .venv-lerobot（3.12）里的同名包而导入失败；写入脚本自己把 hwlib 加进 sys.path
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME")}
        try:
            self.p = subprocess.Popen([python, "-u", script], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=self._log, bufsize=0, env=env)
        except OSError:
            self._log.close()
            raise
        self._lock = threading.Lock()
        try:
            hello = self._read(start_timeout_s)      # 导入 torch / lerobot 需要几秒
            if not hello.get("ok"):
                raise WriterError(hello.get("error", "写入进程启动失败"))
        except BaseException:
            self._abort()                            # T-05：握手失败 / 超时不留孤儿进程与打开的日志句柄
            raise

    def _abort(self) -> None:
        if self.p.poll() is None:
            self.p.kill()
        try:
            self.p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        for f in (self.p.stdin, self.p.stdout):
            try:
                if f is not None:
                    f.close()
            except OSError:
                pass
        self._log.close()

    def _read(self, timeout_s: float) -> dict[str, Any]:
        sel = selectors.DefaultSelector()
        sel.register(self.p.stdout, selectors.EVENT_READ)
        try:
            if not sel.select(timeout_s):
                raise WriterError(f"写入进程 {timeout_s:.0f} s 无响应")
        finally:
            sel.close()
        try:
            h, _ = read_msg(self.p.stdout)
        except EOFError as exc:
            raise WriterError(f"写入进程已退出（返回码 {self.p.poll()}），详见日志") from exc
        return h

    def _call(self, header: dict, blobs: list[bytes] | None = None, timeout_s: float = 30.0) -> dict[str, Any]:
        with self._lock:
            if self.p.poll() is not None:
                raise WriterError(f"写入进程已退出（返回码 {self.p.returncode}）")
            try:
                write_msg(self.p.stdin, header, blobs)
            except (BrokenPipeError, OSError) as exc:
                raise WriterError(f"写入进程管道断开：{exc}") from exc
            r = self._read(timeout_s)
        if not r.get("ok"):
            raise WriterError(r.get("error", "未知错误"))
        return r

    # ---------------------------------------------------------------- Writer 接口
    def open(self, root: str, repo_id: str, fps: int, features: dict, app_info: dict) -> dict:
        return self._call({"cmd": "open", "root": root, "repo_id": repo_id, "fps": fps, "features": features,
                           "app_info": app_info}, timeout_s=120.0)

    def frame(self, values: dict[str, list[float]], task: str, images: list[dict] | None = None) -> dict:
        """images：[{key: 特征名, ring: 帧环路径, seq: 帧序号}]，写入进程自己从共享内存读图（图像不经管道）。"""
        return self._call({"cmd": "frame", "values": values, "task": task, "images": images or []})

    def save(self, sidecars: dict, quality: dict) -> dict:
        return self._call({"cmd": "save", "sidecars": sidecars, "quality": quality}, timeout_s=300.0)

    def discard(self) -> None:
        self._call({"cmd": "discard"})

    def close(self) -> None:
        try:
            if self.p.poll() is None:
                self._call({"cmd": "close"}, timeout_s=120.0)
        finally:
            try:
                self.p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.p.kill()
            self._log.close()
