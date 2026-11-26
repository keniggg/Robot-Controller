"""Per-object RGB captures, with atomic publication and no overwrites."""
from dataclasses import dataclass
import os
from pathlib import Path
import re
import tempfile

import cv2
import numpy as np


DEFAULT_CAPTURE_ROOT = '/home/zhuyupei/alicia_ws_full'
_NUMBERED_PNG = re.compile(r'([0-9]+)\.png', re.IGNORECASE)


@dataclass(frozen=True)
class CaptureFolder:
    name: str
    directory: Path
    count: int
    next_index: int

    @property
    def next_filename(self):
        return '%03d.png' % self.next_index


@dataclass(frozen=True)
class SavedCapture:
    path: Path
    folder: CaptureFolder


class ImageCaptureStore:
    def __init__(self, root=DEFAULT_CAPTURE_ROOT):
        self.root = Path(os.path.expandvars(str(root))).expanduser()
        if not self.root.is_absolute():
            raise ValueError('图像保存根目录必须是绝对路径')

    @staticmethod
    def validate_name(name):
        name = str(name).strip()
        if not name:
            raise ValueError('请输入物体名称')
        if name in ('.', '..') or any(
                char in '/\\' or ord(char) < 32 or ord(char) == 127
                for char in name):
            raise ValueError('物体名称不能包含路径分隔符、控制字符，也不能是 . 或 ..')
        return name

    def folder(self, name):
        name = self.validate_name(name)
        directory = self.root / name
        if directory.is_symlink():
            raise ValueError('物体目录不能是符号链接，请使用新的物体名称')
        count = largest = 0
        if directory.exists():
            with os.scandir(str(directory)) as entries:
                for entry in entries:
                    match = _NUMBERED_PNG.fullmatch(entry.name)
                    if match and entry.is_file(follow_symlinks=False):
                        count += 1
                        largest = max(largest, int(match.group(1)))
        return CaptureFolder(name, directory, count, largest + 1)

    def save_rgb(self, name, rgb):
        """Write a full-resolution RGB uint8 frame as lossless PNG."""
        folder = self.folder(name)
        rgb = np.asarray(rgb)
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or not rgb.size:
            raise ValueError('需要非空的 RGB uint8 三通道图像')
        ok, encoded = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if not ok:
            raise OSError('PNG 编码失败')
        folder.directory.mkdir(parents=True, exist_ok=True)
        # Check again after creation, before opening the temporary file.
        folder = self.folder(folder.name)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                    prefix='.capture-', suffix='.tmp', dir=str(folder.directory),
                    delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(encoded.tobytes())
                stream.flush()
                os.fsync(stream.fileno())
            index = folder.next_index
            while True:
                destination = folder.directory / ('%03d.png' % index)
                try:
                    # A hard link publishes a complete image atomically and
                    # fails if another collector already took this number.
                    os.link(str(temporary), str(destination))
                    break
                except FileExistsError:
                    index += 1
            return SavedCapture(destination, self.folder(folder.name))
        finally:
            if temporary is not None:
                temporary.unlink()
