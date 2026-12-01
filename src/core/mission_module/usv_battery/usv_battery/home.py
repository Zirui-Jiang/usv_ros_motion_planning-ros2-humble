# 起航点的记录与持久化：开机后第一个任务开始时的船位作为起航点，写到文件，算法在水上重启后还能找回。
"""Home position bookkeeping for the low battery return."""
import json
import math
import os
import time


# 起航点存取：固定坐标优先；否则用文件里保存的、未过期的点；都没有时等第一个任务开始再记。
class HomeStore:
    def __init__(self, path="", keep_hours=6.0, fixed=None, wall_clock=time.time):
        self.path, self.keep_seconds, self.wall_clock = path, float(keep_hours) * 3600.0, wall_clock
        self.home, self.source = None, ""
        if fixed is not None and all(math.isfinite(value) for value in fixed):
            self.home, self.source = (float(fixed[0]), float(fixed[1])), "fixed"
        elif path:
            self._load()

    @property
    def fixed(self):
        return self.source == "fixed"

    # 记下起航点并保存；固定坐标时不改。force 为假时已有起航点就不覆盖（只认第一个任务）。
    def record(self, x, y, source, force=False):
        if self.fixed or (self.home is not None and not force):
            return False
        self.home, self.source = (float(x), float(y)), source
        self._save()
        return True

    # 读保存的起航点：超过保留时长视为上一次出航的、不用；墙钟早于保存时刻（Jetson 开机时钟回退、还没对时）时仍采用。
    def _load(self):
        try:
            with open(self.path, encoding="utf-8") as stream:
                data = json.load(stream)
            x, y, saved = float(data["x"]), float(data["y"]), float(data["saved_at"])
        except (OSError, ValueError, KeyError, TypeError):
            return
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self.wall_clock() - saved > self.keep_seconds:
            return
        self.home, self.source = (x, y), "file"

    def _save(self):
        if not self.path:
            return
        try:
            directory = os.path.dirname(self.path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            temporary = self.path + ".tmp"
            with open(temporary, "w", encoding="utf-8") as stream:
                json.dump({"x": self.home[0], "y": self.home[1], "source": self.source,
                           "saved_at": self.wall_clock()}, stream)
            os.replace(temporary, self.path)
        except OSError:
            pass  # 存不下只影响重启后找回，不影响本次返航
