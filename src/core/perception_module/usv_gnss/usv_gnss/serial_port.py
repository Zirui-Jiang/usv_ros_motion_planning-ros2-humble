# 用 termios 直接把串口设成原始模式 8N1 并非阻塞读取整行；不依赖 pyserial（Jetson 镜像里没有）。
"""Non-blocking line reader for a POSIX serial port (raw 8N1, no flow control)."""
import os
import termios

# 一行 NMEA 最长 82 字符；缓冲超过此长度仍无换行时丢弃，防止串口噪声撑爆内存。
MAX_LINE = 1024


# 打开串口并配置波特率；read_lines 一次取走已到达的完整行，设备拔出时抛 OSError。
class SerialLineReader:
    def __init__(self, path: str, baudrate: int):
        speed = getattr(termios, f"B{baudrate}", None)
        if speed is None:
            raise ValueError(f"unsupported baud rate {baudrate}")
        self.path = path
        self._buffer = b""
        self.discarded = 0
        self.fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attributes = termios.tcgetattr(self.fd)
            attributes[0] = termios.IGNPAR                                  # iflag
            attributes[1] = 0                                               # oflag
            attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL    # cflag: 8N1
            attributes[3] = 0                                               # lflag: raw
            attributes[4] = attributes[5] = speed
            # VMIN=1：无数据时非阻塞读报 EAGAIN；VMIN=0 时 Linux 会直接返回 0 字节，与断线（挂断）分不开。
            attributes[6][termios.VMIN] = 1
            attributes[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            os.close(self.fd)
            raise

    # 读出当前可读的全部字节，按换行切分；不完整的尾部留到下一次。
    def read_lines(self) -> list:
        chunks = []
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            if not chunk:
                raise OSError(f"{self.path} closed (end of file)")
            chunks.append(chunk)
            if len(chunk) < 4096:
                break
        if not chunks:
            return []
        data = self._buffer + b"".join(chunks)
        *lines, self._buffer = data.split(b"\n")
        if len(self._buffer) > MAX_LINE:
            self._buffer = b""
            self.discarded += 1
        return [line.decode("ascii", "replace").strip() for line in lines if line.strip()]

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
