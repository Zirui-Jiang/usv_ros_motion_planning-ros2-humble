# 平台回执日志：发出的 $ 报文按类型排队，收到同名 @ 回执时不论成功还是失败都写一行，带收到时刻和对应的发送报文与时刻；与 ROS 无关。
"""Log every platform reply to the adapter's ``$`` messages.

The platform answers each ``$`` line with ``@<kind>,<success>,<error>`` in the
order the lines were sent, so sent lines are queued per kind and each reply is
matched to the oldest one still waiting. Every reply, success or failure,
becomes one tab-separated line: the local time it was received, the reply as
received, the result, the error code, the matching ``$`` line, the local time
it was sent and the round trip in milliseconds.
"""
import collections
import datetime
import os

HEADER = "收到时刻\t回执\t结果\t错误码\t对应发送\t发送时刻\t往返毫秒\n"


# 本地时刻（time.time() 的秒数），精确到毫秒。
def stamp_text(wall):
    return datetime.datetime.fromtimestamp(wall).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


# 一次运行的回执日志；path 为空时只计数、不写文件。每类最多记 backlog 条还没收到回执的发送，平台不回执时不会越攒越多。
class ReplyLog:
    """Match platform replies to sent lines and append each one to a log file."""

    def __init__(self, path=None, backlog=50):
        self.path = path or None
        self.backlog = int(backlog)
        self.pending = {}
        # 各类回执的 [成功, 失败] 次数。
        self.counts = {}
        self._stream = None
        if self.path:
            os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
            fresh = not os.path.exists(self.path) or os.path.getsize(self.path) == 0
            # 行缓冲：每条回执随写随落盘，现场可以 tail -f，进程被杀也不丢。
            self._stream = open(self.path, "a", encoding="utf-8", buffering=1)
            if fresh:
                self._stream.write(HEADER)

    # 记下一条已发出的 $ 报文（text 不含行尾）。
    def sent(self, kind, text, wall):
        queue = self.pending.setdefault(kind, collections.deque(maxlen=self.backlog))
        queue.append((wall, text))

    # 连接断开：之前发出的报文不会再有回执。
    def reset(self):
        self.pending.clear()

    # reply 为 protocol.Reply，text 为收到的原文，wall 为收到时刻；写一行日志并返回这一行的字段字典。
    def received(self, reply, text, wall):
        queue = self.pending.get(reply.kind)
        sent_wall, sent_text = queue.popleft() if queue else (None, "")
        counts = self.counts.setdefault(reply.kind, [0, 0])
        counts[0 if reply.ok else 1] += 1
        record = dict(received=stamp_text(wall), reply=text, ok=reply.ok, error=reply.error, sent=sent_text,
                      sent_at=stamp_text(sent_wall) if sent_wall is not None else "",
                      round_trip_ms=round((wall - sent_wall) * 1000.0) if sent_wall is not None else None)
        if self._stream is not None:
            self._stream.write("\t".join((
                record["received"], text, "成功" if reply.ok else "失败", reply.error,
                sent_text or "（没有对应的发送记录）", record["sent_at"],
                "" if record["round_trip_ms"] is None else str(record["round_trip_ms"]))) + "\n")
        return record

    def close(self):
        if self._stream is not None:
            self._stream.close()
            self._stream = None
