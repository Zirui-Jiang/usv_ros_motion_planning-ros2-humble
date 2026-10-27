# 回执日志：成功、失败都写一行，按类型先发先配，带收到时刻、对应的发送报文和往返时间。
import datetime

from usv_ccs_bridge import protocol as p
from usv_ccs_bridge.reply_log import HEADER, ReplyLog, stamp_text

T0 = datetime.datetime(2026, 10, 27, 15, 2, 3, 105000).timestamp()


def _reply(text):
    return p.decode(text)


def test_every_reply_is_logged_with_its_sent_line(tmp_path):
    path = tmp_path / "logs" / "ccs_replies.log"
    log = ReplyLog(str(path))
    log.sent("OSBHV", "$OSBHV,CA", T0)
    log.sent("OSJET", "$OSJET,57,10.0,0,57,10.0,0", T0 + 0.5)
    log.sent("OSJET", "$OSJET,57,12.0,0,57,12.0,0", T0 + 1.5)
    ok = log.received(_reply("@OSBHV,1,"), "@OSBHV,1,", T0 + 0.018)
    failed = log.received(_reply("@OSJET,0,ERR_FIELD"), "@OSJET,0,ERR_FIELD", T0 + 0.52)
    second = log.received(_reply("@OSJET,1,"), "@OSJET,1,", T0 + 1.51)
    log.close()
    assert ok["sent"] == "$OSBHV,CA" and ok["round_trip_ms"] == 18 and ok["ok"]
    # 同类回执按发送顺序配对：第一条 OSJET 回执对第一条 OSJET。
    assert failed["sent"] == "$OSJET,57,10.0,0,57,10.0,0" and not failed["ok"] and failed["error"] == "ERR_FIELD"
    assert second["sent"] == "$OSJET,57,12.0,0,57,12.0,0" and second["round_trip_ms"] == 10
    lines = path.read_text(encoding="utf-8").splitlines()
    assert lines[0] + "\n" == HEADER
    assert lines[1].split("\t") == ["2026-10-27 15:02:03.123", "@OSBHV,1,", "成功", "", "$OSBHV,CA",
                                    "2026-10-27 15:02:03.105", "18"]
    assert lines[2].split("\t")[1:4] == ["@OSJET,0,ERR_FIELD", "失败", "ERR_FIELD"]
    assert len(lines) == 4
    assert log.counts == {"OSBHV": [1, 0], "OSJET": [1, 1]}


def test_reply_without_a_sent_line_and_after_reconnect(tmp_path):
    path = tmp_path / "ccs_replies.log"
    log = ReplyLog(str(path))
    log.sent("OSCA", "$OSCA,0,40.0,300", T0)
    # 断线后之前发出的报文不会再有回执，重连后的回执不能配到它们。
    log.reset()
    record = log.received(_reply("@OSCA,1,"), "@OSCA,1,", T0 + 2.0)
    assert record["sent"] == "" and record["round_trip_ms"] is None
    log.close()
    # 再次打开同一个文件只追加，不重复表头。
    ReplyLog(str(path)).close()
    lines = path.read_text(encoding="utf-8").splitlines()
    assert lines.count(HEADER.rstrip("\n")) == 1
    assert lines[1].split("\t")[4] == "（没有对应的发送记录）"


def test_counts_without_a_file():
    log = ReplyLog()
    log.sent("COLTYP", "$COLTYP,1,1,headon", T0)
    record = log.received(_reply("@COLTYP,1,"), "@COLTYP,1,", T0 + 0.1)
    assert log.path is None and record["sent"] == "$COLTYP,1,1,headon"
    assert stamp_text(T0) == "2026-10-27 15:02:03.105"


# 平台不回执时待配对队列有上限，不会越攒越多。
def test_pending_queue_is_bounded():
    log = ReplyLog(backlog=3)
    for i in range(10):
        log.sent("OSJET", f"$OSJET,{i},0.0,0,{i},0.0,0", T0 + i)
    assert [text for _, text in log.pending["OSJET"]] == [f"$OSJET,{i},0.0,0,{i},0.0,0" for i in (7, 8, 9)]
