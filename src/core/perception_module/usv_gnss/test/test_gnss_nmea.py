# NMEA 解析：校验和、RMC 有效性与坐标换算、GPTRA 字段；用 2026-11-17 Jetson 上实际收到的无定位语句作样例。
"""Parsing of RMC and GPTRA sentences."""
import pytest

from usv_gnss.nmea import KNOT, NmeaError, RmcSentence, TraSentence, parse_sentence


def sentence(body):
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return f"${body}*{checksum:02X}"


# 室内无定位时接收机发出的原样语句：校验和正确，RMC 无效、TRA 解状态 0。
def test_receiver_lines_without_fix_parse_as_invalid():
    rmc = parse_sentence("$GNRMC,,V,,,,,,,,,,N,V*37\r\n")
    tra = parse_sentence("$GPTRA,-00001.00,0.00,0.00,0.00,0,00,0.00,0000*52")
    assert isinstance(rmc, RmcSentence) and not rmc.valid
    assert (rmc.status, rmc.mode, rmc.latitude, rmc.speed) == ("V", "N", None, None)
    assert isinstance(tra, TraSentence) and tra.quality == 0 and tra.satellites == 0


# NMEA 标准示例（无模式字段的旧版 RMC）：度分换算、节换米每秒。
def test_classic_rmc_example():
    rmc = parse_sentence("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A")
    assert rmc.valid
    assert rmc.latitude == pytest.approx(48 + 7.038 / 60)
    assert rmc.longitude == pytest.approx(11 + 31.0 / 60)
    assert rmc.speed == pytest.approx(22.4 * KNOT)
    assert rmc.course == 84.4


# 南纬西经取负；模式 E（推算）或 N 即使 status 为 A 也无效。
@pytest.mark.parametrize("mode,valid", [("A", True), ("D", True), ("R", True), ("F", True), ("E", False), ("N", False)])
def test_rmc_hemispheres_and_modes(mode, valid):
    rmc = parse_sentence(sentence(f"GNRMC,031500.00,A,3032.718,S,11423.576,W,0.5,10.0,181126,,,{mode},V"))
    assert rmc.valid is valid
    assert rmc.latitude == pytest.approx(-(30 + 32.718 / 60))
    assert rmc.longitude == pytest.approx(-(114 + 23.576 / 60))


def test_tra_fields():
    tra = parse_sentence(sentence("GPTRA,031500.00,359.50,1.20,-0.80,4,18,1.00,0000"))
    assert (tra.heading, tra.pitch, tra.roll, tra.quality, tra.satellites) == (359.5, 1.2, -0.8, 4, 18)


# 2026-11-19 室外实收：接收机改用 GN 前缀发 TRA，必须与 GPTRA 同样解析。
def test_gntra_from_receiver_is_parsed():
    tra = parse_sentence("$GNTRA,014805.00,284.06,-5.67,0.00,4,33,0.00,0000*7D")
    assert isinstance(tra, TraSentence)
    assert (tra.heading, tra.pitch, tra.quality, tra.satellites) == (284.06, -5.67, 4, 33)


def test_unknown_sentence_is_ignored():
    assert parse_sentence(sentence("GNGGA,031500.00,3032.718,N,11423.576,E,4,18,0.6,20.0,M,0.0,M,1.0,0000")) is None


@pytest.mark.parametrize("line", [
    "$GNRMC,,V,,,,,,,,,,N,V*36",        # wrong checksum
    "$GNRMC,,V,,,,,,,,,,N,V",           # no checksum
    "GNRMC,,V,,,,,,,,,,N,V*37",         # no $
])
def test_corrupt_lines_are_rejected(line):
    with pytest.raises(NmeaError):
        parse_sentence(line)


def test_bad_coordinate_is_rejected():
    with pytest.raises(NmeaError):
        parse_sentence(sentence("GNRMC,031500.00,A,3072.718,N,11423.576,E,0.5,10.0,181126,,,A,V"))
