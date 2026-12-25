"""
CCSDS Space Packets (CCSDS 133.0-B-2), the unit almost every spacecraft uses for telemetry.

A packet is a 6-byte primary header, an optional secondary header, the data, and here a
2-byte error check:

    bits   field                    here
    3      version                  0
    1      type                     0 = telemetry (1 = telecommand)
    1      secondary header flag    1: a time code follows the primary header
    11     APID                     application process ID: which packet this is (0..2047)
    2      sequence flags           3 = an unsegmented packet
    14     sequence count           per APID, +1 each packet, wraps at 16384
    16     data length              bytes after the primary header, minus 1

    6      secondary header         CUC time: 4 bytes of seconds, 2 of 1/65536 s (clock.py)
    n      data                     the housekeeping values, big-endian (housekeeping.py)
    2      packet error control     CRC-16-CCITT over everything before it

Why each field earns its bits:
  • The APID tells the ground how to decode the data without any other context.
  • The sequence count is how the ground finds lost packets: a jump from 41 to 44 on one
    APID means two are missing.  14 bits wrap after 16,384 packets, so the ground must
    allow for the wrap (seq_gap).
  • The length lets the ground step from packet to packet in a stream, even through an
    APID it does not know.
  • The CRC catches bit errors from the radio link.  A packet with a bad CRC is dropped,
    not decoded into wrong numbers: a wrong value in an archive is worse than a gap.

Network byte order (big-endian) is the CCSDS convention, whatever the processor uses.
"""

import binascii
import struct
from dataclasses import dataclass

PRIMARY_HEADER = struct.Struct('>HHH')
TIME_CODE = struct.Struct('>IH')                 # CUC: coarse seconds, fine 1/65536 s
CRC = struct.Struct('>H')
HEADER_BYTES = PRIMARY_HEADER.size + TIME_CODE.size
OVERHEAD_BYTES = HEADER_BYTES + CRC.size          # 14 bytes around every packet's data
SEQ_MODULO = 1 << 14


def crc16_ccitt(data: bytes) -> int:
    """CRC-16-CCITT (polynomial x¹⁶ + x¹² + x⁵ + 1, 0x1021, initial value 0xFFFF), as
    CCSDS and ECSS specify for packet error control.  It catches every error of up to 3 bits
    and every burst of up to 16 bits in a packet this size.  The standard library's table
    version: flight code also uses a 256-entry table, one lookup per byte instead of 8 shifts."""
    return binascii.crc_hqx(data, 0xFFFF)


def crc16_ccitt_bitwise(data: bytes, crc: int = 0xFFFF) -> int:
    """The same CRC one bit at a time: the definition, kept to test the fast version against.
    The CRC is the remainder of the message, as a polynomial over GF(2), divided by 0x1021."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


@dataclass(frozen=True)
class Packet:
    apid: int
    seq: int
    coarse: int          # on-board time, whole seconds
    fine: int            # on-board time, 1/65536 s
    data: bytes

    @property
    def obt(self) -> float:
        return self.coarse + self.fine / 65536.0


def encode(apid: int, seq: int, obt: float, data: bytes) -> bytes:
    """One telemetry packet, with its CRC."""
    if not 0 <= apid < 2048:
        raise ValueError(f'APID {apid} does not fit 11 bits')
    coarse = int(obt)
    fine = min(int(round((obt - coarse) * 65536.0)), 65535)
    word1 = (0 << 13) | (0 << 12) | (1 << 11) | apid
    word2 = (0b11 << 14) | (seq % SEQ_MODULO)
    length = TIME_CODE.size + len(data) + CRC.size - 1
    body = PRIMARY_HEADER.pack(word1, word2, length) + TIME_CODE.pack(coarse, fine) + data
    return body + CRC.pack(crc16_ccitt(body))


class PacketError(ValueError):
    """A packet the ground must drop: bad length, bad CRC, not telemetry."""


def decode(raw: bytes) -> Packet:
    """Check and unpack one packet.  Raises PacketError instead of returning bad data."""
    if len(raw) < OVERHEAD_BYTES:
        raise PacketError('shorter than a header and a CRC')
    word1, word2, length = PRIMARY_HEADER.unpack_from(raw)
    if length + 1 + PRIMARY_HEADER.size != len(raw):
        raise PacketError('length field does not match the packet')
    if CRC.unpack_from(raw, len(raw) - CRC.size)[0] != crc16_ccitt(raw[:-CRC.size]):
        raise PacketError('CRC mismatch')
    if word1 >> 13 != 0 or (word1 >> 12) & 1 != 0 or not (word1 >> 11) & 1:
        raise PacketError('not a version-0 telemetry packet with a time code')
    coarse, fine = TIME_CODE.unpack_from(raw, PRIMARY_HEADER.size)
    return Packet(word1 & 0x7FF, word2 & 0x3FFF, coarse, fine, raw[HEADER_BYTES:-CRC.size])


def seq_gap(prev: int, seq: int) -> int:
    """Packets missing between two received sequence counts, allowing for the 14-bit wrap."""
    return (seq - prev - 1) % SEQ_MODULO
