"""Send one recording to a running TEACHER_KWS patrol image over the ESP TCP link."""

import argparse
import socket
import struct
import subprocess
import time
import zlib

HEADER = b"!T1\n"
READY = b"T1 READY\n"
LABELS = {"UNKNOWN", "BEST_TEACHER", "BEST_TEACHING_ASSISTANT"}


def encode_pcm(pcm):
    """Encode mono 8 kHz PCM16LE using the firmware training convention."""
    encoded = bytearray()
    for (sample,) in struct.iter_unpack("<h", pcm):
        magnitude = min(abs(sample), 32635) + 132
        exponent = magnitude.bit_length() - 8
        encoded.append(
            ~(
                (128 if sample < 0 else 0)
                | exponent << 4
                | (magnitude >> (exponent + 3) & 15)
            )
            & 255
        )
    return bytes(encoded)


def blocks(audio):
    for pos in range(0, len(audio), 160):
        part = audio[pos : pos + 160]
        yield bytes([len(part)]) + part


def trailer(audio):
    return b"\0" + struct.pack("<I", zlib.crc32(audio))


def recognize(host, port, audio):
    if not 16000 < len(audio) <= 40000:
        raise ValueError("录音总时长须超过 2 秒且最多 5 秒")
    with (
        socket.create_connection((host, port), timeout=4) as sock,
        sock.makefile("rb") as reply,
    ):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.sendall(b"0 U S\n")
        if not reply.readline(896).startswith(b"T 0 "):
            raise ValueError("停车握手失败")
        sock.sendall(HEADER)
        if reply.readline(896) != READY:
            raise ValueError("开发板未就绪，请确认选择了双问句固件")
        for block in blocks(audio):
            sock.sendall(block)
            time.sleep(block[0] / 8000)
        sock.sendall(trailer(audio))
        fields = reply.readline(896).decode("ascii").split()
        if len(fields) != 2 or fields[0] != "T1" or fields[1] not in LABELS:
            raise ValueError("双问句回包无效")
        return fields[1]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=7070)
    args = parser.parse_args()
    raw = subprocess.check_output(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-i",
            args.audio,
            "-t",
            "5.1",
            "-ar",
            "8000",
            "-ac",
            "1",
            "-f",
            "s16le",
            "-",
        ]
    )
    print(recognize(args.host, args.port, encode_pcm(raw)))
