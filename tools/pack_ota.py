#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Keil MDK-ARM 编译后自动打包脚本 (After Build User Command, 兼容 Python 2.7 & Python 3.x)
功能：
  1. 可选调用 Keil FromElf.exe 将 .axf 转换为纯二进制 .bin
  2. 计算纯 .bin 的标准 IEEE 802.3 CRC32
  3. 组装 64 字节固定头 Ota_ImageHeader_t ("OTAH" + hw_type + hw_rev + fw_ver + size + crc32 + header_crc32)
  4. 输出可直接由 host_app_csharp 下发升级的 .ota 镜像包
"""

from __future__ import print_function
import argparse
import datetime
import os
import struct
import subprocess
import sys
import zlib

OTA_IMAGE_MAGIC = 0x4F544148  # "OTAH"

HW_TYPE_MAP = {
    "master": 0x01,
    "bend": 0x02,
    "wave": 0x03,
}


def parse_version(ver_str):
    parts = [int(x) for x in ver_str.strip().lstrip("vV").split(".")]
    while len(parts) < 3:
        parts.append(0)
    return ((parts[0] & 0xFF) << 16) | ((parts[1] & 0xFF) << 8) | (parts[2] & 0xFF)


def ensure_dir(dir_path):
    if dir_path and not os.path.isdir(dir_path):
        os.makedirs(dir_path)


def main():
    parser = argparse.ArgumentParser(description="Pack Keil .axf/.bin into 64B-header .ota image")
    parser.add_argument("--axf", help="Path to Keil .axf file (if provided with --fromelf, converts to --bin first)")
    parser.add_argument("--fromelf", default=r"D:\Keil_v5\ARM\ARMCLANG\Bin\fromelf.exe", help="Path to FromElf.exe")
    parser.add_argument("--bin", help="Path to raw .bin file (defaults to <axf_stem>.bin when --axf is given)")
    parser.add_argument("--out", required=True, help="Output .ota file path")
    parser.add_argument("--hw-type", required=True, choices=["master", "bend", "wave"], help="Target hardware type")
    parser.add_argument("--fw-ver", default="2.2.0", help="Firmware version string, e.g. 2.2.0")
    parser.add_argument("--hw-rev", type=int, default=1, help="Hardware revision number")
    args = parser.parse_args()

    if not args.bin:
        if not args.axf:
            print("[pack_ota] ERROR: Either --bin or --axf must be specified", file=sys.stderr)
            return 1
        args.bin = os.path.splitext(args.axf)[0] + ".bin"

    if args.axf:
        if not os.path.isfile(args.axf):
            print("[pack_ota] ERROR: AXF file not found: %s" % args.axf, file=sys.stderr)
            return 1
        ensure_dir(os.path.dirname(os.path.abspath(args.bin)))
        cmd = [args.fromelf, "--bin", "--output", args.bin, args.axf]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        out, err = proc.communicate()
        if proc.returncode != 0:
            print("[pack_ota] ERROR: fromelf failed:\n%s\n%s" % (err, out), file=sys.stderr)
            return proc.returncode

    if not os.path.isfile(args.bin):
        print("[pack_ota] ERROR: BIN file not found: %s" % args.bin, file=sys.stderr)
        return 1

    with open(args.bin, "rb") as f:
        payload = f.read()

    if len(payload) == 0:
        print("[pack_ota] ERROR: BIN file is empty!", file=sys.stderr)
        return 1

    hw_type = HW_TYPE_MAP[args.hw_type]
    fw_ver_u32 = parse_version(args.fw_ver)
    image_size = len(payload)
    image_crc32 = zlib.crc32(payload) & 0xFFFFFFFF

    stamp = datetime.datetime.now().strftime("BUILD:%Y-%m-%d %H:%M:%S").encode("ascii")
    reserved = stamp[:40].ljust(40, b"\x00")

    header_body = struct.pack(
        "<IHHIII40s",
        OTA_IMAGE_MAGIC,
        hw_type,
        args.hw_rev & 0xFFFF,
        fw_ver_u32,
        image_size,
        image_crc32,
        reserved,
    )
    assert len(header_body) == 60
    header_crc32 = zlib.crc32(header_body) & 0xFFFFFFFF
    full_header = header_body + struct.pack("<I", header_crc32)
    assert len(full_header) == 64

    ensure_dir(os.path.dirname(os.path.abspath(args.out)))
    with open(args.out, "wb") as f:
        f.write(full_header)
        f.write(payload)

    print(
        "[pack_ota] OK -> %s | hw=%s(%d) ver=v%d.%d.%d bin=%dB crc32=0x%08X"
        % (
            args.out,
            args.hw_type,
            hw_type,
            (fw_ver_u32 >> 16) & 0xFF,
            (fw_ver_u32 >> 8) & 0xFF,
            fw_ver_u32 & 0xFF,
            image_size,
            image_crc32,
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
