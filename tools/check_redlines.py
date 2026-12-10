#!/usr/bin/env python3
"""
Layer 3 & Firmware SDK 静态红线检查脚本（对齐 04_软件规范.docx 与 架构说明.pptx）
检查项：
1. modules/sdk 零芯片寄存器头文件（stm32*/gd32*）与单向依赖（platform 不依赖 sdk/）
2. Layer 3 新建业务模块（app/*.cpp, app/pid_controller.c, app/quintic_scurve.c,
   bootloader/, config/board_*, bsp/*_hw.h）禁止运行态堆分配与隐式堆 STL
3. 禁止大文件/构建产物/办公文档入库（git ls-files 检查）
"""
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ERRORS = []


def check_sdk_iron_rules():
    sdk_dir = os.path.join(ROOT, "modules", "sdk")
    if not os.path.isdir(sdk_dir):
        ERRORS.append("modules/sdk submodule directory missing")
        return

    chip_pat = re.compile(r'#include\s+[<"][^>"]*(?:stm32|gd32)[^>"]*[>"]', re.I)
    for sub in ("platform", "components"):
        base = os.path.join(sdk_dir, sub)
        for dp, _, fns in os.walk(base):
            for fn in fns:
                if fn.endswith((".c", ".cpp", ".h", ".hpp")):
                    fp = os.path.join(dp, fn)
                    txt = open(fp, encoding="utf-8", errors="ignore").read()
                    if chip_pat.search(txt):
                        ERRORS.append(f"[SDK铁律] 发现芯片头文件引用: {os.path.relpath(fp, ROOT)}")

    rev_pat = re.compile(r'#include\s+[<"]sdk/[^>"]*[>"]')
    for dp, _, fns in os.walk(os.path.join(sdk_dir, "platform")):
        for fn in fns:
            if fn.endswith((".c", ".cpp", ".h", ".hpp")):
                fp = os.path.join(dp, fn)
                txt = open(fp, encoding="utf-8", errors="ignore").read()
                if rev_pat.search(txt):
                    ERRORS.append(f"[SDK铁律] platform 反向依赖 components: {os.path.relpath(fp, ROOT)}")


def check_layer3_redlines():
    targets = [
        "app/wave/wave_app.hpp", "app/wave/wave_app.cpp",
        "app/bend/bend_app.hpp", "app/bend/bend_app.cpp",
        "app/master/master_app.hpp", "app/master/master_app.cpp",
        "app/common/pid_controller.h", "app/common/pid_controller.c",
        "app/common/quintic_scurve.h", "app/common/quintic_scurve.c",
        "bootloader/boot_ota.h", "bootloader/boot_ota.c",
        "config/board_config.h", "config/board_defaults.c",
        "config/board_config_store.h", "config/board_config_store.c",
        "bsp/wave_hw.h", "bsp/bend_hw.h", "bsp/master_hw.h",
    ]
    heap_pat = re.compile(
        r"\b(malloc|calloc|realloc|free|new|delete|std::string|std::vector|std::map|std::shared_ptr)\b"
    )
    chip_pat = re.compile(r'#include\s+[<"][^>"]*(?:stm32|gd32)[^>"]*[>"]', re.I)

    for rel in targets:
        fp = os.path.join(ROOT, rel)
        if not os.path.isfile(fp):
            continue
        for idx, line in enumerate(open(fp, encoding="utf-8", errors="ignore"), 1):
            s = line.strip()
            if s.startswith(("//", "/*", "*")):
                continue
            if heap_pat.search(s):
                ERRORS.append(f"[内存红线] {rel}:{idx} 禁止堆分配或隐式堆 STL: {s}")
            if chip_pat.search(s):
                ERRORS.append(f"[架构解耦] {rel}:{idx} 可测业务层禁止引用芯片头文件: {s}")


def check_repo_hygiene():
    bad_ext = re.compile(
        r"\.(bin|hex|elf|axf|o|d|log|zip|7z|rar|pdf|docx|doc|xlsx|pptx|csv|png|jpg|jpeg|mp4|exe|dll)$",
        re.I,
    )
    try:
        out = subprocess.check_output(["git", "ls-files"], cwd=ROOT, text=True)
    except Exception as exc:
        ERRORS.append(f"[仓库卫生] git ls-files 失败: {exc}")
        return

    for path in out.splitlines():
        if bad_ext.search(path):
            ERRORS.append(f"[仓库卫生] 禁止入库的二进制/文档产物: {path}")


def main():
    check_sdk_iron_rules()
    check_layer3_redlines()
    check_repo_hygiene()

    if ERRORS:
        print("Redline check FAILED:")
        for e in ERRORS:
            print("  -", e)
        sys.exit(1)

    print("Redline check PASSED: SDK iron rules, Layer 3 heap/chip isolation, and repo hygiene OK.")


if __name__ == "__main__":
    main()
