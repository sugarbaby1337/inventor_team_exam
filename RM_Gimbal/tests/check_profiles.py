"""只对板级代码的临时副本做语法检查，不链接、不生成解锁固件。"""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import build

# 失败用例必须命中预期的 #error，缺头文件等无关错误不能算通过。
FIELDS = ("WIRING_VERIFIED", "DIVIDER_VERIFIED", "SERVOS_CALIBRATED", "ENABLE_AXES", "CH3_SCOPE_ONLY")
CASES = [
    # 名称、成品板标志、按 FIELDS 排列的宏值、预期诊断（None 表示应通过）
    ("axes",         1, (1, 1, 1, 3, 0), None),
    ("scope",        1, (1, 1, 0, 0, 1), None),
    ("learning",     0, (1, 1, 1, 1, 0), b"Learning board RGB"),
    ("wiring",       1, (0, 1, 1, 3, 0), b"Verify project wiring"),
    ("divider",      1, (1, 0, 1, 3, 0), b"Verify project wiring"),
    ("uncalibrated", 1, (1, 1, 0, 3, 0), b"Calibrate both axes"),
    ("mask",         1, (1, 1, 1, 4, 0), b"Calibrate both axes"),
    ("mixed",        1, (1, 1, 1, 1, 1), b"Only isolated CH3"),
]


def check(path, gcc):
    pins = path / "pins.h"
    original = pins.read_text(encoding="utf-8")
    for label, product, values, diagnostic in CASES:
        config = original
        for field, value in zip(FIELDS, values):
            pattern = rf"^#define[ \t]+{field}[ \t]+\d+\b"
            config, count = re.subn(pattern, f"#define {field} {value}", config, flags=re.MULTILINE)
            if count != 1:
                sys.exit(f"Expected one numeric definition of {field} in pins.h")
        pins.write_text(config, encoding="utf-8")
        result = subprocess.run([
            str(gcc), *build.CFLAGS, "-mcpu=cortex-m3", "-mthumb", "-DSTM32F103xB",
            "-DUSE_HAL_DRIVER", f"-DPRODUCT={product}", "-I" + str(path), "-Ivendor/HAL/Inc",
            "-Ivendor/device", "-Ivendor/CMSIS/Include", "-fsyntax-only", *sorted(path.glob("*.c"))
        ], cwd=build.ROOT, capture_output=True)
        if diagnostic is None:
            passed = result.returncode == 0
        else:
            passed = result.returncode != 0 and b"#error" in result.stderr and diagnostic in result.stderr
        if not passed:
            sys.stderr.buffer.write(result.stderr)
            sys.exit("Unexpected compile result: " + label)
        print("PASS compile guard", label, "allowed" if diagnostic is None else "rejected")


if __name__ == "__main__":
    build.OUT.mkdir(exist_ok=True)
    gcc = build.find_arm() / "arm-none-eabi-gcc"
    with tempfile.TemporaryDirectory(prefix="profile_", dir=build.OUT) as temp:
        board = Path(temp) / "board"
        shutil.copytree(build.ROOT / "board", board)
        check(board, gcc)
