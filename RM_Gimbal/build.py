"""在电脑上构建测试和 STM32 固件。只写 build/，不访问串口或下载器。"""
import argparse
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "build"
CFLAGS = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-g", "-Icore"]


def sources(folder):
    # 编译时用相对路径，兼容安装在含空格或中文目录下的工程。
    return sorted(p.relative_to(ROOT) for p in (ROOT / folder).glob("*.c"))


CORE = sources("core")


def run(*args):
    subprocess.run([str(a) for a in args], cwd=ROOT, check=True)


def installed_tools(prefix):
    """Windows 备用查找，只读系统安装记录，不依赖安装盘符。"""
    if os.name != "nt":
        return
    import winreg
    key = r"SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall"
    for view in (winreg.KEY_WOW64_32KEY, winreg.KEY_WOW64_64KEY):
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key, 0, winreg.KEY_READ | view) as parent:
                for i in range(winreg.QueryInfoKey(parent)[0]):
                    name = winreg.EnumKey(parent, i)
                    if not name.startswith(prefix):
                        continue
                    try:
                        with winreg.OpenKey(parent, name) as item:
                            icon = winreg.QueryValueEx(item, "DisplayIcon")[0]
                        yield Path(icon.split(",")[0].strip('"')).parent
                    except OSError:
                        continue
        except OSError:
            continue


def find_host():
    # 有的 GCC 能显示版本却无法启动编译前端，先用一行 C 代码验证。
    override = os.getenv("HOST_CC")
    if override:
        candidates = [override]
    else:
        candidates = ["gcc", "cc", "clang"]
        candidates += [str(base / "MinGW64/bin/gcc.exe") for base in installed_tools("Dev-C++")]
    for name in candidates:
        cc = shutil.which(name)
        if not cc:
            continue
        probe = subprocess.run([cc, "-std=c11", "-x", "c", "-fsyntax-only", "-"],
                               input=b"int main(void) {return 0;}\n", capture_output=True)
        if probe.returncode == 0:
            return cc
        print(f"Skipping unusable C compiler: {cc}", file=sys.stderr)
        if probe.stderr:
            sys.stderr.buffer.write(probe.stderr)
    sys.exit("No usable C11 compiler. Set HOST_CC to the GCC or Clang executable.")


def host():
    cc = find_host()
    run(cc, "--version")
    suffix = ".exe" if os.name == "nt" else ""
    exe = Path("build") / ("tests" + suffix)
    run(cc, *CFLAGS, "-O2", *CORE, "tests/test.c", "-o", exe)
    run(exe)
    ref = Path("build") / ("test_link" + suffix)
    run(cc, *CFLAGS, "-O2", "tests/test_link.c", "-o", ref)
    run(ref)
    run(sys.executable, "-B", "tools/vision.py", "--check", exe)


def find_arm():
    override = os.getenv("ARM_BIN")
    if override:
        folder = Path(override).expanduser().resolve()
        if not shutil.which(str(folder / "arm-none-eabi-gcc")):
            sys.exit("ARM_BIN must be the directory containing arm-none-eabi-gcc.")
        return folder
    gcc = shutil.which("arm-none-eabi-gcc")
    if gcc:
        return Path(gcc).absolute().parent

    # 先尝试新版 CubeIDE，按数字比较，避免 1.9 排在 1.19 之后。
    def version(path):
        return tuple(map(int, re.findall(r"\d+", str(path))))

    roots = installed_tools("STMicroelectronics STM32CubeIDE")
    for base in sorted(roots, key=version, reverse=True):
        candidates = base.glob("plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe")
        for tool in sorted(candidates, key=version, reverse=True):
            return tool.parent
    sys.exit("Arm GNU Toolchain not found. Set ARM_BIN to its bin directory.")


def check_image(name, product):
    """检查 F103C8 的 20 KiB SRAM 栈顶、64 KiB Flash 上限和关键中断向量。"""
    data = (OUT / (name + ".bin")).read_bytes()
    base = 0x08000000

    def thumb_address(address):
        return (address & 1) and base <= address < base + len(data)

    def vector(index):
        return struct.unpack_from("<I", data, 4 * index)[0]

    sp, pc = vector(0), vector(1)
    if sp != 0x20005000 or not thumb_address(pc) or len(data) > 65536:
        sys.exit("Invalid vector or image size")

    # 头 16 项为内核向量，外设向量下标为 16 + IRQn。
    # 缺失的中断函数可能仍链接到默认死循环，取未使用的 RCC 向量作为对照。
    indexes = [3, 15, 16 + 38]  # HardFault、SysTick、USART2
    if product:
        indexes.extend([16 + 37, 16 + 31, 16 + 32])  # USART1、I2C1 事件及错误
    vectors = [vector(i) for i in indexes]
    if (vector(16 + 5) in vectors or len(set(vectors)) != len(vectors)
            or not all(thumb_address(v) for v in vectors)):
        sys.exit("Missing or invalid interrupt handlers")
    print(f"{name}: vector OK, SP={sp:#010x} reset={pc:#010x}, flash image={len(data)} bytes", flush=True)


def firmware(product):
    prefix = str(find_arm() / "arm-none-eabi-")
    name = "product_armorlink" if product else "learning_armorlink"
    path = "build/" + name
    gcc = prefix + "gcc"
    run(gcc, "--version")
    run(gcc, *CFLAGS, "-Os", "-mcpu=cortex-m3", "-mthumb", "-mfloat-abi=soft",
        "-DSTM32F103xB", "-DUSE_HAL_DRIVER", f"-DPRODUCT={int(product)}",
        "-ffunction-sections", "-fdata-sections", "-fno-common",
        "-Iboard", "-Ivendor/HAL/Inc", "-Ivendor/device", "-Ivendor/CMSIS/Include",
        *CORE, *sources("board"), *sources("vendor/HAL/Src"),
        "vendor/device/system_stm32f1xx.c", "vendor/device/startup_stm32f103xb.s",
        "-Tboard/f103c8.ld", "-Wl,--gc-sections,-Map=" + path + ".map",
        "--specs=nano.specs", "--specs=nosys.specs", "-o", path + ".elf")
    run(prefix + "size", path + ".elf")
    for fmt, ext in (("ihex", "hex"), ("binary", "bin")):
        run(prefix + "objcopy", "-O", fmt, path + ".elf", path + "." + ext)
    check_image(name, product)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("target", nargs="?", default="all", choices=("all", "host", "learning", "product"))
    target = args.parse_args().target
    OUT.mkdir(exist_ok=True)
    if target in ("host", "all"):
        host()
    for board in ("learning", "product"):
        if target in (board, "all"):
            firmware(board == "product")


if __name__ == "__main__":
    main()
