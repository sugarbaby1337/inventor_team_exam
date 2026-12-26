"""离线互测 ArmorLink v1。可指定 RM_Vision_CPP 目录，默认使用同仓库的视觉工程。"""
import argparse
import csv
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build"


def msvc_env():
    """优先沿用 x64 开发者终端，也可在普通终端中定位 VS 和 Windows SDK。"""
    env = os.environ.copy()
    if not env.get("MSVC_ROOT") and shutil.which("cl") and env.get("INCLUDE") and env.get("LIB"):
        return "cl", env
    if env.get("MSVC_ROOT"):
        vs = Path(env["MSVC_ROOT"])
    else:
        where = Path(os.environ.get("ProgramFiles(x86)", "")) / "Microsoft Visual Studio/Installer/vswhere.exe"
        if not where.is_file():
            return None
        install = subprocess.check_output(
            [str(where), "-latest", "-products", "*", "-requires",
             "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath", "-utf8"]
        ).decode("utf-8-sig").strip()
        if not install:
            return None
        vc = Path(install) / "VC"
        version = (vc / "Auxiliary/Build/Microsoft.VCToolsVersion.default.txt").read_text().strip()
        vs = vc / "Tools/MSVC" / version

    if env.get("SDK_ROOT"):
        sdk = Path(env["SDK_ROOT"])
    else:
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\Microsoft\Windows Kits\Installed Roots") as key:
                sdk = Path(winreg.QueryValueEx(key, "KitsRoot10")[0])
        except OSError:
            return None
    versions = [d.name for d in (sdk / "Include").glob("10.*")
                if (d / "ucrt/stdio.h").is_file() and (sdk / "Lib" / d.name / "um/x64/kernel32.lib").is_file()]
    ver = env.get("SDK_VERSION") or max(versions, default="", key=lambda s: tuple(map(int, s.split("."))))
    cl = vs / "bin/Hostx64/x64/cl.exe"
    if not ver or not cl.is_file():
        return None
    inc, lib = sdk / "Include" / ver, sdk / "Lib" / ver
    env["INCLUDE"] = os.pathsep.join(map(str, [vs / "include", inc / "ucrt", inc / "shared", inc / "um"]))
    env["LIB"] = os.pathsep.join(map(str, [vs / "lib/x64", lib / "ucrt/x64", lib / "um/x64"]))
    env["PATH"] = str(cl.parent) + os.pathsep + env.get("PATH", "")
    return str(cl), env


def compile_cpp(work, vision):
    # 协议代码只需 types.hpp 中的 cv::Mat 类型声明，测试不创建或处理图像。
    # 占位头只在此次临时构建中可见，视觉工程保持原样。
    (work / "opencv2").mkdir()
    (work / "opencv2/core.hpp").write_text("#pragma once\nnamespace cv { class Mat {}; }\n", encoding="ascii")
    sources = [str(vision / "src/protocol.cpp"), str(ROOT / "tests/interop.cpp")]
    includes = [ROOT / "core", work, vision / "include"]
    exe = work / ("interop.exe" if os.name == "nt" else "interop")
    cxx = os.getenv("HOST_CXX")
    msvc = msvc_env() if os.name == "nt" and not cxx else None
    if msvc:
        cl, env = msvc
        args = [cl, "/nologo", "/std:c++17", "/EHsc", "/utf-8", "/W4", "/FIvector",
                *("/I" + str(p) for p in includes), "/Fe" + str(exe), *sources]
    else:
        env = None
        cxx = cxx or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            sys.exit("Use an x64 MSVC developer shell or set HOST_CXX to a C++17 g++/clang++.")
        args = [cxx, "-std=c++17", "-Wall", "-Wextra", "-include", "vector",
                *("-I" + str(p) for p in includes), *sources, "-o", str(exe)]
    print(f"C++ compiler: {args[0]}", flush=True)
    subprocess.run(args, cwd=work, env=env, check=True)
    return subprocess.check_output([str(exe)], cwd=work)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vision", nargs="?", type=Path, default=ROOT.parent / "RM_Vision_CPP")
    vision = parser.parse_args().vision.resolve()
    if not (vision / "src/protocol.cpp").is_file():
        sys.exit("Cannot find src/protocol.cpp. Run python -B tests/interop.py <RM_Vision_CPP>.")
    if not __debug__:
        sys.exit("Run tests without Python -O so that assertions are enabled.")
    # 每次互测重编电控，避免旧 tests.exe 与工作目录里的代码不一致。
    subprocess.run([sys.executable, "-B", "build.py", "host"], cwd=ROOT, check=True)
    with tempfile.TemporaryDirectory(prefix="interop_", dir=OUT) as temp:
        wire = compile_cpp(Path(temp), vision)
    tests = OUT / ("tests.exe" if os.name == "nt" else "tests")
    trace = subprocess.check_output([str(tests), "--replay"], input=wire)
    rows = {int(r["ms"]): r for r in csv.DictReader(io.StringIO(trace.decode()))}
    assert rows[33]["seq"] == "65536" and rows[33]["accepted"] == "2"
    assert (rows[33]["yaw_md"], rows[33]["pitch_md"]) == ("950", "-435")
    assert rows[66]["old"] == "1" and rows[90]["bad"] == "1"
    assert rows[100]["state"] == rows[182]["state"] == "HOLD"
    assert rows[183]["state"] == "RETURN" and rows[250]["state"] == "WAIT"
    assert int(rows[333]["yaw_md"]) < 0 and int(rows[333]["pitch_md"]) > 0
    assert rows[600]["state"] == "WAIT" and rows[600]["accepted"] == "4"
    (OUT / "cpp_packets.txt").write_bytes(wire.replace(b"\r\n", b"\n"))
    (OUT / "cpp_replay.csv").write_bytes(trace)
    print(trace.decode().replace("\r\n", "\n"), end="")
    print("PASS team protocol.cpp -> C controller, C commands -> C++ dispatcher -> C ACK")


if __name__ == "__main__":
    main()
