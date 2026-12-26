"""ArmorLink v1: independent reference encoder, offline C replay, optional serial."""
import argparse
import binascii
import csv
import io
from pathlib import Path
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]

def packet(seq, dx, dy, color=1, valid=True, uptime=0):
    if color not in (1,2) or not -320 <= dx < 320 or not -240 <= dy < 240:
        raise ValueError("color or offset out of range")
    def pm(px, half):
        return (1 if px >= 0 else -1)*((abs(px)*1000+half//2)//half)
    fields=(1,1,color,95,1,320+dx,240+dy,86,46,pm(dx,320),pm(dy,240)) if valid else (
            0,2,color,0,0,0,0,0,0,0,0)
    payload=struct.pack("<IIHBBBBHHHHhh",uptime&0xffffffff,seq&0xffffffff,*fields)
    body=struct.pack("<BBHB",1,1,seq&0xffff,len(payload))+payload
    return bytes.fromhex("a55a")+body+struct.pack("<H",binascii.crc_hqx(body,0xffff))

def scenario(mode, seq, dx, dy, color, fps):
    for i in range(5*fps+1):
        t = round(1000*i/fps)
        if i < fps or mode=="track":
            frame = packet(seq+i,dx,dy,color,uptime=t)
        elif mode in ("duplicate","older"):
            index=fps-(1 if mode=="duplicate" else 2)
            frame=packet(seq+index,dx,dy,color,uptime=round(1000*index/fps))
        elif mode=="invalid":
            frame = packet(seq+i,0,0,color,False,t)
        elif mode=="badcrc":
            b = packet(seq+i,dx,dy,color,uptime=t)
            frame = b[:-1]+bytes([b[-1]^1])
        else:
            frame = b""
        yield t,frame

def replay(exe,stream):
    text = "".join(f"{t} {b.hex()}\n" for t,b in stream)
    return subprocess.run([str(exe),"--replay"],input=text,capture_output=True,
                          text=True,check=True).stdout

def check(exe):
    if not __debug__:
        sys.exit("Run tests without Python -O so that assertions are enabled.")
    for fps in (15,30,60):
        for mode in ("silence","duplicate","invalid","older","badcrc","track"):
            text = replay(exe, scenario(mode,0xfffffff9,120,60,2,fps))
            rows = list(csv.DictReader(io.StringIO(text)))
            mid, last = rows[fps], rows[-1]
            assert int(mid["yaw_md"]) > 0 and int(mid["pitch_md"]) < 0
            if mode=="track":
                assert last["state"]=="TRACK" and int(last["yaw_md"])==90000
                assert int(last["pitch_md"])==-30000
            else:
                assert last["yaw_md"]==last["pitch_md"]=="0" and last["state"]=="WAIT"
                assert int(last["accepted"])==(len(rows) if mode=="invalid" else fps)
            if mode in ("duplicate","older"):
                assert int(last["old"])==len(rows)-fps
            if mode=="badcrc":
                assert int(last["bad"])>=len(rows)-fps
    print("PASS Python encoder -> C replay: 18 runs, 15/30/60 fps, uint32 wrap")
    print("Example (seq=1, red, +120,+60):",packet(1,120,60).hex(" "))

def send(port,stream):
    try:
        import serial
    except ImportError:
        sys.exit("Serial only: install pyserial or use tools/send.ps1 on Windows")
    with serial.Serial(port,115200,timeout=0,write_timeout=0.3) as link:
        time.sleep(1.7)
        base=time.monotonic()
        for t,b in stream:
            time.sleep(max(0,base+t/1000-time.monotonic()))
            if b:
                link.write(b)
            if link.in_waiting:
                print(link.read(link.in_waiting).decode("ascii","replace"),end="")

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode",choices=["silence","duplicate","invalid","older","badcrc","track"],default="silence")
    ap.add_argument("--fps",type=int,default=30,choices=[15,30,60])
    ap.add_argument("--start",type=int,default=1)
    ap.add_argument("--dx",type=int,default=120)
    ap.add_argument("--dy",type=int,default=60)
    ap.add_argument("--color",choices=["red","blue"],default="red")
    dest=ap.add_mutually_exclusive_group()
    dest.add_argument("--check",type=Path)
    dest.add_argument("--port")
    dest.add_argument("--wire",action="store_true")
    a=ap.parse_args()
    if a.check:
        check(a.check.resolve())
        return
    stream=scenario(a.mode,a.start,a.dx,a.dy,1 if a.color=="red" else 2,a.fps)
    if a.port:
        send(a.port,stream)
    elif a.wire:
        for t,b in stream:
            print(t,b.hex() or "-")
    else:
        exe=ROOT/"build"/("tests.exe" if sys.platform=="win32" else "tests")
        if not exe.exists():
            sys.exit("Run python build.py host first")
        print(replay(exe,stream),end="")

if __name__=="__main__":
    main()
