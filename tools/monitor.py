"""Read-only MC02 USART1 capture, diagnostics and JSONL logging."""
import argparse
import binascii
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
import time

MAGIC = b"RM01"
FRAME = struct.Struct("<4s16I10f8B4h4H10H10h10h10h10H10BH")
FRAME2 = struct.Struct("<4s16I10f8B4h4H10H10h10h10h10H10B4hH")
FRAMES = {MAGIC: FRAME, b"RM02": FRAME2}
MOTORS = "wheel1 wheel2 wheel3 wheel4 trackL trackR liftL liftR yaw pitch".split()
MODES = ["停止", "行驶", "越阶", "收回", "等待回中", "故障", "零速闭环"]
FAULTS = ["通信硬件", "电机反馈或过温", "零位", "升降超差", "收回超时", "堵转", "配置", "行程越界", "麦轮超速"]
COUNTERS = "bad tx_err lost dbus_err dropped".split()


def unpack(packet):
    values = iter(FRAMES[bytes(packet[:4])].unpack(packet))
    magic = next(values)
    names = ("ms seq online fault rx1 rx2 tx1 tx2 dbus dbus_err bad tx_err lost dropped "
             "max_chassis_ms max_gimbal_ms left_mm right_mm yaw_rad pitch_rad yaw_set_rad "
             "pitch_set_rad gyro_z vx vy wz mode armed zero_ok imu_ok switch0 switch1 output enabled")
    row = {name: next(values) for name in names.split()}
    for key, n in (("channels", 4), ("stack_free", 4), ("ecd", 10), ("rpm", 10),
                   ("current", 10), ("cmd", 10), ("max_gap_ms", 10), ("temp_c", 10)):
        row[key] = [next(values) for _ in range(n)]
    row["faults"] = [v for i,v in enumerate(FAULTS) if row["fault"] & 1 << i]
    row["online_motors"] = [v for i,v in enumerate(MOTORS) if row["online"] & 1 << i]
    row["dr16"] = bool(row["online"] & 1024)
    if row["enabled"] & 32:
        row["fric_running"] = bool(row["online"] & (1 << 14))
        row["online_motors"].extend(name for i, name in enumerate(("fricL", "fricR", "trigger"), 11)
                                    if row["online"] & (1 << i))
    if magic == b"RM02":
        row["ch4"] = next(values)
        row["shoot_rpm"] = [next(values) for _ in range(3)]
    elif row["enabled"] & 64:
        ch4, left = ("yaw_rad", "pitch_rad") if row["enabled"] & 4 else ("left_mm", "right_mm")
        row["ch4"] = int(row.pop(ch4))
        row["shoot_rpm"] = [int(row.pop(k)) for k in (left, "yaw_set_rad", "pitch_set_rad")]
    if row["enabled"] & 128:
        row["wheel_target_rpm"] = [row.pop(k) for k in ("left_mm","right_mm","yaw_set_rad","pitch_set_rad")]
    return row


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = self.skipped = self.resets = 0
        self.prev = None

    def feed(self, data):
        self.buf.extend(data)
        while True:
            pos = min((i for i in (self.buf.find(m) for m in FRAMES) if i >= 0), default=-1)
            if pos == -1:
                del self.buf[:-3]
                return
            del self.buf[:pos]
            size = FRAMES[bytes(self.buf[:4])].size
            if len(self.buf) < size:
                return
            packet = self.buf[:size]
            if binascii.crc_hqx(packet[:-2], 0xFFFF) != int.from_bytes(packet[-2:], "little"):
                self.crc_errors += 1
                del self.buf[0]
                continue
            del self.buf[:size]
            r = unpack(packet)
            if self.prev is not None:
                delta = (r["seq"] - self.prev) & 0xffffffff
                if 0 < delta < 0x80000000:
                    self.skipped += delta - 1
                else:
                    self.resets += 1
            self.prev = r["seq"]
            yield r


def summary(r):
    if "wheel_target_rpm" in r:
        return (f'{r["ms"]} ms  麦轮台架 解锁={r["armed"]} 拨杆={r["switch0"]}/{r["switch1"]} '
                f'目标={[round(x) for x in r["wheel_target_rpm"]]} 实测={r["rpm"][:4]} '
                f'指令={r["cmd"][:4]} 在线掩码={r["online"] & 15:04b} 故障={r["faults"]}')
    shoot = (f'CH4={r["ch4"]} 摩擦轮开关={int(r["fric_running"])} 左右拨RPM={r["shoot_rpm"]} '
             if "ch4" in r else "")
    lift = (f'滑轨零位={r["zero_ok"]} 左右mm={r["left_mm"]:.2f}/{r["right_mm"]:.2f} '
            if r["enabled"] & 4 else "")
    gimbal = (f'云台实际/目标(°) Yaw={math.degrees(r["yaw_rad"]):.2f}/{math.degrees(r["yaw_set_rad"]):.2f} '
              f'Pitch={math.degrees(r["pitch_rad"]):.2f}/{math.degrees(r["pitch_set_rad"]):.2f} '
              if r["enabled"] & 8 else "")
    mode = MODES[r["mode"]] if r["mode"] < len(MODES) else "未知"
    return (f'{r["ms"]} ms  {mode}  输出开关={r["output"]}  DR16={int(r["dr16"])} '
            f'杆量={r["channels"]}  {lift}{gimbal}{shoot}CAN1/2累计={r["rx1"]}/{r["rx2"]} '
            f'在线={",".join(r["online_motors"]) or "无"} '
            f'故障={",".join(r["faults"]) or "无"}')


def monitor(port, seconds, dest):
    import serial
    dev = serial.Serial(baudrate=115200, timeout=0.12)
    dev.port = port
    dev.dtr = dev.rts = False
    parser = Decoder()
    count = received = faults = 0
    first = last = None
    log = None
    report_at = 0
    seen = intermittent = 0
    bench = [[0,0,0,0] for _ in range(4)]
    try:
        with dev:
            start = time.monotonic()
            while time.monotonic() - start < seconds:
                data = dev.read(min(4096,dev.in_waiting or 1))
                received += len(data)
                for r in parser.feed(data):
                    if first is None:
                        first = r
                        dest.parent.mkdir(parents=True,exist_ok=True)
                        log = dest.open("x", encoding="utf8")
                    intermittent |= seen & ~r["online"]
                    seen |= r["online"]
                    faults |= r["fault"]
                    for i,target in enumerate(r.get("wheel_target_rpm",[])):
                        if abs(target) >= 80 and r["online"] & (1<<i):
                            speed = r["rpm"][i]
                            bench[i][0] += 1
                            bench[i][1] += abs(speed-target)
                            bench[i][2] += int(speed*target<0 and abs(speed)>15)
                            bench[i][3] = max(bench[i][3],abs(speed))
                    r["host_time"] = datetime.now().astimezone().isoformat(timespec="milliseconds")
                    log.write(json.dumps(r, ensure_ascii=False) + "\n")
                    count += 1
                    if time.monotonic() >= report_at or last is None or any(
                            r[k] != last[k] for k in ("mode","online","fault")):
                        print(summary(r), flush=True)
                        report_at = time.monotonic() + 1
                        log.flush()
                    last = r
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
    print(f"{port} 收到 {received} 字节，有效帧 {count}，CRC 错误 {parser.crc_errors}，"
          f"序号缺口 {parser.skipped}，序号重置 {parser.resets}")
    if last is None:
        print("未检测到 RM01/RM02 帧。请核对固件、端口、PA9 到 RX 和共地。")
        return 2
    print("日志", dest)
    if "wheel_target_rpm" in last:
        for name,(n,err,reverse,peak) in zip(("左前1","右前2","右后3","左后4"),bench):
            print(name, f"有效点 {n}，转速平均绝对误差 {err/n:.1f} rpm，反向点 {reverse}，实测峰值 {peak} rpm" if n else "未检测到有效点动")
    if not seen & 1024:
        print("本次未检测到有效 DR16 信号。")
    if intermittent:
        print("期间掉线过", [n for i,n in enumerate(MOTORS+["DR16"]) if intermittent & 1<<i])
    if faults:
        print("出现过故障", [n for i,n in enumerate(FAULTS) if faults & 1<<i])
    print("异常计数累计", {k:last[k] for k in COUNTERS})
    if not parser.resets:
        print("采集期计数变化", {k:(last[k]-first[k]) & 0xffffffff for k in ["rx1","rx2","dbus"]+COUNTERS})
    print("最大任务间隔(ms)",last["max_chassis_ms"],last["max_gimbal_ms"])
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",help="串口名称，例如 COM38")
    p.add_argument("--seconds",type=float,default=10)
    p.add_argument("--out",type=Path,help="新建 JSONL 文件路径")
    args = p.parse_args()
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    if not args.port:
        if len(ports)!=1:
            p.error(f"请用 --port 指定调试串口。当前端口 {[v.device for v in ports]}")
        args.port = ports[0].device
    path = args.out or Path(__file__).resolve().parents[1]/"logs"/datetime.now().strftime("mc02_%Y%m%d_%H%M%S_%f.jsonl")
    try:
        sys.exit(monitor(args.port,args.seconds,path))
    except OSError as err:
        sys.exit(f"采集失败：{err}")

