import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from monitor import Decoder, FRAME

data=Path(sys.argv[1]).read_bytes()
n=FRAME.size
assert len(data)==3*n
p=Decoder()
rows=list(p.feed(data))
assert len(rows)==3 and not p.crc_errors and not p.skipped
r=rows[1]
assert r["ms"]==100 and r["seq"]==1 and r["dr16"] and r["mode"]==2
assert r["online_motors"]==["yaw"] and r["channels"][2]==-321
assert r["rx2"]==70000
if "--bench" in sys.argv:
    assert r["wheel_target_rpm"]==[101,-102,-103,104] and "left_mm" not in r
else:
    assert r["left_mm"]==17.25 and r["pitch_set_rad"]==-0.25 and "wheel_target_rpm" not in r
assert r["rpm"][8]==-96 and r["cmd"][7]==-500 and r["ecd"][8]==8191
assert r["temp_c"][8]==34 and r["max_gap_ms"][1]==65535
stream=bytearray(data)
stream[n+14]^=1
p=Decoder()
out=[]
for b in b"noiseRM"+stream:
    out.extend(p.feed(bytes([b])))
assert [x["seq"] for x in out]==[0,2] and p.crc_errors==1 and p.skipped==1
print("USART1: C to Python, signed fields, CRC, fragmentation and resync passed")
