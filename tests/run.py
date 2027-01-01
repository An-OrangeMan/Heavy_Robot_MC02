"""Build host-only test profiles from a temporary copy. No Keil settings are changed."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os, shutil, subprocess, re

root = Path(__file__).resolve().parents[1]
cc = os.environ.get("CC") or shutil.which("clang") or shutil.which("gcc")
zig = Path(os.environ.get("TEMP", "/tmp"))/"rm27-zig"/"ziglang"/"zig.exe"
compiler = [cc] if cc else [str(zig) if zig.exists() else "zig", "cc"]
config = dict(ROBOT_OUTPUT_ENABLE=0, WHEEL_ENABLE=1, TRACK_ENABLE=1, GIMBAL_ENABLE=1, LIFT_ENABLE=1,
    CHASSIS_WHEEL_DIAMETER=152, CHASSIS_WHEEL_TRACK=360, CHASSIS_WHEEL_BASE=400,
    CHASSIS_REDUCTION_RATIO=19, CHASSIS_MAX_SPEED=2, CHASSIS_MAX_WZ=3,
    CHASSIS_ACCEL=10, CHASSIS_ALPHA=20, CLIMB_WHEEL_DIAMETER=90, CLIMB_TRACK_WIDTH=360,
    CLIMB_REDUCTION_RATIO=19, CLIMB_MAX_SPEED=2, LIFT_GEAR_MODULE=1, LIFT_GEAR_TEETH=20,
    LIFT_REDUCTION_RATIO=19, LIFT_MAX_HEIGHT=100, LIFT_MAX_SPEED=20, LIFT_RETURN_SPEED=10,
    LIFT_ACCEL=200, LIFT_SYNC_ERROR_MAX=3, LIFT_SYNC_KP=4, LIFT_HOLD_KP=5, LIFT_TOL_MM=0.5,
    LIFT_RETURN_TIMEOUT_MS=3000, GIMBAL_YAW_ZERO=0, GIMBAL_PITCH_ZERO=0,
    GIMBAL_PITCH_MIN_ANGLE=-10, GIMBAL_PITCH_MAX_ANGLE=20, YAW_ANGLE_KP=4,
    PITCH_ANGLE_KP=4, YAW_RATE_MAX=2, PITCH_RATE_MAX=2, GIMBAL_CENTER_RATE=1,
    DRIVE_BUDGET=4000, BLOCKED_CURRENT=100, OUTPUT_LIMITS="{1000,1000,1000,1000,1000,1000,1000,1000,1000,1000}")
for name in ("WHEEL", "TRACK", "LIFT", "YAW", "PITCH"):
    config[name+"_PID"] = "{1000,0,0}"

with TemporaryDirectory() as tmp:
    folder=Path(tmp)
    for profile in ("drive","passive","simulation"):
        app=folder/profile
        shutil.copytree(root/"application", app)
        if profile=="passive":
            h=app/"robot_config.h"
            h.write_text(h.read_text(encoding="utf8").replace("ROBOT_OUTPUT_ENABLE 1","ROBOT_OUTPUT_ENABLE 0").replace("WHEEL_ENABLE 1","WHEEL_ENABLE 0"),encoding="utf8")
        if profile=="simulation":
            found=set()
            for h in app.glob("*.h"):
                def change(m):
                    key=m[1]
                    if key not in config: return m[0]
                    found.add(key)
                    return f"#define {key} {config[key]}"
                h.write_text(re.sub(r"^#define (\w+) .*$", change, h.read_text(encoding="utf8"),flags=re.M),encoding="utf8")
            assert found==set(config),set(config)-found
        sources=[str(p) for p in app.glob("*.c") if p.name!="INS_task.c"]
        pid=root/"components/controller"
        exe=folder/(profile+".exe")
        subprocess.run(compiler+["-std=c99","-O0","-I"+str(app),"-I"+str(pid),*sources,
            str(pid/"pid.c"),str(root/"tests"/("drive_test.c" if profile=="drive" else "test.c")),"-o",str(exe),"-lm"],check=True)
        subprocess.run([str(exe)], check=True)


    bench=folder/"wheel_test.exe"
    sources=[str(p) for p in (root/"application").glob("*.c") if p.name!="INS_task.c"]
    subprocess.run(compiler+["-std=c99","-DWHEEL_BENCH=1","-I"+str(root/"application"),"-I"+str(pid),
        *sources,str(pid/"pid.c"),str(root/"tests/wheel_test.c"),"-o",str(bench),"-lm"],check=True)
    subprocess.run([str(bench)],check=True)
    import sys
    for is_bench in (0, 1):
        exe=folder/"frame.exe"
        fixture=folder/"frame.bin"
        subprocess.run(compiler+[f"-DWHEEL_BENCH={is_bench}","-std=c99","-I"+str(root/"application"),"-I"+str(pid),
            "-I"+str(root/"Bsp/inc"),str(root/"Bsp/debug_frame.c"),str(root/"application/detect_task.c"),
            str(root/"tests/frame_fixture.c"),"-o",str(exe)],check=True)
        subprocess.run([str(exe),str(fixture)],check=True)
        subprocess.run([sys.executable,str(root/"tests/check_frame.py"),str(fixture)]+(["--bench"] if is_bench else []),check=True)
