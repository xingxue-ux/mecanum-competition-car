"""Build for STM32F407ZGT6. Never connects to a board."""
import argparse
from pathlib import Path
import os
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
CFLAGS = CPU + [
    "-O2", "-g", "-std=gnu11", "-Wall", "-Wextra", "-Wno-unused-parameter",
    "-ffunction-sections", "-fdata-sections", "-fno-common", "-DSTM32F407xx",
    "-Isrc", "-Icmsis/device", "-Icmsis/core",
]
STAGE_DRIVERS = """chassis clock competition config encoder esp_reset faultlog imu imu_mount
inertial k230 log motion motor panel pca9685 profile scanner servo servo_pwm speed_ctrl stepper
syscalls task_code uart""".split()


def run(tool, *args):
    name = "arm-none-eabi-" + tool
    folder = os.environ.get("ARM_GCC_BIN")
    executable = shutil.which(name, path=folder)
    if not executable:
        raise SystemExit(f"Cannot find {name}. Set ARM_GCC_BIN or PATH to the Arm GNU toolchain bin directory.")
    subprocess.run([executable, *args], cwd=ROOT, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="Build the legacy full mission separately")
    parser.add_argument("--skip-qr", action="store_true",
                        help="Build the full mission with QR scan bypassed")
    parser.add_argument("--raw-pick", action="store_true",
                        help="Build the raw-area camera alignment and pick trainer")
    parser.add_argument("--light-test", action="store_true",
                        help="Build the bring-up image that only drives PC13 and the PE3 ring")
    parser.add_argument("--imu-probe", action="store_true",
                        help="Build the parked-chassis IMU stability probe read back over SWD")
    parser.add_argument("--imu-store", action="store_true",
                        help="With --imu-probe: persist the re-levelled mount to Flash")
    parser.add_argument("--imu-break", action="store_true",
                        help="With --imu-probe: deliberately tilt the stored up by 9 deg")
    args = parser.parse_args()
    full = args.full or args.skip_qr or args.raw_pick
    cflags = list(CFLAGS)
    if args.skip_qr or args.raw_pick:
        cflags.append("-DQR_SCAN_ENABLED=0")
    if args.raw_pick:
        cflags.append("-DRAW_PICK_TRAINING=1")
    if args.imu_store:
        cflags.append("-DIMU_PROBE_STORE=1")
    if args.imu_break:
        cflags.append("-DIMU_PROBE_BREAK=1")
    if args.light_test:
        OUT = Path("build/light_test/f407_4motor")
    elif args.imu_probe:
        OUT = Path("build/imu_probe/f407_4motor")
    elif args.raw_pick:
        OUT = Path("build/raw_pick/f407_4motor")
    elif full:
        OUT = Path("build/full/f407_4motor")
    else:
        OUT = Path("build/f407_4motor")
    obj_dir = OUT.parent / "obj"
    (ROOT / obj_dir).mkdir(exist_ok=True, parents=True)
    objects = []
    if args.light_test:
        sources = [ROOT / "src" / "clock.c", ROOT / "src" / "panel.c",
                   ROOT / "lighttest" / "main.c"]
    elif args.imu_probe:
        sources = [ROOT / "src" / name for name in
                   ("clock.c", "uart.c", "log.c", "config.c", "imu.c",
                    "inertial.c", "imu_mount.c", "panel.c", "profile.c",
                    "syscalls.c")]
        sources.append(ROOT / "imuprobe" / "main.c")
    elif full:
        sources = sorted((ROOT / "src").glob("*.c"))
    else:
        sources = [ROOT / "src" / (name + ".c") for name in STAGE_DRIVERS]
        sources.extend(sorted((ROOT / "stage1").glob("*.c")))
    sources.append(ROOT / "cmsis/device/startup_stm32f407xx.s")
    for src in sources:
        obj = obj_dir / (src.stem + ".o")
        flags = ["-x", "assembler-with-cpp"] if src.suffix == ".s" else []
        run("gcc", *cflags, *flags, "-c", src.relative_to(ROOT), "-o", obj)
        objects.append(obj)
    elf = OUT.with_suffix(".elf")
    run("gcc", *objects, *CPU, "-O2", "-g", "-nostartfiles",
        "-specs=nano.specs", "-specs=nosys.specs", "-Wl,--gc-sections",
        "-Wl,--print-memory-usage", "-T", "cmsis/ld/stm32f407zgt6.ld",
        "-Wl,-Map=" + str(OUT.with_suffix(".map")), "-lm", "-o", elf)
    for fmt, ext in (("ihex", ".hex"), ("binary", ".bin")):
        run("objcopy", "-O", fmt, elf, OUT.with_suffix(ext))
    # 0x08020000 (sector 5) belongs to the fault log; 0x080E0000 (sector 11) to
    # the configuration. Growing past either must fail here, not at run time.
    if (ROOT / OUT.with_suffix(".bin")).stat().st_size > 0x20000:
        raise SystemExit("Application would overlap the fault-log sector at 0x08020000.")
    run("size", elf)
