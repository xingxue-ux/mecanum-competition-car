"""Run offline host tests only. No device, account or radio access."""
import os
import shutil
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware/f407_4motor"
SUITES = {
    "vision": ("task_code", "competition", "k230"),
    "mission": (),
    "mission_raw_training": ("task_code",),
    "stage1": ("../stage1/stage", "../stage1/serial", "motion", "profile",
               "k230", "competition", "scanner", "task_code"),
    "imu_mount": ("imu_mount",),
    "teach": ("teach",),
    "inertial": ("inertial",),
    "speed_ctrl": ("speed_ctrl",),
    "braking": ("profile",),
    "motion_nav": ("motion", "nav", "profile", "route11", "k230", "competition", "task_code"),
    "stepper": ("stepper",),
    "servo": ("servo",),
    "log": ("log",),
}
DEFINES = """BOARD_CONFIG_H MOTOR_DUTY_MAX=1000 ENCODER_CPR=1320 SPEED_PERIOD_MS=50
K230_UART_BAUD=115200 BOARD_UART_BAUD=115200 FIELD_TEST_BOOT=1""".split()


def run_c_tests():
    path = FW / "build/host"
    path.mkdir(parents=True, exist_ok=True)
    for suite, sources in SUITES.items():
        binary = path / (suite + (".exe" if os.name == "nt" else ""))
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Isrc",
                        *["-D" + d for d in DEFINES], f"tests/{suite}_test.c",
                        *[f"src/{s}.c" for s in sources], "-lm", "-o", binary],
                       cwd=FW, check=True)
        subprocess.run([binary], cwd=FW, check=True)


if __name__ == "__main__":
    run_c_tests()
    if shutil.which("javac") and shutil.which("java"):
        subprocess.run([sys.executable, "-B", "android/RoutePad/test.py"], cwd=ROOT, check=True)
    else:
        print("SKIP: RoutePad Java tests require a JDK")
    for test in ["tools/test_route_report.py", "tools/test_route11_ble.py",
                 "esp32/qr_bridge/tests/qr_test.py"]:
        subprocess.run([sys.executable, "-B", test], cwd=ROOT, check=True)
