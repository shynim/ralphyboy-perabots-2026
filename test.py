from pathlib import Path

ROOT = Path(".")
OUT_FILE = ROOT / "wanted_bundle.txt"

WANTED_PATHS: list[str] = [
    "CMakeLists.txt",
    "sdkconfig.defaults",
    "partitions.csv",
    "main/CMakeLists.txt",
    "main/main.cpp",
    "components/config/CMakeLists.txt",
    "components/config/include/pins.h",
    "components/config/include/geometry.h",
    "components/config/include/tuning.h",
    "components/config/include/timing.h",
    "components/core/CMakeLists.txt",
    "components/core/include/types.h",
    "components/core/include/units.h",
    "components/core/include/crc.h",
    "components/core/include/mailbox.h",
    "components/core/include/triple_buffer.h",
    "components/core/include/spsc_ring.h",
    "components/hal/CMakeLists.txt",
    "components/hal/include/clock.h",
    "components/hal/clock.cpp",
    "components/hal/include/i2c.h",
    "components/hal/i2c.cpp",
    "components/hal/include/uart.h",
    "components/hal/uart.cpp",
    "components/hal/include/pcnt.h",
    "components/hal/pcnt.cpp",
    "components/hal/include/pwm.h",
    "components/hal/pwm.cpp",
    "components/hal/include/capture.h",
    "components/hal/capture.cpp",
    "components/hal/include/adc.h",
    "components/hal/adc.cpp",
    "components/hal/include/rmt.h",
    "components/hal/rmt.cpp",
    "components/hal/include/nvs.h",
    "components/hal/nvs.cpp",
    "components/hal/include/trial1_runner.h",
    "components/hal/trial1_runner.cpp",
    "components/drivers/CMakeLists.txt",
    "components/drivers/include/driver_io.h",
    "components/drivers/include/expander.h",
    "components/drivers/expander.cpp",
    "components/drivers/include/motors.h",
    "components/drivers/motors.cpp",
    "components/drivers/include/encoders.h",
    "components/drivers/encoders.cpp",
    "components/drivers/include/sonar.h",
    "components/drivers/sonar.cpp",
    "components/drivers/include/imu.h",
    "components/drivers/imu.cpp",
    "components/drivers/include/lidar.h",
    "components/drivers/lidar.cpp",
    "components/drivers/include/lidar_driver.h",
    "components/drivers/lidar_driver.cpp",
    "components/drivers/include/lidar_parser.h",
    "components/drivers/lidar_parser.cpp",
    "host_test/test_hal_3b.cpp",
    "host_test/test_hal_3c.cpp",
    "host_test/test_hal_3d_trial1.cpp",
    "host_test/test_drivers_trial1.cpp",
]


def main() -> None:
    written = 0
    missing = 0

    with OUT_FILE.open("w", encoding="utf-8", errors="replace") as out:
        out.write(f"# Wanted Files Bundle ({len(WANTED_PATHS)} requested)\n\n")
        for rel in WANTED_PATHS:
            norm = Path(rel).as_posix()
            p = ROOT / norm
            if not p.exists() or not p.is_file():
                out.write(f"===== FILE: {norm} (MISSING ON DISK) =====\n\n")
                missing += 1
                continue

            try:
                content = p.read_text(encoding="utf-8", errors="replace")
            except OSError as e:
                out.write(f"===== FILE: {norm} (ERROR: {e}) =====\n\n")
                missing += 1
                continue

            out.write(f"===== FILE: {norm} =====\n")
            out.write(content)
            if not content.endswith("\n"):
                out.write("\n")
            out.write(f"===== END FILE: {norm} =====\n\n")
            written += 1

    print(f"Wrote {written} files to {OUT_FILE} (missing/errors: {missing}).")


if __name__ == "__main__":
    main()