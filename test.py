from pathlib import Path

ROOT = Path(".")
IMU_H = ROOT / "components/drivers/include/imu.h"


def main() -> None:
    if not IMU_H.exists():
        print("Missing components/drivers/include/imu.h")
        return

    text = IMU_H.read_text(encoding="utf-8")
    old = "static constexpr uint8_t k_hdr1 = 0x55u;"
    new = "static constexpr uint8_t k_hdr1 = 0xAAu;  // BNO085 UART-RVC uses 0xAA, 0xAA header"

    if old not in text:
        print("Could not find k_hdr1 = 0x55u in imu.h")
        return

    IMU_H.write_text(text.replace(old, new, 1), encoding="utf-8")
    print("Updated k_hdr1 to 0xAAu in components/drivers/include/imu.h")


if __name__ == "__main__":
    main()