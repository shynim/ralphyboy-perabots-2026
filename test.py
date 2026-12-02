from pathlib import Path

CANDIDATES = [
    "components/config/include/pins.h",
    "components/drivers/lidar.cpp",
    "components/drivers/src/lidar.cpp",
    "components/drivers/include/lidar.h",
]

def main() -> None:
    root = Path.cwd()
    for rel in CANDIDATES:
        path = root / rel
        if path.is_file():
            print(f"--- BEGIN {rel} ---")
            print(path.read_text(encoding="utf-8", errors="replace"))
            print(f"--- END {rel} ---\n")
        else:
            print(f"[missing] {rel}")

if __name__ == "__main__":
    main()