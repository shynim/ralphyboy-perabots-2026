import shutil
from pathlib import Path

ROOT = Path(".")

OLD_HAL_DIR = ROOT / "components" / "hal"
NEW_HAL_DIR = ROOT / "components" / "perabot_hal"
BUILD_DIR = ROOT / "build"

PERABOT_HAL_CMAKE = """idf_component_register(
  SRCS
    "i2c.cpp"
    "uart.cpp"
    "pwm.cpp"
    "pcnt.cpp"
    "capture.cpp"
  INCLUDE_DIRS
    "include"
  REQUIRES
    config
    core
    hal
    esp_timer
    esp_driver_i2c
    esp_driver_uart
    esp_driver_gpio
    esp_driver_ledc
    esp_driver_pcnt
)
"""

DRIVERS_CMAKE = """idf_component_register(
  SRCS
    "expander.cpp"
  INCLUDE_DIRS
    "include"
  REQUIRES
    config
    core
    perabot_hal
)
"""

MAIN_CMAKE = """idf_component_register(
  SRCS
    "main.cpp"
  INCLUDE_DIRS
    "."
  REQUIRES
    config
    core
    perabot_hal
    drivers
    esp_timer
)
"""


def update_requires_line(text: str, old_dep: str, new_dep: str) -> str:
    lines = text.splitlines()
    out: list[str] = []
    for line in lines:
        stripped = line.strip()
        if stripped == old_dep:
            indent = line[: len(line) - len(line.lstrip())]
            out.append(f"{indent}{new_dep}")
        else:
            out.append(line)
    result = "\n".join(out)
    if text.endswith("\n"):
        result += "\n"
    return result


def main() -> None:
    if OLD_HAL_DIR.exists():
        if NEW_HAL_DIR.exists():
            for item in OLD_HAL_DIR.rglob("*"):
                rel = item.relative_to(OLD_HAL_DIR)
                target = NEW_HAL_DIR / rel
                if item.is_dir():
                    target.mkdir(parents=True, exist_ok=True)
                else:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.move(str(item), str(target))
            shutil.rmtree(OLD_HAL_DIR, ignore_errors=True)
        else:
            OLD_HAL_DIR.rename(NEW_HAL_DIR)
        print(f"Moved {OLD_HAL_DIR} -> {NEW_HAL_DIR}")
    elif NEW_HAL_DIR.exists():
        print(f"{NEW_HAL_DIR} already exists.")
    else:
        print(f"Warning: {OLD_HAL_DIR} not found.")

    if NEW_HAL_DIR.exists():
        hal_cmake_path = NEW_HAL_DIR / "CMakeLists.txt"
        if hal_cmake_path.exists():
            existing = hal_cmake_path.read_text(encoding="utf-8")
            # Keep existing SRCS if customized, or ensure clean REQUIRES
            if "REQUIRES" in existing:
                # Replace standalone `hal` requirement line with `perabot_hal` + `hal` (for ESP-IDF hal)
                lines = existing.splitlines()
                new_lines: list[str] = []
                for line in lines:
                    s = line.strip()
                    if s == "hal":
                        indent = line[: len(line) - len(line.lstrip())]
                        new_lines.append(f"{indent}perabot_hal")
                        new_lines.append(f"{indent}hal")
                    else:
                        new_lines.append(line)
                updated = "\n".join(new_lines) + ("\n" if existing.endswith("\n") else "")
                hal_cmake_path.write_text(updated, encoding="utf-8")
                print(f"Updated {hal_cmake_path}")
        else:
            hal_cmake_path.write_text(PERABOT_HAL_CMAKE, encoding="utf-8")
            print(f"Created {hal_cmake_path}")

    for rel in ("components/drivers/CMakeLists.txt", "main/CMakeLists.txt"):
        p = ROOT / rel
        if p.exists():
            text = p.read_text(encoding="utf-8")
            updated = update_requires_line(text, "hal", "perabot_hal")
            p.write_text(updated, encoding="utf-8")
            print(f"Updated {p}")

    if rel == "components/drivers/CMakeLists.txt":
        pass

    drivers_p = ROOT / "components/drivers/CMakeLists.txt"
    if not drivers_p.exists():
        drivers_p.write_text(DRIVERS_CMAKE, encoding="utf-8")
        print(f"Created {drivers_p}")

    main_p = ROOT / "main/CMakeLists.txt"
    if not main_p.exists():
        main_p.write_text(MAIN_CMAKE, encoding="utf-8")
        print(f"Created {main_p}")

    if BUILD_DIR.exists():
        shutil.rmtree(BUILD_DIR, ignore_errors=True)
        print(f"Removed {BUILD_DIR} for a clean CMake reconfigure.")


if __name__ == "__main__":
    main()