from pathlib import Path

ROOT = Path(".")


def patch_i2c() -> None:
    p = ROOT / "components/perabot_hal/i2c.cpp"
    if not p.exists():
        print("Missing components/perabot_hal/i2c.cpp")
        return
    text = p.read_text(encoding="utf-8")
    replacements = [
        ("bus_cfg.sda_io_num = sda_pin_;", "bus_cfg.sda_io_num = static_cast<gpio_num_t>(sda_pin_);"),
        ("bus_cfg.scl_io_num = scl_pin_;", "bus_cfg.scl_io_num = static_cast<gpio_num_t>(scl_pin_);"),
    ]
    updated = text
    for old, new in replacements:
        updated = updated.replace(old, new)
    p.write_text(updated, encoding="utf-8")
    print("Patched components/perabot_hal/i2c.cpp")


def patch_pcnt() -> None:
    p = ROOT / "components/perabot_hal/pcnt.cpp"
    if not p.exists():
        print("Missing components/perabot_hal/pcnt.cpp")
        return
    lines = p.read_text(encoding="utf-8").splitlines()
    bad_flags = (
        ".virt_edge_io_num",
        ".virt_level_io_num",
        ".io_loop_back",
    )
    kept = [line for line in lines if not any(flag in line for flag in bad_flags)]
    updated = "\n".join(kept) + ("\n" if lines else "")
    p.write_text(updated, encoding="utf-8")
    print("Patched components/perabot_hal/pcnt.cpp")


def main() -> None:
    patch_i2c()
    patch_pcnt()


if __name__ == "__main__":
    main()