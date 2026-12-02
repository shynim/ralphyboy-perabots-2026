from pathlib import Path

ROOT = Path(".")


def patch_capture() -> None:
    p = ROOT / "components/perabot_hal/capture.cpp"
    if not p.exists():
        print("Missing components/perabot_hal/capture.cpp")
        return
    lines = p.read_text(encoding="utf-8").splitlines()
    bad_flags = (
        ".pull_down",
        ".input_invert",
    )
    kept = [line for line in lines if not any(flag in line for flag in bad_flags)]
    updated = "\n".join(kept) + ("\n" if lines else "")
    p.write_text(updated, encoding="utf-8")
    print("Patched components/perabot_hal/capture.cpp")


def main() -> None:
    patch_capture()


if __name__ == "__main__":
    main()