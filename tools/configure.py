"""Initialize editable machine settings without replacing existing files."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def initialize(root=ROOT):
    for folder in ("ur5e/src", "franka/ros2/src"):
        for template in sorted((root / folder).glob("*/config/*.example.yaml")):
            target = template.with_name(template.name.replace(".example.yaml", ".yaml"))
            try:
                with target.open("x", encoding="utf-8") as out:
                    out.write(template.read_text(encoding="utf-8"))
            except FileExistsError:
                continue
            print(f"Created {target.relative_to(root)}")


if __name__ == "__main__":
    initialize()
