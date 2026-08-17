"""Compatibility launcher for the tactile GPU delivery profile."""

from assemble_delivery import main


if __name__ == "__main__":
    raise SystemExit(main(["--profile", "tactile-gpu"]))
