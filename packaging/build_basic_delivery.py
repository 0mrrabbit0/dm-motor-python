"""Compatibility launcher for the basic delivery profile."""

from assemble_delivery import main


if __name__ == "__main__":
    raise SystemExit(main(["--profile", "basic"]))
