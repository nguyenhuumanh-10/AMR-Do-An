import sys

from amr_control_center.__main__ import main


if __name__ == "__main__":
    sys.argv.insert(1, "--robot")
    raise SystemExit(main())
