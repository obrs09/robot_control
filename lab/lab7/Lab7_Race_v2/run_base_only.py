#!/usr/bin/env python3
"""Test the vehicle route from the master. Only the base worker is deployed and started."""
import sys

from run_lab7 import cli


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    return cli(["--base-only", *args])


if __name__ == "__main__":
    sys.exit(main())
