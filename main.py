#!/usr/bin/env python3
"""Runs AutonomAir from a source checkout. Same as the ``autonomair`` command."""

import sys

from autonomair.cli import main

if __name__ == "__main__":
    sys.exit(main())
