#!/usr/bin/env python3
"""Regenerate every .drawio in this directory: python3 make_all.py  (DIAG_SVG=1 also writes rough .svg previews)."""
import os, subprocess, sys
here = os.path.dirname(os.path.abspath(__file__))
rc = 0
for f in sorted(os.listdir(here)):
    if f.startswith('d') and f.endswith('.py'):
        rc |= subprocess.call([sys.executable, f], cwd=here)
sys.exit(rc)
