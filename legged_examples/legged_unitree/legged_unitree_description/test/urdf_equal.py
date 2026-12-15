#!/usr/bin/env python3
"""urdf_equal.py A.urdf B.urdf: exit 0 if equal ignoring comments and whitespace, else print the first difference."""
import sys
import xml.etree.ElementTree as ET


def canon(path):
    return ET.canonicalize(from_file=path, with_comments=False, strip_text=True)


a, b = canon(sys.argv[1]), canon(sys.argv[2])
if a == b:
    sys.exit(0)
i = next((k for k in range(min(len(a), len(b))) if a[k] != b[k]), min(len(a), len(b)))
print(f"differ at char {i}:\n  A: {a[max(0, i - 80):i + 80]}\n  B: {b[max(0, i - 80):i + 80]}")
sys.exit(1)
