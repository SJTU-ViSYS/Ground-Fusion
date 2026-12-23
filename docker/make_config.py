#!/usr/bin/env python3
"""Copy a released config with a new output folder and optional 'key=value' overrides; nothing else changes.

Usage: make_config.py <released yaml> <output yaml> <output folder> [key=value ...]
"""
import re
import shutil
import sys
from pathlib import Path


def main():
    source, target, folder = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    text = source.read_text(encoding="utf-8")
    changes = dict(item.split("=", 1) for item in sys.argv[4:])
    changes["output_path"] = '"%s"' % folder
    for key, value in changes.items():
        text, count = re.subn(r"(?m)^%s:[^\n#]*" % re.escape(key), "%s: %s " % (key, value), text)
        if count != 1:
            sys.exit("key %s found %d times in %s" % (key, count, source))
    target.write_text(text, encoding="utf-8")
    for calib in source.parent.glob("*_cam.yaml"):
        shutil.copy(calib, target.parent / calib.name)


if __name__ == "__main__":
    main()
