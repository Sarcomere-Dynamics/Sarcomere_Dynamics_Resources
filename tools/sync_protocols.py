#!/usr/bin/env python3
# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

"""Copy the protocol-generated modules from the Sarcomere protocols repository into artusapi.

artusapi ships a copy of a few files that are generated in the protocols repository
(Sarcomere-Dynamics/artus_systems_protocols, private). That repository is the source of
truth for them and for the firmware; the copies here are never edited by hand.

    tools/sync_protocols.py                       copy, from the default checkout
    tools/sync_protocols.py --protocols <dir>     copy, from that checkout
    tools/sync_protocols.py --check               copy nothing; exit 1 if a copy is out of date

The protocols checkout is, in order: --protocols, $ARTUS_PROTOCOLS_DIR, then
../artus_firware_systems/protocols next to this repository.

Before copying it runs that checkout's own `tools/gen_protocol.py --check`, so a YAML
change that was not regenerated there is caught here rather than copied half-done.

To change a value: edit the YAML in the protocols repository, run tools/gen_protocol.py
there, commit it, then run this script and commit the result here.
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent

# generated file in the protocols repository -> its copy in this repository
FILES = {
    "generated/py/artus_protocol_robots.py": "artusapi/common/artus_protocol_robots.py",
}


def protocols_dir(arg):
    if arg:
        return Path(arg).expanduser().resolve()
    env = os.environ.get("ARTUS_PROTOCOLS_DIR")
    if env:
        return Path(env).expanduser().resolve()
    return (REPO.parent / "artus_firware_systems" / "protocols").resolve()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument(
        "--protocols", help="path to a checkout of the protocols repository"
    )
    ap.add_argument(
        "--check",
        action="store_true",
        help="copy nothing; exit 1 if a copy here differs from the protocols checkout",
    )
    args = ap.parse_args()

    src_root = protocols_dir(args.protocols)
    generator = src_root / "tools" / "gen_protocol.py"
    if not generator.is_file():
        print(
            f"ERROR no protocols checkout at {src_root} (tools/gen_protocol.py not found).\n"
            f"      Pass --protocols <dir> or set ARTUS_PROTOCOLS_DIR.",
            file=sys.stderr,
        )
        return 1

    # The checkout's generated files must match its own YAML first
    result = subprocess.run(
        [sys.executable, str(generator), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        print(result.stdout + result.stderr, file=sys.stderr)
        print(
            f"ERROR {src_root}: generated files do not match the YAML there.\n"
            f"      Run tools/gen_protocol.py in that repository first.",
            file=sys.stderr,
        )
        return 1

    problems = 0
    for src_rel, dst_rel in FILES.items():
        src, dst = src_root / src_rel, REPO / dst_rel
        if not src.is_file():
            print(f"ERROR {src} is missing", file=sys.stderr)
            problems += 1
            continue
        text = src.read_text()
        current = dst.read_text() if dst.exists() else None
        if current == text:
            print(f"ok        {dst_rel}")
        elif args.check:
            print(
                f"{'DIFFERS' if current is not None else 'MISSING'}   {dst_rel} "
                f"(run tools/sync_protocols.py and commit the result)"
            )
            problems += 1
        else:
            dst.write_text(text)
            print(f"written   {dst_rel}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
