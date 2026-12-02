#!/usr/bin/env python3
"""Draw the figures of a saved fit again, without fitting."""
import argparse
import sys

from unicorn_identification import plots


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--plot', action='store_true')
    ap.add_argument('--out', help='where the PNGs go (default <folder>/figures)')
    args = ap.parse_args()
    for path in plots.render(args.folder, show=args.plot, out=args.out):
        print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
