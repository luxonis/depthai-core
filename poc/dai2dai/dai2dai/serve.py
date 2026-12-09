"""dai-serve: python -m dai2dai.serve [--port 11600] [--once] [--apps DIR] [--pidfile FILE]"""

import argparse
import os

from .participant import serveLoop
from .protocol import DEFAULT_PORT


def main(argv=None):
    parser = argparse.ArgumentParser(prog="dai2dai.serve")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--apps", default=os.path.expanduser("~/.cache/dai2dai/apps"))
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--pidfile")
    parser.add_argument("--accept-timeout", type=float, default=None)
    args = parser.parse_args(argv)
    os.environ.setdefault("DAI2DAI_ROLE", "device")
    if args.pidfile:
        with open(args.pidfile, "w") as f:
            f.write(str(os.getpid()))
    serveLoop(args.port, args.apps, args.once, args.accept_timeout)


if __name__ == "__main__":
    main()
