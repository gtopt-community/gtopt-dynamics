# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""``python -m stabgui``: serve the GUI on 127.0.0.1:8765 (default)."""

from __future__ import annotations

import argparse
import sys

import uvicorn
from gtopt_shared import gui_security as gsec

from .app import create_app
from .config import load_settings


def main(argv: list[str] | None = None) -> int:
    """Parse the options and serve."""
    settings = load_settings()
    parser = argparse.ArgumentParser(prog="gtopt-stability-gui")
    parser.add_argument("--host", default=settings.host)
    parser.add_argument("--port", type=int, default=settings.port)
    args = parser.parse_args(argv)
    error = gsec.bind_policy_error(args.host)
    if error:
        print(error, file=sys.stderr)
        return 2
    token, generated = gsec.resolve_auth_token(args.host)
    settings = settings.__class__(
        **{**settings.__dict__, "host": args.host, "port": args.port}
    )
    app = create_app(settings, token=token, csrf=gsec.csrf_required())
    if token is not None:
        how = "generated" if generated else "from GTOPT_GUI_AUTH_TOKEN"
        print(f"access token {how}; log in with:", file=sys.stderr)
        print(gsec.login_url(args.host, args.port, token), file=sys.stderr)
    print(f"gtopt-dynamics GUI on http://{args.host}:{args.port}/", file=sys.stderr)
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")
    return 0


if __name__ == "__main__":
    sys.exit(main())
