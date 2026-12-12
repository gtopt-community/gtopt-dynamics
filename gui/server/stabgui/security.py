# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Request guards of gtopt's guiservice, as a Starlette middleware.

Same policy and the same helpers (``gtopt_shared.gui_security``, shared
with gtopt's guiservice; this module is only the Starlette glue):

* ``Host`` allowlist (DNS-rebinding guard): loopback names, the concrete
  bind address and ``GTOPT_GUI_ALLOWED_HOSTS``;
* optional shared-token authentication (``GTOPT_GUI_AUTH`` /
  ``GTOPT_GUI_AUTH_TOKEN``; ``auto`` = only when not bound to loopback):
  ``/?token=...`` sets an ``HttpOnly`` / ``SameSite=Strict`` cookie holding
  the token digest, scripts send ``Authorization: Bearer``;
* CSRF: every state-changing request carries ``X-GTOpt-GUI``;
* security headers (CSP ``'self'`` only, no framing, ``no-store`` on
  ``/api/``).
"""

from __future__ import annotations

import hmac
from collections.abc import Awaitable, Callable

from gtopt_shared import gui_security as gsec
from starlette.middleware.base import BaseHTTPMiddleware
from starlette.requests import Request
from starlette.responses import (
    JSONResponse,
    PlainTextResponse,
    RedirectResponse,
    Response,
)
from starlette.types import ASGIApp

GUI_REQUEST_HEADER = "X-GTOpt-GUI"
COOKIE = "stabgui_auth"
_SAFE = frozenset({"GET", "HEAD", "OPTIONS"})


class GuardMiddleware(BaseHTTPMiddleware):
    """Host allowlist, token authentication, CSRF header, security headers."""

    def __init__(
        self,
        app: ASGIApp,
        bind_host: str,
        token: str | None,
        csrf: bool = True,
        allowed_hosts: frozenset[str] | None = None,
    ) -> None:
        super().__init__(app)
        self.bind_host = bind_host
        self.token = token
        self.csrf = csrf
        self.allowed_hosts = allowed_hosts or frozenset()

    def _authenticated(self, request: Request) -> bool:
        if self.token is None:
            return True
        if gsec.token_matches(gsec.presented_bearer(request.headers), self.token):
            return True
        cookie = request.cookies.get(COOKIE, "")
        return bool(cookie) and hmac.compare_digest(
            cookie.encode(), gsec.token_digest(self.token).encode()
        )

    async def dispatch(
        self, request: Request, call_next: Callable[[Request], Awaitable[Response]]
    ) -> Response:
        """Apply the guards, then the security headers."""
        path = request.url.path
        response: Response
        if not gsec.host_allowed(
            request.headers.get("host"),
            allowed_hosts=",".join(sorted(self.allowed_hosts)),
            bind_host=self.bind_host,
        ):
            response = JSONResponse({"detail": "Host not allowed"}, status_code=403)
        elif not self._authenticated(request):
            presented = request.query_params.get("token")
            if (
                self.token is not None
                and request.method == "GET"
                and gsec.token_matches(presented, self.token)
            ):
                target = gsec.without_token_query(path, request.query_params.items())
                response = RedirectResponse(target, status_code=303)
                response.set_cookie(
                    COOKIE,
                    gsec.token_digest(self.token),
                    httponly=True,
                    samesite="strict",
                    secure=gsec.cookie_secure(),
                )
            elif path.startswith("/api/"):
                response = JSONResponse(
                    {"detail": "authentication required"}, status_code=401
                )
            else:
                response = PlainTextResponse(
                    "authentication required: open the login link printed by "
                    "the server (http://<host>:<port>/?token=...)",
                    status_code=401,
                )
        elif (
            self.csrf
            and request.method not in _SAFE
            and not request.headers.get(GUI_REQUEST_HEADER)
        ):
            response = JSONResponse(
                {"detail": f"missing {GUI_REQUEST_HEADER} header"}, status_code=403
            )
        else:
            response = await call_next(request)
        gsec.apply_security_headers(response, path)
        return response
