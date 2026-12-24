"""Optional bearer-token and HTTP Basic authentication.

Auth is disabled by default: the API is meant to stay on the LAN/WireGuard.
Setting NAVBOT_API_TOKEN enables bearer auth, and setting both NAVBOT_API_USER
and NAVBOT_API_PASSWORD enables HTTP Basic auth. If both are configured either
one is accepted. /api/v1/healthz is always unauthenticated.
"""

from __future__ import annotations

import base64
import binascii
import os
import secrets

from fastapi import Header, HTTPException


def _token() -> str:
    return os.environ.get("NAVBOT_API_TOKEN", "").strip()


def _basic_credentials() -> tuple[str, str] | None:
    user = os.environ.get("NAVBOT_API_USER", "").strip()
    password = os.environ.get("NAVBOT_API_PASSWORD", "")
    if not user or not password:
        return None
    return user, password


def auth_enabled() -> bool:
    return bool(_token() or _basic_credentials())


def _challenge() -> str:
    if _basic_credentials() is not None and _token():
        return 'Basic realm="navbot", Bearer'
    if _basic_credentials() is not None:
        return 'Basic realm="navbot"'
    return "Bearer"


def _unauthorized(detail: str) -> HTTPException:
    return HTTPException(
        status_code=401,
        detail=detail,
        headers={"WWW-Authenticate": _challenge()},
    )


def _check_basic(header: str, expected: tuple[str, str]) -> bool:
    try:
        decoded = base64.b64decode(header, validate=True).decode("utf-8")
    except (binascii.Error, UnicodeDecodeError, ValueError):
        return False
    if ":" not in decoded:
        return False
    user, password = decoded.split(":", 1)
    exp_user, exp_password = expected
    user_ok = secrets.compare_digest(user, exp_user)
    pass_ok = secrets.compare_digest(password, exp_password)
    return user_ok and pass_ok


async def require_token(
    authorization: str | None = Header(default=None),
) -> None:
    token = _token()
    basic = _basic_credentials()
    if not token and basic is None:
        return
    if not authorization:
        raise _unauthorized("missing credentials")
    if authorization.startswith("Bearer ") and token:
        provided = authorization[len("Bearer "):]
        if secrets.compare_digest(provided, token):
            return
    if authorization.startswith("Basic ") and basic is not None:
        provided = authorization[len("Basic "):].strip()
        if _check_basic(provided, basic):
            return
    raise _unauthorized("invalid credentials")
