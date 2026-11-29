"""Optional bearer-token authentication.

Phase 1 ships with auth disabled by default: the API is meant to stay on the
LAN/WireGuard. Setting NAVBOT_API_TOKEN turns on bearer auth without code
changes. /api/v1/healthz is always unauthenticated.
"""

from __future__ import annotations

import os
import secrets

from fastapi import Header, HTTPException

_TOKEN = os.environ.get("NAVBOT_API_TOKEN", "").strip()


def auth_enabled() -> bool:
    return bool(_TOKEN)


async def require_token(
    authorization: str | None = Header(default=None),
) -> None:
    if not _TOKEN:
        return
    prefix = "Bearer "
    if not authorization or not authorization.startswith(prefix):
        raise HTTPException(
            status_code=401,
            detail="missing bearer token",
            headers={"WWW-Authenticate": "Bearer"},
        )
    provided = authorization[len(prefix):]
    if not secrets.compare_digest(provided, _TOKEN):
        raise HTTPException(
            status_code=401,
            detail="invalid bearer token",
            headers={"WWW-Authenticate": "Bearer"},
        )
