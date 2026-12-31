import json
import os
import secrets
from pathlib import Path

import bcrypt
import jwt
from datetime import datetime, timedelta, timezone
from fastapi import HTTPException

# Docker needs a writable NUEVO_USERS_FILE outside the read-only source tree.
DEFAULT_USERS_FILE = Path(__file__).parent.parent / "users.json"
USERS_FILE = Path(os.getenv("NUEVO_USERS_FILE", str(DEFAULT_USERS_FILE)))


def verify_password(plain: str, hashed: str) -> bool:
    return bcrypt.checkpw(plain.encode("utf-8"), hashed.encode("utf-8"))


def hash_password(plain: str) -> str:
    return bcrypt.hashpw(plain.encode("utf-8"), bcrypt.gensalt()).decode("utf-8")


# Restarting the process invalidates existing sessions.
JWT_SECRET = secrets.token_hex(32)
JWT_ALGORITHM = "HS256"
JWT_EXPIRE_DAYS = 30


def create_token(username: str, role: str) -> str:
    payload = {
        "sub": username,
        "role": role,
        "exp": datetime.now(timezone.utc) + timedelta(days=JWT_EXPIRE_DAYS),
    }
    return jwt.encode(payload, JWT_SECRET, algorithm=JWT_ALGORITHM)


def decode_token(token: str) -> dict:
    """Return JWT payload dict (keys: sub, role). Raises HTTPException on failure."""
    try:
        return jwt.decode(token, JWT_SECRET, algorithms=[JWT_ALGORITHM])
    except jwt.ExpiredSignatureError:
        raise HTTPException(status_code=401, detail="Token expired — please log in again")
    except jwt.InvalidTokenError:
        raise HTTPException(status_code=401, detail="Invalid token")


_DEFAULT_USERS = {
    "admin": {
        "role": "admin",
        "password_hash": "$2b$12$lIim4XUxmvnT777xRMuCee9rZerLu0QHkbbxvZ72bD/8hmsnV7Mhu",
    },
    "user": {
        "role": "user",
        "password_hash": "$2b$12$ZiuN.Wowr1dJQohSctUIz./FrTGrxEoPPwSSgluqsjtlrao94MHWC",
    },
}

PROTECTED_USERNAMES = {"admin"}


def _create_default_users() -> dict:
    print("[Auth] Creating default users.json…")
    return {name: dict(info) for name, info in _DEFAULT_USERS.items()}


_users_cache = None  # type: dict | None  # populated on first load


def load_users() -> dict:
    """Load users from cache or disk. Creates users.json with defaults if missing."""
    global _users_cache
    if _users_cache is not None:
        return _users_cache
    if not USERS_FILE.exists():
        users = _create_default_users()
        save_users(users)
        print(f"[Auth] Created default users.json at {USERS_FILE}")
        return _users_cache  # type: ignore[return-value]
    with open(USERS_FILE) as f:
        _users_cache = json.load(f)
    return _users_cache


def save_users(users: dict) -> None:
    global _users_cache
    USERS_FILE.parent.mkdir(parents=True, exist_ok=True)
    with open(USERS_FILE, "w") as f:
        json.dump(users, f, indent=2)
    _users_cache = users
