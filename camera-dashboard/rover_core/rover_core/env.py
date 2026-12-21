"""Lightweight zero-dependency .env loader for rover_core and scripts."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Dict, Optional


def _parse_env_file(path: Path) -> Dict[str, str]:
    parsed: Dict[str, str] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        if line.startswith("export "):
            line = line[len("export "):].strip()
        key, val = line.split("=", 1)
        key = key.strip()
        val = val.strip()
        if len(val) >= 2 and val[0] == val[-1] and val[0] in ('"', "'"):
            val = val[1:-1]
        if key:
            parsed[key] = val
    return parsed


def repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def resolve_repo_path(value: str) -> str:
    """Resolve a relative path against repo root if it does not exist in cwd."""
    if not value:
        return value
    p = Path(value)
    if p.is_absolute() or p.exists():
        return value
    cand = repo_root() / p
    return str(cand) if cand.exists() else value


def load_env(start: Optional[str | Path] = None, override: bool = False) -> Optional[Path]:
    """Load the nearest `.env` file walking up from `start` (default: repo root).

    Existing environment variables are preserved unless `override=True`.
    """
    base = Path(start).resolve() if start else Path(__file__).resolve().parents[2]
    if base.is_file():
        base = base.parent

    for directory in (base, *base.parents):
        candidate = directory / ".env"
        if candidate.is_file():
            for key, val in _parse_env_file(candidate).items():
                if override:
                    os.environ[key] = val
                else:
                    os.environ.setdefault(key, val)
            return candidate
    return None
