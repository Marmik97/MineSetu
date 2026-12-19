#!/usr/bin/env python3
"""Generate manifest.json for a simulation/mapping run (reusable across /+)."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Any
import xml.etree.ElementTree as ET


def _run_stdout(cmd: list[str], cwd: Path | None = None) -> str:
    try:
        out = subprocess.check_output(cmd, cwd=cwd, stderr=subprocess.DEVNULL, text=True, timeout=5)
        return out.strip()
    except Exception:
        return "unknown"


def get_git_info(ws_dir: Path) -> dict[str, Any]:
    commit = _run_stdout(["git", "rev-parse", "HEAD"], cwd=ws_dir)
    short_commit = _run_stdout(["git", "rev-parse", "--short", "HEAD"], cwd=ws_dir)
    status = _run_stdout(["git", "status", "--porcelain"], cwd=ws_dir)
    return {
        "commit": commit,
        "commit_short": short_commit,
        "dirty": bool(status),
    }


def get_config_hashes(ws_dir: Path) -> dict[str, str]:
    cfg_dir = ws_dir / "config"
    hashes: dict[str, str] = {}
    if cfg_dir.is_dir():
        for path in sorted(cfg_dir.glob("*.yaml")):
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            hashes[f"config/{path.name}"] = digest
    return hashes


def get_package_versions(ws_dir: Path) -> dict[str, str]:
    versions: dict[str, str] = {
        "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
        "ign_gazebo": _run_stdout(["ign", "gazebo", "--version"]),
        "ign_sdf": _run_stdout(["ign", "sdf", "--version"]),
    }

    # Workspace packages from src/*/package.xml
    src_dir = ws_dir / "src"
    if src_dir.is_dir():
        for pkg_xml in sorted(src_dir.glob("*/package.xml")):
            try:
                root = ET.parse(pkg_xml).getroot()
                name = root.findtext("name", default=pkg_xml.parent.name)
                ver = root.findtext("version", default="unknown")
                versions[name] = ver
            except Exception:
                pass

    # Key installed ROS 2 packages
    for pkg in ("slam_toolbox", "nav2_map_server", "ros_gz_bridge", "ros_gz_sim"):
        pkg_xml = Path("/opt/ros") / versions["ros_distro"] / "share" / pkg / "package.xml"
        if pkg_xml.is_file():
            try:
                root = ET.parse(pkg_xml).getroot()
                versions[pkg] = root.findtext("version", default="unknown")
            except Exception:
                versions[pkg] = "unknown"

    return versions


def write_manifest(
    out_path: Path,
    ws_dir: Path,
    world_id: str,
    world_seed: int,
    fov_mode: str,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Build and write manifest.json, returning the manifest dict."""
    manifest: dict[str, Any] = {
        "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "git": get_git_info(ws_dir),
        "world_id": world_id,
        "world_seed": int(world_seed),
        "fov_mode": fov_mode,
        "package_versions": get_package_versions(ws_dir),
        "config_hashes": get_config_hashes(ws_dir),
    }
    if extra:
        manifest.update(extra)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(manifest, indent=2, sort_keys=False) + "\n", encoding="utf-8")
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description="Write run manifest.json.")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workspace-dir", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--world-id", required=True)
    parser.add_argument("--world-seed", type=int, required=True)
    parser.add_argument("--fov-mode", default="360")
    args = parser.parse_args()

    write_manifest(args.out, args.workspace_dir, args.world_id, args.world_seed, args.fov_mode)
    print(f"Wrote manifest to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
