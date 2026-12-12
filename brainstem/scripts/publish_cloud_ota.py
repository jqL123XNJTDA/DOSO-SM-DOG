#!/usr/bin/env python3
"""Publish a packaged ARM64 brainstem release tarball to Aliyun private OSS and DOSO Cloud OTA.

Zero third-party dependencies (pure Python 3 stdlib) so GitHub Actions runners can run it
immediately after `scripts/package_release.py` without installing extra packages.

Required environment variables (configured as GitHub Repository Secrets):
  - DOSO_OSS_ACCESS_KEY_ID
  - DOSO_OSS_ACCESS_KEY_SECRET
  - DOSO_RELEASE_API_TOKEN

Optional environment variables (have production defaults):
  - DOSO_OTA_CLOUD_URL   (default: https://api.dosorobotics.com/ota)
  - DOSO_OSS_BUCKET      (default: doso-ota-prod-shanghai)
  - DOSO_OSS_ENDPOINT    (default: oss-cn-shanghai.aliyuncs.com)
"""

from __future__ import annotations

import argparse
import base64
from email.utils import formatdate
import hashlib
import hmac
import http.client
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any
import urllib.error
import urllib.parse
import urllib.request

SEMVER_RE = re.compile(r"^\d+\.\d+\.\d+(?:-[0-9A-Za-z.-]+)?(?:\+[0-9A-Za-z.-]+)?$")
ALLOWED_CHANNELS = ("dev", "qa", "stable")


def sha256_file(path: Path) -> tuple[str, int]:
    digest = hashlib.sha256()
    total = 0
    with path.open("rb") as fh:
        while chunk := fh.read(65536):
            digest.update(chunk)
            total += len(chunk)
    return digest.hexdigest(), total


def md5_b64_file(path: Path) -> tuple[str, int]:
    digest = hashlib.md5()
    total = 0
    with path.open("rb") as fh:
        while chunk := fh.read(65536):
            digest.update(chunk)
            total += len(chunk)
    return base64.b64encode(digest.digest()).decode("ascii"), total


def resolve_channel(tag: str, requested: str) -> str:
    req = (requested or "auto").strip().lower()
    if req in ALLOWED_CHANNELS:
        return req
    if req != "auto":
        raise SystemExit(f"Unsupported channel: {requested!r} (expected auto/dev/qa/stable)")
    low = tag.lower()
    if "-dev" in low:
        return "dev"
    if any(tok in low for tok in ("-qa", "-rc", "-beta", "-alpha", "-pre")):
        return "qa"
    return "stable"


def sanitize_release_id(raw: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "-", raw.strip()).strip("-.")
    if not cleaned:
        raise SystemExit(f"Invalid release id derived from {raw!r}")
    return cleaned[:96]


def sign_oss_header(
    method: str,
    bucket: str,
    object_key: str,
    ak_id: str,
    ak_secret: str,
    date_hdr: str,
    content_md5: str = "",
    content_type: str = "",
) -> str:
    clean_key = object_key.lstrip("/")
    canonical_resource = f"/{bucket}/{clean_key}"
    string_to_sign = f"{method}\n{content_md5}\n{content_type}\n{date_hdr}\n{canonical_resource}"
    sig = base64.b64encode(
        hmac.new(ak_secret.encode("utf-8"), string_to_sign.encode("utf-8"), hashlib.sha1).digest()
    ).decode("ascii")
    return f"OSS {ak_id}:{sig}"


def oss_request(
    method: str,
    bucket: str,
    endpoint: str,
    object_key: str,
    ak_id: str,
    ak_secret: str,
    body_path: Path | None = None,
    content_type: str = "",
    timeout_s: int = 120,
) -> tuple[int, bytes]:
    clean_key = object_key.lstrip("/")
    date_hdr = formatdate(usegmt=True)
    content_md5 = ""
    size = 0
    if body_path is not None:
        content_md5, size = md5_b64_file(body_path)
    auth = sign_oss_header(
        method=method,
        bucket=bucket,
        object_key=clean_key,
        ak_id=ak_id,
        ak_secret=ak_secret,
        date_hdr=date_hdr,
        content_md5=content_md5,
        content_type=content_type,
    )
    host = f"{bucket}.{endpoint}"
    headers: dict[str, str] = {
        "Host": host,
        "Date": date_hdr,
        "Authorization": auth,
    }
    if content_type:
        headers["Content-Type"] = content_type
    if content_md5:
        headers["Content-MD5"] = content_md5
    if body_path is not None:
        headers["Content-Length"] = str(size)

    conn = http.client.HTTPSConnection(host, timeout=timeout_s)
    try:
        url_path = "/" + urllib.parse.quote(clean_key, safe="/-_.~")
        if body_path is not None:
            conn.putrequest(method, url_path)
            for k, v in headers.items():
                conn.putheader(k, v)
            conn.endheaders()
            with body_path.open("rb") as fh:
                while chunk := fh.read(65536):
                    conn.send(chunk)
        else:
            conn.request(method, url_path, headers=headers)
        resp = conn.getresponse()
        return resp.status, resp.read()
    finally:
        conn.close()


def cloud_api_json(
    base_url: str,
    method: str,
    path: str,
    token: str,
    body: dict[str, Any] | None = None,
    timeout_s: int = 30,
) -> tuple[int, Any]:
    url = base_url.rstrip("/") + path
    headers = {
        "Accept": "application/json",
        "Authorization": f"Bearer {token}",
    }
    data: bytes | None = None
    if body is not None:
        headers["Content-Type"] = "application/json"
        data = json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = resp.read()
            return resp.status, json.loads(raw.decode("utf-8")) if raw else None
    except urllib.error.HTTPError as err:
        raw = err.read()
        try:
            parsed = json.loads(raw.decode("utf-8")) if raw else {"error": f"http_{err.code}"}
        except ValueError:
            parsed = {"error": raw.decode("utf-8", errors="replace")[:300]}
        return err.code, parsed


def _ensure_canary_rollout(
    *,
    cloud_url: str,
    api_token: str,
    release_id: str,
    channel: str,
    model: str,
    hw_rev: str,
    existing_releases: list[Any],
) -> None:
    """Abort superseded non-terminal rollouts for the same model+channel and start a canary rollout.

    Canary ring receives the release immediately; prod stages always keep `autoPromote: False`
    so production cutover remains an explicit manual click in DOSO-OTA Console.
    """
    rel_channel_map: dict[str, str] = {
        str(r.get("releaseId") or ""): str(r.get("channel") or "")
        for r in existing_releases
        if isinstance(r, dict) and r.get("releaseId")
    }
    rel_channel_map[release_id] = channel

    st_ro, rollouts = cloud_api_json(cloud_url, "GET", "/v1/rollouts", api_token)
    if st_ro != 200 or not isinstance(rollouts, list):
        raise SystemExit(f"Failed to query cloud rollouts (HTTP {st_ro}): {rollouts}")

    already_active_same = False
    for ro in rollouts:
        if not isinstance(ro, dict):
            continue
        rid = str(ro.get("rolloutId") or "")
        status = str(ro.get("status") or "")
        ro_rel = str(ro.get("releaseId") or "")
        ro_model = str(ro.get("targetModel") or "")
        if status in ("completed", "aborted"):
            continue
        if ro_rel == release_id:
            already_active_same = True
            continue
        if ro_model == model and rel_channel_map.get(ro_rel) == channel:
            st_ab, ab_body = cloud_api_json(
                cloud_url, "POST", f"/v1/rollouts/{urllib.parse.quote(rid)}/abort", api_token
            )
            if st_ab not in (200, 204):
                print(f"WARN: failed to abort superseded rollout {rid} (HTTP {st_ab}): {ab_body}", flush=True)
            else:
                print(f"OTA_ROLLOUT_SUPERSEDED oldRolloutId={rid} oldReleaseId={ro_rel} channel={channel}", flush=True)

    if already_active_same:
        print(f"OTA_ROLLOUT_ALREADY_ACTIVE releaseId={release_id}", flush=True)
        return

    if channel == "stable":
        stages = [
            {"name": "canary", "ring": "canary", "percent": 100, "bakeSeconds": 0, "autoPromote": False},
            {"name": "prod-10", "ring": "prod", "percent": 10, "bakeSeconds": 1800, "autoPromote": False},
            {"name": "prod-100", "ring": "prod", "percent": 100, "bakeSeconds": 0, "autoPromote": False},
        ]
    else:
        stages = [
            {"name": "canary", "ring": "canary", "percent": 100, "bakeSeconds": 0, "autoPromote": False},
        ]

    rollout_id = sanitize_release_id(f"ro-{release_id}")
    payload: dict[str, Any] = {
        "rolloutId": rollout_id,
        "releaseId": release_id,
        "targetModel": model,
        "stages": stages,
        "circuitBreaker": {"maxFailureCount": 1, "maxFailureRate": 0.05},
    }
    if hw_rev.strip().lower() not in ("", "*", "any", "arm64-universal"):
        payload["targetHardwareRevision"] = hw_rev.strip()

    st_cr, created = cloud_api_json(cloud_url, "POST", "/v1/rollouts", api_token, body=payload)
    if st_cr not in (200, 201):
        raise SystemExit(f"Failed to create auto canary rollout (HTTP {st_cr}): {created}")
    print(
        f"OTA_ROLLOUT_CREATED rolloutId={rollout_id} releaseId={release_id} channel={channel} stages={len(stages)}",
        flush=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Sync packaged brainstem archive to DOSO private OSS & Cloud OTA")
    parser.add_argument("--tag", required=True, help="Git release tag (e.g. v0.0.6 or v0.0.6-qa.1)")
    parser.add_argument("--archive", type=Path, required=True, help="Path to doso-brainstem-<tag>-linux-arm64.tar.gz")
    parser.add_argument("--channel", default="auto", help="Target OTA channel: auto, stable, qa, or dev")
    parser.add_argument("--release-id", default="", help="Optional custom releaseId")
    parser.add_argument("--sequence", type=int, default=0, help="Optional explicit sequence (>0); auto-incremented if 0")
    parser.add_argument("--model", default=os.environ.get("DOSO_DEFAULT_MODEL", "THUNDER 01"))
    parser.add_argument("--hw-rev", default=os.environ.get("DOSO_DEFAULT_HW_REV", "arm64-universal"))
    parser.add_argument("--key-id", default=os.environ.get("DOSO_SIGNING_KEY_ID", "release-key-2026-01"))
    parser.add_argument("--min-battery", type=int, default=20)
    parser.add_argument("--health-timeout-ms", type=int, default=30000)
    parser.add_argument(
        "--auto-rollout",
        default="canary",
        choices=("canary", "none"),
        help="Automatically supersede old rollouts of the same channel and create a canary rollout (prod stays manual promote)",
    )
    parser.add_argument("--overwrite", action="store_true", help="Overwrite OSS object if key already exists")
    parser.add_argument("--changelog", default="", help="Optional release changelog (defaults to git tag annotation)")
    parser.add_argument("--dry-run", action="store_true", help="Validate and print plan without uploading or registering")
    parser.add_argument(
        "--require-secrets",
        action="store_true",
        help="Exit non-zero if OSS/Cloud secrets are missing (default skips gracefully for forks)",
    )
    args = parser.parse_args()

    cloud_url = (os.environ.get("DOSO_OTA_CLOUD_URL") or "https://api.dosorobotics.com/ota").strip().rstrip("/")
    bucket = (os.environ.get("DOSO_OSS_BUCKET") or "doso-ota-prod-shanghai").strip()
    endpoint = (os.environ.get("DOSO_OSS_ENDPOINT") or "oss-cn-shanghai.aliyuncs.com").strip()
    ak_id = (os.environ.get("DOSO_OSS_ACCESS_KEY_ID") or "").strip()
    ak_secret = (os.environ.get("DOSO_OSS_ACCESS_KEY_SECRET") or "").strip()
    api_token = (os.environ.get("DOSO_RELEASE_API_TOKEN") or "").strip()

    if not args.archive.is_file():
        raise SystemExit(f"Archive not found: {args.archive}")

    tag = args.tag.strip()
    version = tag.lstrip("vV")
    if not SEMVER_RE.fullmatch(version):
        raise SystemExit(f"Tag {tag!r} does not contain a valid semver version (got {version!r})")

    channel = resolve_channel(tag, args.channel)
    # Match tarball manifest.json `release_id` (= tag) so on-robot doso-ota health check passes cleanly.
    release_id = sanitize_release_id(args.release_id or tag)
    object_key = f"firmware/{channel}/{release_id}/brainstem.tar.gz"
    sha256, size_bytes = sha256_file(args.archive)

    if not (ak_id and ak_secret and api_token):
        msg = "Skipping DOSO Cloud OTA sync: DOSO_OSS_ACCESS_KEY_ID / DOSO_OSS_ACCESS_KEY_SECRET / DOSO_RELEASE_API_TOKEN not configured."
        if args.require_secrets and not args.dry_run:
            raise SystemExit(msg)
        print(msg)
        return 0

    st_list, existing_list = cloud_api_json(cloud_url, "GET", "/v1/releases", api_token)
    if st_list != 200 or not isinstance(existing_list, list):
        raise SystemExit(f"Failed to query cloud releases (HTTP {st_list}): {existing_list}")

    existing_same = next(
        (r for r in existing_list if isinstance(r, dict) and r.get("releaseId") == release_id),
        None,
    )
    if existing_same and str(existing_same.get("artifactSha256", "")).lower() == sha256.lower():
        print(f"OTA_ALREADY_SYNCED releaseId={release_id} sequence={existing_same.get('sequence')} sha256={sha256[:12]}")
        if args.auto_rollout == "canary" and not args.dry_run:
            _ensure_canary_rollout(
                cloud_url=cloud_url,
                api_token=api_token,
                release_id=release_id,
                channel=channel,
                model=args.model.strip(),
                hw_rev=args.hw_rev.strip(),
                existing_releases=existing_list,
            )
        return 0

    max_seq = max((int(r.get("sequence") or 0) for r in existing_list if isinstance(r, dict)), default=200)
    sequence = args.sequence if args.sequence > 0 else max(max_seq + 1, 201)

    if existing_same:
        # Release ID exists with a different artifact hash; keep history immutable by suffixing sequence.
        release_id = sanitize_release_id(f"{release_id}-s{sequence}")
        object_key = f"firmware/{channel}/{release_id}/brainstem.tar.gz"

    changelog = (args.changelog or os.environ.get("DOSO_RELEASE_CHANGELOG") or "").strip()
    if not changelog:
        try:
            tag_msg = subprocess.check_output(
                ["git", "tag", "-l", "--format=%(contents:subject)", tag],
                stderr=subprocess.DEVNULL,
                text=True,
            ).strip()
            if tag_msg:
                changelog = tag_msg[:500]
        except Exception:
            changelog = ""

    template: dict[str, Any] = {
        "manifest": {
            "manifestVersion": 1,
            "releaseId": release_id,
            "channel": channel,
            "sequence": sequence,
            "version": version,
            "issuedAtMs": 0,
            "expiresAtMs": 1800 * 1000,
            "model": args.model.strip(),
            "hardwareRevision": args.hw_rev.strip(),
            "minimumBootloaderVersion": "1.0.0",
            "minimumBrainstemVersion": "0.0.1",
            "minimumBatteryPercent": int(args.min_battery),
            "artifactUrl": "https://placeholder.invalid/signed-at-dispatch",
            "artifactSizeBytes": size_bytes,
            "artifactSha256": sha256,
            "keyId": args.key_id.strip(),
            "rollbackPolicy": {
                "mode": "automatic",
                "healthTimeoutMs": int(args.health_timeout_ms),
            },
            "artifactType": "brainstem_release",
        },
        "objectKey": object_key,
    }
    if changelog:
        template["changelog"] = changelog

    if args.dry_run:
        print(json.dumps({"dryRun": True, "bucket": bucket, "objectKey": object_key, "releaseId": release_id, "sequence": sequence, "sizeBytes": size_bytes, "sha256": sha256}, indent=2))
        return 0

    if not args.overwrite:
        st_head, _ = oss_request("HEAD", bucket, endpoint, object_key, ak_id, ak_secret, timeout_s=30)
        if st_head == 200:
            raise SystemExit(f"OSS object already exists (pass --overwrite to replace): {object_key}")

    print(f"Uploading {args.archive.name} ({size_bytes:,} B) -> oss://{bucket}/{object_key} ...", flush=True)
    st_put, put_body = oss_request(
        "PUT",
        bucket,
        endpoint,
        object_key,
        ak_id,
        ak_secret,
        body_path=args.archive,
        content_type="application/gzip",
        timeout_s=180,
    )
    if st_put not in (200, 201):
        raise SystemExit(f"OSS upload failed (HTTP {st_put}): {put_body.decode('utf-8', errors='replace')[:300]}")

    print(f"Registering cloud OTA release {release_id} (channel={channel}, version={version}, seq={sequence}) ...", flush=True)
    st_reg, reg_body = cloud_api_json(cloud_url, "POST", "/v1/releases", api_token, body=template)
    if st_reg not in (200, 201):
        raise SystemExit(f"Cloud OTA register failed (HTTP {st_reg}): {reg_body}")

    print(f"OTA_SYNC_OK releaseId={release_id} channel={channel} version={version} sequence={sequence} sha256={sha256[:12]}")
    if args.auto_rollout == "canary":
        _ensure_canary_rollout(
            cloud_url=cloud_url,
            api_token=api_token,
            release_id=release_id,
            channel=channel,
            model=args.model.strip(),
            hw_rev=args.hw_rev.strip(),
            existing_releases=existing_list,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
