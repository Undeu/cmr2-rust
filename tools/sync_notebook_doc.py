import argparse
import io
import json
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

try:
    from google.oauth2 import service_account
    from googleapiclient.discovery import build
    from googleapiclient.http import MediaIoBaseUpload
except ImportError:  # Permet --dry-run et les tests unitaires sans les libs Google
    service_account = None
    build = None
    MediaIoBaseUpload = None

MAX_GDOC_CHARS = 980_000  # Marge de sécurité sous le plafond Google Docs (~1,02 M)

DOC_NAMES = [
    "CMR2_01_Docs_Core_Tools",
    "CMR2_02_Gfx_Shaders",
    "CMR2_03_Frontend_UI",
    "CMR2_04_Drive_Physique_Terrain",
    "CMR2_05_Drive_Degats_Obstacles_SDK",
    "CMR2_06_Drive_Scene_Ciel_Effets",
    "CMR2_07_Drive_Audio_Session_Tests",
]

IGNORED_FILES = {"Cargo.lock", "Pack-Project.bat"}
IGNORED_PREFIXES = ("Prompt/",)
BINARY_EXTS = {
    ".png", ".jpg", ".jpeg", ".bmp", ".tga", ".dds", ".ico",
    ".wav", ".mp3", ".ogg", ".flac",
    ".bin", ".exe", ".dll", ".pdb", ".lib", ".so", ".dylib",
    ".zip", ".7z", ".tar", ".gz", ".blend", ".pdf",
}

DRIVE_PHYSIQUE = {
    "src/drive/body_contact.rs",
    "src/drive/engine.rs",
    "src/drive/footprint.rs",
    "src/drive/powertrain.rs",
    "src/drive/setup.rs",
    "src/drive/suspension.rs",
    "src/drive/suspension_profile.rs",
    "src/drive/tarmac_hard.rs",
    "src/drive/terrain.rs",
    "src/drive/grip_overlay.rs",
    "src/drive/surface_detail.rs",
    "src/drive/tire.rs",
    "src/drive/tire_model.rs",
    "src/drive/vehicle.rs",
}

DRIVE_WORLD_SDK = {
    "src/drive/convex.rs",
    "src/drive/dynamic_body.rs",
    "src/drive/obstacles.rs",
    "src/drive/poles.rs",
    "src/drive/props.rs",
    "src/drive/route.rs",
    "src/drive/stage.rs",
    "src/drive/ground_color.rs",
    "src/drive/texture_mask.rs",
}

DRIVE_SCENE_CIEL = {
    "src/drive/astronomy.rs",
    "src/drive/atmosphere.rs",
    "src/drive/championship_calendar.rs",
    "src/drive/exhaust.rs",
    "src/drive/mirrors.rs",
    "src/drive/smoke_atlas.rs",
}


def bucket_for(rel_path: str) -> str:
    if rel_path.startswith("src/gfx/"):
        return "CMR2_02_Gfx_Shaders"
    if (
        rel_path == "src/frontend.rs"
        or rel_path.startswith("src/frontend/")
        or rel_path.startswith("src/drive/live_tuning/")
    ):
        return "CMR2_03_Frontend_UI"
    if rel_path.startswith("src/drive/"):
        if rel_path.startswith("src/drive/physics/") or rel_path in DRIVE_PHYSIQUE:
            return "CMR2_04_Drive_Physique_Terrain"
        if (
            rel_path.startswith((
                "src/drive/damage/",
                "src/drive/panels/",
                "src/drive/map_sdk/",
                "src/drive/cloth/",
                "src/drive/stage_model/",
            ))
            or rel_path in DRIVE_WORLD_SDK
        ):
            return "CMR2_05_Drive_Degats_Obstacles_SDK"
        if (
            rel_path.startswith(("src/drive/scene/", "src/drive/effects/"))
            or rel_path in DRIVE_SCENE_CIEL
        ):
            return "CMR2_06_Drive_Scene_Ciel_Effets"
        return "CMR2_07_Drive_Audio_Session_Tests"
    return "CMR2_01_Docs_Core_Tools"


def git_info() -> tuple[str, str, list[str]]:
    branch = os.environ.get("GITHUB_REF_NAME", "").strip()
    if not branch:
        branch = subprocess.check_output(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"], text=True
        ).strip()
    commit = subprocess.check_output(
        ["git", "rev-parse", "--short", "HEAD"], text=True
    ).strip()
    raw_files = subprocess.check_output(["git", "ls-files", "-z"])
    files = [p.decode("utf-8") for p in raw_files.split(b"\x00") if p]
    return branch, commit, sorted(files)


def build_bundles() -> dict[str, str]:
    branch, commit, files = git_info()
    tracked_set = set(files)
    stale_routes = sorted(
        (DRIVE_PHYSIQUE | DRIVE_WORLD_SDK | DRIVE_SCENE_CIEL) - tracked_set
    )
    if stale_routes:
        print(
            f"[WARN] Chemins de routage introuvables dans git ls-files : {stale_routes}",
            file=sys.stderr,
        )

    now = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    grouped: dict[str, list[tuple[str, str]]] = {name: [] for name in DOC_NAMES}

    for rel in files:
        if rel.startswith(IGNORED_PREFIXES):
            continue
        p = Path(rel)
        if not p.is_file() or p.name in IGNORED_FILES or p.suffix.lower() in BINARY_EXTS:
            continue
        raw = p.read_bytes()
        if b"\x00" in raw:
            continue
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError:
            text = raw.decode("latin-1")
        grouped[bucket_for(rel)].append((rel, text))

    bundles: dict[str, str] = {}
    for doc_name, entries in grouped.items():
        toc = "\n".join(f"- {rel} ({len(txt):,} chars)" for rel, txt in entries)
        header = (
            f"# {doc_name}\n"
            f"Repo: cmr2-rust | Branch: {branch} | Commit: {commit} | Synced: {now}\n"
            f"Files ({len(entries)}):\n{toc}\n\n"
        )
        parts = [header]
        for rel, txt in entries:
            parts.append(f"{'=' * 80}\nFILE: {rel}\n{'=' * 80}\n{txt.rstrip()}\n\n")
        full_text = "".join(parts)
        if len(full_text) > MAX_GDOC_CHARS:
            sys.exit(
                f"ERREUR : {doc_name} dépasse la limite ({len(full_text):,} > {MAX_GDOC_CHARS:,} chars)."
            )
        bundles[doc_name] = full_text
    return bundles


def find_target_docs(drive) -> dict[str, str]:
    found: dict[str, str] = {}
    duplicates: dict[str, list[str]] = {}
    page_token = None
    query = "mimeType = 'application/vnd.google-apps.document' and trashed = false"
    while True:
        resp = drive.files().list(
            q=query,
            fields="nextPageToken, files(id, name)",
            pageSize=100,
            pageToken=page_token,
        ).execute()
        for item in resp.get("files", []):
            name = item["name"]
            if name in DOC_NAMES:
                if name in found:
                    duplicates.setdefault(name, [found[name]]).append(item["id"])
                else:
                    found[name] = item["id"]
        page_token = resp.get("nextPageToken")
        if not page_token:
            break
    if duplicates:
        sys.exit(
            f"ERREUR : Google Docs en doublon détectés (noms identiques) : {duplicates}"
        )
    return found


def print_dry_run_summary(bundles: dict[str, str]) -> None:
    for doc_name in DOC_NAMES:
        text = bundles[doc_name]
        file_count = text.count("\nFILE: ")
        chars = len(text)
        pct = chars * 100.0 / MAX_GDOC_CHARS
        warn = " [WARN > 85%]" if pct > 85.0 else ""
        print(
            f"[DRY-RUN] {doc_name}: {file_count} files, {chars:,} chars ({pct:.1f}% of {MAX_GDOC_CHARS:,}){warn}"
        )


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Sync codebase bundles to Google Docs.")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Build bundles locally and print size summary without calling Google Drive.",
    )
    args = parser.parse_args(argv)

    bundles = build_bundles()
    if args.dry_run:
        print_dry_run_summary(bundles)
        return

    if service_account is None or build is None or MediaIoBaseUpload is None:
        sys.exit(
            "Dépendances Google Drive manquantes. Installer google-api-python-client et google-auth."
        )

    sa_raw = os.environ["GDRIVE_SA_JSON"].strip()
    sa_info = (
        json.loads(sa_raw)
        if sa_raw.startswith("{")
        else json.loads(Path(sa_raw).read_text(encoding="utf-8"))
    )
    creds = service_account.Credentials.from_service_account_info(
        sa_info,
        scopes=["https://www.googleapis.com/auth/drive"],
    )
    drive = build("drive", "v3", credentials=creds, cache_discovery=False)

    doc_ids = find_target_docs(drive)

    missing = [name for name in DOC_NAMES if name not in doc_ids]
    if missing:
        visible = sorted(doc_ids.keys())
        sys.exit(
            f"Google Docs introuvables ou non partagés : {missing}\n"
            f"Docs visibles par le robot : {visible}"
        )

    for doc_name in DOC_NAMES:
        text = bundles[doc_name]
        media = MediaIoBaseUpload(
            io.BytesIO(text.encode("utf-8")),
            mimetype="text/plain",
            resumable=True,
        )
        updated = (
            drive.files()
            .update(fileId=doc_ids[doc_name], media_body=media, fields="id,modifiedTime")
            .execute()
        )
        print(f"[OK] {doc_name}: {len(text):,} chars ({updated['modifiedTime']})")


if __name__ == "__main__":
    main()
