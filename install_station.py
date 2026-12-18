"""Install the team's nojudge data on Windows, macOS or Linux using Python only."""
import argparse
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parent
ARCHIVE = ROOT / "calibration/nojudge-station.zip"
DIGEST = "5744cf020e7b7ab73b3919f023dc7f92bc72fd9ccddbf265b4edb86d1facf098"
CALIBRATION = Path(".cache/huggingface/lerobot/calibration")
MOTOR = CALIBRATION / "robots/so_follower/follower_red.json"
LEROBOT_ARCHIVE = ROOT / "calibration/lerobot-calibration.zip"
LEROBOT_DIGEST = "1fc86992b0bd6a857d2ac930ffa76eaef731a607740b30a2ad5dbe8fe7442094"


def install(root, home, check=False, lerobot_only=False):
    path, expected = (LEROBOT_ARCHIVE, LEROBOT_DIGEST) if lerobot_only else (ARCHIVE, DIGEST)
    data = path.read_bytes()
    if sha256(data).hexdigest() != expected:
        raise ValueError("Calibration ZIP checksum mismatch. Download the original ZIP again.")
    with ZipFile(BytesIO(data)) as archive:
        if lerobot_only:
            files = {home / CALIBRATION / name: archive.read(name) for name in archive.namelist()}
        else:
            files = {home / MOTOR if name == MOTOR.name else root / name: archive.read(name)
                     for name in archive.namelist()}
    conflicts = []
    missing = []
    for path, content in files.items():
        if path.resolve() != path or (path.exists() and
                                      (not path.is_file() or path.read_bytes() != content)):
            conflicts.append(path)
        elif not path.exists():
            missing.append(path)
    if conflicts or (check and missing):
        raise ValueError("No files written. Different, linked or missing files:\n" +
                         "\n".join(map(str, conflicts + (missing if check else []))))
    for path in missing:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("xb") as stream:
            stream.write(files[path])
    for path, content in files.items():
        if path.read_bytes() != content:
            raise ValueError(f"Verification failed: {path}")
    print(f"Verified {len(files)} files. Added {len(missing)}. No device access.")
    print(home / (CALIBRATION if lerobot_only else MOTOR))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify without installing")
    parser.add_argument("--lerobot-only", action="store_true",
                        help="Install both SO-101 follower profiles and the leader profile only")
    args = parser.parse_args()
    try:
        install(ROOT, Path.home().resolve(), args.check, args.lerobot_only)
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
