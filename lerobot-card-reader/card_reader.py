"""Read one Halli Galli card from a RealSense D455 or an image."""

import argparse
import base64
from contextlib import contextmanager, nullcontext
from io import BytesIO
import json
from pathlib import Path
import os
import shutil
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

from huggingface_hub import hf_hub_download, snapshot_download
from PIL import Image, ImageOps


PROJECT = Path(__file__).resolve().parent
RUN = PROJECT / ".run"
WEIGHTS_REPO = "mradermacher/OneJev1.6-0.8B-GGUF"
WEIGHTS_REV = "54f205a532e283f1b0697d78891f6968c57c3ebc"
TOKENIZER_REPO = "OmniJev/OneJev1.6-0.8B"
TOKENIZER_REV = "bcd88a382f314b26cb7b1b7f369c1ed3502ee7a0"
MODEL = "OneJev1.6-0.8B.Q8_0"
PORT = 8765
BASE_URL = f"http://127.0.0.1:{PORT}"
CAMERA = "Intel(R) RealSense(TM) Depth Camera 455  RGB"
SHAPES = {
    "circle": "동그라미", "square": "사각형", "triangle": "삼각형",
    "bar": "막대", "unknown": "판독 불가",
}
COLORS = {
    "red": "빨강", "blue": "파랑", "green": "초록",
    "white": "흰색", "gray": "회색", "other": "기타", "unknown": "판독 불가",
}


def capture():
    ffmpeg = os.environ.get("FFMPEG") or str(
        Path.home() / "miniforge3/envs/lerobot/bin/ffmpeg"
    )
    if not Path(ffmpeg).is_file() and not shutil.which(ffmpeg):
        ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("FFmpeg가 필요합니다.")
    # AVFoundation selects the D455 RGB stream by name, independent of device indices.
    command = [
        ffmpeg, "-hide_banner", "-nostdin", "-loglevel", "error",
        "-f", "avfoundation", "-framerate", "30", "-video_size", "1280x720",
        "-i", f"{CAMERA}:none", "-ss", "0.6", "-frames:v", "1",
        "-c:v", "mjpeg", "-q:v", "3", "-f", "image2pipe", "pipe:1",
    ]
    try:
        result = subprocess.run(command, capture_output=True, timeout=15)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("D455 RGB에서 15초 안에 영상 프레임을 받지 못했습니다.") from exc
    if result.returncode or not result.stdout:
        details = result.stderr.decode(errors="replace").strip()
        raise RuntimeError(f"D455 RGB 촬영 실패. {details}")
    return result.stdout


def call_api(url, payload=None, *, timeout=2):
    if payload is None:
        request = Request(url)
    else:
        request = Request(
            url, data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json", "Accept": "application/json"},
        )
    with urlopen(request, timeout=timeout) as response:
        try:
            return json.load(response)
        except (json.JSONDecodeError, UnicodeDecodeError) as exc:
            raise ValueError("OneJev 서버에서 JSON 응답을 받지 못했습니다. 모델 API 주소를 확인하세요.") from exc


@contextmanager
def local_model():
    try:
        status = call_api(BASE_URL + "/health")
    except (OSError, URLError, ValueError):
        status = None
    if status is not None:
        if status.get("model") != MODEL:
            raise RuntimeError(f"포트 {PORT}에 다른 서버가 실행 중입니다.")
        yield
        return

    weights = hf_hub_download(
        WEIGHTS_REPO, f"{MODEL}.gguf", revision=WEIGHTS_REV, local_files_only=True
    )
    mmproj = hf_hub_download(
        WEIGHTS_REPO, "OneJev1.6-0.8B.mmproj-f16.gguf",
        revision=WEIGHTS_REV, local_files_only=True,
    )
    tokenizer = snapshot_download(
        TOKENIZER_REPO, revision=TOKENIZER_REV,
        allow_patterns=["*.json", "merges.txt", "*.jinja"], local_files_only=True,
    )
    command = [
        str(PROJECT / ".venv/bin/qev"), "serve",
        "--gguf", weights, "--mmproj", mmproj, "--tokenizer", tokenizer,
        "--llama-server", "/opt/homebrew/bin/llama-server",
        "--host", "127.0.0.1", "--port", str(PORT), "--max-branch-tokens", "4096",
    ]
    log = RUN / "onejev.log"
    with log.open("w") as output:
        server = subprocess.Popen(
            command, stdout=output, stderr=subprocess.STDOUT,
            env={**os.environ, "HF_HUB_OFFLINE": "1"},
        )
    try:
        deadline = time.monotonic() + 70
        while server.poll() is None and time.monotonic() < deadline:
            try:
                status = call_api(BASE_URL + "/health")
            except (OSError, URLError, ValueError):
                time.sleep(0.3)
                continue
            if status.get("model") == MODEL:
                break
            raise RuntimeError(f"포트 {PORT}에 다른 서버가 실행 중입니다.")
        else:
            raise RuntimeError(f"OneJev 서버를 시작하지 못했습니다. 로그는 {log}에 있습니다.")
        yield
    finally:
        if server.poll() is None:
            server.terminate()
            try:
                server.wait(timeout=8)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()


def read_card(jpeg, *, endpoint=None):
    encoded = base64.b64encode(jpeg).decode("ascii")
    request = {
        "state": {
            "task": "Read the repeated symbols on the one face-up Halli Galli card. "
                    "Use only the picture. Ignore the table and any plain card backs.",
            "camera": "<image:1>",
        },
        "media": [{"type": "image", "data": "data:image/jpeg;base64," + encoded}],
        "questions": {
            "shape": {
                "type": "choice",
                "instructions": "What shape is printed repeatedly on the face-up card?",
                "criteria": {
                    "circle": "round circular dots or disks",
                    "square": "four-sided squares or rectangles",
                    "triangle": "three-sided triangles",
                    "bar": "long thin bars or ovals",
                    "unknown": "no single clearly readable face-up card",
                },
            },
            "count": {
                "type": "choice",
                "instructions": "Count the separate symbols on the face of the card.",
                "criteria": {
                    "1": "exactly one symbol", "2": "exactly two symbols",
                    "3": "exactly three symbols", "4": "exactly four symbols",
                    "5": "exactly five symbols",
                    "unknown": "no single clearly readable face-up card",
                },
            },
            "color": {
                "type": "choice",
                "instructions": "What color are the symbols? Ignore the card's background.",
                "criteria": {
                    "red": "red symbols", "blue": "blue symbols", "green": "green symbols",
                    "white": "white symbols", "gray": "gray symbols",
                    "other": "another color", "unknown": "no clearly visible symbols",
                },
            },
        },
    }
    started = time.monotonic()
    response = call_api(endpoint or BASE_URL + "/v1/systemone", request, timeout=45)
    if not isinstance(response, dict) or not isinstance(response.get("answers"), dict):
        raise ValueError("OneJev 응답에 카드 판독 결과가 없습니다.")
    return response, time.monotonic() - started


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path, help="read an existing photo")
    parser.add_argument("--capture-only", action="store_true", help="save a D455 frame without inference")
    parser.add_argument("--crop", type=int, nargs=4, metavar=("LEFT", "TOP", "RIGHT", "BOTTOM"),
                        help="send only this pixel rectangle to OneJev")
    parser.add_argument("--endpoint", metavar="URL",
                        help="use a model server at this HTTP(S) /v1/systemone URL")
    parser.add_argument("--json", action="store_true", help="print raw decision scores")
    args = parser.parse_args()
    if args.endpoint:
        try:
            endpoint = urlsplit(args.endpoint)
            valid_endpoint = endpoint.scheme in ("http", "https") and endpoint.hostname
        except ValueError:
            valid_endpoint = False
        if not valid_endpoint:
            parser.error("--endpoint requires an HTTP(S) URL for /v1/systemone")
    if args.capture_only and args.image:
        parser.error("--capture-only must be used with the camera")

    RUN.mkdir(exist_ok=True, mode=0o700)
    if args.image:
        source = args.image.expanduser()
        raw = source.read_bytes()
    else:
        source = RUN / "latest.jpg"
        raw = capture()
        source.write_bytes(raw)
    if args.capture_only:
        print(source)
        return

    with Image.open(BytesIO(raw)) as image:
        frame = ImageOps.exif_transpose(image).convert("RGB")
    if args.crop:
        left, top, right, bottom = args.crop
        if not (0 <= left < right <= frame.width and 0 <= top < bottom <= frame.height):
            parser.error(f"--crop must be inside {frame.width} × {frame.height} pixels")
        frame = frame.crop(args.crop)
    frame.thumbnail((1280, 1280))
    buffer = BytesIO()
    frame.save(buffer, format="JPEG", quality=93)
    connection = nullcontext() if args.endpoint else local_model()
    with connection:
        response, elapsed = read_card(buffer.getvalue(), endpoint=args.endpoint)

    answers = response["answers"]
    shape = answers["shape"]["choice"]
    count = answers["count"]["choice"]
    color = answers["color"]["choice"]
    if args.json:
        print(json.dumps(
            {"image": str(source), "model": response.get("model") if args.endpoint else MODEL,
             "inference_s": round(elapsed, 3), "answers": answers},
            ensure_ascii=False, indent=2,
        ))
        return
    if shape == "unknown" or count == "unknown":
        print(f"카드 판독 불가 · {elapsed:.2f}초")
    else:
        color_text = "" if color == "unknown" else f"{COLORS[color]} "
        print(f"{color_text}{SHAPES[shape]} {count}개 · {elapsed:.2f}초")
    print(f"프레임 {source}")


if __name__ == "__main__":
    try:
        main()
    except HTTPError as exc:
        message = exc.read().decode(errors="replace")
        sys.exit(f"OneJev 요청 실패 ({exc.code}). {message[:500]}")
    except (RuntimeError, OSError, ValueError) as exc:
        sys.exit(str(exc))
