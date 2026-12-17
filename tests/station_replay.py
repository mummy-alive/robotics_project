"""Full camera and telemetry replays are local to the original station."""
import os
from unittest import skipUnless

station_replay = skipUnless(
    os.environ.get("HALLI_REPLAY") == "1",
    "Needs the original recordings and tests/fixtures (HALLI_REPLAY=1)",
)
