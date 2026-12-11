# Halli Galli robot system

The Mac runs card recognition and the LeRobot button actions. The Doosan dealer sends card release events to the Judge. The ESP32 handles the player buttons, display, and gate.

## Mac setup

Use Python 3.12 or newer. Install the Mac dependencies and run the offline tests.

```sh
python -m pip install -r requirements-mac.txt
python -m unittest discover -s tests
```

Keep the station's `card-layout.json` and calibration and motion files under `recordings/` on the local machine. Image-dependent tests load the station fixtures when available. LeRobot also uses its local motor calibration. See [Doosan commands](halli_galli_dealer/COMMANDS.md) for the dealer setup and Judge connection.

The ESP32 sketches are in `firmware/` and `arduino/`.
