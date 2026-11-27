"""Start the GUI server on a fake SID Lab board (no hardware): try the pages, Start / Stop, the spine view.

    python host/tests/run_fake_board.py [--data <folder>] [--port 8766]
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import device                       # noqa: E402
import server                       # noqa: E402
from fake_sidlab_board import FakeSidlabSerial, PODS, PODS6   # noqa: E402

# FAKE_MISSING=T6: that pod does not answer (to try the Connections view)
# FAKE_PODS=6: the second set's six IMUs (T1 T7 T12 L3 L5 S2) instead of the senior's eight
pods = PODS6 if os.environ.get("FAKE_PODS") == "6" else PODS
device.serial.Serial = lambda *a, **k: FakeSidlabSerial(sd=True, missing_pod=os.environ.get("FAKE_MISSING") or None, pods=pods)
server.guess_port = lambda: "FAKE"
if "--port" not in sys.argv:
    sys.argv += ["--port", "8766"]
if "--no-browser" not in sys.argv:
    sys.argv.append("--no-browser")
server.main()
