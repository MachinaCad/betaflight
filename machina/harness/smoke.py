"""One version 1 flight at a board rate, summarised: a quick look while developing the checks."""

import json
import sys
import tempfile
import time
from pathlib import Path

import bf_probe as bp
import numpy as np

rate = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
script = sys.argv[2] if len(sys.argv) > 2 else "acro"
work = Path(tempfile.mkdtemp(prefix="smoke_"))
f = bp.Flight(packet="v1", gyro_rate=rate, script=script, shift=-2.0, dshot_detect_ms=0)
eeprom = bp.provision(f, work)
t0 = time.perf_counter()
res, rec, rc, ctx = bp.fly(f, eeprom, work, log_copy=Path("/out/smoke_sitl.log"))
res["segments"] = res.get("segments")
print(json.dumps({k: v for k, v in res.items() if k not in ("traj_sha256", "reply_sha256")}, indent=1))
k = res["steps"]
col = {c: i for i, c in enumerate(bp.RCOLS)}
print("status_or", hex(res["status_or"]), "packet_errors", res["packet_errors"])
print("last reply cells", rc[-1, col["cells"]], "batt", rc[-1, col["batt_latest_cv"]], rc[-1, col["amp_latest_ca"]])
print("attitude last", rc[-1, col["att_roll"] : col["att_yaw"] + 1], "physics", np.degrees(bp.euler_flu(rec[k - 1, 3:7])))
print("wall", time.perf_counter() - t0)
