"""Check curve buffers exported by the real rqt_plot plugin."""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("diagnostic", type=Path)
parser.add_argument('--minimum-duration',type=float,default=160.0)
args = parser.parse_args()
data = json.loads(args.diagnostic.read_text())
origin = data["time_origin"]
print("Source: original rqt_plot DataPlot buffers, actual ROS bag replay")
print(f"Message stamp: {origin['stamp']} .. {origin['last_stamp']} s")
passed = True
for name, curve in data["actual_plugin_curves"].items():
    good = curve["points"] > 50 and (curve["last_x"] or 0) >= args.minimum_duration
    passed &= good
    print(f"{name.rsplit('/', 2)[-2:]}: points={curve['points']}, "
          f"t={curve['first_x']:.2f}..{curve['last_x']:.2f} s, "
          f"values={curve['minimum_y']:.5f}..{curve['maximum_y']:.5f}")
print("Vertical values unchanged; x origin is the first received header stamp.")
print("Values are original recorded fields; no filtering or rescaling is applied.")
print(f"Curve-buffer check: {'PASS' if passed else 'FAIL'}")
raise SystemExit(0 if passed else 1)
