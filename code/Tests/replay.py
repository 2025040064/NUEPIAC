import subprocess
import sys
from pathlib import Path

bench = Path(__file__).resolve().parents[1] / "Tools" / "bench.py"
stream = subprocess.check_output([sys.executable, "-B", str(bench)])
subprocess.run([sys.argv[1]], input=stream, check=True)
