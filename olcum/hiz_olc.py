import argparse
import json
import os
import re
import statistics
import subprocess
from pathlib import Path

from calistir import ON_EK, SURUMLER

# bilgisayar bosken calistirilmali, kosular sirayla
if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("veri", type=Path)
    p.add_argument("--dizi", default="freiburg1_desk")
    p.add_argument("--exe", type=Path, default=Path("build/Release/odometri.exe" if os.name == "nt" else "build/odometri"))
    p.add_argument("--tur", type=int, default=3)
    a = p.parse_args()
    Path("cikti").mkdir(exist_ok=True)
    sureler = {s: [] for s in SURUMLER}
    for _ in range(a.tur):
        for surum in SURUMLER:
            o = subprocess.run([a.exe.resolve(), a.veri / (ON_EK + a.dizi), "--surum", surum, "--cikti", "cikti/hiz.txt"],
                               capture_output=True, text=True, encoding="utf-8", check=True)
            m = re.search(r"ortanca ([\d.]+) ms\s+%95 ([\d.]+) ms", o.stdout)
            sureler[surum].append((float(m[1]), float(m[2])))
            print(surum, sureler[surum][-1], flush=True)
    sonuc = {"dizi": a.dizi, "tur": a.tur}
    for surum, s in sureler.items():
        sonuc[surum] = {"ortanca_ms": statistics.median(x[0] for x in s), "yuzde95_ms": statistics.median(x[1] for x in s)}
    Path("sonuclar/hiz.json").write_text(json.dumps(sonuc, indent=2) + "\n", encoding="utf-8")
