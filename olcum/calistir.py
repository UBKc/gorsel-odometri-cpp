import argparse
import csv
import os
import re
import statistics
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from degerlendir import degerlendir

ON_EK = "rgbd_dataset_"
AYAR = ["freiburg1_xyz", "freiburg1_desk2"]
TEST = ["freiburg1_desk", "freiburg1_room", "freiburg2_desk", "freiburg3_long_office_household", "freiburg3_walking_xyz"]
SURUMLER = ["kare", "anahtar", "pencere"]
OLCULER = ["ate_m", "rpe_m_s", "rpe_derece_s", "olcek", "ate_olcekli_m", "anahtar", "kopan"]


def kos(exe, veri, dizi, surum, tohum, cikti, ayarlar=()):
    klasor = veri / (ON_EK + dizi)
    komut = [exe, klasor, "--surum", surum, "--tohum", str(tohum), "--cikti", cikti]
    for a in ayarlar:
        komut += ["--kamera", a[7:]] if a.startswith("kamera=") else ["--ayar", a]
    # ayni anda cok kosu var, opencv her birinde butun cekirdekleri kullanmasin
    ortam = dict(os.environ, OPENCV_FOR_THREADS_NUM="2")
    o = subprocess.run(komut, capture_output=True, text=True, encoding="utf-8", env=ortam)
    if o.returncode:
        raise RuntimeError(o.stderr)
    m = re.search(r"kare (\d+)\s+anahtar (\d+)\s+kopan (\d+)", o.stdout)
    r = degerlendir(cikti, klasor / "groundtruth.txt")
    return {"dizi": dizi, "surum": surum, "tohum": tohum, "kare": int(m[1]), "anahtar": int(m[2]), "kopan": int(m[3]), **r}


def csv_yaz(dosya, satirlar):
    with open(dosya, "w", newline="", encoding="utf-8") as f:
        y = csv.DictWriter(f, satirlar[0].keys(), lineterminator="\n")
        y.writeheader()
        y.writerows(satirlar)


# ayni anahtarli kosularin ortancasi, en azi ve en cogu
def ozetle(satirlar, anahtarlar):
    gruplar = {}
    for s in satirlar:
        gruplar.setdefault(tuple(s[a] for a in anahtarlar), []).append(s)
    ozet = []
    for ad, g in gruplar.items():
        o = dict(zip(anahtarlar, ad), kosu=len(g), kare=g[0]["kare"])
        for olcu in OLCULER:
            d = [s[olcu] for s in g]
            o[olcu], o[olcu + "_en_az"], o[olcu + "_en_cok"] = statistics.median(d), min(d), max(d)
        ozet.append(o)
    return ozet


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("veri", type=Path)
    p.add_argument("--kume", choices=["ayar", "test"], default="test")
    p.add_argument("--exe", type=Path, default=Path("build/Release/odometri.exe" if os.name == "nt" else "build/odometri"))
    p.add_argument("--tohum", type=int, default=5)
    p.add_argument("--is", dest="paralel", type=int, default=12)
    a = p.parse_args()

    yollar = Path("cikti/yollar")
    yollar.mkdir(parents=True, exist_ok=True)
    isler = [(d, s, t) for d in (AYAR if a.kume == "ayar" else TEST) for s in SURUMLER for t in range(a.tohum)]

    def is_yap(x):
        r = kos(a.exe.resolve(), a.veri, *x, yollar / ("%s_%s_%d.txt" % x))
        print(*x, r["ate_m"], r["rpe_m_s"], r["kopan"], flush=True)
        return r

    with ThreadPoolExecutor(a.paralel) as havuz:
        sonuc = list(havuz.map(is_yap, isler))
    csv_yaz("sonuclar/%s_kosulari.csv" % a.kume, sonuc)
    csv_yaz("sonuclar/%s_ozeti.csv" % a.kume, ozetle(sonuc, ["dizi", "surum"]))
