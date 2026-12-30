import argparse
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from calistir import AYAR, csv_yaz, kos

# her satirda kilitli ayarlardan sadece biri degisiyor
DENEMELER = ["", "pencere=5", "pencere=15", "ozellik=1000", "ozellik=2000", "oran=0.7", "oran=0.9",
             "arama_piksel=5", "arama_piksel=15", "anahtar_metre=0.1", "anahtar_metre=0.2",
             "anahtar_derece=10", "anahtar_derece=20", "kamera=ros"]

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("veri", type=Path)
    p.add_argument("--exe", type=Path, default=Path("build/Release/odometri.exe" if os.name == "nt" else "build/odometri"))
    p.add_argument("--is", dest="paralel", type=int, default=12)
    a = p.parse_args()
    klasor = Path("cikti/ayar")
    klasor.mkdir(parents=True, exist_ok=True)

    def is_yap(x):
        i, dizi = x
        return kos(a.exe.resolve(), a.veri, dizi, "pencere", 0, klasor / ("%d_%s.txt" % x), [DENEMELER[i]] if DENEMELER[i] else [])

    isler = [(i, d) for i in range(len(DENEMELER)) for d in AYAR]
    with ThreadPoolExecutor(a.paralel) as havuz:
        sonuc = list(havuz.map(is_yap, isler))
    csv_yaz("sonuclar/ayar_denemeleri.csv", [
        {"degisen": DENEMELER[i] or "kilitli ayarlar", "dizi": d, **{k: r[k] for k in ["ate_m", "rpe_m_s", "anahtar", "kopan"]}}
        for (i, d), r in zip(isler, sonuc)])
