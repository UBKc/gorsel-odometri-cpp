import argparse
import re
import subprocess
from pathlib import Path

import numpy as np

from calistir import AYAR, ON_EK, SURUMLER, TEST, csv_yaz
from degerlendir import ate, eslestir, goreli_hata, yol_oku


# evo'yu disaridan, komut satirindan calistirip rmse satirini aliyorum
def evo(komut, *arguman):
    o = subprocess.run([komut, "tum", *map(str, arguman)], capture_output=True, text=True)
    if o.returncode:
        raise RuntimeError(o.stdout + o.stderr)
    return float(re.search(r"rmse\s+([\d.]+)", o.stdout)[1])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("veri", type=Path)
    p.add_argument("--yollar", type=Path, default=Path("cikti/yollar"))
    a = p.parse_args()
    satirlar = []
    for dizi in AYAR + TEST:
        gercek = a.veri / (ON_EK + dizi) / "groundtruth.txt"
        for surum in SURUMLER:
            tahmin = a.yollar / ("%s_%s_0.txt" % (dizi, surum))
            t, T, G = eslestir(yol_oku(tahmin), yol_oku(gercek))
            # evo'da saniye birimi yok, goreli hatayi iki tarafta da 30 kare arayla hesapliyorum
            i = np.arange(len(t) - 30)
            m, derece = goreli_hata(T, G, i, i + 30)
            ortak = [gercek, tahmin, "--t_max_diff", 0.02]
            goreli = [*ortak, "-d", 30, "-u", "f", "--all_pairs", "-r"]
            satirlar.append({
                "dizi": dizi, "surum": surum,
                "ate_benim": round(ate(T, G), 6), "ate_evo": evo("evo_ape", *ortak, "-a"),
                "rpe30_m_benim": round(m, 6), "rpe30_m_evo": evo("evo_rpe", *goreli, "trans_part"),
                "rpe30_derece_benim": round(derece, 6), "rpe30_derece_evo": evo("evo_rpe", *goreli, "angle_deg")})
            print(satirlar[-1], flush=True)
    csv_yaz("sonuclar/evo_karsilastirma.csv", satirlar)
    for ad in ["ate", "rpe30_m", "rpe30_derece"]:
        print(ad, "en buyuk fark", max(abs(s[ad + "_benim"] - s[ad + "_evo"]) for s in satirlar))
