import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from calistir import ON_EK, TEST
from degerlendir import eslestir, hizala, yol_oku

RENK = {"kare": "#257de0", "anahtar": "#f47230", "pencere": "#00b894"}
AD = {"kare": "kareden kareye", "anahtar": "anahtar kareye göre", "pencere": "anahtar kare + pencere düzeltmesi"}
BASLIK = {"freiburg1_desk": "fr1/desk", "freiburg1_room": "fr1/room", "freiburg2_desk": "fr2/desk",
          "freiburg3_long_office_household": "fr3/office", "freiburg3_walking_xyz": "fr3/walking (yürüyen insanlar)"}

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("veri", type=Path)
    p.add_argument("--yollar", type=Path, default=Path("cikti/yollar"))
    a = p.parse_args()
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": "#191919",
                         "axes.labelcolor": "#666666", "xtick.color": "#666666", "ytick.color": "#666666"})
    sekil, eksenler = plt.subplots(2, 3, figsize=(12, 8), layout="constrained")
    for eksen, dizi in zip(eksenler.flat, TEST):
        gercek = yol_oku(a.veri / (ON_EK + dizi) / "groundtruth.txt")
        for i, surum in enumerate(RENK):
            t, T, G = eslestir(yol_oku(a.yollar / ("%s_%s_0.txt" % (dizi, surum))), gercek)
            if i == 0:
                eksen.plot(G[:, 0, 3], G[:, 1, 3], color="#191919", lw=3, alpha=0.35, label="gerçek yol")
            R, o, _ = hizala(T[:, :3, 3], G[:, :3, 3])
            x = T[:, :3, 3] @ R.T + o
            eksen.plot(x[:, 0], x[:, 1], color=RENK[surum], lw=1.4, label=AD[surum])
        eksen.set_title(BASLIK[dizi], loc="left", fontsize=11)
        eksen.set_aspect("equal", adjustable="datalim")
        eksen.grid(color="#e5e5e5", lw=0.6)
        eksen.set_axisbelow(True)
        eksen.spines[["top", "right", "left", "bottom"]].set_visible(False)
        eksen.tick_params(length=0)
        eksen.set_xlabel("x (metre)")
        eksen.set_ylabel("y (metre)")
    son = eksenler.flat[-1]
    son.axis("off")
    cizgiler, adlar = eksenler.flat[0].get_legend_handles_labels()
    son.legend(cizgiler, adlar, loc="center", frameon=False, fontsize=11, title="Kameranın yukarıdan görünen yolu",
               title_fontsize=11, labelspacing=1)
    sekil.savefig("sonuclar/yollar.png", dpi=130)
