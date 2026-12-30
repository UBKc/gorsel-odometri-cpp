import argparse
import json
from pathlib import Path

import numpy as np


# tum dosyasi: zaman tx ty tz qx qy qz qw -> zamanlar ve 4x4 pozlar
def yol_oku(dosya):
    v = np.loadtxt(dosya, comments="#", ndmin=2)
    q = v[:, 4:8] / np.linalg.norm(v[:, 4:8], axis=1, keepdims=True)
    x, y, z, w = q.T
    T = np.tile(np.eye(4), (len(v), 1, 1))
    T[:, 0, :3] = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], 1)
    T[:, 1, :3] = np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], 1)
    T[:, 2, :3] = np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1)
    T[:, :3, 3] = v[:, 1:4]
    return v[:, 0], T


# sirali b icinde her a'ya en yakin elemanin sirasi
def en_yakin(a, b):
    i = np.clip(np.searchsorted(b, a), 1, len(b) - 1)
    return i - (a - b[i - 1] < b[i] - a)


def eslestir(tahmin, gercek, en_fazla=0.02):
    t1, T1 = tahmin
    t2, T2 = gercek
    i = en_yakin(t1, t2)
    tamam = np.abs(t2[i] - t1) < en_fazla
    return t1[tamam], T1[tamam], T2[i[tamam]]


# umeyama: hatayi en kucuk yapan donme, oteleme ve olcek
def hizala(a, b):
    ma, mb = a.mean(0), b.mean(0)
    U, D, Vt = np.linalg.svd((b - mb).T @ (a - ma))
    S = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ S @ Vt
    olcek = (D * np.diag(S)).sum() / ((a - ma) ** 2).sum()
    return R, mb - R @ ma, olcek


# asil olcum olceksiz, cunku derinlik zaten metre. olcekli hali sadece hatanin ne kadari olcekten geliyor diye
def ate(T, G, olcekli=False):
    a, b = T[:, :3, 3], G[:, :3, 3]
    olcek = hizala(a, b)[2] if olcekli else 1.0
    R, t, _ = hizala(olcek * a, b)
    return np.sqrt((np.linalg.norm(olcek * a @ R.T + t - b, axis=1) ** 2).mean())


# goreli hata: 1 saniye arayla iki kare arasindaki hareket, gercegindeki hareketle karsilastiriliyor
def rpe(t, T, G, saniye=1.0):
    j = en_yakin(t + saniye, t)
    # dizinin sonunda ve kare eksik olan yerlerde 1 saniye sonrasi yok
    i = np.flatnonzero(np.abs(t[j] - t - saniye) < 0.02)
    return goreli_hata(T, G, i, j[i])


def goreli_hata(T, G, i, j):
    E = np.linalg.inv(np.linalg.inv(G[i]) @ G[j]) @ np.linalg.inv(T[i]) @ T[j]
    oteleme = np.linalg.norm(E[:, :3, 3], axis=1)
    aci = np.degrees(np.arccos(np.clip((np.trace(E[:, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return np.sqrt((oteleme**2).mean()), np.sqrt((aci**2).mean())


def degerlendir(tahmin, gercek):
    t, T, G = eslestir(yol_oku(tahmin), yol_oku(gercek))
    m, derece = rpe(t, T, G)
    return {"ate_m": round(ate(T, G), 5), "rpe_m_s": round(m, 5), "rpe_derece_s": round(derece, 4),
            "olcek": round(hizala(T[:, :3, 3], G[:, :3, 3])[2], 4), "ate_olcekli_m": round(ate(T, G, True), 5),
            "eslesen_kare": len(t)}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tahmin", type=Path)
    p.add_argument("gercek", type=Path)
    p.add_argument("--sinir", type=float, help="ate bundan buyukse hata koduyla cikar")
    a = p.parse_args()
    sonuc = degerlendir(a.tahmin, a.gercek)
    print(json.dumps(sonuc))
    if a.sinir is not None and not sonuc["ate_m"] <= a.sinir:
        raise SystemExit("ate siniri asti: %.3f > %.3f" % (sonuc["ate_m"], a.sinir))
