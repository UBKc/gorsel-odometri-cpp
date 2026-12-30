#include "optimizasyon.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/LU>

using Eigen::Matrix3d;
using Eigen::Vector3d;

// capraz(a) * b = a x b
Matrix3d capraz(const Vector3d& v) {
    Matrix3d m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
}

// donme vektoru: yonu eksen, boyu aci
Eigen::Quaterniond so3_us(const Vector3d& w) {
    const double aci = w.norm();
    // sin(aci / 2) / aci, sifira yakinken bolme yerine seri acilimi
    const double s = aci < 1e-6 ? 0.5 - aci * aci / 48 : std::sin(aci / 2) / aci;
    return Eigen::Quaterniond(std::cos(aci / 2), s * w.x(), s * w.y(), s * w.z()).normalized();
}

Vector3d so3_log(const Eigen::Quaterniond& q) {
    // q ile -q ayni donme, kisa olani aliyorum
    const Vector3d v = q.w() < 0 ? Vector3d(-q.vec()) : Vector3d(q.vec());
    const double n = v.norm(), w = std::abs(q.w());
    return n < 1e-9 ? Vector3d(2 * v) : Vector3d(2 * std::atan2(n, w) / n * v);
}

// donerken ayni anda ilerleyen kameranin otelemesi t = V * ilk uc deger
static Matrix3d se3_V(const Vector3d& w) {
    const double a = w.norm();
    const Matrix3d W = capraz(w);
    if (a < 1e-4) return Matrix3d::Identity() + W / 2 + W * W / 6;
    return Matrix3d::Identity() + (1 - std::cos(a)) / (a * a) * W + (a - std::sin(a)) / (a * a * a) * W * W;
}

Poz se3_us(const Vektor6& x) {
    const Vector3d w = x.tail<3>();
    return {so3_us(w), se3_V(w) * x.head<3>()};
}

Vektor6 se3_log(const Poz& T) {
    const Vector3d w = so3_log(T.R);
    Vektor6 x;
    x << se3_V(w).inverse() * T.t, w;
    return x;
}

Vector3d izdusum(const Kamera& k, const Vector3d& p) {
    return {k.fx * p.x() / p.z() + k.cx, k.fy * p.y() / p.z() + k.cy, BF / p.z()};
}

static Vector3d kalinti(const Kamera& k, const Vector3d& p, const Gozlem& g) {
    Vector3d r = izdusum(k, p) - g.olcum;
    if (g.olcum.z() <= 0) r.z() = 0;
    return r;
}

double ki_kare(const Kamera& k, const Poz& T, const Vector3d& nokta, const Gozlem& g) {
    const Vector3d p = T * nokta;
    return p.z() < 0.05 ? 1e6 : g.agirlik * kalinti(k, p, g).squaredNorm();
}

Dogrusal dogrusallastir(const Kamera& k, const Poz& T, const Vector3d& nokta, const Gozlem& g) {
    Dogrusal d;
    const Vector3d p = T * nokta;
    if (p.z() < 0.05) {  // kameranin arkasina dusen nokta hesaba girmiyor
        d.r.setZero(), d.J_poz.setZero(), d.J_nokta.setZero();
        d.agirlik = 0, d.hata = 1e6;
        return d;
    }
    d.r = kalinti(k, p, g);

    // zincir kurali: once izdusumun kameradaki noktaya gore turevi
    const double iz = 1 / p.z(), iz2 = iz * iz;
    Matrix3d J;
    J << k.fx * iz, 0, -k.fx * p.x() * iz2,
         0, k.fy * iz, -k.fy * p.y() * iz2,
         0, 0, -BF * iz2;
    if (g.olcum.z() <= 0) J.row(2).setZero();
    // kucuk hareket x icin p' = p + oteleme + donme x p
    d.J_poz << J, -J * capraz(p);
    d.J_nokta = J * T.R.toRotationMatrix();

    // huber: esige kadar kare, sonra dogrusal. yanlis eslesme sonucu cekip goturemiyor
    const double e2 = g.agirlik * d.r.squaredNorm(), e = std::sqrt(e2), esik = std::sqrt(KI_KARE);
    d.agirlik = g.agirlik * (e <= esik ? 1 : esik / e);
    d.hata = e <= esik ? e2 : 2 * esik * e - KI_KARE;
    return d;
}

// noktalar sabit, sadece kameranin konumu degisiyor. donen deger: hangi gozlemler tutarli
std::vector<bool> konum_iyilestir(const Kamera& k, Poz& T, const std::vector<Vector3d>& noktalar,
                                  const std::vector<Gozlem>& gozlemler) {
    std::vector<bool> tutarli(gozlemler.size(), true);
    // ikinci turda ilk turda ayiklanan gozlemler yok
    for (int tur = 0; tur < 2; tur++) {
        for (int i = 0; i < 10; i++) {
            Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
            Vektor6 b = Vektor6::Zero();
            for (size_t j = 0; j < gozlemler.size(); j++) {
                if (!tutarli[j]) continue;
                const Dogrusal d = dogrusallastir(k, T, noktalar[gozlemler[j].nokta], gozlemler[j]);
                H += d.agirlik * d.J_poz.transpose() * d.J_poz;
                b -= d.agirlik * d.J_poz.transpose() * d.r;
            }
            const Vektor6 x = H.ldlt().solve(b);
            if (!x.allFinite()) break;
            T = se3_us(x) * T;
            if (x.norm() < 1e-6) break;
        }
        for (size_t j = 0; j < gozlemler.size(); j++)
            tutarli[j] = ki_kare(k, T, noktalar[gozlemler[j].nokta], gozlemler[j]) < KI_KARE;
    }
    return tutarli;
}

static double toplam_hata(const Kamera& k, const std::vector<Poz>& pozlar, const std::vector<Vector3d>& noktalar,
                          const std::vector<Gozlem>& gozlemler) {
    double h = 0;
    for (const Gozlem& g : gozlemler) h += dogrusallastir(k, pozlar[g.kare], noktalar[g.nokta], g).hata;
    return h;
}

// penceredeki kameralari ve noktalari birlikte duzeltiyor. ilk kamera sabit, yoksa butun sahne kayabilir
double demet_ayari(const Kamera& k, std::vector<Poz>& pozlar, std::vector<Vector3d>& noktalar,
                   const std::vector<Gozlem>& gozlemler, int iterasyon) {
    using Matris63 = Eigen::Matrix<double, 6, 3>;
    const int boy = 6 * (int(pozlar.size()) - 1);
    std::vector<std::vector<int>> noktanin(noktalar.size());
    for (size_t i = 0; i < gozlemler.size(); i++) noktanin[gozlemler[i].nokta].push_back(int(i));

    double hata = toplam_hata(k, pozlar, noktalar, gozlemler), lambda = 1e-4;
    for (int i = 0; i < iterasyon && boy > 0; i++) {
        // denklem: [B W; W^T C] [kameralar; noktalar] = [b; c]
        Eigen::MatrixXd S = Eigen::MatrixXd::Zero(boy, boy);
        Eigen::VectorXd b = Eigen::VectorXd::Zero(boy);
        std::vector<Matrix3d> C(noktalar.size(), Matrix3d::Zero());
        std::vector<Vector3d> c(noktalar.size(), Vector3d::Zero());
        std::vector<Matris63> W(gozlemler.size());
        for (size_t j = 0; j < gozlemler.size(); j++) {
            const Gozlem& g = gozlemler[j];
            const Dogrusal d = dogrusallastir(k, pozlar[g.kare], noktalar[g.nokta], g);
            C[g.nokta] += d.agirlik * d.J_nokta.transpose() * d.J_nokta;
            c[g.nokta] -= d.agirlik * d.J_nokta.transpose() * d.r;
            if (g.kare == 0) continue;
            const int s = 6 * (g.kare - 1);
            S.block<6, 6>(s, s) += d.agirlik * d.J_poz.transpose() * d.J_poz;
            b.segment<6>(s) -= d.agirlik * d.J_poz.transpose() * d.r;
            W[j] = d.agirlik * d.J_poz.transpose() * d.J_nokta;
        }
        S.diagonal() *= 1 + lambda;

        // schur tumleyeni: her nokta 3x3 tek basina cozulebildigi icin noktalari denklemden cikariyorum,
        // geriye binlerce bilinmeyen yerine sadece kameralar kaliyor
        for (size_t n = 0; n < noktalar.size(); n++) {
            C[n].diagonal() *= 1 + lambda;
            C[n].diagonal().array() += 1e-9;
            C[n] = C[n].inverse().eval();
            for (int j : noktanin[n]) {
                if (gozlemler[j].kare == 0) continue;
                const int s = 6 * (gozlemler[j].kare - 1);
                const Matris63 WC = W[j] * C[n];
                b.segment<6>(s) -= WC * c[n];
                for (int l : noktanin[n])
                    if (gozlemler[l].kare > 0)
                        S.block<6, 6>(s, 6 * (gozlemler[l].kare - 1)) -= WC * W[l].transpose();
            }
        }
        const Eigen::VectorXd x = S.ldlt().solve(b);
        if (!x.allFinite()) break;

        std::vector<Poz> yeni_pozlar = pozlar;
        std::vector<Vector3d> yeni_noktalar = noktalar;
        for (size_t j = 1; j < pozlar.size(); j++) yeni_pozlar[j] = se3_us(x.segment<6>(6 * (j - 1))) * pozlar[j];
        for (size_t n = 0; n < noktalar.size(); n++) {
            Vector3d sag = c[n];
            for (int j : noktanin[n])
                if (gozlemler[j].kare > 0) sag -= W[j].transpose() * x.segment<6>(6 * (gozlemler[j].kare - 1));
            yeni_noktalar[n] += C[n] * sag;
        }

        // adim hatayi dusurmediyse geri aliyorum ve lambda ile adimi kisaltiyorum
        const double yeni_hata = toplam_hata(k, yeni_pozlar, yeni_noktalar, gozlemler);
        if (yeni_hata < hata) {
            const bool bitti = hata - yeni_hata < 1e-4 * hata;
            pozlar = yeni_pozlar, noktalar = yeni_noktalar, hata = yeni_hata;
            lambda = std::max(lambda / 10, 1e-9);
            if (bitti) break;
        } else {
            lambda *= 10;
        }
    }
    return hata;
}
