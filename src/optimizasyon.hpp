#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

using Vektor6 = Eigen::Matrix<double, 6, 1>;  // ilk uc deger oteleme, son uc deger donme

struct Kamera {
    double fx, fy, cx, cy;
    std::array<double, 5> bozulma;
};

// dunyadaki noktayi kameraya tasiyor: p_kamera = R * p_dunya + t
struct Poz {
    Eigen::Quaterniond R = Eigen::Quaterniond::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();

    Eigen::Vector3d operator*(const Eigen::Vector3d& p) const { return R * p + t; }
    Poz operator*(const Poz& o) const { return {(R * o.R).normalized(), R * o.t + t}; }
    Poz ters() const { return {R.conjugate(), -(R.conjugate() * t)}; }
};

Eigen::Matrix3d capraz(const Eigen::Vector3d& v);
Eigen::Quaterniond so3_us(const Eigen::Vector3d& w);
Eigen::Vector3d so3_log(const Eigen::Quaterniond& q);
Poz se3_us(const Vektor6& x);
Vektor6 se3_log(const Poz& T);

// olcum: piksel x, piksel y, BF / derinlik. derinlik yoksa ucuncusu 0
struct Gozlem {
    int kare, nokta;
    Eigen::Vector3d olcum;
    double agirlik;
};

// ters derinligi piksele ceviren sabit, boylece uc kalinti ayni birimde oluyor
constexpr double BF = 40.0;
// 3 serbestlik dereceli ki-kare dagiliminin %95 siniri
constexpr double KI_KARE = 7.815;

Eigen::Vector3d izdusum(const Kamera& k, const Eigen::Vector3d& p);

struct Dogrusal {
    Eigen::Vector3d r;                 // kalinti: izdusum - olcum
    Eigen::Matrix<double, 3, 6> J_poz;
    Eigen::Matrix3d J_nokta;
    double agirlik, hata;              // huber agirligi ve huber hatasi
};
Dogrusal dogrusallastir(const Kamera& k, const Poz& T, const Eigen::Vector3d& nokta, const Gozlem& g);
double ki_kare(const Kamera& k, const Poz& T, const Eigen::Vector3d& nokta, const Gozlem& g);

std::vector<bool> konum_iyilestir(const Kamera& k, Poz& T, const std::vector<Eigen::Vector3d>& noktalar,
                                  const std::vector<Gozlem>& gozlemler);
double demet_ayari(const Kamera& k, std::vector<Poz>& pozlar, std::vector<Eigen::Vector3d>& noktalar,
                   const std::vector<Gozlem>& gozlemler, int iterasyon);
