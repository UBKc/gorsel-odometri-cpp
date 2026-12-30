#pragma once

#include <map>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "optimizasyon.hpp"

struct Ayarlar {
    bool her_kare_anahtar = false;  // kareden kareye surumu
    int pencere = 10;               // birlikte duzeltilen anahtar kare sayisi, 1 ise duzeltme yok
    int tohum = 0;                  // ransac'in rastgele sayi tohumu
    int ozellik = 1500;             // kare basina orb kosesi
    double oran = 0.8;              // en iyi eslesme ikinciden bu kadar iyi olmali
    double ransac_piksel = 4;
    double arama_piksel = 8;        // haritadan izdusen noktanin arandigi yaricap
    double anahtar_metre = 0.15;    // bu kadar ilerleyince ya da donunce yeni anahtar kare
    double anahtar_derece = 15;
    int en_az_eslesme = 100;        // eslesme bunun altina inince yeni anahtar kare
    double en_uzak = 5;             // metre, daha uzaktaki derinlige guvenmiyorum
};

struct Kare {
    std::vector<Eigen::Vector3d> olcum;  // piksel x, piksel y, BF / derinlik
    std::vector<double> agirlik;
    cv::Mat tanim;                       // satir basina bir orb tanimlayicisi
    std::vector<int> nokta;              // koseye karsilik gelen harita noktasi, yoksa -1
    Poz poz;
    int no = 0;                          // anahtar kare numarasi
};

struct Eslesme {
    int kose, nokta;  // karedeki kose, haritadaki nokta
};

struct HaritaNoktasi {
    Eigen::Vector3d yer;
    cv::Mat tanim;
};

class Odometri {
public:
    Odometri(const Kamera& kamera, const Ayarlar& ayar) : kamera(kamera), ayar(ayar) {}
    bool isle(double zaman, const cv::Mat& renk, const cv::Mat& derinlik);
    std::vector<std::pair<double, Poz>> yol() const;
    size_t anahtar_sayisi() const { return anahtar_pozlar.size(); }

private:
    struct Kayit {
        double zaman;
        int anahtar;
        Poz goreli;
    };

    Kare kare_hazirla(const cv::Mat& renk, const cv::Mat& derinlik) const;
    std::vector<Eslesme> kareyle_esle(const Kare& kare, const Kare& eski) const;
    void haritayla_esle(const Kare& kare, std::vector<Eslesme>& eslesmeler) const;
    bool konum_bul(Kare& kare, const Kare& eski) const;
    bool anahtar_gerekli(const Kare& kare) const;
    void anahtar_kare_ekle(Kare kare);
    void pencereyi_duzelt();

    Kamera kamera;
    Ayarlar ayar;
    Kare onceki;                           // konumu bulunan son kare
    std::vector<Kare> pencere;             // son anahtar kareler, en yenisi sonda
    std::map<int, HaritaNoktasi> harita;   // penceredeki karelerin gordugu noktalar
    std::vector<Poz> anahtar_pozlar;
    std::vector<Kayit> kayitlar;
    int siradaki_nokta = 0, ust_uste_kopan = 0;
};
