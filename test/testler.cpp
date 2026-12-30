#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>

#include "optimizasyon.hpp"
#include "veri.hpp"

using Eigen::Vector3d;
namespace fs = std::filesystem;

int hata = 0;

void kontrol(bool dogru, const char* ne) {
    std::printf("%s  %s\n", dogru ? "gecti" : "KALDI", ne);
    if (!dogru) hata++;
}

double poz_farki(const Poz& a, const Poz& b) { return se3_log(a * b.ters()).norm(); }

void lie_testi() {
    const Vector3d ceyrek(0, 0, std::acos(-1.0) / 2);
    kontrol((so3_us(ceyrek) * Vector3d(1, 0, 0) - Vector3d(0, 1, 0)).norm() < 1e-12, "z ekseninde 90 derece x'i y'ye goturuyor");

    double so3 = 0, se3 = 0, ters = 0;
    for (double aci : {0.0, 1e-8, 1e-5, 1e-3, 0.5, 2.0, 3.1}) {
        const Vector3d w = aci * Vector3d(1, -2, 3).normalized();
        so3 = std::max(so3, (so3_log(so3_us(w)) - w).norm());
        Vektor6 x;
        x << 0.3, -1.2, 0.7, w;
        se3 = std::max(se3, (se3_log(se3_us(x)) - x).norm());
        ters = std::max(ters, poz_farki(se3_us(x).ters(), se3_us(-x)));
    }
    kontrol(so3 < 1e-9, "so3: log(us(w)) = w, cok kucuk ve 180 dereceye yakin acilarda da");
    kontrol(se3 < 1e-9, "se3: log(us(x)) = x");
    kontrol(ters < 1e-9, "se3: us(-x), us(x)'in tersi");

    // vida hareketi: z ekseninde donerken x yonunde ilerleyen kamera ceyrek daire ciziyor
    Vektor6 vida;
    vida << 1, 0, 0, ceyrek;
    const double r = 1 / ceyrek.z();
    kontrol((se3_us(vida).t - Vector3d(r, r, 0)).norm() < 1e-12, "donerek ilerleyince yol daire yayi");
}

void turev_testi() {
    const Kamera k = kamera_sec("fr1");
    Vektor6 x;
    x << 0.1, -0.2, 0.3, 0.2, -0.1, 0.3;
    const Poz T = se3_us(x);
    const Vector3d nokta(0.4, -0.3, 2.0);
    const Vector3d olcum = izdusum(k, T * nokta) + Vector3d(0.5, -0.4, 0.3);
    const double h = 1e-6;
    for (const double derinlik : {olcum.z(), 0.0}) {
        const Gozlem g{0, 0, {olcum.x(), olcum.y(), derinlik}, 1.0};
        const Dogrusal d = dogrusallastir(k, T, nokta, g);
        double fark_poz = 0, fark_nokta = 0;
        for (int i = 0; i < 6; i++) {
            const Vektor6 e = h * Vektor6::Unit(i);
            const Vector3d sayisal = (dogrusallastir(k, se3_us(e) * T, nokta, g).r - dogrusallastir(k, se3_us(-e) * T, nokta, g).r) / (2 * h);
            fark_poz = std::max(fark_poz, (sayisal - d.J_poz.col(i)).norm());
        }
        for (int i = 0; i < 3; i++) {
            const Vector3d e = h * Vector3d::Unit(i);
            const Vector3d sayisal = (dogrusallastir(k, T, nokta + e, g).r - dogrusallastir(k, T, nokta - e, g).r) / (2 * h);
            fark_nokta = std::max(fark_nokta, (sayisal - d.J_nokta.col(i)).norm());
        }
        kontrol(fark_poz < 1e-4, derinlik > 0 ? "poz turevi sayisal turevle ayni" : "poz turevi derinlik yokken de ayni");
        kontrol(fark_nokta < 1e-4, derinlik > 0 ? "nokta turevi sayisal turevle ayni" : "nokta turevi derinlik yokken de ayni");
    }
    const Dogrusal arkada = dogrusallastir(k, Poz{}, {0, 0, -1}, {0, 0, {0, 0, 0}, 1.0});
    kontrol(arkada.agirlik == 0, "kameranin arkasindaki nokta hesaba girmiyor");
}

// kameranin onunde rastgele noktalar
std::vector<Vector3d> sahne(int n, std::mt19937& rastgele) {
    std::uniform_real_distribution<double> xy(-1.2, 1.2), z(1.5, 4);
    std::vector<Vector3d> noktalar;
    for (int i = 0; i < n; i++) {
        const double x = xy(rastgele), y = xy(rastgele);
        noktalar.emplace_back(x, y, z(rastgele));
    }
    return noktalar;
}

void konum_testi() {
    const Kamera k = kamera_sec("fr1");
    std::mt19937 rastgele(1);
    std::normal_distribution<double> gurultu(0, 0.5);
    const std::vector<Vector3d> noktalar = sahne(200, rastgele);
    Vektor6 x;
    x << 0.05, -0.03, 0.08, 0.04, -0.06, 0.02;
    const Poz gercek = se3_us(x);

    std::vector<Gozlem> temiz, bozuk;
    for (int i = 0; i < 200; i++) {
        const Vector3d olcum = izdusum(k, gercek * noktalar[i]);
        temiz.push_back({0, i, olcum, 1.0});
        const Vector3d g(gurultu(rastgele), gurultu(rastgele), gurultu(rastgele));
        // her bes eslesmeden biri 40 piksel yanlis
        bozuk.push_back({0, i, olcum + g + (i % 5 ? Vector3d::Zero() : Vector3d(40, -40, 0)), 1.0});
    }
    Poz T;
    konum_iyilestir(k, T, noktalar, temiz);
    kontrol(poz_farki(T, gercek) < 1e-8, "gurultusuz sahnede konumu tam buluyor");

    T = Poz{};
    const std::vector<bool> tutarli = konum_iyilestir(k, T, noktalar, bozuk);
    int yakalanan = 0;
    for (int i = 0; i < 200; i += 5) yakalanan += !tutarli[i];
    kontrol(poz_farki(T, gercek) < 2e-3, "eslesmelerin %20'si yanlisken de konumu buluyor");
    kontrol(yakalanan == 40, "yanlis eslesmelerin hepsini ayikliyor");
}

void demet_testi() {
    const Kamera k = kamera_sec("fr1");
    std::mt19937 rastgele(2);
    std::normal_distribution<double> gurultu(0, 1);
    const std::vector<Vector3d> gercek_noktalar = sahne(150, rastgele);
    std::vector<Poz> gercek_pozlar;
    for (int i = 0; i < 5; i++) {
        Vektor6 x;
        x << 0.08 * i, 0.02 * i, 0.03 * i, 0.01 * i, -0.03 * i, 0.02 * i;
        gercek_pozlar.push_back(se3_us(x));
    }
    std::vector<Gozlem> gozlemler;
    for (int i = 0; i < 5; i++)
        for (int n = 0; n < 150; n++) gozlemler.push_back({i, n, izdusum(k, gercek_pozlar[i] * gercek_noktalar[n]), 1.0});

    std::vector<Poz> pozlar = gercek_pozlar;
    std::vector<Vector3d> noktalar = gercek_noktalar;
    for (size_t i = 1; i < pozlar.size(); i++) {
        Vektor6 x;
        for (int j = 0; j < 6; j++) x[j] = 0.01 * gurultu(rastgele);
        pozlar[i] = se3_us(x) * pozlar[i];
    }
    for (Vector3d& n : noktalar) n += 0.02 * Vector3d(gurultu(rastgele), gurultu(rastgele), gurultu(rastgele));

    std::vector<Poz> p = pozlar;
    std::vector<Vector3d> q = noktalar;
    const double once = demet_ayari(k, p, q, gozlemler, 0), sonra = demet_ayari(k, p, q, gozlemler, 30);
    double poz_hatasi = 0, nokta_hatasi = 0;
    for (size_t i = 0; i < p.size(); i++) poz_hatasi = std::max(poz_hatasi, poz_farki(p[i], gercek_pozlar[i]));
    for (size_t n = 0; n < q.size(); n++) nokta_hatasi = std::max(nokta_hatasi, (q[n] - gercek_noktalar[n]).norm());
    kontrol(sonra < 1e-6 * once, "pencere duzeltmesi hatayi dusuruyor");
    kontrol(poz_hatasi < 1e-5 && nokta_hatasi < 1e-4, "bozulan kameralari ve noktalari geri buluyor");
    kontrol(poz_farki(p[0], pozlar[0]) == 0, "ilk kamera sabit kaliyor");

    // gurultulu olcumde her iki yone de kucuk oynama hatayi artirmali, yani en dusuk noktada olmaliyim
    for (Gozlem& g : gozlemler) g.olcum += 0.5 * Vector3d(gurultu(rastgele), gurultu(rastgele), gurultu(rastgele));
    p = pozlar, q = noktalar;
    const double en_az = demet_ayari(k, p, q, gozlemler, 50);
    bool dip = true;
    for (int i = 0; i < 6; i++)
        for (double h : {-1e-3, 1e-3}) {
            std::vector<Poz> oynak = p;
            oynak[2] = se3_us(h * Vektor6::Unit(i)) * oynak[2];
            std::vector<Vector3d> sabit = q;
            dip = dip && demet_ayari(k, oynak, sabit, gozlemler, 0) > en_az;
        }
    kontrol(dip, "gurultulu olcumde en dusuk hatali yerde duruyor");
}

void veri_testi() {
    const fs::path klasor = fs::temp_directory_path() / "odometri_testi_freiburg2";
    fs::create_directories(klasor);
    std::ofstream(klasor / "rgb.txt") << "# aciklama\n1.000 rgb/a.png\n1.033 rgb/b.png\n1.066 rgb/c.png\n1.100 rgb/d.png\n";
    // ikincisinin 0,02 saniye yakininda derinlik yok
    std::ofstream(klasor / "depth.txt") << "# aciklama\n0.990 depth/1.png\n1.005 depth/2.png\n1.070 depth/3.png\n1.119 depth/4.png\n";

    const auto liste = liste_oku(klasor / "rgb.txt");
    kontrol(liste.size() == 4 && liste[1].first == 1.033 && liste[1].second == "rgb/b.png", "aciklama satirlarini atlayip listeyi okuyor");
    const std::vector<KareYolu> kareler = dizi_oku(klasor);
    kontrol(kareler.size() == 3, "derinligi 0,02 saniyeden uzak kare atiliyor");
    kontrol(kareler.size() == 3 && kareler[0].derinlik.filename() == "2.png" && kareler[1].derinlik.filename() == "3.png" &&
                kareler[2].derinlik.filename() == "4.png", "her renge zamani en yakin derinlik geliyor");
    kontrol(kamera_adi_bul(klasor) == "fr2" && kamera_sec("fr2").fx == 520.9, "kamera klasor adindan bulunuyor");

    // dosyaya kameranin yeri yaziliyor: dunya 2 metre onundeyse kamera -2'de
    Poz T;
    T.t = {0, 0, 2};
    yol_yaz(klasor / "yol.txt", {{1.5, T}});
    std::ifstream dosya(klasor / "yol.txt");
    std::string baslik;
    std::getline(dosya, baslik);
    double v[8] = {};
    for (double& d : v) dosya >> d;
    kontrol(v[0] == 1.5 && v[3] == -2 && v[7] == 1, "yol tum biciminde ve kameradan dunyaya yaziliyor");
}

int main() {
    lie_testi();
    turev_testi();
    konum_testi();
    demet_testi();
    veri_testi();
    std::printf("%s\n", hata ? "hata var" : "butun testler gecti");
    return hata ? 1 : 0;
}
