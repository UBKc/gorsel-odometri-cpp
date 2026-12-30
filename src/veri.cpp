#include "veri.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>

namespace fs = std::filesystem;

// degerler tum rgb-d sayfasindaki kalibrasyon tablosundan
Kamera kamera_sec(const std::string& ad) {
    if (ad == "fr1") return {517.3, 516.5, 318.6, 255.3, {0.2624, -0.9531, -0.0054, 0.0026, 1.1633}};
    if (ad == "fr2") return {520.9, 521.0, 325.1, 249.7, {0.2312, -0.7849, -0.0033, -0.0001, 0.9172}};
    if (ad == "fr3") return {535.4, 539.2, 320.1, 247.6, {}};
    if (ad == "ros") return {525.0, 525.0, 319.5, 239.5, {}};
    throw std::invalid_argument("bilinmeyen kamera: " + ad);
}

std::string kamera_adi_bul(const fs::path& klasor) {
    const std::string ad = fs::canonical(klasor).filename().u8string();
    for (const char* no : {"1", "2", "3"})
        if (ad.find(std::string("freiburg") + no) != ad.npos || ad.find(std::string("fr") + no) != ad.npos)
            return std::string("fr") + no;
    throw std::invalid_argument("kamera klasor adindan anlasilmiyor, --kamera ile ver");
}

std::vector<std::pair<double, std::string>> liste_oku(const fs::path& yol) {
    std::ifstream dosya(yol);
    if (!dosya) throw std::runtime_error("dosya acilamadi: " + yol.u8string());
    std::vector<std::pair<double, std::string>> liste;
    for (std::string satir; std::getline(dosya, satir);) {
        if (satir.empty() || satir[0] == '#') continue;
        std::istringstream s(satir);
        double zaman;
        std::string ad;
        if (s >> zaman >> ad) liste.emplace_back(zaman, ad);
    }
    return liste;
}

// renk ve derinlik ayni anda cekilmiyor, her renge zamani en yakin derinligi veriyorum
std::vector<KareYolu> dizi_oku(const fs::path& klasor) {
    const auto renkler = liste_oku(klasor / "rgb.txt"), derinlikler = liste_oku(klasor / "depth.txt");
    std::vector<KareYolu> kareler;
    size_t j = 0;
    for (const auto& [zaman, renk] : renkler) {
        const auto fark = [&, z = zaman](size_t i) { return std::abs(derinlikler[i].first - z); };
        while (j + 1 < derinlikler.size() && fark(j + 1) <= fark(j)) j++;
        if (j < derinlikler.size() && fark(j) < 0.02)
            kareler.push_back({zaman, klasor / fs::u8path(renk), klasor / fs::u8path(derinlikler[j].second)});
    }
    return kareler;
}

// cv::imread windows'ta turkce karakterli yolu acamiyor, dosyayi kendim okuyup cozduruyorum
cv::Mat resim_oku(const fs::path& yol, int bicim) {
    std::ifstream dosya(yol, std::ios::binary);
    const std::vector<char> veri((std::istreambuf_iterator<char>(dosya)), std::istreambuf_iterator<char>());
    const cv::Mat resim = veri.empty() ? cv::Mat() : cv::imdecode(veri, bicim);
    if (resim.empty()) throw std::runtime_error("resim okunamadi: " + yol.u8string());
    return resim;
}

// tum bicimi kameranin dunyadaki yerini istiyor, bizdeki poz dunyadan kameraya, o yuzden tersi
void yol_yaz(const fs::path& dosya, const std::vector<std::pair<double, Poz>>& yol) {
    std::ofstream cikti(dosya);
    cikti << "# zaman tx ty tz qx qy qz qw\n";
    for (const auto& [zaman, poz] : yol) {
        const Poz T = poz.ters();
        char satir[200];
        std::snprintf(satir, sizeof satir, "%.6f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n", zaman, T.t.x(), T.t.y(), T.t.z(),
                      T.R.x(), T.R.y(), T.R.z(), T.R.w());
        cikti << satir;
    }
    if (!cikti) throw std::runtime_error("yol yazilamadi: " + dosya.u8string());
}
