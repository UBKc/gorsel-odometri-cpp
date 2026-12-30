#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "takip.hpp"
#include "veri.hpp"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

namespace fs = std::filesystem;

const char* KULLANIM =
    "kullanim: odometri <dizi klasoru> [secenekler]\n"
    "  --cikti <dosya>       varsayilan yol.txt\n"
    "  --surum <ad>          kare, anahtar ya da pencere (varsayilan)\n"
    "  --kamera <ad>         fr1, fr2, fr3 ya da ros, varsayilan klasor adindan\n"
    "  --tohum <n>           ransac tohumu, varsayilan 0\n"
    "  --ayar <ad>=<deger>   takip ayarini degistirir, ornek: --ayar ozellik=1500\n";

struct Secenekler {
    fs::path klasor, cikti = "yol.txt";
    std::string kamera;
    Ayarlar ayar;
};

void ayar_degistir(Ayarlar& a, const std::string& s) {
    const size_t esit = s.find('=');
    if (esit == s.npos) throw std::invalid_argument("--ayar ad=deger biciminde olmali");
    const std::string ad = s.substr(0, esit);
    const double d = std::stod(s.substr(esit + 1));
    const std::map<std::string, int*> tamsayilar{
        {"pencere", &a.pencere}, {"ozellik", &a.ozellik}, {"en_az_eslesme", &a.en_az_eslesme}};
    const std::map<std::string, double*> kesirliler{
        {"oran", &a.oran}, {"ransac_piksel", &a.ransac_piksel}, {"arama_piksel", &a.arama_piksel},
        {"anahtar_metre", &a.anahtar_metre}, {"anahtar_derece", &a.anahtar_derece}, {"en_uzak", &a.en_uzak}};
    if (tamsayilar.count(ad)) *tamsayilar.at(ad) = int(d);
    else if (kesirliler.count(ad)) *kesirliler.at(ad) = d;
    else throw std::invalid_argument("bilinmeyen ayar: " + ad);
}

Secenekler argumanlari_oku(int argc, char** argv) {
    Secenekler c;
    for (int i = 1; i < argc; i++) {
        const std::string s = argv[i];
        const auto deger = [&] {
            if (i + 1 >= argc) throw std::invalid_argument(s + " icin deger yok");
            return std::string(argv[++i]);
        };
        if (s == "--cikti") c.cikti = deger();
        else if (s == "--kamera") c.kamera = deger();
        else if (s == "--tohum") c.ayar.tohum = std::stoi(deger());
        else if (s == "--ayar") ayar_degistir(c.ayar, deger());
        else if (s == "--surum") {
            const std::string ad = deger();
            if (ad != "kare" && ad != "anahtar" && ad != "pencere") throw std::invalid_argument("bilinmeyen surum: " + ad);
            c.ayar.her_kare_anahtar = ad == "kare";
            if (ad != "pencere") c.ayar.pencere = 1;
        }
        else if (s.rfind("--", 0) == 0 || !c.klasor.empty()) throw std::invalid_argument("taninmayan arguman: " + s);
        else c.klasor = s;
    }
    if (c.klasor.empty()) throw std::invalid_argument("dizi klasoru vermedin");
    if (c.ayar.pencere < 1) throw std::invalid_argument("pencere en az 1 olmali");
    return c;
}

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    try {
        const Secenekler c = argumanlari_oku(argc, argv);
        const std::vector<KareYolu> kareler = dizi_oku(c.klasor);
        if (kareler.empty()) throw std::runtime_error("eslesen renk ve derinlik karesi yok");
        Odometri odometri(kamera_sec(c.kamera.empty() ? kamera_adi_bul(c.klasor) : c.kamera), c.ayar);

        int kopan = 0;
        std::vector<double> sureler;
        for (const KareYolu& k : kareler) {
            const cv::Mat renk = resim_oku(k.renk, cv::IMREAD_COLOR), derinlik = resim_oku(k.derinlik, cv::IMREAD_UNCHANGED);
            if (derinlik.type() != CV_16U || derinlik.size() != renk.size())
                throw std::runtime_error("derinlik 16 bit ve renkle ayni boyutta olmali: " + k.derinlik.u8string());
            // diskten okuma sureye dahil degil
            const auto t = std::chrono::steady_clock::now();
            if (!odometri.isle(k.zaman, renk, derinlik)) kopan++;
            sureler.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
        }
        yol_yaz(c.cikti, odometri.yol());

        // ilk 30 kare isinma
        if (sureler.size() > 60) sureler.erase(sureler.begin(), sureler.begin() + 30);
        std::sort(sureler.begin(), sureler.end());
        std::printf("kare %zu  anahtar %zu  kopan %d  ortanca %.2f ms  %%95 %.2f ms\n", kareler.size(), odometri.anahtar_sayisi(),
                    kopan, sureler[sureler.size() / 2], sureler[sureler.size() * 95 / 100]);
        return 0;
    } catch (const std::invalid_argument& h) {
        std::cerr << "hata: " << h.what() << "\n" << KULLANIM;
    } catch (const std::exception& h) {
        std::cerr << "hata: " << h.what() << "\n";
    }
    return 2;
}
