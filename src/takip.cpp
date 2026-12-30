#include "takip.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/features.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/imgproc.hpp>

constexpr int EN_AZ_NOKTA = 15;       // bundan az tutarli eslesmeyle bulunan konuma guvenmiyorum
constexpr int KOPUK_SINIRI = 10;      // bu kadar kare ust uste kaybolursa haritayi bastan kuruyorum
constexpr int TANIM_ESIGI = 50;       // 256 bitlik tanimlayicida en fazla farkli bit
constexpr int FAST_ESIGI = 7;         // varsayilan 20, bulanik karede kose az kaliyordu

static cv::Matx33d kamera_matrisi(const Kamera& k) { return {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1}; }

// orb koselerini buluyor, mercek bozulmasini gideriyor, derinligi ekliyor
Kare Odometri::kare_hazirla(const cv::Mat& renk, const cv::Mat& derinlik) const {
    Kare kare;
    cv::Mat gri;
    cv::cvtColor(renk, gri, cv::COLOR_BGR2GRAY);
    std::vector<cv::KeyPoint> koseler;
    cv::ORB::create(ayar.ozellik, 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, FAST_ESIGI)
        ->detectAndCompute(gri, cv::noArray(), koseler, kare.tanim);
    if (koseler.empty()) return kare;

    std::vector<cv::Point2f> ham, duz;
    cv::KeyPoint::convert(koseler, ham);
    const cv::Matx33d K = kamera_matrisi(kamera);
    cv::undistortPoints(ham, duz, K, kamera.bozulma, cv::noArray(), K);

    for (size_t i = 0; i < koseler.size(); i++) {
        // derinlik resmi renge hizali, bozulmasi giderilmemis pikselden okuyorum
        const double z = derinlik.at<ushort>(cvRound(ham[i].y), cvRound(ham[i].x)) / 5000.0;
        kare.olcum.emplace_back(duz[i].x, duz[i].y, z > 0 && z < ayar.en_uzak ? BF / z : 0);
        // kucultulmus resimde bulunan kosenin yeri daha belirsiz
        kare.agirlik.push_back(1 / std::pow(1.2, 2 * koseler[i].octave));
    }
    kare.nokta.assign(koseler.size(), -1);
    return kare;
}

// eski karede gorunen harita noktalarini tanimlayicilarina gore bu karede ariyorum
std::vector<Gozlem> Odometri::kareyle_esle(const Kare& kare, const Kare& eski) const {
    std::vector<Gozlem> gozlemler;
    if (kare.tanim.rows < 2 || eski.tanim.empty()) return gozlemler;
    std::vector<std::vector<cv::DMatch>> adaylar;
    cv::BFMatcher(cv::NORM_HAMMING).knnMatch(eski.tanim, kare.tanim, adaylar, 2);
    std::vector<bool> dolu(kare.olcum.size(), false);
    for (const auto& a : adaylar) {
        const int nokta = eski.nokta[a[0].queryIdx], kose = a[0].trainIdx;
        if (!harita.count(nokta) || dolu[kose] || a[0].distance > ayar.oran * a[1].distance) continue;
        dolu[kose] = true;
        gozlemler.push_back({kose, nokta, kare.olcum[kose], kare.agirlik[kose]});
    }
    return gozlemler;
}

// konum kabaca bilinince butun harita noktalarini resme izdusurup yakinindaki koselerle esliyorum
void Odometri::haritayla_esle(const Kare& kare, std::vector<Gozlem>& gozlemler) const {
    std::vector<bool> dolu(kare.olcum.size(), false);
    std::vector<int> eslesen;
    for (const Gozlem& g : gozlemler) {
        dolu[g.kare] = true;
        eslesen.push_back(g.nokta);
    }
    std::sort(eslesen.begin(), eslesen.end());
    // her nokta icin butun koselere bakmak yavasti, koseleri yaricap yuksekliginde seritlere ayiriyorum
    const double r = ayar.arama_piksel;
    std::map<int, std::vector<int>> seritler;
    for (size_t i = 0; i < kare.olcum.size(); i++) seritler[int(std::floor(kare.olcum[i].y() / r))].push_back(int(i));
    for (const auto& [no, nokta] : harita) {
        const Eigen::Vector3d p = kare.poz * nokta.yer;
        if (p.z() < 0.05 || std::binary_search(eslesen.begin(), eslesen.end(), no)) continue;
        const Eigen::Vector2d piksel = izdusum(kamera, p).head<2>();
        const int serit = int(std::floor(piksel.y() / r));
        int en_iyi = TANIM_ESIGI, kose = -1;
        for (int s = serit - 1; s <= serit + 1; s++) {
            const auto adaylar = seritler.find(s);
            if (adaylar == seritler.end()) continue;
            for (int i : adaylar->second) {
                if (dolu[i] || (kare.olcum[i].head<2>() - piksel).squaredNorm() > r * r) continue;
                const int fark = int(cv::norm(nokta.tanim, kare.tanim.row(i), cv::NORM_HAMMING));
                if (fark < en_iyi) en_iyi = fark, kose = i;
            }
        }
        if (kose < 0) continue;
        dolu[kose] = true;
        gozlemler.push_back({kose, no, kare.olcum[kose], kare.agirlik[kose]});
    }
}

bool Odometri::konum_bul(Kare& kare, const Kare& eski) const {
    std::vector<Gozlem> gozlemler = kareyle_esle(kare, eski);
    if (int(gozlemler.size()) < EN_AZ_NOKTA) return false;

    // ransac yanlis eslesmelere ragmen ilk konumu veriyor
    std::vector<cv::Point3d> uzay;
    std::vector<cv::Point2d> piksel;
    for (const Gozlem& g : gozlemler) {
        const Eigen::Vector3d& p = harita.at(g.nokta).yer;
        uzay.emplace_back(p.x(), p.y(), p.z());
        piksel.emplace_back(g.olcum.x(), g.olcum.y());
    }
    cv::Mat K(kamera_matrisi(kamera));
    cv::UsacParams ransac;
    ransac.randomGeneratorState = ayar.tohum;
    ransac.threshold = ayar.ransac_piksel;
    ransac.maxIterations = 500;
    cv::Mat donme, oteleme;
    std::vector<int> tutarli;
    if (!cv::solvePnPRansac(uzay, piksel, K, cv::noArray(), donme, oteleme, tutarli, ransac)) return false;
    if (int(tutarli.size()) < EN_AZ_NOKTA) return false;
    donme.convertTo(donme, CV_64F), oteleme.convertTo(oteleme, CV_64F);
    kare.poz.R = so3_us(Eigen::Vector3d(donme.ptr<double>()));
    kare.poz.t = Eigen::Vector3d(oteleme.ptr<double>());

    // gauss-newton, haritayla yeniden esleme, tekrar gauss-newton. ransac'in sectiklerini degil butun
    // eslesmeleri veriyorum, secim tohuma gore degisip sonucu oynatiyordu, yanlislari huber zaten bastiriyor
    for (int tur = 0; tur < 2; tur++) {
        if (tur == 1) haritayla_esle(kare, gozlemler);
        std::vector<Eigen::Vector3d> yerler;
        std::vector<Gozlem> sirali = gozlemler;
        for (size_t i = 0; i < sirali.size(); i++) {
            yerler.push_back(harita.at(gozlemler[i].nokta).yer);
            sirali[i].nokta = int(i);
        }
        const std::vector<bool> uyuyor = konum_iyilestir(kamera, kare.poz, yerler, sirali);
        std::vector<Gozlem> kalan;
        for (size_t i = 0; i < gozlemler.size(); i++)
            if (uyuyor[i]) kalan.push_back(gozlemler[i]);
        gozlemler = kalan;
        if (int(gozlemler.size()) < EN_AZ_NOKTA) return false;
    }
    for (const Gozlem& g : gozlemler) kare.nokta[g.kare] = g.nokta;
    return true;
}

bool Odometri::anahtar_gerekli(const Kare& kare) const {
    if (ayar.her_kare_anahtar) return true;
    const Vektor6 hareket = se3_log(kare.poz * pencere.back().poz.ters());
    const auto eslesen = std::count_if(kare.nokta.begin(), kare.nokta.end(), [](int n) { return n >= 0; });
    return hareket.head<3>().norm() > ayar.anahtar_metre || eslesen < ayar.en_az_eslesme ||
           hareket.tail<3>().norm() * 180 / CV_PI > ayar.anahtar_derece;
}

void Odometri::anahtar_kare_ekle(Kare kare) {
    // pencere 1 ise harita sadece bu karenin kendi noktalarindan olusuyor
    if (ayar.pencere == 1) std::fill(kare.nokta.begin(), kare.nokta.end(), -1);
    const Poz ters = kare.poz.ters();
    for (size_t i = 0; i < kare.olcum.size(); i++) {
        const Eigen::Vector3d& o = kare.olcum[i];
        const cv::Mat tanim = kare.tanim.row(int(i));
        if (kare.nokta[i] >= 0) {
            harita[kare.nokta[i]].tanim = tanim;  // son gorunusu daha benzer olur
        } else if (o.z() > 0) {
            const double z = BF / o.z();
            const Eigen::Vector3d p((o.x() - kamera.cx) / kamera.fx * z, (o.y() - kamera.cy) / kamera.fy * z, z);
            harita[siradaki_nokta] = {ters * p, tanim};
            kare.nokta[i] = siradaki_nokta++;
        }
    }
    kare.no = int(anahtar_pozlar.size());
    anahtar_pozlar.push_back(kare.poz);
    pencere.push_back(kare);
    if (int(pencere.size()) > ayar.pencere) pencere.erase(pencere.begin());
    if (ayar.pencere > 1) pencereyi_duzelt();

    // artik hicbir anahtar karenin gormedigi noktalari atiyorum
    std::map<int, HaritaNoktasi> kalan;
    for (const Kare& k : pencere)
        for (int n : k.nokta)
            if (n >= 0) kalan[n] = harita[n];
    harita = std::move(kalan);
}

void Odometri::pencereyi_duzelt() {
    std::map<int, std::vector<std::pair<int, int>>> gorenler;  // nokta -> (kare, kose)
    for (size_t k = 0; k < pencere.size(); k++)
        for (size_t i = 0; i < pencere[k].nokta.size(); i++)
            if (pencere[k].nokta[i] >= 0) gorenler[pencere[k].nokta[i]].emplace_back(int(k), int(i));

    std::vector<Poz> pozlar;
    for (const Kare& k : pencere) pozlar.push_back(k.poz);
    std::vector<Eigen::Vector3d> noktalar;
    std::vector<int> numaralar;
    std::vector<Gozlem> gozlemler;
    std::vector<int*> yerleri;
    for (const auto& [no, liste] : gorenler) {
        if (liste.size() < 2) continue;  // tek kareden gorunen nokta konuma bilgi katmiyor
        for (const auto& [k, i] : liste) {
            gozlemler.push_back({k, int(noktalar.size()), pencere[k].olcum[i], pencere[k].agirlik[i]});
            yerleri.push_back(&pencere[k].nokta[i]);
        }
        noktalar.push_back(harita[no].yer);
        numaralar.push_back(no);
    }
    if (gozlemler.empty()) return;
    demet_ayari(kamera, pozlar, noktalar, gozlemler, 10);

    // tek kareden gorunen noktalar da kareleriyle birlikte kaysin
    for (const auto& [no, liste] : gorenler)
        if (liste.size() == 1) {
            const int k = liste[0].first;
            harita[no].yer = pozlar[k].ters() * (pencere[k].poz * harita[no].yer);
        }
    for (size_t n = 0; n < noktalar.size(); n++) harita[numaralar[n]].yer = noktalar[n];
    for (size_t k = 0; k < pencere.size(); k++) pencere[k].poz = anahtar_pozlar[pencere[k].no] = pozlar[k];
    // duzeltmeden sonra hala tutmayan eslesmeyi koparmak yanlis noktanin kalmasini onluyor
    for (size_t j = 0; j < gozlemler.size(); j++)
        if (ki_kare(kamera, pozlar[gozlemler[j].kare], noktalar[gozlemler[j].nokta], gozlemler[j]) > KI_KARE) *yerleri[j] = -1;
}

bool Odometri::isle(double zaman, const cv::Mat& renk, const cv::Mat& derinlik) {
    Kare kare = kare_hazirla(renk, derinlik);
    // once bir onceki kareyle esliyorum, bulaniklik benzer oldugu icin daha cok eslesme cikiyor
    const bool bulundu = pencere.empty() || konum_bul(kare, onceki) || konum_bul(kare, pencere.back());
    // kopan karede kamera yerinde duruyor sayiyorum
    if (!bulundu) kare.poz = kayitlar.back().goreli * anahtar_pozlar[kayitlar.back().anahtar];
    ust_uste_kopan = bulundu ? 0 : ust_uste_kopan + 1;
    if (ust_uste_kopan == KOPUK_SINIRI) {
        pencere.clear();
        harita.clear();
    }
    if (pencere.empty() || (bulundu && anahtar_gerekli(kare))) {
        anahtar_kare_ekle(kare);
        kare = pencere.back();  // duzeltilmis konum ve yeni nokta numaralariyla
        ust_uste_kopan = 0;
    }
    if (ust_uste_kopan == 0) onceki = kare;
    // konumu anahtar kareye gore sakliyorum, anahtar kare sonradan duzelince bu da duzeliyor
    kayitlar.push_back({zaman, pencere.back().no, kare.poz * pencere.back().poz.ters()});
    return bulundu;
}

std::vector<std::pair<double, Poz>> Odometri::yol() const {
    std::vector<std::pair<double, Poz>> sonuc;
    for (const Kayit& k : kayitlar) sonuc.emplace_back(k.zaman, k.goreli * anahtar_pozlar[k.anahtar]);
    return sonuc;
}
