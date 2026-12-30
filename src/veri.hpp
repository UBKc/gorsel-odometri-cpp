#pragma once

#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "optimizasyon.hpp"

struct KareYolu {
    double zaman;
    std::filesystem::path renk, derinlik;
};

Kamera kamera_sec(const std::string& ad);
std::string kamera_adi_bul(const std::filesystem::path& klasor);
std::vector<std::pair<double, std::string>> liste_oku(const std::filesystem::path& yol);
std::vector<KareYolu> dizi_oku(const std::filesystem::path& klasor);
cv::Mat resim_oku(const std::filesystem::path& yol, int bicim);
void yol_yaz(const std::filesystem::path& dosya, const std::vector<std::pair<double, Poz>>& yol);
