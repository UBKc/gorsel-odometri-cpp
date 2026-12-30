cmake_minimum_required(VERSION 3.24)
project(odometri LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# eigen sadece baslik dosyalarindan olusuyor, surumu ve ozeti sabit olarak indiriyorum.
# SOURCE_SUBDIR olmayan bir klasoru gosteriyor, boylece eigen'in kendi testleri derlenmiyor
include(FetchContent)
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
  URL_HASH SHA256=e9c326dc8c05cd1e044c71f30f1b2e34a6161a3b6ecf445d56b53ff1669e3dec
  SOURCE_SUBDIR yok)
FetchContent_MakeAvailable(eigen)

find_package(OpenCV 5 REQUIRED COMPONENTS core imgproc imgcodecs features geometry)

if(MSVC)
  add_compile_options(/W4 /utf-8)
else()
  add_compile_options(-Wall -Wextra)
endif()

add_library(ortak STATIC src/veri.cpp src/takip.cpp src/optimizasyon.cpp)
target_include_directories(ortak PUBLIC src)
# SYSTEM: kutuphanelerin kendi uyarilari benimkilere karismasin
target_include_directories(ortak SYSTEM PUBLIC ${eigen_SOURCE_DIR})
target_link_libraries(ortak PUBLIC ${OpenCV_LIBS})

add_executable(odometri src/ana.cpp)
add_executable(testler test/testler.cpp)

foreach(hedef odometri testler)
  target_link_libraries(${hedef} PRIVATE ortak)
  if(WIN32)
    # dll'ler exe'nin yaninda olmazsa program acilmiyor
    add_custom_command(TARGET ${hedef} POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_RUNTIME_DLLS:${hedef}> $<TARGET_FILE_DIR:${hedef}>
      COMMAND_EXPAND_LISTS)
  endif()
endforeach()

enable_testing()
add_test(NAME birim COMMAND testler)
