@echo off
chcp 65001 >nul
rem Kabul testlerini derler ve calistirir. gcc yoksa WinLibs (MinGW-w64) kurar.
rem Sonuc ayrica tests\son_test_sonucu.txt dosyasina yazilir.
cd /d "%~dp0.."
set "LOG=tests\son_test_sonucu.txt"

for /d %%D in ("%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders.WinLibs*") do set "PATH=%PATH%;%%D\mingw64\bin"
where gcc >nul 2>nul
if errorlevel 1 (
  echo gcc bulunamadi. WinLibs kuruluyor, bu birkac dakika surebilir...
  echo gcc bulunamadi, kurulum baslatildi > "%LOG%"
  winget install -e --id BrechtSanders.WinLibs.POSIX.UCRT --accept-source-agreements --accept-package-agreements
)
for /d %%D in ("%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders.WinLibs*") do set "PATH=%PATH%;%%D\mingw64\bin"
where gcc >nul 2>nul
if errorlevel 1 (
  echo gcc hala bulunamadi. Pencereyi kapatip bu dosyayi tekrar calistirin.
  echo gcc kurulduktan sonra da bulunamadi >> "%LOG%"
  pause
  exit /b 1
)

gcc --version | findstr /i "gcc" > "%LOG%"
gcc -O2 -Imain tests\test_kabul.c main\dsp.c -lm -o tests\test_kabul.exe 2>> "%LOG%"
if errorlevel 1 (
  echo Derleme basarisiz >> "%LOG%"
  type "%LOG%"
  pause
  exit /b 1
)
tests\test_kabul.exe >> "%LOG%"
type "%LOG%"
echo.
pause
