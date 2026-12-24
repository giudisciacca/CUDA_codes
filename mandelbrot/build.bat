@echo off
rem Uso: build.bat [target]    (default: mandelbrot_cpu)
rem Compila in Release ed esegue il programma.
setlocal
cd /d "%~dp0"

set "TARGET=%~1"
if "%TARGET%"=="" set "TARGET=mandelbrot_cpu"

rem Configura solo la prima volta
if not exist "build\Mandelbrot.sln" (
    cmake -S . -B build -G "Visual Studio 17 2022" || exit /b 1
)

cmake --build build --config Release --target %TARGET% || exit /b 1

echo.
"build\Release\%TARGET%.exe"
