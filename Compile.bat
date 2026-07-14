@echo off
rem Paso 1: Crea el directorio build
if not exist build mkdir build
cd build

rem Paso 2: Configura el proyecto con CMake
echo Configurando el proyecto con CMake...
cmake ..

rem Paso 3: Construye el proyecto
echo Compilando el proyecto...
cmake --build . --config Release

rem Paso 4: Regresa al directorio raíz
cd ..
echo Compilacion completada.
pause