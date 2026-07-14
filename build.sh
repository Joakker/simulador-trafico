#!/usr/bin/env bash

set -e

BUILD_DIR=build

if [ -d "$BUILD_DIR" ]; then
    echo "Removiendo el directorio de compilación..."
    rm -rf "$BUILD_DIR"
fi

# Paso 1: Crea el directorio build
mkdir "$BUILD_DIR"

# Paso 2: Configura el proyecto con CMake
echo "Configurando proyecto con CMake..."
cmake -S . -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release

# Paso 3: Compila el proyecto
echo "Compilando el proyecto..."
cmake --build "$BUILD_DIR" --config Release