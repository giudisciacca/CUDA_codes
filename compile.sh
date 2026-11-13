#!/bin/bash

if [ -z "$1" ]; then
    echo "Usage: ./compile.sh <source_file.cu>"
    exit 1
fi

SOURCE="$1"
OUTPUT="${SOURCE%.*}"

nvcc "$SOURCE" -o "$OUTPUT"

if [ $? -eq 0 ]; then
    echo "Compilation successful: $OUTPUT"
else
    echo "Compilation failed"
    exit 1
fi