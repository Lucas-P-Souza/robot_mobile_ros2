#!/bin/bash

# Puxa o IP e a senha do .env
export $(cat .env | grep -v '^#' | xargs)

echo "🚀 Mandando o rpi_ws pra placa ($RPI_IP)..."

# Sincroniza só o que mudou e ignora as pastas de compilação do PC
sshpass -p "$RPI_PASS" rsync -avz \
    --exclude='build/' \
    --exclude='install/' \
    --exclude='log/' \
    -e "ssh -o StrictHostKeyChecking=no" \
    ./rpi_ws/ rpi@$RPI_IP:/home/rpi/rpi_ws/

echo "Código atualizado!"