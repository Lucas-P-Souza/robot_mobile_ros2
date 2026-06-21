#!/bin/bash

# Carrega as variáveis do .env
export $(cat .env | grep -v '^#' | xargs)

echo "Conectando no robô em $RPI_IP..."

# Entra via SSH e executa os comandos na placa de uma vez só
sshpass -p "$RPI_PASS" ssh -o StrictHostKeyChecking=no rpi@$RPI_IP