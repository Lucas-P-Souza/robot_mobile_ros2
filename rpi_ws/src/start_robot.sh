#!/bin/bash

# 1. Entra na raiz do workspace do robô
cd ~/rpi_ws/

echo "🤖 Dando a partida no sistema..."

# 2. Carrega o ambiente do ROS 2 e o seu código
source /opt/ros/humble/setup.bash
source install/setup.bash

# (Se o micro-ros estiver compilado em outra pasta, descomente a linha abaixo)
# source ~/microros_ws/install/setup.bash

# 3. Derruba qualquer processo que esteja travando a câmera (pra não dar pau no OpenCV)
echo "🧹 Liberando a câmera (/dev/video0)..."
fuser -k /dev/video0 2>/dev/null

# 4. Inicia a ponte com a STM32 (Micro-ROS Agent) via USB
echo "📡 Subindo o Micro-ROS Agent..."
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 &
PID_AGENT=$!

# 5. Inicia o Cérebro (Multiplexador)
echo "➡️ Subindo o Multiplexador..."
ros2 run robot_multiplexer multiplexer_node &
PID_MUX=$!

# 6. Inicia a Visão (Câmera)
echo "➡️ Subindo a Câmera..."
ros2 run cpp_send_camera send_camera &
PID_CAM=$!

echo "✅ Tudo rodando liso! Manda um [Ctrl+C] pra abortar a missão."

# 7. Se apertar Ctrl+C, mata os três processos de uma vez sem deixar lixo rodando
trap "echo -e '\n🛑 Desligando o bagulho...'; kill -9 $PID_AGENT $PID_MUX $PID_CAM; exit" INT

wait