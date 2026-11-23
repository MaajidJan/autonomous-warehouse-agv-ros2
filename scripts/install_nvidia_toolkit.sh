#!/bin/bash
set -e

echo "[AGV SETUP] Installing NVIDIA Container Toolkit for WSL2..."

# 1. Download and install NVIDIA signing key
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | gpg --dearmor --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg

# 2. Add NVIDIA stable repository
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
  sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
  tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

# 3. Update apt and install
apt-get update
apt-get install -y nvidia-container-toolkit

# 4. Configure Docker daemon to recognize nvidia runtime
nvidia-ctk runtime configure --runtime=docker

# 5. Restart Docker service via systemd
systemctl restart docker

echo "[AGV SETUP] NVIDIA Container Toolkit configured and Docker restarted successfully!"

