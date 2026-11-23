#!/bin/bash
set -e

GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}===================================================================${NC}"
echo -e "${BLUE}  Autonomous Warehouse AGV MVP - Phase 1 Verification Suite        ${NC}"
echo -e "${BLUE}===================================================================${NC}"

FAILURES=0

# Check 1: WSLg Display & Socket
echo -n "[Check 1/6] Verifying WSLg Display Socket (/tmp/.X11-unix/X0)... "
if [ -S /tmp/.X11-unix/X0 ]; then
    echo -e "${GREEN}PASSED${NC}"
else
    echo -e "${RED}FAILED (Socket /tmp/.X11-unix/X0 not found)${NC}"
    FAILURES=$((FAILURES + 1))
fi

# Check 2: NVIDIA Driver Passthrough
echo -n "[Check 2/6] Verifying NVIDIA GPU Passthrough (/dev/dxg & nvidia-smi)... "
if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    GPU_NAME=$(nvidia-smi --query-gpu=name --format=csv,noheader | head -n1)
    echo -e "${GREEN}PASSED (${GPU_NAME})${NC}"
else
    echo -e "${RED}FAILED (nvidia-smi unavailable or no GPU detected)${NC}"
    FAILURES=$((FAILURES + 1))
fi

# Check 3: Docker Engine & Daemon
echo -n "[Check 3/6] Verifying Docker Daemon Connection... "
if docker info >/dev/null 2>&1; then
    DOCKER_VER=$(docker version --format '{{.Server.Version}}')
    echo -e "${GREEN}PASSED (Docker ${DOCKER_VER})${NC}"
else
    echo -e "${RED}FAILED (Docker daemon not accessible)${NC}"
    FAILURES=$((FAILURES + 1))
fi

# Check 4: Docker GPU Support
echo -n "[Check 4/6] Verifying Docker NVIDIA GPU Container Runtime... "
if docker run --rm --gpus all ubuntu:22.04 nvidia-smi >/dev/null 2>&1; then
    echo -e "${GREEN}PASSED${NC}"
else
    echo -e "${RED}FAILED (Docker cannot run containers with --gpus all)${NC}"
    FAILURES=$((FAILURES + 1))
fi

# Check 5: Workspace Structure
echo -n "[Check 5/6] Verifying ROS 2 Workspace Package Layout... "
EXPECTED_PKGS=("agv_description" "agv_sim" "agv_navigation" "agv_perception" "agv_docking" "agv_bringup")
ALL_FOUND=true
for pkg in "${EXPECTED_PKGS[@]}"; do
    if [ ! -f "/mnt/d/AGV/agv_ws/src/${pkg}/package.xml" ]; then
        ALL_FOUND=false
        break
    fi
done

if [ "$ALL_FOUND" = true ]; then
    echo -e "${GREEN}PASSED (All 6 core packages initialized)${NC}"
else
    echo -e "${RED}FAILED (One or more package.xml manifests missing)${NC}"
    FAILURES=$((FAILURES + 1))
fi

# Check 6: Docker Compose Build & Config Syntax
echo -n "[Check 6/6] Validating docker-compose.yml configuration... "
if docker compose -f /mnt/d/AGV/docker/docker-compose.yml config >/dev/null 2>&1; then
    echo -e "${GREEN}PASSED${NC}"
else
    echo -e "${RED}FAILED (docker-compose.yml syntax or structure error)${NC}"
    FAILURES=$((FAILURES + 1))
fi

echo -e "${BLUE}===================================================================${NC}"
if [ $FAILURES -eq 0 ]; then
    echo -e "${GREEN}ALL PHASE 1 PRE-FLIGHT VERIFICATIONS PASSED SUCCESSFULLY!${NC}"
    echo -e "${YELLOW}Next Step: Build the container image via: docker compose -f /mnt/d/AGV/docker/docker-compose.yml build${NC}"
    exit 0
else
    echo -e "${RED}${FAILURES} CHECK(S) FAILED. Inspect the issues above before proceeding.${NC}"
    exit 1
fi

