#!/usr/bin/env bash
# Step 4: Docker GPU & WSLg vs Xvfb Camera Rendering Benchmark
set -e

OUT="/home/agv/AGV/reports/evidence/gpu_benchmark.txt"
mkdir -p /home/agv/AGV/reports/evidence

echo "# Step 4: Docker GPU Configuration & WSLg vs Xvfb Rendering Benchmark" > "$OUT"
echo "Date: $(date '+%Y-%m-%d %H:%M:%S')" >> "$OUT"
echo "" >> "$OUT"

echo "## 1. NVIDIA GPU Detection (nvidia-smi)" >> "$OUT"
echo '```' >> "$OUT"
nvidia-smi >> "$OUT" 2>&1 || echo "nvidia-smi failed" >> "$OUT"
echo '```' >> "$OUT"
echo "" >> "$OUT"

echo "## 2. OpenGL Renderer under WSLg Display (DISPLAY=:0)" >> "$OUT"
echo '```' >> "$OUT"
DISPLAY=:0 glxinfo -B >> "$OUT" 2>&1 || echo "glxinfo DISPLAY=:0 failed" >> "$OUT"
echo '```' >> "$OUT"
echo "" >> "$OUT"

echo "## 3. OpenGL Renderer under Xvfb Virtual Display (xvfb-run)" >> "$OUT"
echo '```' >> "$OUT"
xvfb-run -a glxinfo -B >> "$OUT" 2>&1 || echo "glxinfo xvfb failed" >> "$OUT"
echo '```' >> "$OUT"
echo "" >> "$OUT"

echo "GPU and glxinfo checks recorded to $OUT"
