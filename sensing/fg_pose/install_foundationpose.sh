#!/usr/bin/env bash
# Set up the 'foundationpose' conda env for FG pose tracking.
#
# Target: RTX 5060 Laptop (Blackwell, sm_120) -> needs CUDA 12.8+ and
# PyTorch built for cu128. The CUDA toolkit (nvcc + headers) comes from
# conda-forge, so no system-wide CUDA install or sudo is needed.
#
# Usage: bash install_foundationpose.sh
set -euo pipefail

FP_DIR="$(cd "$(dirname "$0")/../FoundationPose" && pwd)"
ENV=foundationpose

# conda's activate scripts (incl. cuda-nvcc's) reference unset variables
set +u
source ~/miniconda3/bin/activate

echo "=== [1/6] conda env ($ENV) + build tools + CUDA 12.8 toolkit"
if ! conda env list | grep -qE "^$ENV\s"; then
  conda create -y -n "$ENV" --override-channels -c conda-forge \
    python=3.11 pip cmake ninja eigen boost-cpp pybind11 cxx-compiler \
    "cuda-version=12.8" cuda-nvcc cuda-cudart-dev cuda-cccl cuda-nvrtc-dev \
    cuda-profiler-api libcublas-dev libcusparse-dev libcusolver-dev libcurand-dev
fi
conda activate "$ENV"
set -u

# CUDA 12.8 supports host compilers up to GCC 13; conda-forge's cxx-compiler
# is GCC 14, so build with the system GCC 13 instead.
export CC=/usr/bin/gcc CXX=/usr/bin/g++ CUDAHOSTCXX=/usr/bin/g++
export NVCC_CCBIN=/usr/bin/g++

export CUDA_HOME="$CONDA_PREFIX"
export PATH="$CUDA_HOME/bin:$PATH"
export CPATH="$CONDA_PREFIX/targets/x86_64-linux/include:${CPATH:-}"
export LIBRARY_PATH="$CONDA_PREFIX/targets/x86_64-linux/lib:$CONDA_PREFIX/lib:${LIBRARY_PATH:-}"
export TORCH_CUDA_ARCH_LIST="12.0"
export FORCE_CUDA=1
export MAX_JOBS=6   # 15 GB RAM: keep parallel nvcc jobs modest
nvcc --version | tail -1

echo "=== [2/6] PyTorch (cu128)"
python -c "import torch" 2>/dev/null || \
  python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
python -c "import torch; print('torch', torch.__version__, 'cuda', torch.version.cuda, 'gpu ok', torch.cuda.is_available())"

echo "=== [3/6] Python requirements + RealSense"
python -m pip install -r "$FP_DIR/requirements.txt" pyrealsense2 gdown

echo "=== [4/6] nvdiffrast"
python -c "import nvdiffrast.torch" 2>/dev/null || \
  python -m pip install --no-build-isolation "git+https://github.com/NVlabs/nvdiffrast.git"

echo "=== [5/6] PyTorch3D (slow compile)"
python -c "import pytorch3d.renderer" 2>/dev/null || \
  python -m pip install --no-build-isolation "git+https://github.com/facebookresearch/pytorch3d.git"

echo "=== [6/6] mycpp extension"
bash "$FP_DIR/build_all_conda.sh"

echo "=== DONE"
python -c "import torch, nvdiffrast.torch, pytorch3d, pyrealsense2; print('all imports ok')"
