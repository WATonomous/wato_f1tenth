# Built locally with `./watod build-base` until prebuilt images are published.
# The base is picked by architecture and GPU (`GPU` from watod: nvidia or none):
#   amd64 + nvidia -> CUDA 12.9 + TensorRT   amd64 + none -> CPU only
#   arm64 + nvidia -> Jetson CUDA + TensorRT  arm64 + none -> CPU only
ARG GPU=nvidia
ARG BASE_IMAGE_CPU=ghcr.io/watonomous/wato_f1tenth/base:jazzy-ubuntu24.04
ARG BASE_IMAGE_AMD64_NVIDIA=ghcr.io/watonomous/wato_f1tenth/base:cuda12.9-trt-jazzy-ubuntu24.04
ARG BASE_IMAGE_ARM64_NVIDIA=ghcr.io/watonomous/wato_f1tenth/base:jetson-cuda12.8-trt-jazzy-ubuntu24.04

FROM ${BASE_IMAGE_AMD64_NVIDIA} AS base_amd64_nvidia
FROM ${BASE_IMAGE_ARM64_NVIDIA} AS base_arm64_nvidia
FROM ${BASE_IMAGE_CPU} AS base_amd64_none
FROM ${BASE_IMAGE_CPU} AS base_arm64_none

################################ Source ################################
# NOTE: You should add in the source stage in the following order:
#   - clone git repositories -> copy source code
# This will make your builds significantly faster
FROM base_${TARGETARCH}_${GPU} AS source

WORKDIR ${AMENT_WS}/src

# Clone external repositories here, e.g. WATonomous/deep_ros for ONNX/TensorRT inference:
# RUN git clone https://github.com/WATonomous/deep_ros.git deep_ros

# Copy in source code
COPY src/perception perception
COPY src/infrastructure/wato_lifecycle_manager wato_lifecycle_manager
COPY src/wato_test wato_test

################################# Dependencies ################################
# NOTE: You should be relying on ROSDEP as much as possible
# Use this stage as a last resort
FROM base_${TARGETARCH}_${GPU} AS dependencies
ARG TARGETARCH
ARG GPU

# Use bash with pipefail so piped RUN commands (e.g. curl | gpg) fail loudly.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# cuVSLAM (NVIDIA stereo visual SLAM, github.com/nvidia-isaac/cuVSLAM) as the Python package
# `cuvslam`, for cuvslam_bridge. Not a ROS package, so not rosdep. Needs CUDA: GPU=none skips it.
#   - amd64: NVIDIA's cu12 / Python 3.12 wheel.
#   - arm64 (Orin): NVIDIA only ships a Python 3.10 wheel for Orin (JetPack 6, Ubuntu 22.04), so
#     the Python binding is compiled here for our Python 3.12 against NVIDIA's prebuilt Orin library
#     (libcuvslam.so, CUDA 12.6, glibc <= 2.34; it needs only cudart, cuBLAS, cuSOLVER and cuSPARSE
#     12, which the Jetson base has). The headers come from the same release's source, and pip
#     copies libcuvslam.so next to the binding, so the SDK and source are deleted afterwards.
ARG CUVSLAM_VERSION=17.0.1
ARG CUVSLAM_RELEASE_URL=https://github.com/nvidia-isaac/cuVSLAM/releases/download/v${CUVSLAM_VERSION}
# hadolint ignore=DL3003
RUN if [ "${GPU}" != "nvidia" ]; then \
      echo "GPU=${GPU}: skipping cuVSLAM (needs CUDA)"; \
    elif [ "${TARGETARCH}" = "amd64" ]; then \
      pip3 install --no-cache-dir \
        "${CUVSLAM_RELEASE_URL}/cuvslam-${CUVSLAM_VERSION}%2Bcu12-cp312-abi3-manylinux_2_39_x86_64.whl"; \
    else \
      apt-get update && apt-get install -y --no-install-recommends python3-dev && \
      rm -rf /var/lib/apt/lists/* && \
      mkdir -p /tmp/cuvslam/sdk && cd /tmp/cuvslam && \
      wget -q -O sdk.tar.gz \
        "${CUVSLAM_RELEASE_URL}/cuvslam-cpp-${CUVSLAM_VERSION}-orin-cuda12.6.3-ubuntu22.04.tar.gz" && \
      tar -xzf sdk.tar.gz -C sdk && \
      wget -q -O src.tar.gz \
        "https://github.com/nvidia-isaac/cuVSLAM/archive/refs/tags/v${CUVSLAM_VERSION}.tar.gz" && \
      mkdir src && tar -xzf src.tar.gz -C src --strip-components=1 && \
      CUVSLAM_BUILD_DIR=/tmp/cuvslam/sdk pip3 install --no-cache-dir ./src/python && \
      cd / && rm -rf /tmp/cuvslam; \
    fi && \
    if [ "${GPU}" = "nvidia" ]; then \
      python3 -c "import cuvslam; print('cuvslam', cuvslam.get_version())"; \
    fi
