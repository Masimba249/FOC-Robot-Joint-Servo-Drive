# Reproducible build environment: Arm GNU toolchain + CMake + Ninja + Python.
#   docker build -t foc-servo-build docker
#   docker run --rm -v "$PWD":/src -w /src foc-servo-build \
#       sh -c "cmake -B build-arm -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake && cmake --build build-arm"
FROM ubuntu:24.04

ARG ARM_GNU_VERSION=13.3.rel1
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl xz-utils git cmake ninja-build make \
        python3 python3-pip python3-venv gcc libc6-dev cppcheck \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL "https://developer.arm.com/-/media/Files/downloads/gnu/${ARM_GNU_VERSION}/binrel/arm-gnu-toolchain-${ARM_GNU_VERSION}-x86_64-arm-none-eabi.tar.xz" \
        | tar -xJ -C /opt \
    && ln -s /opt/arm-gnu-toolchain-${ARM_GNU_VERSION}-x86_64-arm-none-eabi /opt/arm-gnu

ENV PATH="/opt/arm-gnu/bin:${PATH}"

RUN git config --system --add safe.directory '*'
