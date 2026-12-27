FROM mcr.microsoft.com/devcontainers/cpp:ubuntu-24.04

# The base image already has gcc, clang, cmake, gdb, git and a non-root "vscode" user
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3 python3-dev python3-venv python3-pip \
        ninja-build clang-format clang-tidy valgrind \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 blocks system-wide pip installs, so use a virtual environment
RUN python3 -m venv /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir pytest ruff debugpy \
    && chown -R vscode:vscode /opt/venv

RUN chmod +x build.sh

ENV PATH="/opt/venv/bin:${PATH}"
