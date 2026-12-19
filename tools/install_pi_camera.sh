#!/usr/bin/env bash
# 파이 카메라(Module 3)용 libcamera를 ~/opt/libcamera-rpi에 빌드한다 (2026-12-19). 시스템 폴더는 건드리지 않는다.
#   왜 직접: 우분투 24.04의 0.2.0에는 파이 5 처리기가 없고, ROS의 0.8.0은 커널 6.8 raspi와 장치 이름이 다르다(tools/pi_camera.py 머리말).
#   확인: python3 tools/pi_camera.py --list
set -euo pipefail
TAG="${1:-v0.8.0+rpt20261104}"
sudo apt-get install -y --no-install-recommends meson ninja-build python3-ply python3-jinja2 python3-yaml pybind11-dev libssl-dev libudev-dev libyaml-dev nlohmann-json3-dev
mkdir -p ~/src; cd ~/src
[ -d libcamera-rpi ] || git clone --filter=blob:none https://github.com/raspberrypi/libcamera libcamera-rpi
cd libcamera-rpi; git checkout -q "$TAG"
[ -d build ] || meson setup build --buildtype=release --prefix="$HOME/opt/libcamera-rpi" --libdir=lib -Dpipelines=rpi/pisp,virtual -Dipas=rpi/pisp \
    -Dpycamera=enabled -Dv4l2=disabled -Dgstreamer=disabled -Dtest=false -Dlc-compliance=disabled -Dcam=disabled -Dqcam=disabled -Ddocumentation=disabled
nice -n 15 ninja -C build -j3
ninja -C build install
