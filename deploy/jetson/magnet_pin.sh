#!/usr/bin/env bash
# 電磁鐵的 Pin 31（PQ.06）開機時打開輸出（要 sudo，在 Jetson 上跑；install.sh 也會跑這支）。可以重複跑。
#
#   ssh -t orin workspace/orca/deploy/jetson/magnet_pin.sh
#
# JetPack 6 預設把這支腳的輸出級關著（pinmux 暫存器 0x58：tristate＋內部上拉）：程式要求 HIGH／LOW 都成功，
# 腳上的電壓卻不會變，電磁鐵控制不了。改成 0x40（關掉 tristate 和上拉，仍然是 GPIO）就好，2026-12-30 在 orin 上實測。
# 暫存器重開機會還原，所以做成開機服務 orca-magnet-pin.service，排在 Docker（ball_dropper）之前。
# 電磁鐵換腳的話，這裡的位址和 src/orca_actuators/config/ball_dropper.yaml 的 pin 要一起改。
#
# 檢查：sudo busybox devmem 0x2430070 要是 0x00000040
set -euo pipefail

if [[ ! -e /etc/nv_tegra_release ]]; then
  echo '這不是 Jetson（沒有 /etc/nv_tegra_release），不做' >&2
  exit 1
fi

sudo tee /etc/systemd/system/orca-magnet-pin.service > /dev/null << 'UNIT'
# 由 orca 的 deploy/jetson/magnet_pin.sh 產生：打開 Pin 31（PQ.06，放球的電磁鐵）的輸出
[Unit]
Description=Pin 31 pinmux（orca 電磁鐵）
Before=docker.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/busybox devmem 0x2430070 32 0x40

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable orca-magnet-pin.service
sudo systemctl restart orca-magnet-pin.service

value=$(sudo busybox devmem 0x2430070)
if [[ $value != 0x00000040 ]]; then
  echo "Pin 31 的暫存器是 ${value}，應該是 0x00000040：電磁鐵會控制不了" >&2
  exit 1
fi
echo 'Pin 31（電磁鐵）的輸出：開了，開機會自動設定'
