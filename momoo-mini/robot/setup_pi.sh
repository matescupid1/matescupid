#!/bin/bash
# Momoo Mini - Raspberry Pi Zero 2 W setup (Raspberry Pi OS Lite 64-bit, Bookworm).
# Copy the robot/ folder to the Pi (e.g. /home/pi/robot), then:  bash setup_pi.sh
set -e
cd "$(dirname "$0")"

echo "== system packages"
sudo apt-get update
sudo apt-get install -y python3-venv python3-dev python3-numpy python3-pil mpg123 \
     libportaudio2 libopenblas0 i2c-tools git

echo "== enable I2C (IMU), SPI (screen), I2S audio (mic + amp)"
sudo raspi-config nonint do_i2c 0
sudo raspi-config nonint do_spi 0
CFG=/boot/firmware/config.txt
grep -q "googlevoicehat-soundcard" $CFG || echo "dtoverlay=googlevoicehat-soundcard" | sudo tee -a $CFG
grep -q "^dtparam=i2s=on" $CFG || echo "dtparam=i2s=on" | sudo tee -a $CFG

echo "== python environment"
python3 -m venv --system-site-packages ~/momoo-venv
~/momoo-venv/bin/pip install --upgrade pip
~/momoo-venv/bin/pip install pyserial requests onnxruntime sounddevice luma.lcd \
     adafruit-blinka adafruit-circuitpython-bno08x

echo "== start at boot"
sudo tee /etc/systemd/system/momoo-mini.service >/dev/null <<EOF
[Unit]
Description=Momoo Mini
After=network-online.target sound.target
Wants=network-online.target

[Service]
User=$USER
WorkingDirectory=$(pwd)
ExecStart=$HOME/momoo-venv/bin/python main.py
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable momoo-mini

echo
echo "Done. Next: edit config.py (HUB_URL), reboot, then run calibrate.py (see its top)."
echo "After calibration:  sudo systemctl start momoo-mini   (logs: journalctl -u momoo-mini -f)"
