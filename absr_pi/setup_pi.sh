#!/bin/bash
# ABSR - one-time setup on the Raspberry Pi.
#   bash setup_pi.sh            installs the packages
#   bash setup_pi.sh service    also makes the program start automatically at boot
set -e
cd "$(dirname "$0")"

echo "== Installing packages (about 2-5 minutes) =="
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-flask python3-serial \
                    i2c-tools v4l-utils
sudo apt install -y python3-smbus2 || sudo pip install --break-system-packages smbus2

echo "== Giving user '$USER' access to serial ports, I2C and the camera =="
sudo usermod -aG dialout,i2c,video "$USER"
sudo raspi-config nonint do_i2c 0 || true

mkdir -p logs
[ -f ~/absr/models/yolov8n.onnx ] || echo "!! Model missing: copy yolov8n.onnx to ~/absr/models/ (see README)"

if [ "$1" = "service" ]; then
  echo "== Installing the auto-start service =="
  sudo tee /etc/systemd/system/absr.service >/dev/null <<EOF
[Unit]
Description=ABSR rover
After=network.target

[Service]
User=$USER
WorkingDirectory=$PWD
ExecStart=/usr/bin/python3 $PWD/app.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable absr
  echo "Service installed. Start it now with: sudo systemctl start absr"
  echo "Watch its output with:                 journalctl -u absr -f"
fi

echo
echo "Done. LOG OUT AND BACK IN (or reboot) once so the new group rights apply."
echo "Then run:  cd $PWD && python3 app.py"
