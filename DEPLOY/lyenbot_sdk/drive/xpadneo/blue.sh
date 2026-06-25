cd ~/xpadneo/

echo 123 | sudo -S  ./uninstall.sh
sleep 1
echo 123 | sudo -S  ./install.sh
sleep 1
echo 123 | sudo -S  rmmod btusb
echo 123 | sudo -S  rmmod bluetooth
echo 123 | sudo -S  modprobe btusb
echo 123 | sudo -S  modprobe bluetooth
echo 123 | sudo -S  systemctl restart bluetooth
echo 123 | sudo -S  hciconfig hci0 up

