#Store .service files as /etc/systemd/system/socat-tcp.service and /etc/systemd/system/socat-pty.service

#Enable the services:
sudo systemctl daemon-reload
sudo systemctl enable --now socat-pty.service socat-tcp.service

#Confirm the services started correctly, and virtual serial devices were created:
sudo systemctl status socat-pty.service socat-tcp.service
ls -la /dev/ttyV0 /dev/ttyV1

#Check open connections:
sudo ss -tnp | grep 3030

#Check data is being sent across TCP/IP connection:
sudo tcpdump -i any -nn -A host <YOUR_HOST_IP> and port 3030 
