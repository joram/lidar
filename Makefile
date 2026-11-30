PI       ?= john@lidar.local
REPO     ?= https://github.com/joram/lidar.git
PI_DIR   ?= lidar

SSH = ssh -o StrictHostKeyChecking=accept-new $(PI)

.PHONY: setup ssh-key pi-deps pi-serial pi-clone pi-reboot-if-needed update ssh read service logs web-local capture cad

## setup: one-shot provisioning of the Pi (key, packages, UART, repo, web service)
setup: ssh-key pi-deps pi-serial pi-clone service pi-reboot-if-needed
	@echo "Pi ready. Web display: http://$(lastword $(subst @, ,$(PI))):8000/"

## ssh-key: install local SSH key on the Pi (prompts for password once)
ssh-key:
	@$(SSH) -o BatchMode=yes true 2>/dev/null || ssh-copy-id -o StrictHostKeyChecking=accept-new $(PI)

## pi-deps: install packages needed on the Pi
pi-deps:
	$(SSH) 'sudo apt-get update -q && sudo apt-get install -y -q git python3-serial'

## pi-serial: enable GPIO UART and free it from the login console
pi-serial:
	$(SSH) 'sudo raspi-config nonint do_serial_hw 0 && sudo raspi-config nonint do_serial_cons 1'

## pi-clone: clone the repo on the Pi, or pull if already cloned
pi-clone:
	$(SSH) 'if [ -d $(PI_DIR)/.git ]; then git -C $(PI_DIR) pull --ff-only; else git clone $(REPO) $(PI_DIR); fi'

## pi-reboot-if-needed: reboot when /dev/serial0 isn't present yet
pi-reboot-if-needed:
	@$(SSH) 'test -e /dev/serial0' && echo "/dev/serial0 present" || { \
		echo "Rebooting Pi to enable UART..."; \
		$(SSH) 'sudo systemctl reboot' || true; }

## update: pull latest code on the Pi and restart the web service
update: service

## ssh: open a shell on the Pi
ssh:
	$(SSH)

## read: dump raw bytes from the lidar on the Pi
read:
	$(SSH) 'sudo systemctl stop lidar-web 2>/dev/null; cd $(PI_DIR) && python3 read_serial.py; sudo systemctl start lidar-web 2>/dev/null || true'

## service: install + (re)start the web display as a systemd service on the Pi
service: pi-clone
	$(SSH) 'sudo cp $(PI_DIR)/lidar-web.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable lidar-web && sudo systemctl restart lidar-web'
	@echo "Web display: http://$(lastword $(subst @, ,$(PI))):8000/"

## logs: follow the web service logs on the Pi
logs:
	$(SSH) 'journalctl -u lidar-web -f'

## web-local: run the web display locally against the sample capture
web-local:
	python3 server.py --replay samples/capture.bin

## capture: record ~2s of raw lidar bytes from the Pi into samples/capture.bin
capture:
	$(SSH) 'sudo systemctl stop lidar-web 2>/dev/null; python3 -c "import serial,sys; p=serial.Serial(\"/dev/serial0\",230400,timeout=2); p.reset_input_buffer(); sys.stdout.buffer.write(p.read(46080))"; sudo systemctl start lidar-web 2>/dev/null || true' > samples/capture.bin
	@ls -l samples/capture.bin

## cad: export the gantry STLs (cad/stl/) and check they fit the print bed
cad:
	$(MAKE) -C cad
