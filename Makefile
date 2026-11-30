PI       ?= john@lidar.local
REPO     ?= https://github.com/joram/lidar.git
PI_DIR   ?= lidar

SSH = ssh -o StrictHostKeyChecking=accept-new $(PI)

.PHONY: setup ssh-key pi-deps pi-serial pi-clone pi-reboot-if-needed update ssh read

## setup: one-shot provisioning of the Pi (key, packages, UART, repo clone)
setup: ssh-key pi-deps pi-serial pi-clone pi-reboot-if-needed
	@echo "Pi ready. Run 'make ssh' then 'cd $(PI_DIR) && python3 read_serial.py'"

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

## update: pull latest code on the Pi
update: pi-clone

## ssh: open a shell on the Pi
ssh:
	$(SSH)

## read: dump raw bytes from the lidar on the Pi
read:
	$(SSH) 'cd $(PI_DIR) && python3 read_serial.py'
