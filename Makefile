.PHONY: sync setup run stop shutdown voltage imu check-joints check-zero check-imu imu-delay sim viewer gamepad-headless-enable gamepad-headless-disable gamepad-map gamepad-test gamepad-map-local gamepad-test-local

HOST ?= microban
ID ?=
ARGS ?=

sync:
	rsync -avz \
		--exclude='.git' \
		--exclude='.venv' \
		--exclude='__pycache__' \
		--exclude='cad' \
		--exclude='docs' \
		--exclude='logs' \
		--exclude='src/debug' \
		--exclude='src/sim' \
		--exclude='src/model/mjcf' \
		./ $(HOST):microban

setup: sync
	ssh $(HOST) "bash -l -c 'cd microban && uv sync --frozen'"

sim:
	PYTHONPATH=src uv run --group sim src/sim/sim_main.py --hz 50

viewer:
	PYTHONPATH=src uv run src/sim/viewer_main.py --hz 25

run: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/main.py'"

stop:
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/stop.py'"

voltage: sync
	ssh $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/voltage.py $(ID)'"

imu: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/imu.py'"

# Hardware checks before the first walk, in this order (docs/hd1910_first_walk.md).
check-joints: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/hw_check.py joints $(ARGS)'"

check-zero: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/hw_check.py zero $(ARGS)'"

check-imu: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/hw_check.py imu'"

# Robot hanging. Copies the recording back to logs/ on this computer.
imu-delay: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/hw_check.py imu-delay $(ARGS)'"
	mkdir -p logs && rsync -avz --include='imu_delay_*' --exclude='*' $(HOST):microban/logs/ logs/

shutdown:
	ssh -tt $(HOST) "sudo shutdown -h now"

# Opt-in headless mode: a service launches the control loop when START is held 2s on
# the gamepad (no SSH needed); B stops it. See docs/usage.md.
gamepad-headless-enable: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && sudo bash systemd/install-gamepad-daemon.sh'"

gamepad-headless-disable:
	ssh -tt $(HOST) "bash -l -c 'cd microban && sudo bash systemd/install-gamepad-daemon.sh --uninstall'"

# Gamepad mapping wizard (see docs/gamepad.md). Writes ~/.config/microban/gamepad.json
# on the machine the pad is connected to: the Pi (gamepad-map) or this PC (-local, for make sim).
gamepad-map: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/gamepad_map.py'"

gamepad-test: sync
	ssh -tt $(HOST) "bash -l -c 'cd microban && PYTHONPATH=src .venv/bin/python src/gamepad_map.py --test'"

gamepad-map-local:
	PYTHONPATH=src uv run src/gamepad_map.py

gamepad-test-local:
	PYTHONPATH=src uv run src/gamepad_map.py --test
