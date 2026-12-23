.PHONY: host-brain test sim-test flash-usb flash-uart clean train fleet
host-brain:
	g++ -O2 -std=c++17 -Wall -Wextra -o firmware/host_test/host_brain firmware/host_test/host_brain.cpp
test: host-brain
	g++ -O2 -std=c++17 -Wall -Wextra -o /tmp/face_preview firmware/host_test/face_preview.cpp && /tmp/face_preview
	python -m pytest -q tests
sim-test: host-brain   ## full scripted run against the PC build of the firmware
	python sim/esp32_hil.py --headless --host-brain firmware/host_test/host_brain
flash-usb:
	cd firmware/esp32_brain && pio run -e usb -t upload
flash-uart:
	cd firmware/esp32_brain && pio run -e uart -t upload
clean:
	rm -f firmware/host_test/host_brain

train:           ## PPO on 32 robots in parallel, curriculum on (set PROCS to your core count)
	python train/train.py --robots 32 --procs $${PROCS:-1} --steps 20e6 --out runs/stairs
fleet:           ## watch six robots on increasingly hard lanes (scripted hop controller)
	python train/view_fleet.py --scripted --robots 6
