# Contributing

Thanks for helping! Quick rules:

1. Fork, create a branch, open a pull request.
2. `pip install -r requirements-dev.txt && make test` must pass (needs `g++`). CI runs the same, plus a
   PlatformIO build of the firmware.
3. Keep `firmware/esp32_brain/brain.h` free of Arduino calls so it stays testable on the PC.
4. If you change the wire protocol, update `protocol.h`, the `struct` formats in `sim/esp32_hil.py`,
   `docs/protocol.md` and the size assertions.
5. For controller changes, include the output of `make sim-test` (before/after) in the PR description.

Bug reports: include your board, OS, how it is connected (USB or UART), and the terminal output.
