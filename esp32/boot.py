# MicroPython runs boot.py automatically during startup, before main.py.
# Keep this startup hook minimal; initialize hardware in a later application stage.
print("OmniGaze: Booting ESP32-S3")
print("OmniGaze: MicroPython startup complete")
