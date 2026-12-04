import ctypes, json, socket, time

class XINPUT_GAMEPAD(ctypes.Structure):
    _fields_ = [
        ("wButtons", ctypes.c_ushort),
        ("bLeftTrigger", ctypes.c_ubyte),
        ("bRightTrigger", ctypes.c_ubyte),
        ("sThumbLX", ctypes.c_short),
        ("sThumbLY", ctypes.c_short),
        ("sThumbRX", ctypes.c_short),
        ("sThumbRY", ctypes.c_short),
    ]

class XINPUT_STATE(ctypes.Structure):
    _fields_ = [("dwPacketNumber", ctypes.c_ulong), ("Gamepad", XINPUT_GAMEPAD)]

xinput = ctypes.windll.xinput1_4
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
state = XINPUT_STATE()
BUTTON_MASKS = [0x1000, 0x2000, 0x4000, 0x8000, 0x0100, 0x0200, 0x0020, 0x0010, 0x0040, 0x0080]

print("Polling XInput controller 0 (works in background)...")
while True:
    if xinput.XInputGetState(0, ctypes.byref(state)) == 0:
        g = state.Gamepad
        axes = [
            round(-g.sThumbLX / 32768.0, 3),
            round(g.sThumbLY / 32768.0, 3),
            round(1.0 - 2.0 * (g.bLeftTrigger / 255.0), 3),
            round(-g.sThumbRX / 32768.0, 3),
            round(g.sThumbRY / 32768.0, 3),
            round(1.0 - 2.0 * (g.bRightTrigger / 255.0), 3),
        ]
        buttons = [1 if (g.wButtons & m) else 0 for m in BUTTON_MASKS]
        sock.sendto(json.dumps({"axes": axes, "buttons": buttons}).encode(), ("127.0.0.1", 5005))
    time.sleep(0.02)
