from PS2Controller import PS2Controller  # Save your lib as PS2Controller.py
import time

# Initialize with CORRECT PIN SWAP (DAT=GP14, CLK=GP13)
ps2 = PS2Controller(
    di_pin_no=14,  # DAT → GP14
    clk_pin_no=13, # CLK → GP13
    do_pin_no=12,  # CMD → GP12
    cs_pin_no=15   # ATT → GP15
)

print("🔌 Initializing PS2 controller...")
ps2.init()  # Does full config handshake

print("🎮 Press buttons or move sticks...")
while True:
    ps2.read_once(debug=False)  # Prints active buttons/stick positions
    time.sleep_ms(50)