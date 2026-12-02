"""Property ids the Raptor Pro firmware (1.4.8) answers.

Names are the vendor SDK's own identifiers; values were confirmed by reading
each id back from the device.
"""

# projectors
LASER = 3                    # bool
LASER_CURRENT = 5            # float, 27000..110000 (default 50000)
LASER_PULSE_WIDTH = 4        # int, 100..15000
LASER_LINE = 151             # bool
LASER_2 = 152                # bool
LASER_3 = 153                # bool
LASER_2_CURRENT = 154        # float, 100000..1500000 (default 800000)
LASER_3_CURRENT = 155        # float, 100000..1500000 (default 800000)
LINE_LASER_MODE_SWITCH = 192  # int 0..2

# LEDs
LIGHT_RGB_WHITE = 156        # bool
LIGHT_IR_WHITE = 157         # bool
LIGHT_IR_BLUE = 158          # bool
LIGHT_RGB_WHITE_LEVEL = 159  # int 100..800000
LIGHT_IR_WHITE_LEVEL = 160   # int 0..100
LIGHT_IR_BLUE_LEVEL = 161    # int 0..100
FLOOD = 6                    # bool
INDICATOR_LIGHT = 164        # int 0..9

# sensors
IR_EXPOSURE = 2026           # int 100..3000
IR_HDR = 162                 # bool
IR_HDR_EXPOSURE = 163        # int 100..3000
IR_LEFT_FRAME_RATE = 207     # int 1..90
IR_RIGHT_FRAME_RATE = 208    # int 1..90
IR_MIRROR = 18               # bool
IR_CHANNEL_DATA_SOURCE = 2028
COLOR_EXPOSURE = 2001        # int 0..6000
HARDWARE_DISTORTION_SWITCH = 61

# housekeeping
FAN_WORK_MODE = 62
FAN_WORK_LEVEL = 110
CALIBRATION_TIME = 181
CALIBRATION_STATUS = 186
DEVICE_PID = 111

NAMES = {v: k for k, v in list(globals().items()) if isinstance(v, int) and k.isupper()}
