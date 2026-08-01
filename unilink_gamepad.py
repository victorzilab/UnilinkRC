#!/usr/bin/env python3
"""
UnilinkRC PC Gamepad Tool
=========================
A robust, cross-platform Python tool to read telemetry from the UnilinkRC TX board over USB Serial
and emulate a virtual gamepad on the PC.

Features:
- Auto-detects OS and initializes virtual gamepad:
  * Linux: Uses `evdev` to create a virtual uinput joystick device.
  * Windows: Uses `vgamepad` (requires ViGEmBus driver) to emulate an Xbox 360 controller.
- Graceful fallback: If drivers/permissions are missing, prints real-time formatted telemetry in the console and displays setup guides.
- Command-line arguments:
  * --port: Specify the serial port (e.g., /dev/ttyUSB0 or COM3).
  * --baud: Specify the baud rate (default: 115200).
  * --invert-chX: Invert stick axes options.
- Dynamic channel & button parsing.
- Joystick Mapping (Mode 2 standard style):
  * CH1 -> Left Stick Up/Down (Throttle)
  * CH2 -> Left Stick Left/Right (Yaw)
  * CH3 -> Right Stick Left/Right (Roll)
  * CH4 -> Right Stick Up/Down (Pitch)
"""

import sys
import os
import time
import argparse

# Check platform
IS_LINUX = sys.platform.startswith('linux')
IS_WINDOWS = sys.platform.startswith('win32') or sys.platform.startswith('cygwin')

# Global imports placeholder
evdev = None
vgamepad = None

# Attempt imports based on platform
if IS_LINUX:
    try:
        import evdev
    except ImportError:
        pass
elif IS_WINDOWS:
    try:
        import vgamepad
    except ImportError:
        pass

# Attempt serial import
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Error: 'pyserial' package is not installed.")
    print("Please run: pip install pyserial")
    sys.exit(1)


def parse_arguments():
    parser = argparse.ArgumentParser(description="UnilinkRC PC-side Gamepad Emulation Tool")
    parser.add_argument('-p', '--port', type=str, default=None,
                        help="Serial/USB port (e.g., /dev/ttyUSB0 on Linux or COM3 on Windows). Auto-detects if omitted.")
    parser.add_argument('-b', '--baud', type=int, default=115200,
                        help="Baud rate for serial connection (default: 115200)")
    parser.add_argument('--invert-ch1', action='store_true', help="Invert Throttle axis (CH1)")
    parser.add_argument('--invert-ch2', action='store_true', help="Invert Yaw axis (CH2)")
    parser.add_argument('--invert-ch3', action='store_true', help="Invert Roll axis (CH3)")
    parser.add_argument('--invert-ch4', action='store_true', help="Invert Pitch axis (CH4)")
    return parser.parse_args()


def find_serial_port():
    """Tries to find a CP210x, CH340, or USB-to-UART bridge port automatically."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        return None

    # Try filtering for typical USB-to-UART descriptors
    for p in ports:
        desc = p.description.lower()
        if any(keyword in desc for keyword in ["cp210", "ch340", "usb", "uart", "serial"]):
            return p.device

    # Fallback to the first available port
    return ports[0].device


class LinuxGamepad:
    """Linux virtual gamepad emulator using evdev/uinput."""
    def __init__(self):
        if evdev is None:
            raise ImportError("The 'evdev' python package is not installed. Please run: pip install evdev")

        # Define gamepad capabilities (Absolute axes for sticks)
        # Standard range is typically -32768 to 32767
        # CH1: Throttle (ABS_Y)
        # CH2: Yaw (ABS_X)
        # CH3: Roll (ABS_RX)
        # CH4: Pitch (ABS_RY)
        self.cap = {
            evdev.ecodes.EV_KEY: [evdev.ecodes.BTN_A, evdev.ecodes.BTN_B, evdev.ecodes.BTN_X, evdev.ecodes.BTN_Y],
            evdev.ecodes.EV_ABS: [
                (evdev.ecodes.ABS_X, evdev.AbsInfo(value=0, min=-32768, max=32767, fuzz=0, flat=0, resolution=0)),
                (evdev.ecodes.ABS_Y, evdev.AbsInfo(value=0, min=-32768, max=32767, fuzz=0, flat=0, resolution=0)),
                (evdev.ecodes.ABS_RX, evdev.AbsInfo(value=0, min=-32768, max=32767, fuzz=0, flat=0, resolution=0)),
                (evdev.ecodes.ABS_RY, evdev.AbsInfo(value=0, min=-32768, max=32767, fuzz=0, flat=0, resolution=0)),
            ]
        }
        try:
            self.ui = evdev.UInput(self.cap, name="UnilinkRC Virtual Gamepad")
        except PermissionError as e:
            raise PermissionError(
                "Permission Denied: Cannot access '/dev/uinput'.\n"
                "To fix this, add your user to the 'input' group or run with sudo:\n"
                "  sudo usermod -aG input $USER\n"
                "  (You may need to log out and log back in for changes to take effect)\n"
                "Or temporarily run this script using 'sudo'."
            ) from e

    def update(self, channels, buttons_mask, inversions):
        # Map channels 0-2000 to -32768 to 32767
        # Throttle (CH1), Yaw (CH2), Roll (CH3), Pitch (CH4)
        ch_vals = [0, 0, 0, 0]
        for idx in range(min(4, len(channels))):
            val = channels[idx]
            # Map 0-2000 to -32768 to 32767
            mapped = int((val / 2000.0) * 65535 - 32768)
            # Clip bounds
            mapped = max(-32768, min(32767, mapped))
            if inversions[idx]:
                mapped = -mapped
            ch_vals[idx] = mapped

        # Write absolute events
        self.ui.write(evdev.ecodes.EV_ABS, evdev.ecodes.ABS_Y, ch_vals[0])  # Left Stick Y (Throttle)
        self.ui.write(evdev.ecodes.EV_ABS, evdev.ecodes.ABS_X, ch_vals[1])  # Left Stick X (Yaw)
        self.ui.write(evdev.ecodes.EV_ABS, evdev.ecodes.ABS_RX, ch_vals[2]) # Right Stick X (Roll)
        self.ui.write(evdev.ecodes.EV_ABS, evdev.ecodes.ABS_RY, ch_vals[3]) # Right Stick Y (Pitch)

        # Write buttons (up to 4 mapped from bitmask)
        for b_idx in range(4):
            btn_state = 1 if (buttons_mask & (1 << b_idx)) else 0
            btn_code = [evdev.ecodes.BTN_A, evdev.ecodes.BTN_B, evdev.ecodes.BTN_X, evdev.ecodes.BTN_Y][b_idx]
            self.ui.write(evdev.ecodes.EV_KEY, btn_code, btn_state)

        self.ui.syn()

    def close(self):
        self.ui.close()


class WindowsGamepad:
    """Windows virtual gamepad emulator using vgamepad/ViGEmBus."""
    def __init__(self):
        if vgamepad is None:
            raise ImportError(
                "The 'vgamepad' python package is not installed.\n"
                "Please run: pip install vgamepad"
            )
        try:
            self.gamepad = vgamepad.VX360Gamepad()
        except Exception as e:
            raise RuntimeError(
                "Could not initialize vgamepad. Ensure that the ViGEmBus driver is installed on Windows.\n"
                "Download and install it from: https://github.com/ViGEm/ViGEmBus/releases"
            ) from e

    def update(self, channels, buttons_mask, inversions):
        # Map 0-2000 to float -1.0 to 1.0 (vgamepad uses floats or custom mappings)
        floats = [0.0, 0.0, 0.0, 0.0]
        for idx in range(min(4, len(channels))):
            val = channels[idx]
            mapped = (val / 1000.0) - 1.0 # 0 -> -1.0, 1000 -> 0.0, 2000 -> 1.0
            mapped = max(-1.0, min(1.0, mapped))
            if inversions[idx]:
                mapped = -mapped
            floats[idx] = mapped

        # Set axes on X360 Gamepad
        # vgamepad sticks use values between -32768 and 32767
        self.gamepad.left_joystick_values(x_value=int(floats[1] * 32767), y_value=int(floats[0] * 32767))   # (Yaw, Throttle)
        self.gamepad.right_joystick_values(x_value=int(floats[2] * 32767), y_value=int(floats[3] * 32767))  # (Roll, Pitch)

        # Map button bitmask to standard X360 buttons
        # Bit 0 -> A, Bit 1 -> B, Bit 2 -> X, Bit 3 -> Y
        btn_mapping = [
            vgamepad.XUSB_BUTTON.XUSB_GAMEPAD_A,
            vgamepad.XUSB_BUTTON.XUSB_GAMEPAD_B,
            vgamepad.XUSB_BUTTON.XUSB_GAMEPAD_X,
            vgamepad.XUSB_BUTTON.XUSB_GAMEPAD_Y
        ]
        for b_idx in range(4):
            if buttons_mask & (1 << b_idx):
                self.gamepad.press_button(btn_mapping[b_idx])
            else:
                self.gamepad.release_button(btn_mapping[b_idx])

        self.gamepad.update()

    def close(self):
        pass


def print_telemetry_hud(version, num_channels, channels, buttons):
    """Draws a clean, real-time updated ASCII HUD of joystick values."""
    # Move cursor up and clear line
    sys.stdout.write("\033[H\033[J")
    print("================ UnilinkRC Telemetry HUD ================")
    print(f" Protocol Version: {version}")
    print(f" Active Channels : {num_channels}")
    print(f" Buttons Bitmask : {bin(buttons)} (dec: {buttons})")
    print("---------------------------------------------------------")

    # Map sticks visually
    # Mode 2: Left (Throttle, Yaw), Right (Roll, Pitch)
    ch1 = channels[0] if len(channels) > 0 else 1000
    ch2 = channels[1] if len(channels) > 1 else 1000
    ch3 = channels[2] if len(channels) > 2 else 1000
    ch4 = channels[3] if len(channels) > 3 else 1000

    # Joystick raw output
    print(f" CH1 (Throttle): {ch1:<5} | CH2 (Yaw)  : {ch2:<5}")
    print(f" CH3 (Roll)    : {ch3:<5} | CH4 (Pitch): {ch4:<5}")
    print("---------------------------------------------------------")

    # Simple visualizer helper
    def visual_bar(val):
        pct = max(0, min(100, int((val / 2000.0) * 100)))
        bars = int(pct / 5)
        return "[" + "=" * bars + " " * (20 - bars) + "]"

    print(f" Throttle [Y-] : {visual_bar(ch1)}")
    print(f" Yaw      [X-] : {visual_bar(ch2)}")
    print(f" Roll     [X+] : {visual_bar(ch3)}")
    print(f" Pitch    [Y+] : {visual_bar(ch4)}")
    print("=========================================================")
    print(" Press Ctrl+C to exit.")
    sys.stdout.flush()


def main():
    args = parse_arguments()
    port = args.port

    if not port:
        print("Scanning for USB serial devices...")
        port = find_serial_port()
        if not port:
            print("Error: No serial port found. Connect your Devkit V1 via USB, or specify port manually with -p.")
            sys.exit(1)
        print(f"Auto-detected serial port: {port}")

    print(f"Opening {port} at {args.baud} baud...")
    try:
        ser = serial.Serial(port, args.baud, timeout=1.0)
    except Exception as e:
        print(f"Error: Could not open port {port}. details: {e}")
        sys.exit(1)

    # Initialize Gamepad Interface
    gamepad = None
    fallback_mode = False

    inversions = [args.invert_ch1, args.invert_ch2, args.invert_ch3, args.invert_ch4]

    print("\nInitializing Gamepad Driver...")
    if IS_LINUX:
        try:
            gamepad = LinuxGamepad()
            print("Successfully initialized Linux Uinput Virtual Gamepad!")
        except Exception as e:
            print("\n" + "="*60)
            print("WARNING: Gamepad emulation could not be initialized.")
            print(e)
            print("="*60)
            print("Falling back to HUD display-only mode.\n")
            fallback_mode = True
            time.sleep(3)
    elif IS_WINDOWS:
        try:
            gamepad = WindowsGamepad()
            print("Successfully initialized Windows vgamepad Controller!")
        except Exception as e:
            print("\n" + "="*60)
            print("WARNING: Gamepad emulation could not be initialized.")
            print(e)
            print("="*60)
            print("Falling back to HUD display-only mode.\n")
            fallback_mode = True
            time.sleep(3)
    else:
        print("Platform not supported for Virtual Gamepad Emulation.")
        print("Running in Telemetry display-only mode.")
        fallback_mode = True
        time.sleep(2)

    # Flush input buffer
    ser.reset_input_buffer()

    # Enter reading loop
    print("Reading telemetry data... Move sticks to see changes.")
    try:
        while True:
            line = ser.readline()
            if not line:
                continue

            try:
                line_str = line.decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

            if not line_str.startswith("RC:"):
                # Forward other print/debug statements directly to console
                if line_str:
                    print(f"[Device Debug] {line_str}")
                continue

            # Parse RC frame
            # Format: RC:<version>,<channel_count>,<ch1>,<ch2>,<ch3>,<ch4>,<buttons>
            parts = line_str[3:].split(',')
            if len(parts) < 3:
                continue

            try:
                version = int(parts[0])
                channel_count = int(parts[1])
                channels = [int(x) for x in parts[2:2+channel_count]]
                buttons = int(parts[-1])
            except ValueError:
                continue

            # Update virtual gamepad
            if not fallback_mode and gamepad:
                try:
                    gamepad.update(channels, buttons, inversions)
                except Exception as ex:
                    print(f"Error updating gamepad: {ex}")
                    fallback_mode = True

            # Always update or print telemetry
            print_telemetry_hud(version, channel_count, channels, buttons)

    except KeyboardInterrupt:
        print("\nExiting PC Gamepad Tool.")
    finally:
        ser.close()
        if gamepad:
            gamepad.close()


if __name__ == '__main__':
    main()
