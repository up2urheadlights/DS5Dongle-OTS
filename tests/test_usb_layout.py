"""Host regression: python tests/test_usb_layout.py (requires g++ on PATH and a
TinyUSB checkout in TINYUSB_PATH, or the Pico SDK's in PICO_SDK_PATH).

Builds src/usb_descriptors.cpp on the host three ways and checks the
descriptors the ports serve: full speed (Pico and BL616 intervals), high speed
(the Alef: bInterval encoding and the device qualifier), and the BL616 layout,
where src/port/bl616/usb_hid_bl616.cpp folds the wake / Game Bar keyboard into
the DualSense HID interface. See usb_layout_test.cpp.
"""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def tinyusb_dir():
    candidates = []
    if os.environ.get('TINYUSB_PATH'):
        candidates.append(Path(os.environ['TINYUSB_PATH']))
    if os.environ.get('PICO_SDK_PATH'):
        candidates.append(Path(os.environ['PICO_SDK_PATH']) / 'lib/tinyusb')
    for path in candidates:
        if (path / 'src/tusb.h').exists():
            return path
    return None


class UsbLayoutTests(unittest.TestCase):
    def setUp(self):
        self.tinyusb = tinyusb_dir()
        if self.tinyusb is None:
            self.skipTest('could not look: no TinyUSB checkout (set TINYUSB_PATH or PICO_SDK_PATH)')

    def build_and_run(self, defines, sources, wraps=()):
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            # usb_descriptors.cpp needs only port::usb_get_serial() from the port
            # layer, which the test defines; port/port.h would pull a platform in.
            text = (ROOT / 'src/usb_descriptors.cpp').read_text(encoding='utf-8')
            text, n = re.subn(r'#include "port/port\.h"', '#include <cstddef>\n#include <cstdint>\n'
                              'namespace port { size_t usb_get_serial(uint16_t *, size_t); }', text)
            self.assertEqual(n, 1, 'usb_descriptors.cpp no longer includes port/port.h once')
            descriptors = work / 'usb_descriptors.cpp'
            descriptors.write_text(text, encoding='utf-8')
            exe = work / 'usb_layout_test'
            cmd = ['g++', '-std=gnu++20', '-O1', '-Wall', '-Wno-missing-field-initializers', '-Wno-volatile',
                   '-DCFG_TUSB_MCU=OPT_MCU_NONE', '-DCFG_TUSB_OS=OPT_OS_NONE', '-DENABLE_SERIAL=0',
                   '-DENABLE_WAKE_HID', '-DTUP_DCD_ENDPOINT_MAX=8',
                   # The embedded toolchains' newlib maps C's _Static_assert to
                   # static_assert in C++ (sys/cdefs.h); glibc does not.
                   '-D_Static_assert=static_assert']
            cmd += [f'-D{d}' for d in defines]
            cmd += ['-I', str(ROOT / 'src'), '-I', str(self.tinyusb / 'src'),
                    str(ROOT / 'tests/usb_layout_test.cpp'), str(descriptors)]
            cmd += [str(ROOT / s) for s in sources]
            if wraps:
                cmd.append('-Wl,' + ','.join(f'--wrap={w}' for w in wraps))
            cmd += ['-o', str(exe)]
            subprocess.run(cmd, check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            print(result.stdout, end='')
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_full_speed(self):
        self.build_and_run(['BOARD_TUD_MAX_SPEED=OPT_MODE_FULL_SPEED'], [])

    def test_high_speed(self):
        self.build_and_run(['BOARD_TUD_MAX_SPEED=OPT_MODE_HIGH_SPEED', 'USB_LAYOUT_HS'], [])

    def test_bl616_layout(self):
        self.build_and_run(
            ['BOARD_TUD_MAX_SPEED=OPT_MODE_FULL_SPEED', 'USB_LAYOUT_BL616', 'DS5_BL616_DIAG_LOG=0'],
            ['src/port/bl616/usb_hid_bl616.cpp'],
            wraps=['tud_descriptor_configuration_cb', 'tud_hid_descriptor_report_cb', 'tud_hid_n_ready',
                   'tud_hid_n_report', 'tud_hid_n_keyboard_report', 'tud_hid_get_report_cb'])


if __name__ == '__main__':
    unittest.main()
