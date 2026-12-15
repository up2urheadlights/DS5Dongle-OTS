from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src'


class StickRemapTests(unittest.TestCase):
    def test_firmware(self):
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            (tmp / 'pico/platform').mkdir(parents=True)
            (tmp / 'pico/platform/sections.h').write_text('#define __not_in_flash(name)\n')
            # utils.h reaches the placement macros through the port layer, which
            # picks its platform from the SDK's macros: present the host as a Pico.
            (tmp / 'pico.h').write_text('#define __not_in_flash_func(name) name\n#define __not_in_flash(name)\n')
            opcodes = re.findall(r'case (HCI_OPCODE_\w+):', (SRC / 'utils.h').read_text(encoding='utf-8'))
            (tmp / 'hci_cmd.h').write_text('enum { ' + ', '.join(opcodes) + ' };\n')
            exe = tmp / 'stick_remap.exe'
            subprocess.run(['g++', '-std=c++20', '-DPICO_SDK_VERSION_MAJOR=2', '-I', str(tmp), '-I', str(SRC),
                            str(SRC / 'button_utils.cpp'), str(SRC / 'button_remap.cpp'),
                            str(ROOT / 'tests/stick_remap_test.cpp'), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    unittest.main()
