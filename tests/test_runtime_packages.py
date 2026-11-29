"""Redistributed Python packages must match the official release checksums."""

import hashlib
import unittest
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGES = {
    'amd64': '9e35319bffedab8b36ad44d8f377cb4f1733bcec257a0b6d04d94f01486ddb38',
    'win32': '4afd37bc88ed1391209a4c58deb902cd0741a476692412b23d340aff6e9285e7',
    'arm64': '7b58787a047b400edbfcb539aa3cdb4e2ed77bf0f22cae42b7c01cedd7dd6614',
}


class TestRuntimePackages(unittest.TestCase):
    def test_packages_are_complete_and_match_official_checksums(self):
        for architecture, expected in PACKAGES.items():
            with self.subTest(architecture=architecture):
                package = ROOT / 'runtime-packages' / f'python-3.13.17-embed-{architecture}.zip'
                self.assertEqual(hashlib.sha256(package.read_bytes()).hexdigest(), expected)
                with zipfile.ZipFile(package) as archive:
                    self.assertIsNone(archive.testzip())
                    for name in ('python.exe', 'python313.dll', 'python313.zip', 'python313._pth', 'LICENSE.txt'):
                        self.assertIn(name, archive.namelist())


if __name__ == '__main__':
    unittest.main()
