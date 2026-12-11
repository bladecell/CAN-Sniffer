"""tools/release.sh in a throwaway repo with a fake idf.py: refusals, asset names, SHA256SUMS and the bundle it writes."""
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
UTIL = "#define APP_VERSION_MAJOR 1\n#define APP_VERSION_MINOR 2\n#define APP_VERSION_PATCH 4\n#define API_VERSION 3\n"
# Stands in for idf.py: writes the app image the way the real build does (descriptor version = git describe) and the gzipped UI.
FAKE_IDF = r"""#!/usr/bin/env bash
set -e
while [ $# -gt 0 ]; do case "$1" in -B) b="$2"; shift 2;; -C) c="$2"; shift 2;; *) shift;; esac; done
ver="$(git -C "$c" describe --always --tags --dirty)"
{ head -c 48 /dev/zero; printf '%s' "$ver"; head -c 400 /dev/zero; } > "$b/CAN-Sniffer.bin"
mkdir -p "$c/../frontend/dist"; printf 'gzip-payload' > "$c/../frontend/dist/index.html.gz"
"""


def git(cwd, *a):
    subprocess.run(["git", "-c", "user.email=t@t", "-c", "user.name=t", *a], cwd=cwd, check=True, capture_output=True)


class ReleaseScript(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = os.path.join(self.tmp.name, "repo")
        os.makedirs(os.path.join(self.root, "tools"))
        os.makedirs(os.path.join(self.root, "sw/firmware/main/include"))
        for f in ("release.sh", "make_web_bundle.py"):
            shutil.copy(os.path.join(HERE, f), os.path.join(self.root, "tools", f))
        with open(os.path.join(self.root, "sw/firmware/main/include/utilities.h"), "w") as f:
            f.write(UTIL)
        self.bin = os.path.join(self.tmp.name, "bin")
        os.makedirs(self.bin)
        idf = os.path.join(self.bin, "idf.py")
        with open(idf, "w") as f:
            f.write(FAKE_IDF)
        os.chmod(idf, os.stat(idf).st_mode | stat.S_IXUSR)
        git(self.root, "init", "-q")
        git(self.root, "add", ".")
        git(self.root, "commit", "-qm", "init")
        self.out = os.path.join(self.tmp.name, "out")

    def tearDown(self):
        self.tmp.cleanup()

    def run_release(self, *args):
        env = dict(os.environ, PATH=self.bin + os.pathsep + os.environ["PATH"])
        return subprocess.run(["bash", os.path.join(self.root, "tools/release.sh"), *args, "--out", self.out],
                              capture_output=True, text=True, env=env)

    def test_rejects_bad_version(self):
        self.assertNotEqual(self.run_release("1.2").returncode, 0)
        self.assertNotEqual(self.run_release("v1.2.4").returncode, 0)

    def test_requires_tag_at_head(self):
        r = self.run_release("1.2.4")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("does not exist", r.stderr)
        git(self.root, "tag", "v1.2.4")
        git(self.root, "commit", "-q", "--allow-empty", "-m", "next")
        self.assertIn("HEAD is not at", self.run_release("1.2.4").stderr)

    def test_requires_source_version_to_match_tag(self):
        git(self.root, "tag", "v1.2.5")
        self.assertIn("utilities.h says", self.run_release("1.2.5").stderr)

    def test_refuses_dirty_tree(self):
        git(self.root, "tag", "v1.2.4")
        with open(os.path.join(self.root, "tools/release.sh"), "a") as f:
            f.write("# edit\n")
        self.assertIn("modified", self.run_release("1.2.4").stderr)

    def test_assets(self):
        git(self.root, "tag", "v1.2.4")
        r = self.run_release("1.2.4")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sorted(os.listdir(self.out)), ["SHA256SUMS", "can-sniffer-fw-1.2.4.bin", "can-sniffer-web-1.2.4.bin"])
        self.assertIn("gh release create v1.2.4", r.stdout)
        with open(os.path.join(self.out, "can-sniffer-web-1.2.4.bin"), "rb") as f:
            b = f.read()
        self.assertEqual(b[:4], b"CWWB")
        self.assertEqual(b[40:56].rstrip(b"\0"), b"1.2.4")  # version field
        self.assertEqual(int.from_bytes(b[56:58], "little"), 3)  # firmware API
        self.assertEqual(int.from_bytes(b[60:64], "little"), 0xFFFFFFFF)  # sequence left to the device
        self.assertEqual(b[64:], b"gzip-payload")
        self.assertNotEqual(self.run_release("1.2.4").returncode, 0)  # output dir no longer fresh


if __name__ == "__main__":
    unittest.main()
