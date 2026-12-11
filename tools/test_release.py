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


class MirrorStep(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        t = self.tmp.name
        self.root = os.path.join(t, "repo")
        os.makedirs(os.path.join(self.root, "tools"))
        shutil.copy(os.path.join(HERE, "release.sh"), os.path.join(self.root, "tools/release.sh"))
        git(self.root, "init", "-q")
        self.remote = os.path.join(t, "remote.git")
        git(t, "init", "-q", "--bare", "-b", "release-mirror", self.remote)
        self.src = os.path.join(t, "src")
        os.makedirs(self.src)
        for n, d in (("can-sniffer-fw-1.2.4.bin", b"fw"), ("can-sniffer-web-1.2.4.bin", b"web")):
            with open(os.path.join(self.src, n), "wb") as f:
                f.write(d)
        subprocess.run("sha256sum can-sniffer-fw-1.2.4.bin can-sniffer-web-1.2.4.bin > SHA256SUMS", shell=True, cwd=self.src, check=True)
        self.env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")

    def tearDown(self):
        self.tmp.cleanup()

    def mirror(self, tag="v1.2.4", work=None):
        work = work or os.path.join(self.tmp.name, "work")
        r = subprocess.run(["bash", os.path.join(self.root, "tools/release.sh"), "mirror", tag, "--from", self.src,
                            "--work", work, "--remote", self.remote], capture_output=True, text=True, env=self.env)
        return r, work

    def push(self, work):
        subprocess.run(["git", "-C", work, "push", "-q", "origin", "release-mirror"], check=True, env=self.env)

    def test_creates_orphan_branch_without_pushing(self):
        r, work = self.mirror()
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("git -C %s push origin release-mirror" % work, r.stdout)
        self.assertEqual(sorted(os.listdir(os.path.join(work, "v1.2.4"))),
                         ["SHA256SUMS", "can-sniffer-fw-1.2.4.bin", "can-sniffer-web-1.2.4.bin"])
        self.assertEqual(subprocess.run(["git", "-C", work, "rev-list", "--count", "HEAD"], capture_output=True, text=True).stdout.strip(), "1")
        heads = subprocess.run(["git", "-C", self.remote, "branch", "--list"], capture_output=True, text=True).stdout
        self.assertEqual(heads.strip(), "")  # nothing pushed

    def test_second_version_appends_and_existing_is_refused(self):
        r, work = self.mirror()
        self.push(work)
        r, work2 = self.mirror(work=os.path.join(self.tmp.name, "work2"))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("immutable", r.stderr)
        for f in os.listdir(self.src):
            os.rename(os.path.join(self.src, f), os.path.join(self.src, f.replace("1.2.4", "1.2.5")))
        subprocess.run("sed -i s/1.2.4/1.2.5/g SHA256SUMS", shell=True, cwd=self.src, check=True)
        r, work3 = self.mirror("v1.2.5", os.path.join(self.tmp.name, "work3"))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(os.path.isfile(os.path.join(work3, "v1.2.4/SHA256SUMS")))
        self.assertTrue(os.path.isfile(os.path.join(work3, "v1.2.5/SHA256SUMS")))

    def test_refuses_bad_input(self):
        self.assertNotEqual(self.mirror("1.2.4")[0].returncode, 0)
        with open(os.path.join(self.src, "can-sniffer-fw-1.2.4.bin"), "ab") as f:
            f.write(b"x")
        r, _ = self.mirror()
        self.assertIn("does not match", r.stderr)
        os.remove(os.path.join(self.src, "SHA256SUMS"))
        self.assertIn("missing", self.mirror(work=os.path.join(self.tmp.name, "w9"))[0].stderr)


if __name__ == "__main__":
    unittest.main()
