"""tools/release.sh in a throwaway repo with a fake idf.py and bun: the fw and web flows (refusals, asset names, SHA256SUMS, bundle header) and the mirror step."""
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
UTIL = "#define APP_VERSION_MAJOR 1\n#define APP_VERSION_MINOR 2\n#define APP_VERSION_PATCH 4\n#define API_VERSION 3\n"
PKG = '{\n  "name": "frontend",\n  "version": "0.3.1"\n}\n'
# Stands in for idf.py: writes the app image the way sw/firmware/CMakeLists.txt does (descriptor version = fw tags only, "fw-" removed).
# It does not write the gzipped UI: the fw flow must not need it.
FAKE_IDF = r"""#!/usr/bin/env bash
set -e
while [ $# -gt 0 ]; do case "$1" in -B) b="$2"; shift 2;; -C) c="$2"; shift 2;; *) shift;; esac; done
ver="$(git -C "$c" describe --always --tags --dirty --match 'fw-v*')"
{ head -c 48 /dev/zero; printf '%s' "${ver#fw-}"; head -c 400 /dev/zero; } > "$b/CAN-Sniffer.bin"
"""
# Stands in for bun: `install` does nothing, `run build` writes the gzipped UI in the current directory.
FAKE_BUN = r"""#!/usr/bin/env bash
set -e
[ "$1" = run ] || exit 0
mkdir -p dist; printf 'gzip-payload' > dist/index.html.gz
"""


def script(path, text):
    with open(path, "w") as f:
        f.write(text)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)


def git(cwd, *a):
    subprocess.run(["git", "-c", "user.email=t@t", "-c", "user.name=t", *a], cwd=cwd, check=True, capture_output=True)


class ReleaseScript(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = os.path.join(self.tmp.name, "repo")
        os.makedirs(os.path.join(self.root, "tools"))
        os.makedirs(os.path.join(self.root, "sw/firmware/main/include"))
        os.makedirs(os.path.join(self.root, "sw/frontend"))
        for f in ("release.sh", "make_web_bundle.py"):
            shutil.copy(os.path.join(HERE, f), os.path.join(self.root, "tools", f))
        with open(os.path.join(self.root, "sw/firmware/main/include/utilities.h"), "w") as f:
            f.write(UTIL)
        with open(os.path.join(self.root, "sw/frontend/package.json"), "w") as f:
            f.write(PKG)
        self.bin = os.path.join(self.tmp.name, "bin")
        os.makedirs(self.bin)
        script(os.path.join(self.bin, "idf.py"), FAKE_IDF)
        script(os.path.join(self.bin, "bun"), FAKE_BUN)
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

    def test_rejects_bad_arguments(self):
        for args in (("1.2.4",), ("fw", "1.2"), ("fw", "v1.2.4"), ("web", "1.2.4.5"), ("both", "1.2.4"), ("v1.2.4", "1.2.4")):
            self.assertNotEqual(self.run_release(*args).returncode, 0, args)

    def test_requires_tag_at_head(self):
        for kind, ver in (("fw", "1.2.4"), ("web", "0.3.1")):
            r = self.run_release(kind, ver)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("does not exist", r.stderr)
        git(self.root, "tag", "fw-v1.2.4")
        git(self.root, "tag", "web-v0.3.1")
        git(self.root, "commit", "-q", "--allow-empty", "-m", "next")
        self.assertIn("HEAD is not at", self.run_release("fw", "1.2.4").stderr)
        self.assertIn("HEAD is not at", self.run_release("web", "0.3.1").stderr)

    def test_a_tag_of_the_other_stream_does_not_count(self):
        git(self.root, "tag", "web-v1.2.4")
        self.assertIn("does not exist", self.run_release("fw", "1.2.4").stderr)
        git(self.root, "tag", "fw-v0.3.1")
        self.assertIn("does not exist", self.run_release("web", "0.3.1").stderr)

    def test_fw_version_comes_from_utilities_h(self):
        git(self.root, "tag", "fw-v1.2.5")
        self.assertIn("utilities.h says", self.run_release("fw", "1.2.5").stderr)

    def test_web_version_comes_from_package_json(self):
        git(self.root, "tag", "web-v1.2.4")  # the firmware version is not the web version
        self.assertIn("package.json says", self.run_release("web", "1.2.4").stderr)

    def test_refuses_dirty_tree(self):
        git(self.root, "tag", "fw-v1.2.4")
        git(self.root, "tag", "web-v0.3.1")
        with open(os.path.join(self.root, "tools/release.sh"), "a") as f:
            f.write("# edit\n")
        self.assertIn("modified", self.run_release("fw", "1.2.4").stderr)
        self.assertIn("modified", self.run_release("web", "0.3.1").stderr)

    def test_fw_assets(self):
        git(self.root, "tag", "fw-v1.2.4")
        # a web tag on the same commit must not change the app descriptor version
        git(self.root, "tag", "web-v0.3.1")
        os.remove(os.path.join(self.bin, "bun"))  # the fw flow needs no frontend build
        r = self.run_release("fw", "1.2.4")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sorted(os.listdir(self.out)), ["SHA256SUMS", "can-sniffer-fw-1.2.4.bin"])
        self.assertIn("gh release create fw-v1.2.4", r.stdout)
        self.assertIn("mirror fw-v1.2.4", r.stdout)
        with open(os.path.join(self.out, "SHA256SUMS")) as f:
            self.assertEqual(len(f.read().splitlines()), 1)
        self.assertNotEqual(self.run_release("fw", "1.2.4").returncode, 0)  # output dir no longer fresh

    def test_web_assets(self):
        git(self.root, "tag", "web-v0.3.1")
        os.remove(os.path.join(self.bin, "idf.py"))  # the web flow needs no firmware build
        r = self.run_release("web", "0.3.1")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sorted(os.listdir(self.out)), ["SHA256SUMS", "can-sniffer-web-0.3.1.bin"])
        self.assertIn("gh release create web-v0.3.1", r.stdout)
        self.assertIn("mirror web-v0.3.1", r.stdout)
        with open(os.path.join(self.out, "can-sniffer-web-0.3.1.bin"), "rb") as f:
            b = f.read()
        self.assertEqual(b[:4], b"CWWB")
        self.assertEqual(b[40:56].rstrip(b"\0"), b"0.3.1")  # version field
        self.assertEqual(int.from_bytes(b[56:58], "little"), 3)  # firmware API from utilities.h
        self.assertEqual(int.from_bytes(b[60:64], "little"), 0xFFFFFFFF)  # sequence left to the device
        self.assertEqual(b[64:], b"gzip-payload")
        with open(os.path.join(self.out, "SHA256SUMS")) as f:
            self.assertEqual(len(f.read().splitlines()), 1)
        self.assertNotEqual(self.run_release("web", "0.3.1").returncode, 0)


class MirrorStep(unittest.TestCase):
    kind = "fw"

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
        with open(os.path.join(self.src, "can-sniffer-fw-1.2.4.bin"), "wb") as f:
            f.write(b"fw")
        subprocess.run("sha256sum can-sniffer-fw-1.2.4.bin > SHA256SUMS", shell=True, cwd=self.src, check=True)
        self.env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")

    def tearDown(self):
        self.tmp.cleanup()

    def mirror(self, tag="fw-v1.2.4", work=None):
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
        self.assertEqual(sorted(os.listdir(os.path.join(work, "fw-v1.2.4"))),
                         ["SHA256SUMS", "can-sniffer-fw-1.2.4.bin"])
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
        r, work3 = self.mirror("fw-v1.2.5", os.path.join(self.tmp.name, "work3"))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(os.path.isfile(os.path.join(work3, "fw-v1.2.4/SHA256SUMS")))
        self.assertTrue(os.path.isfile(os.path.join(work3, "fw-v1.2.5/SHA256SUMS")))

    def test_web_directory_sits_next_to_fw(self):
        r, work = self.mirror()
        self.push(work)
        os.makedirs(os.path.join(self.tmp.name, "websrc"))
        src = os.path.join(self.tmp.name, "websrc")
        with open(os.path.join(src, "can-sniffer-web-0.3.1.bin"), "wb") as f:
            f.write(b"web")
        subprocess.run("sha256sum can-sniffer-web-0.3.1.bin > SHA256SUMS", shell=True, cwd=src, check=True)
        r = subprocess.run(["bash", os.path.join(self.root, "tools/release.sh"), "mirror", "web-v0.3.1", "--from", src,
                            "--work", os.path.join(self.tmp.name, "w2"), "--remote", self.remote], capture_output=True, text=True, env=self.env)
        self.assertEqual(r.returncode, 0, r.stderr)
        w2 = os.path.join(self.tmp.name, "w2")
        self.assertEqual(sorted(os.listdir(os.path.join(w2, "web-v0.3.1"))), ["SHA256SUMS", "can-sniffer-web-0.3.1.bin"])
        self.assertTrue(os.path.isdir(os.path.join(w2, "fw-v1.2.4")))
        # a web tag needs the web asset, not the fw one
        self.assertIn("missing", self.mirror("web-v1.2.4", os.path.join(self.tmp.name, "w3"))[0].stderr)

    def test_refuses_bad_input(self):
        self.assertNotEqual(self.mirror("1.2.4")[0].returncode, 0)
        self.assertNotEqual(self.mirror("v1.2.4", os.path.join(self.tmp.name, "w8"))[0].returncode, 0)
        with open(os.path.join(self.src, "can-sniffer-fw-1.2.4.bin"), "ab") as f:
            f.write(b"x")
        r, _ = self.mirror()
        self.assertIn("does not match", r.stderr)
        os.remove(os.path.join(self.src, "SHA256SUMS"))
        self.assertIn("missing", self.mirror(work=os.path.join(self.tmp.name, "w9"))[0].stderr)


if __name__ == "__main__":
    unittest.main()
