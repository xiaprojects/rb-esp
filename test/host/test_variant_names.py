"""The names of the firmware variants, and the versions a release may have.

An update is found by the image name, so BuildMachine-2.0.sh and BuildMachine-2.0.bat must build the same
images under the same names. No compiler and no ESP-IDF: it reads the scripts and the templates, and runs
BuildMachine-2.0.sh where it builds nothing.

    python3 test/host/test_variant_names.py
"""
import os
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
PREFIX = "BuildMachine-Template-"

# Product 5 in a file named RB-02. They are built and released, as RB-05-*, so they keep their file name
# until the maintainer decides. Take a line away when its template is renamed; do not add one.
KNOWN_WRONG_NAMES = {
    "RB-02-NONTOUCH-30hz-TRAFFIC-2.8",
    "RB-02-NONTOUCH-30hz-TRAFFICDIAG-2.8",
    "RB-02-TOUCH-30hz-TRAFFIC-1.7",
    "RB-02-TOUCH-30hz-TRAFFIC-2.1",
    "RB-02-TOUCH-30hz-TRAFFIC-2.8",
    "RB-02-TOUCH-30hz-TRAFFIC-3.5",
    "RB-02-TOUCH-30hz-TRAFFIC-4.0",
    "RB-02-TOUCH-30hz-TRAFFICDIAG-1.7",
    "RB-02-TOUCH-30hz-TRAFFICDIAG-2.1",
    "RB-02-TOUCH-30hz-TRAFFICDIAG-2.8",
    "RB-02-TOUCH-30hz-TRAFFICDIAG-3.5",
    "RB-02-TOUCH-30hz-TRAFFICDIAG-4.0",
}


def read(*path):
    with open(os.path.join(ROOT, *path), encoding="utf-8", errors="replace") as f:
        return f.read()


def images(script):
    """(image name, template, follows the pixel clock) of each build line, in order"""
    if script.endswith(".bat"):
        line = r'^\s*call :build (\S+) "main\\RB\\BuildMachine-Template-([^"]*)" "([^"]*)" app( %%P)?\s*$'
    else:
        line = r'^\s*build ([A-Z]\S*) "\$(?:\{T\}|T)([^"]*)" "([^"]*)" app( "\$P")?\s*$'
    return [(out + name, source + name, bool(clock)) for name, source, out, clock in re.findall(line, read(script), re.M)]


def product_line(template):
    found = re.findall(r"^\s*#define\s+RB_PRODUCT_LINE\s+(\d+)", read("main", "RB", PREFIX + template + ".h"), re.M)
    return int(found[-1]) if found else None


def templates():
    names = sorted(os.listdir(os.path.join(ROOT, "main", "RB")))
    return [n[len(PREFIX):-2] for n in names if n.startswith(PREFIX) and n.endswith(".h")]


class Names(unittest.TestCase):
    maxDiff = None

    def test_every_build_line_is_understood(self):
        for script, start in (("BuildMachine-2.0.sh", r"^\s*build [A-Z]"), ("BuildMachine-2.0.bat", r"^\s*call :build ")):
            self.assertEqual(len(re.findall(start, read(script), re.M)), len(images(script)), script)
            self.assertGreater(len(images(script)), 0, script)

    def test_each_name_once(self):
        for script in ("BuildMachine-2.0.sh", "BuildMachine-2.0.bat"):
            names = [name for name, _, _ in images(script)]
            self.assertEqual([], sorted({n for n in names if names.count(n) > 1}), script)

    def test_both_scripts_build_the_same(self):
        self.assertEqual(sorted(images("BuildMachine-2.0.sh")), sorted(images("BuildMachine-2.0.bat")))

    def test_every_built_template_exists(self):
        have = set(templates())
        for script in ("BuildMachine-2.0.sh", "BuildMachine-2.0.bat"):
            self.assertEqual([], [t for _, t, _ in images(script) if t not in have], script)
        for script in ("BuildMachine.bat", "BuildMachine-ems.bat", "BuildMachine-Blackscreen.bat"):
            used, name = [], None
            for line in read(script).splitlines():
                found = re.match(r'\s*set "TEMPLATE=([^"]+)"', line)
                name = found.group(1) if found else name
                found = re.match(r"\s*copy /Y main\\RB\\BuildMachine-Template-(\S*)%TEMPLATE%\.h ", line)
                if found:
                    used.append(found.group(1) + name)
            self.assertGreater(len(used), 0, script)
            self.assertEqual([], [t for t in used if t not in have], script)

    def test_the_image_name_carries_its_product(self):
        for name, template, _ in images("BuildMachine-2.0.sh"):
            found = re.match(r"RB-(\d+)-", name)
            if found:  # the DIAG images have no product in their name
                self.assertEqual(int(found.group(1)), product_line(template), name)

    def test_the_template_name_carries_its_product(self):
        wrong = {t for t in templates() if re.match(r"RB-\d+-", t) and int(t[3:5]) != product_line(t)}
        self.assertEqual(sorted(KNOWN_WRONG_NAMES), sorted(wrong))


@unittest.skipUnless(shutil.which("bash") and shutil.which("git") and os.name == "posix", "needs bash and git")
class Script(unittest.TestCase):
    def run_script(self, folder, *patterns, **env):
        return subprocess.run(["bash", os.path.join(folder, "BuildMachine-2.0.sh"), *patterns], text=True, timeout=60,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                              env={**os.environ, "RB_COMMERCIAL_DIR": "OFF", "PIXEL_CLOCKS": "20", **env})

    def test_the_script_lists_what_was_read_here(self):
        done = self.run_script(ROOT, LIST_ONLY="1")
        self.assertEqual(0, done.returncode, done.stderr)
        self.assertEqual(sorted(n for n, _, _ in images("BuildMachine-2.0.sh")), sorted(done.stdout.split()))

    def build_nothing(self, tag, commits_after=0):
        """The script at that tag, in a repository of its own, with an idf.py that must not be called"""
        with tempfile.TemporaryDirectory() as folder:
            os.makedirs(os.path.join(folder, "main", "RB"))
            os.makedirs(os.path.join(folder, "bin"))
            shutil.copy(os.path.join(ROOT, "BuildMachine-2.0.sh"), folder)
            open(os.path.join(folder, "main", "RB", "BuildMachine.h"), "w").close()
            with open(os.path.join(folder, "bin", "idf.py"), "w") as f:
                f.write("#!/bin/sh\nexit 1\n")
            os.chmod(f.name, 0o755)
            git = ["git", "-C", folder, "-c", "user.name=test", "-c", "user.email=test@localhost",
                   "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false"]
            commit = [*git, "commit", "-q", "--allow-empty", "-m", "test"]
            subprocess.run([*git, "init", "-q"], check=True)
            subprocess.run(commit, check=True)
            if tag:
                subprocess.run([*git, "tag", tag], check=True)
            for _ in range(commits_after):
                subprocess.run(commit, check=True)
            return self.run_script(folder, "no-such-variant", PATH=os.path.join(folder, "bin") + os.pathsep + os.environ["PATH"])

    def test_a_release_with_a_part_above_9_is_refused(self):
        for tag in ("1.7.10", "1.10.0", "10.0.0", "1.1.30"):
            done = self.build_nothing(tag)
            self.assertNotEqual(0, done.returncode, tag)
            self.assertIn(tag, done.stderr)
            self.assertIn("one digit", done.stderr)

    def test_every_other_version_builds(self):
        for tag, commits_after in (("1.7.4", 0), ("9.9.9", 0), ("1.7.4", 1), ("1.7.10", 1), ("1.7.10-rc1", 0), (None, 0)):
            done = self.build_nothing(tag, commits_after)
            self.assertEqual(0, done.returncode, (tag, commits_after, done.stderr))


if __name__ == "__main__":
    unittest.main()
