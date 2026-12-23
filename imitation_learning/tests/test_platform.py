"""Windows·Linux 차이를 다루는 코드 시험 (하드웨어 없이): python imitation_learning/tests/test_platform.py"""

import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import il_common
from il_hw import KeyReader


class TestPorts(unittest.TestCase):
    def test_empty_linux_ports_are_hidden(self):
        from types import SimpleNamespace as P
        from unittest import mock
        from so101_common import serial_ports
        found = [P(device="/dev/ttyS5", hwid="n/a"), P(device="COM3", hwid="USB"), P(device="COM1", hwid="n/a"),
                 P(device="/dev/ttyS0", hwid="PNP0501"), P(device="/dev/ttyACM0", hwid="USB")]
        with mock.patch("serial.tools.list_ports.comports", return_value=found):
            self.assertEqual([p.device for p in serial_ports()], ["/dev/ttyACM0", "/dev/ttyS0", "COM1", "COM3"])


class TestConfig(unittest.TestCase):
    def load(self, windows, extra=""):
        text = (ROOT / "config.toml").read_text(encoding="utf-8") + extra
        keep = il_common.WINDOWS
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "c.toml"
            p.write_text(text, encoding="utf-8")
            il_common.WINDOWS = windows
            try:
                return il_common.load_config(p)
            finally:
                il_common.WINDOWS = keep

    def test_each_os_gets_its_own_values(self):
        win, lin = self.load(True), self.load(False)
        self.assertEqual((win.robot["follower_port"], win.robot["leader_port"]), ("COM3", "COM3"))
        self.assertEqual({c["name"]: c["index"] for c in win.cameras}, {"front": 2, "wrist": 1})
        self.assertTrue(lin.robot["follower_port"].startswith("/dev/"))
        self.assertEqual(win.robot["follower_id"], lin.robot["follower_id"])
        # 카메라 이름과 순서는 학습한 모델과 맞아야 하므로 OS가 달라도 같다
        self.assertEqual([c["name"] for c in win.cameras], [c["name"] for c in lin.cameras])
        self.assertFalse({"windows", "linux"} & (set(win) | set(lin)))

    def test_unknown_camera_is_rejected(self):
        with self.assertRaises(SystemExit):
            self.load(True, "\n[windows.cameras]\nfrnt = 3\n")

    def test_python_exists(self):
        self.assertTrue(il_common.PYTHON.exists())
        self.assertEqual(subprocess.call([str(il_common.PYTHON), "-c", ""]), 0)


@unittest.skipIf(os.name == "nt", "Windows는 msvcrt를 쓴다")
class TestKeys(unittest.TestCase):
    def setUp(self):
        import pty
        self.master, slave = pty.openpty()
        self.pid = os.fork()
        if self.pid == 0:  # 새 터미널을 가진 자식이 키를 읽어 결과를 적는다
            import fcntl
            import termios
            os.setsid()
            fcntl.ioctl(slave, termios.TIOCSCTTY, 0)
            for fd in (0, 1, 2):
                os.dup2(slave, fd)
            sys.stdin = open(0, closefd=False)
            keys, end = KeyReader(), time.time() + 20
            os.write(1, b"ready\n") if keys.poll() is None else None
            while time.time() < end:
                if k := keys.poll():
                    os.write(1, f"<{k}>".encode())
                    if k == "quit":
                        KeyReader.release()
                        mode = termios.tcgetattr(0)[3]
                        os.write(1, b"<restored>" if mode & termios.ICANON and mode & termios.ECHO else b"<broken>")
                        os.write(1, f"<{input()}>".encode())
                        break
                time.sleep(0.01)
            os._exit(0)
        os.close(slave)
        self.out = b""
        self.wait(b"ready")

    def tearDown(self):
        os.close(self.master)
        os.waitpid(self.pid, 0)

    def wait(self, text):
        import select
        end = time.time() + 10
        while text not in self.out:
            self.assertLess(time.time(), end, (text, self.out))
            if select.select([self.master], [], [], 0.1)[0]:
                self.out += os.read(self.master, 1024)

    def test_keys(self):
        for sent, want in ((b"n", b"<next>"), (b"\x1b[C", b"<next>"), (b"\x1b[D", b"<redo>"), (b"R", b"<redo>"), (b" ", b"<next>")):
            self.out = b""
            os.write(self.master, sent)
            self.wait(want)
        self.out = b""
        os.write(self.master, b"\x1b[A")  # 위 화살표는 아무 일도 하지 않는다 (Esc로 읽으면 안 된다)
        time.sleep(0.2)
        os.write(self.master, b"\x1b")
        time.sleep(0.01)
        os.write(self.master, b"[C")      # 화살표가 두 번에 나뉘어 와도 Esc가 아니다
        self.wait(b"<next>")
        self.assertNotIn(b"quit", self.out)
        os.write(self.master, b"\x1b")
        self.wait(b"<restored>")
        os.write(self.master, b"y\n")     # 끝난 뒤 input()이 평소처럼 된다
        self.wait(b"<y>")


if __name__ == "__main__":
    unittest.main()
