#!/usr/bin/env python3
"""@file test_build_guard.py
@brief Проверки с подставными замерами без расходования ОЗУ. Запуск python3 scripts/test_build_guard.py
"""
import contextlib
import fcntl
import io
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import build_guard as guard


class BuildGuardTest(unittest.TestCase):
    """@brief Реальные короткие команды под контролем имитированных показаний WSL."""

    def setUp(self):
        """@brief Изолировать журнал и замеры от работающих сборок."""
        self.log = io.StringIO()
        self.enterContext(contextlib.redirect_stderr(io.StringIO()))
        self.memory = self.enterContext(patch.object(guard, "memory", return_value=(4096, 1024)))

    def test_refuse_start(self):
        """@brief При дефиците ОЗУ команда вообще не запускается."""
        self.memory.return_value = (2559, 2048)
        with patch.object(subprocess, "Popen") as start:
            self.assertEqual(guard.run(["make"], 2, self.log), 125)
            start.assert_not_called()

    def test_warn_and_recover(self):
        """@brief При умеренном дефиците сборка продолжается с прежним кодом выхода."""
        self.memory.side_effect = [(3000, 1024), (1900, 800)] + [(3000, 800)] * 10
        code = guard.run(["sh", "-c", "sleep 0.5; exit 7"], 2, self.log)
        self.assertEqual(code, 7)
        self.assertIn("Мало доступной", self.log.getvalue())
        self.assertIn("1900 МиБ", self.log.getvalue())

    def test_low_swap(self):
        """@brief Если подкачка заканчивается, остановить сборку раньше."""
        self.memory.side_effect = [(4096, 1024), (2000, 511)]
        self.assertEqual(guard.run(["sleep", "5"], 1, self.log), 125)

    def test_children(self):
        """@brief Остановить и потомка, игнорирующего TERM, сохранив соседний процесс."""
        with tempfile.TemporaryDirectory() as tmp, subprocess.Popen(["sleep", "10"]) as other:
            pid = Path(tmp) / "pid"
            self.memory.side_effect = [(4096, 1024), (1535, 2000)]
            try:
                command = ["sh", "-c", """trap '' TERM
sleep 10 &
echo $! > "$1"
wait""", "test", str(pid)]
                self.assertEqual(guard.run(command, 2, self.log), 125)
                self.assertIsNone(other.poll())
                # Завершённый потомок может кратко оставаться в /proc как зомби.
                state = Path("/proc") / pid.read_text().strip() / "stat"
                for _ in range(50):
                    try:
                        if state.read_text().split()[2] == "Z":
                            break
                    except FileNotFoundError:
                        break
                    time.sleep(0.01)
                else:
                    self.fail("Дочерний процесс всё ещё работает")
            finally:
                other.terminate()

    def test_parallelism(self):
        """@brief Проверить переменные среды и ограничение для прямого запуска Make."""
        with tempfile.TemporaryDirectory() as tmp:
            make = Path(tmp) / "make"
            make.write_text('#!/bin/sh\ntest "$1:$MAKEFLAGS:$CMAKE_BUILD_PARALLEL_LEVEL" = "-j1:-j1:1"\n')
            make.chmod(0o700)
            self.assertEqual(guard.run([str(make)], 1, self.log), 0)

    def test_lock(self):
        """@brief Две сборки не должны одновременно расходовать общий запас."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "guard.log"
            with path.open("a") as lock, patch.object(guard, "LOG", path), \
                    patch.object(sys, "argv", ["guard", "--", "true"]):
                fcntl.flock(lock, fcntl.LOCK_EX)
                self.assertEqual(guard.main(), 125)


if __name__ == "__main__":
    unittest.main()
