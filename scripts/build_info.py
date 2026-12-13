"""Подставляет в прошивку короткий хэш коммита (поле build_id сообщения Info)."""
import subprocess

Import("env")  # noqa: F821 - объект сборки PlatformIO

try:
    short_hash = subprocess.check_output(
        ["git", "rev-parse", "--short=8", "HEAD"], cwd=env["PROJECT_DIR"], text=True  # noqa: F821
    ).strip()
    build_id = int(short_hash, 16)
except (OSError, subprocess.CalledProcessError, ValueError):
    build_id = 0

env.Append(CPPDEFINES=[("FW_BUILD_ID", "0x%08Xu" % build_id)])  # noqa: F821
