"""Session logs for developing the app further.

Each run writes one log file to the system temp folder
(``%TEMP%\\OpenArchSweptPaths\\logs`` on Windows). The newest 30 are kept.
Uncaught errors and Qt warnings are logged too, and after a hard crash the
Python call stack is written to the end of the file.
"""

from __future__ import annotations

import datetime
import faulthandler
import logging
import os
import sys
import tempfile
import traceback
from pathlib import Path

ROOT = Path(tempfile.gettempdir()) / "OpenArchSweptPaths"
LOG_DIR = ROOT / "logs"
AUTOSAVE_DIR = ROOT / "autosave"
KEEP = 30

log = logging.getLogger("openarchsp")
_log_file: Path | None = None


def setup_logging() -> Path | None:
    """Start this session's log file; returns its path (None if logging could not start)."""
    global _log_file
    if _log_file is not None:
        return _log_file
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        old = sorted(LOG_DIR.glob("openarch-*.log"), key=lambda p: p.stat().st_mtime)
        for stale in old[:-KEEP]:
            try:
                stale.unlink()
            except OSError:
                pass
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        path = LOG_DIR / f"openarch-{stamp}-{os.getpid()}.log"
        handler = logging.FileHandler(path, encoding="utf-8")
    except OSError:
        return None
    handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s"))
    log.addHandler(handler)
    log.setLevel(logging.DEBUG)
    _log_file = path
    try:
        faulthandler.enable(handler.stream)
    except (OSError, ValueError):
        pass
    from openarchsp import __version__
    log.info("OpenArch Swept Paths %s · Python %s · %s", __version__, sys.version.split()[0], sys.platform)

    previous = sys.excepthook

    def excepthook(kind, value, tb):
        log.error("Uncaught error:\n%s", "".join(traceback.format_exception(kind, value, tb)))
        previous(kind, value, tb)

    sys.excepthook = excepthook
    try:
        from PySide6.QtCore import QtMsgType, qInstallMessageHandler

        levels = {QtMsgType.QtDebugMsg: logging.DEBUG, QtMsgType.QtInfoMsg: logging.INFO,
                  QtMsgType.QtWarningMsg: logging.WARNING, QtMsgType.QtCriticalMsg: logging.ERROR,
                  QtMsgType.QtFatalMsg: logging.CRITICAL}

        def qt_messages(kind, _context, message):
            log.log(levels.get(kind, logging.INFO), "Qt: %s", message)

        qInstallMessageHandler(qt_messages)
    except Exception:  # pragma: no cover - logging must never stop the app
        pass
    return path
