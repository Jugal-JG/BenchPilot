"""Read a `.env` file (NAME=value lines) into the environment, for local settings
such as the plan assistant's model and its provider's API key.

    copy .env.example .env      (Ubuntu: cp .env.example .env), then fill in .env

Rules, kept small on purpose:
- Variables already set in the real environment win: `.env` never overrides them.
- An empty value (`GOOGLE_API_KEY=`) is skipped, as if the line weren't there.
- Lines are NAME=value; `export NAME=value` also works. Blank lines and lines
  starting with # are ignored. A value may be in "double" or 'single' quotes;
  an unquoted value ends at " #" (a comment after it). No ${VAR} expansion.
- The file may be saved by Notepad (UTF-8 with a byte order mark, CRLF line ends).
- A missing `.env` is fine: nothing is loaded.

Nothing here prints, logs or returns a value: callers only get the names that
were loaded and the line numbers that were skipped, so a key can't leak through
the console or the run logs. `.env` is git-ignored; only `.env.example` (with no
key in it) is committed.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import MutableMapping

FILENAME = ".env"
_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*\Z")
_SECRET_HINTS = ("KEY", "TOKEN", "SECRET", "PASSWORD")


@dataclass
class EnvFileResult:
    path: Path
    found: bool = False
    loaded: list[str] = field(default_factory=list)      # names set from the file
    kept: list[str] = field(default_factory=list)        # names already in the environment (they win)
    empty: list[str] = field(default_factory=list)       # names left empty in the file (skipped)
    bad_lines: list[int] = field(default_factory=list)   # line numbers that aren't NAME=value

    def summary(self) -> str:
        """One line for the console: names only, never values."""
        if not self.found:
            return f"no {self.path.name} file (optional: copy .env.example to .env)"
        parts = [f"loaded {', '.join(self.loaded) if self.loaded else 'nothing'} from {self.path.name}"]
        if self.kept:
            parts.append(f"kept from your environment: {', '.join(self.kept)}")
        if self.empty:
            parts.append(f"empty, skipped: {', '.join(self.empty)}")
        if self.bad_lines:
            parts.append(f"ignored line(s) {', '.join(map(str, self.bad_lines))} (not NAME=value)")
        return "; ".join(parts) + " (values not shown)"


def parse(text: str) -> tuple[list[tuple[str, str]], list[int]]:
    """(name, value) pairs in file order, and the numbers of lines that didn't parse."""
    pairs: list[tuple[str, str]] = []
    bad: list[int] = []
    for n, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        name, sep, value = line.partition("=")
        name = name.strip()
        if not sep or not _NAME.match(name):
            bad.append(n)
            continue
        value = value.strip()
        if value[:1] in ("'", '"'):
            quote = value[0]
            end = value.find(quote, 1)
            if end == -1:
                bad.append(n)
                continue
            value = value[1:end]
        else:
            value = re.split(r"\s+#", value, maxsplit=1)[0].rstrip()
        pairs.append((name, value))
    return pairs, bad


def load_env_file(path: str | Path, environ: MutableMapping[str, str] | None = None) -> EnvFileResult:
    """Put the file's variables into `environ` (default: os.environ) unless already set there."""
    environ = os.environ if environ is None else environ
    path = Path(path)
    result = EnvFileResult(path)
    try:
        text = path.read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        return result
    result.found = True
    pairs, result.bad_lines = parse(text)
    for name, value in pairs:
        if name in result.loaded or name in result.empty:
            continue  # a name given twice: the first line counts
        if name in environ:
            if name not in result.kept:
                result.kept.append(name)
        elif value == "":
            if name not in result.empty:
                result.empty.append(name)
        else:
            environ[name] = value
            if name not in result.loaded:
                result.loaded.append(name)
    return result


def secret_values(environ: MutableMapping[str, str] | None = None) -> list[str]:
    """Values of variables whose names look secret (…KEY, …TOKEN…), for redaction."""
    environ = os.environ if environ is None else environ
    return [v for k, v in environ.items()
            if len(v) >= 6 and any(h in k.upper() for h in _SECRET_HINTS)]


def redact(text: str, environ: MutableMapping[str, str] | None = None) -> str:
    """`text` with any secret-looking variable's value replaced by ***."""
    for v in sorted(secret_values(environ), key=len, reverse=True):
        text = text.replace(v, "***")
    return text
