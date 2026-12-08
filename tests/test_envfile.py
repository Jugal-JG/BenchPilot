"""The .env file: local settings (the plan assistant's model and its API key) loaded at
startup. Real environment variables win, a missing file is fine, and no value is ever
printed. No real key or network is used: every key here is made up.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import types
from pathlib import Path

import pytest

from benchpilot.api import serve as serve_mod
from benchpilot.assistant import assistant_from_env
from benchpilot.envfile import load_env_file, parse, redact

ROOT = Path(__file__).resolve().parents[1]
FAKE_KEY = "AIzaFAKE-test-key-0123456789abcdef"


@pytest.fixture
def clean_env(monkeypatch):
    """No model settings in the environment during the test, and none left behind after it
    (loading a .env writes to os.environ directly)."""
    import os

    saved = dict(os.environ)
    for name in ("GOOGLE_API_KEY", "GEMINI_API_KEY", "BENCHPILOT_LLM"):
        os.environ.pop(name, None)
    yield monkeypatch
    os.environ.clear()
    os.environ.update(saved)


def write_env(tmp_path: Path, text: str, *, bom: bool = False, crlf: bool = False) -> Path:
    if crlf:
        text = text.replace("\n", "\r\n")
    p = tmp_path / ".env"
    p.write_bytes(("﻿" if bom else "").encode() + text.encode("utf-8"))
    return p


def test_env_file_is_loaded(tmp_path):
    env: dict[str, str] = {}
    p = write_env(tmp_path, f"# a comment\n\nBENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite\nGOOGLE_API_KEY={FAKE_KEY}\n")
    r = load_env_file(p, env)
    assert r.found and r.loaded == ["BENCHPILOT_LLM", "GOOGLE_API_KEY"]
    assert env == {"BENCHPILOT_LLM": "google_genai:gemini-3.5-flash-lite", "GOOGLE_API_KEY": FAKE_KEY}


def test_real_environment_wins_over_env_file(tmp_path):
    env = {"BENCHPILOT_LLM": "ollama:my-local-model"}
    r = load_env_file(write_env(tmp_path, "BENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite\n"), env)
    assert env["BENCHPILOT_LLM"] == "ollama:my-local-model"
    assert r.kept == ["BENCHPILOT_LLM"] and r.loaded == []


def test_missing_env_file_is_fine(tmp_path):
    env: dict[str, str] = {}
    r = load_env_file(tmp_path / ".env", env)
    assert not r.found and env == {} and "copy .env.example to .env" in r.summary()


def test_empty_key_is_skipped_not_set(tmp_path):
    env: dict[str, str] = {}
    r = load_env_file(write_env(tmp_path, "GOOGLE_API_KEY=\nBENCHPILOT_LLM=x:y\n"), env)
    assert "GOOGLE_API_KEY" not in env and r.empty == ["GOOGLE_API_KEY"]


def test_notepad_file_with_bom_and_crlf(tmp_path):
    env: dict[str, str] = {}
    load_env_file(write_env(tmp_path, f"GOOGLE_API_KEY={FAKE_KEY}\nBENCHPILOT_LLM=a:b\n", bom=True, crlf=True), env)
    assert env == {"GOOGLE_API_KEY": FAKE_KEY, "BENCHPILOT_LLM": "a:b"}


def test_line_formats():
    pairs, bad = parse('export A=1\nB = "two words # not a comment"\nC=\'x\'\nD=plain # comment\n'
                       "E=a#b\nnot a line\n9X=bad name\nF=\"unclosed\n")
    assert dict(pairs) == {"A": "1", "B": "two words # not a comment", "C": "x", "D": "plain", "E": "a#b"}
    assert bad == [6, 7, 8]


def test_summary_and_console_never_show_values(tmp_path, clean_env, capsys):
    write_env(tmp_path, f"GOOGLE_API_KEY={FAKE_KEY}\nBENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite\noops\n")
    r = serve_mod.load_local_env(tmp_path)
    out = capsys.readouterr().out
    assert "GOOGLE_API_KEY" in out and "BENCHPILOT_LLM" in out and "line(s) 3" in out
    assert FAKE_KEY not in out and "gemini" not in out  # names only, not even the harmless values
    assert FAKE_KEY not in r.summary()




def test_serve_startup_loads_env_and_never_prints_the_key(tmp_path, clean_env, capsys):
    """The startup lines of `serve` (settings + assistant status), with a model that fails to load
    and an error message that (badly) quotes the key: the key still doesn't reach the console."""
    import langchain_core  # noqa: F401  (the assistant's own dependency)

    fake = types.ModuleType("langchain.chat_models")

    def init_chat_model(spec, **kw):
        import os
        raise ValueError(f"the provider refused key {os.environ['GOOGLE_API_KEY']}")

    fake.init_chat_model = init_chat_model
    clean_env.setitem(sys.modules, "langchain", types.ModuleType("langchain"))
    clean_env.setitem(sys.modules, "langchain.chat_models", fake)
    write_env(tmp_path, f"GOOGLE_API_KEY={FAKE_KEY}\nBENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite\n")

    serve_mod.load_local_env(tmp_path)
    import os
    assert os.environ["GOOGLE_API_KEY"] == FAKE_KEY  # loaded for the provider's package to read
    manager = types.SimpleNamespace(plans_dir=tmp_path / "plans", root=tmp_path)
    serve_mod.build_app(manager, None)
    out = capsys.readouterr().out
    assert "Plan assistant: off" in out and "***" in out
    assert FAKE_KEY not in out


def test_model_loads_from_env_file_when_provider_is_installed(tmp_path, clean_env):
    """With requirements-llm.txt installed, the .env.example settings plus a (fake) key load
    Gemini 3.5 Flash-Lite. Skipped where the optional packages aren't installed (e.g. CI).
    No request is sent: loading a model doesn't call the API."""
    pytest.importorskip("langchain.chat_models")
    pytest.importorskip("langchain_google_genai")
    text = (ROOT / ".env.example").read_text(encoding="utf-8").replace("GOOGLE_API_KEY=", f"GOOGLE_API_KEY={FAKE_KEY}")
    load_env_file(write_env(tmp_path, text))
    a = assistant_from_env()
    assert a.available, a.reason
    assert a.model_name == "google_genai:gemini-3.5-flash-lite"


def test_redact_hides_secret_looking_values():
    env = {"GOOGLE_API_KEY": FAKE_KEY, "BENCHPILOT_LLM": "google_genai:gemini-3.5-flash-lite"}
    assert redact(f"bad key {FAKE_KEY}!", env) == "bad key ***!"
    assert redact("google_genai:gemini-3.5-flash-lite", env) == "google_genai:gemini-3.5-flash-lite"


def test_env_example_has_the_model_and_an_empty_key():
    pairs, bad = parse((ROOT / ".env.example").read_text(encoding="utf-8"))
    d = dict(pairs)
    assert bad == [] and d["BENCHPILOT_LLM"] == "google_genai:gemini-3.5-flash-lite" and d["GOOGLE_API_KEY"] == ""


@pytest.mark.skipif(shutil.which("git") is None or not (ROOT / ".git").exists(), reason="needs a git checkout")
def test_env_is_ignored_and_env_example_is_tracked():
    def git(*args: str) -> subprocess.CompletedProcess:
        return subprocess.run(["git", "-c", f"safe.directory={ROOT}", *args], cwd=ROOT,
                              capture_output=True, text=True)

    assert git("check-ignore", "-q", "--no-index", ".env").returncode == 0
    assert git("check-ignore", "-q", "--no-index", ".env.local").returncode == 0
    assert git("check-ignore", "-q", "--no-index", ".env.example").returncode == 1
    tracked = git("ls-files", "--error-unmatch", ".env.example")
    assert tracked.returncode == 0, ".env.example should be committed"
    assert git("ls-files", "--error-unmatch", ".env").returncode != 0, ".env must never be committed"
