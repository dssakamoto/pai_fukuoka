"""秘密情報がリポジトリに入っていないことの検査 (TASK-0048 / NFR-03)。

追跡されているテキストファイルに、API キーなどの形式の文字列が無いこと、.env が追跡されていないこと、
.env.example が変数名だけ (値が空) であることを保証する。履歴全体の走査は、提出前に一度手元で行う (docs/notes/secrets-check.md)。
検査の正しさ自体を、実行時に組み立てた偽のキーで確かめる (テストの中にキーらしい文字列を直書きしない)。
"""

import re
import subprocess

import pytest

from so101_vlm.robot.model_paths import REPO_ROOT

# 既知のキー・トークンの形式 (値の長さまで見る。短い例示は対象外)
PATTERNS = {
    "anthropic": re.compile(r"sk-ant-[A-Za-z0-9_-]{20,}"),
    "openai": re.compile(r"sk-(?:proj-)?[A-Za-z0-9_-]{32,}"),
    "google": re.compile(r"AIza[0-9A-Za-z_-]{35}"),
    "github": re.compile(r"gh[pousr]_[A-Za-z0-9]{36}|github_pat_[A-Za-z0-9_]{50,}"),
    "slack": re.compile(r"xox[baprs]-[A-Za-z0-9-]{10,}"),
    "private_key": re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
}
SKIP_PREFIXES = ("assets/so101/", ".venv/", ".git/")  # 取得した外部モデル (メッシュ等)。テキストでも秘密は入らない
SKIP_NAMES = {"uv.lock"}  # ハッシュが大量に並ぶ。キーの形式には当たらないが、読む価値がない


def find_secrets(text: str) -> list[str]:
    """【機能概要】: text に含まれるキー・トークンの種類を返す (値は返さない) 🔵"""
    return [name for name, pattern in PATTERNS.items() if pattern.search(text)]


def _tracked_text_files() -> list[str]:
    try:
        out = subprocess.run(["git", "ls-files", "-z"], cwd=REPO_ROOT, capture_output=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("git が使えないため、追跡ファイルを列挙できません")
    return [p for p in out.decode("utf-8").split("\0") if p and not p.startswith(SKIP_PREFIXES) and p.rsplit("/", 1)[-1] not in SKIP_NAMES]


# =============================================================== 検査自体の確認 (偽のキーを実行時に組み立てる)
@pytest.mark.parametrize(
    "name, text",
    [
        ("anthropic", "key = '" + "sk-" + "ant-" + "a" * 40 + "'"),
        ("openai", "OPENAI_API_KEY=" + "sk-" + "b" * 48),
        ("openai", "OPENAI_API_KEY=" + "sk-" + "proj-" + "c" * 40),
        ("google", "GEMINI_API_KEY=" + "AI" + "za" + "d" * 35),
        ("github", "token " + "gh" + "p_" + "e" * 36),
        ("private_key", "-----BEGIN " + "RSA PRIVATE KEY" + "-----"),
    ],
)
def test_the_scanner_detects_fake_keys(name, text):
    assert name in find_secrets(text)


@pytest.mark.parametrize(
    "text", ["OPENAI_API_KEY=", "OPENAI_API_KEY=   ", "sk-short", "the AIza prefix alone", "SECRET_KEY=super-secret-value"]
)
def test_the_scanner_ignores_empty_values_and_short_examples(text):
    assert find_secrets(text) == []


# =============================================================== リポジトリ
def test_no_tracked_file_contains_a_key():
    hits = []
    for rel in _tracked_text_files():
        try:
            text = (REPO_ROOT / rel).read_text(encoding="utf-8")
        except (UnicodeDecodeError, OSError):
            continue  # バイナリ (画像・動画など)
        kinds = find_secrets(text)
        if kinds:
            hits.append(f"{rel}: {kinds}")  # 値は表示しない
    assert not hits, f"キーらしい文字列が追跡ファイルにあります: {hits}"


def test_dotenv_is_not_tracked_and_is_ignored():
    tracked = _tracked_text_files()
    assert ".env" not in tracked and not any(p.endswith("/.env") for p in tracked)
    ignored = (REPO_ROOT / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert ".env" in [line.strip() for line in ignored]


def test_env_example_has_variable_names_only():
    lines = (REPO_ROOT / ".env.example").read_text(encoding="utf-8").splitlines()
    assignments = [line for line in lines if "=" in line and not line.lstrip().startswith("#")]
    assert assignments, ".env.example に変数名がありません"
    assert all(line.split("=", 1)[1].strip() == "" for line in assignments), "値が入っています (変数名だけにする)"
    assert {"ANTHROPIC_API_KEY", "OPENAI_API_KEY", "GEMINI_API_KEY"} <= {line.split("=", 1)[0] for line in assignments}
