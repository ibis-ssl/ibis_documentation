#!/usr/bin/env python3
"""取得した文書の相対リンクを、公開サイトで開けるリンクに直す（fetch_docs.sh から呼ぶ）。

- ibis-ssl/specs サブモジュール配下 -> docs/specs への相対パス
- 取得済みのファイル -> そのまま（README を持つディレクトリはその README）
- 取得していないファイル・ディレクトリ -> GitHub の URL（画像は raw）
- 元のリポジトリにもないもの -> 変更せず警告

あわせて、GitHub と表示が変わる「#番号」をエスケープする。
- zensical.toml の magiclink は #番号 を crane の Issue につなぐため、crane 以外では無効にする
- 行頭の「#53 は…」は、空白がなくても見出しとして扱われるため、本文に戻す
"""

import configparser
import os
import posixpath
import re
import sys
from pathlib import Path
from urllib.parse import quote, unquote

FENCE = re.compile(r"^\s*(?:>\s*)*(?:[-*+]\s+|\d+\.\s+)?(`{3,}|~{3,})(.*)$")
# インラインコードは読み飛ばし、リンク・参照定義・HTML 属性の URL だけを置き換える
LINK = re.compile(
    r"(?P<code>(?P<tick>(?<!`)`+(?!`)).+?(?<!`)(?P=tick)(?!`))"
    r"|(?P<pre>\]\(\s*<)(?P<angle>[^>\n]+)(?=>)"
    r"|(?P<pre2>\]\(\s*)(?P<inline>(?:[^\s()<>]|\([^\s()]*\))+)"
    r"|(?P<pre3>^\s{0,3}\[[^\]^][^\]]*\]:\s*<?)(?P<ref>[^\s>]+)"
    r"|(?P<pre4>\b(?:src|href)=\")(?P<attr>[^\"]+)"
    r"|(?P<url>https?://[^\s<>()]+)"
    r"|(?P<issue>(?<![A-Za-z0-9_&#\\])(?<!=[\"'])#(?=\d))"
)
FALSE_HEADING = re.compile(r"^(\s*(?:(?:[-*+]|\d+\.|>)\s+)*)#(?=\d)")
IMAGES = (".png", ".jpg", ".jpeg", ".gif", ".webp", ".svg")
EXTERNAL = re.compile(r"^(?:[a-zA-Z][a-zA-Z0-9+.-]*:|//|#|/)")


class Repo:
    def __init__(self, root, name, branch, src, dest):
        self.name, self.branch = name, branch
        self.src = "" if src == "." else src
        self.dest = dest
        self.out = root / "out" / dest
        self.types = {"": "tree"}
        for entry in (root / f"{name}.tree").read_bytes().decode().split("\0"):
            if entry:
                meta, path = entry.split("\t", 1)
                self.types[path] = meta.split()[1]
        modules = configparser.ConfigParser()
        modules.read_string(
            re.sub(r"(?m)^\s+", "", (root / f"{name}.gitmodules").read_text())
        )
        self.specs = [
            m["path"]
            for m in (modules[s] for s in modules.sections())
            if re.search(r"ibis-ssl/specs(?:\.git)?/?$", m["url"])
        ]

    def published(self, path):
        """リポジトリ内のパスに対応する取得済みファイルの、docs/ からのパスを返す"""
        if self.src and path != self.src and not path.startswith(self.src + "/"):
            return None
        rel = posixpath.relpath(path or ".", self.src or ".")
        for candidate in (rel, posixpath.join(rel, "README.md"), posixpath.join(rel, "index.md")):
            if (self.out / candidate).is_file():
                return posixpath.normpath(posixpath.join(self.dest, candidate))
        return None


def rewrite(target, repo, file_path, page, specs_root, warnings):
    if EXTERNAL.match(target):
        return target
    raw, sep, suffix = re.match(r"([^#?]*)([#?]?)(.*)", target, re.S).groups()
    if not raw:
        return target
    path = posixpath.normpath(posixpath.join(posixpath.dirname(file_path), unquote(raw)))
    path = "" if path == "." else path
    new = None
    for module in repo.specs:
        if path == module or path.startswith(module + "/"):
            inner = posixpath.relpath(path, module)
            inner = "README.md" if inner == "." else inner
            if (specs_root / inner).is_dir():
                new = f"https://github.com/ibis-ssl/specs/tree/main/{quote(inner)}"
            elif (specs_root / inner).is_file():
                new = quote(posixpath.relpath(f"docs/specs/{inner}", posixpath.dirname(page)))
            break
    else:
        found = repo.published(path)
        if found:
            new = quote(posixpath.relpath(found, posixpath.dirname(page)))
        elif path in repo.types:
            kind = "blob" if repo.types[path] == "blob" else "tree"
            if path.lower().endswith(IMAGES):
                kind = "raw"  # blob の URL は HTML を返すため、埋め込みで表示できない
            new = f"https://github.com/ibis-ssl/{repo.name}/{kind}/{repo.branch}/{quote(path)}"
    if new is None:
        warnings.append(f"{repo.name}/{file_path}: {target}")
        return target
    return new + sep + suffix


def page_url(target):
    """.md への相対リンクを、ビルド後のページの URL（末尾が / の形）に直す"""
    if EXTERNAL.match(target):
        return target
    return re.sub(
        r"^([^#?]*?)(?:(?<![^/])(?:README|index)|(?<=[^/]))\.md(?=[#?]|$)",
        lambda m: (m[1].rstrip("/") or ".") + "/",
        target,
    )


def convert(text, replace, issue_links):
    def substitute(match):
        if match.group("code") or match.group("url"):
            return match.group(0)
        if match.group("issue"):
            return "#" if issue_links else r"\#"
        for prefix, name in (("pre", "angle"), ("pre2", "inline"), ("pre3", "ref"), ("pre4", "attr")):
            if match.group(name) is not None:
                return match.group(prefix) + replace(match.group(name))

    lines, fence = [], None
    for line in text.split("\n"):
        marker = FENCE.match(line)
        if fence:
            if marker and marker[1].startswith(fence) and not marker[2].strip():
                fence = None
        elif marker and not (marker[1][0] == "`" and "`" in marker[2]):
            fence = marker[1]
        else:
            line = FALSE_HEADING.sub(r"\1\\#", LINK.sub(substitute, line))
        lines.append(line)
    return "\n".join(lines)


def main():
    root = Path(sys.argv[1])
    warnings = []
    for row in (root / "sources.tsv").read_text().splitlines():
        repo = Repo(root, *row.split("\t"))
        for file in sorted(repo.out.rglob("*.md")):
            rel = file.relative_to(repo.out).as_posix()
            file_path = posixpath.join(repo.src, rel)
            page = posixpath.join(repo.dest, rel)
            specs_root = root / "out/docs/specs"
            text = file.read_bytes().decode()
            new = convert(
                text,
                lambda t: rewrite(t, repo, file_path, page, specs_root, warnings),
                issue_links=repo.name == "crane",
            )
            if new != text:
                file.write_bytes(new.encode())
        # HTML はそのまま公開されるため、リンク先だけをビルド後の URL に合わせる
        for file in sorted(repo.out.rglob("*.html")):
            rel = file.relative_to(repo.out).as_posix()
            file_path = posixpath.join(repo.src, rel)
            page = posixpath.join(repo.dest, rel)
            text = file.read_bytes().decode()
            new = re.sub(
                r"(\b(?:src|href)=\")([^\"]+)",
                lambda m: m[1]
                + page_url(rewrite(m[2], repo, file_path, page, specs_root, warnings)),
                text,
            )
            file.write_bytes(new.encode())
    prefix = "::warning::" if os.environ.get("GITHUB_ACTIONS") else "warning: "
    if warnings:
        print(f"{prefix}元のリポジトリにも存在しないリンク先: {len(warnings)} 件")
        print("\n".join(f"  {w}" for w in warnings))


if __name__ == "__main__":
    main()
