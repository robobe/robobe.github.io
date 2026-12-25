import os
import pathlib
import re
import subprocess
from datetime import datetime, timedelta, timezone


def _frontmatter_and_intro(path):
    text = path.read_text(encoding="utf-8")
    title = path.stem.replace("_", " ").replace("-", " ").title()
    description = ""
    body = text
    if text.startswith("---\n") and text.count("---\n") >= 2:
        _, metadata, body = text.split("---\n", 2)
        for line in metadata.splitlines():
            if line.startswith("title:"):
                title = line.partition(":")[2].strip().strip("'\"")
            elif line.startswith("description:"):
                description = line.partition(":")[2].strip().strip("'\"")
    if not description:
        for paragraph in re.split(r"\n\s*\n", body):
            paragraph = re.sub(r"[#*_`!]", "", paragraph).strip()
            if paragraph and not paragraph.startswith(("- ", "<", "![")):
                description = " ".join(paragraph.split())
                break
    return title, description[:180].rstrip(" .,;:") + ("..." if len(description) > 180 else "")


def _latest_doc_times(docs_dir):
    repo_dir = pathlib.Path(
        subprocess.check_output(["git", "rev-parse", "--show-toplevel"], text=True).strip()
    )
    docs_prefix = docs_dir.relative_to(repo_dir)
    output = subprocess.check_output(
        ["git", "log", "--format=commit%x09%ct", "--name-only", "--", str(docs_prefix)],
        text=True,
    )
    latest = {}
    timestamp = None
    for line in output.splitlines():
        if line.startswith("commit\t"):
            timestamp = int(line.split("\t", 1)[1])
        elif timestamp and line.endswith(".md"):
            path = pathlib.Path(line)
            if path.is_relative_to(docs_prefix):
                latest.setdefault(path.relative_to(docs_prefix), timestamp)
    return latest

def define_env(env):
    @env.macro
    def latest_posts(limit=10):
        docs_dir = pathlib.Path(env.conf["docs_dir"])
        current = pathlib.Path(env.page.file.src_path)
        cutoff = datetime.now(timezone.utc) - timedelta(days=30)
        posts = []
        for relative_path, timestamp in _latest_doc_times(docs_dir).items():
            updated = datetime.fromtimestamp(timestamp, timezone.utc)
            if relative_path == current or updated < cutoff:
                continue
            path = docs_dir / relative_path
            if not path.is_file():
                continue
            title, description = _frontmatter_and_intro(path)
            url = "/" + relative_path.with_suffix("").as_posix().removesuffix("/index") + "/"
            posts.append((timestamp, f"- [{title}]({url}) — {updated:%Y-%m-%d} — {description}"))
        return "\n".join(item[1] for item in sorted(posts, reverse=True)[:int(limit)])

    @env.macro
    def page_folder_links():
        # Get the URL and path of the current page
        url = env.page.url.rstrip('/')  # e.g., blog/2024/intro
        mk_path = env.page.file.src_path   # e.g., blog/2024/intro.md
        path = pathlib.Path(mk_path).parent.parent.as_posix()
        # Get the folder components (exclude the filename)
        folder_parts = path.split(os.sep)

        # Build partial URLs
        parts = []
        current_url = ""
        for part in folder_parts:
            current_url += "/" + part
            display_part = part.replace("_", " ")
            parts.append(f"[{display_part}]({current_url}/)")

        return " / ".join(parts)
