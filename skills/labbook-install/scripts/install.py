"""Install labbook skills and write machine-local provider settings."""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def command(*args):
    return subprocess.check_output(args, text=True).strip()


def github_repo(value):
    value = value.strip().removeprefix("https://github.com/")
    value = value.removeprefix("git@github.com:").removeprefix("ssh://git@github.com/")
    value = value.rstrip("/").removesuffix(".git")
    if not re.fullmatch(r"[A-Za-z0-9-]+/[A-Za-z0-9_.-]+", value):
        raise ValueError("Enter a GitHub repository as owner/name or a GitHub URL.")
    return value


def repo_info(repo):
    return json.loads(command("gh", "repo", "view", repo, "--json", "nameWithOwner,visibility,sshUrl,url"))


def install():
    for executable in ("git", "gh"):
        if not shutil.which(executable):
            raise ValueError(f"Install {executable} before running setup.")
    print("Use gh auth login for GitHub and sign in to Drive in its browser or desktop app.")
    print("Enter repository and folder identifiers below.")

    notebook = repo_info(github_repo(input("Private GitHub notebook repository: ")))
    if notebook["visibility"] != "PRIVATE":
        raise ValueError("The notebook must be a private GitHub repository.")
    public_input = input("Public results repository (optional): ").strip()
    public_repo = None
    if public_input:
        publication = repo_info(github_repo(public_input))
        if publication["visibility"] != "PUBLIC":
            raise ValueError("Choose a public repository for results.")
        public_repo = publication["nameWithOwner"]

    default_path = Path.home() / "labbooks" / notebook["nameWithOwner"]
    checkout = Path(input(f"Notebook checkout [{default_path}]: ").strip() or default_path)
    checkout = checkout.expanduser().resolve()
    folder = input("Restricted Google Drive folder URL or ID: ").strip()
    match = re.fullmatch(r"(?:https://drive\.google\.com/drive/(?:u/\d+/)?folders/)?([A-Za-z0-9_-]+)(?:\?[^\s]*)?", folder)
    if not match:
        raise ValueError("Enter a Google Drive folder ID or a Drive folder URL.")
    local = input("Local Drive for desktop folder (optional): ").strip()
    local_path = Path(local).expanduser().resolve() if local else None
    if local_path and not local_path.is_dir():
        raise ValueError(f"Drive folder is unavailable locally: {local_path}")

    agent = input("Install for codex, claude, or both [both]: ").strip() or "both"
    if agent not in {"codex", "claude", "both"}:
        raise ValueError("Choose codex, claude, or both.")
    roots = {
        "codex": Path(os.environ.get("CODEX_HOME") or Path.home() / ".codex"),
        "claude": Path(os.environ.get("CLAUDE_CONFIG_DIR") or Path.home() / ".claude"),
    }
    slots = []
    skills = Path(__file__).resolve().parents[2]
    for name in (roots if agent == "both" else (agent,)):
        for skill in ("labbook", "labbook-install"):
            source = skills / skill
            dest = roots[name].expanduser().resolve() / "skills" / skill
            if source == dest:
                continue
            if not (source / "SKILL.md").is_file():
                raise ValueError(f"Skill is missing: {source}")
            if dest.is_dir() and not dest.is_symlink():
                source_files = {p.relative_to(source): p.read_bytes() for p in source.rglob("*") if p.is_file()}
                dest_files = {p.relative_to(dest): p.read_bytes() for p in dest.rglob("*") if p.is_file()}
                if source_files == dest_files:
                    continue
            if dest.exists() or dest.is_symlink():
                raise ValueError(f"Existing skill at {dest}. Move it aside before installing.")
            slots.append((source, dest))

    config_dir = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "labbook"
    config_path = config_dir / "config.json"
    config = {
        "notebook": {"repo": notebook["nameWithOwner"], "path": str(checkout)},
        "public_repo": public_repo,
        "evidence": {
            "provider": "gdrive",
            "folder_id": match[1],
            "local_path": str(local_path) if local_path else None,
        },
    }
    if config_path.exists() and input(f"Update {config_path}? [y/N]: ").strip().lower() != "y":
        raise ValueError("Setup ended before updating configuration.")

    if checkout.exists():
        found = github_repo(command("git", "-C", str(checkout), "remote", "get-url", "origin"))
        if found.lower() != notebook["nameWithOwner"].lower():
            raise ValueError("The checkout's origin does not match the private notebook.")
    else:
        protocol = command("gh", "config", "get", "git_protocol", "--host", "github.com")
        url = notebook["sshUrl"] if protocol == "ssh" else notebook["url"]
        checkout.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "clone", "--", url, str(checkout)], check=True)

    created = []
    try:
        for source, dest in slots:
            dest.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
                staging = Path(temp) / dest.name
                shutil.copytree(source, staging)
                # Reserve the destination exclusively before publishing the copy.
                dest.mkdir()
                created.append(dest)
                for item in staging.iterdir():
                    item.rename(dest / item.name)
        config_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile(mode="w", dir=config_dir, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                json.dump(config, handle, indent=2)
                handle.write("\n")
                handle.close()
                temporary.replace(config_path)
            finally:
                temporary.unlink(missing_ok=True)
    except BaseException:
        for dest in reversed(created):
            shutil.rmtree(dest)
        raise
    print(f"Installed labbook settings at {config_path}")
    print("Restart your agent and test a Drive artifact from the private checkout.")


if __name__ == "__main__":
    try:
        install()
    except (ValueError, OSError, subprocess.CalledProcessError, EOFError, KeyboardInterrupt) as error:
        sys.exit(f"Installation stopped: {error}")
