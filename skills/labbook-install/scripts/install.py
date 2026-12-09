"""Install labbook skills and write machine-local provider settings."""

import argparse
import fcntl
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import uuid
from contextlib import ExitStack, contextmanager
from datetime import datetime, timezone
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
    targets = agent_roots(agent)
    config_path = settings_dir() / "config.json"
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

    source = Path(__file__).resolve().parents[2]
    revision = checkout_revision(source.parent)
    with operation_lock():
        install_skills(source, targets, revision, replace=False)
        write_json(config_path, config)
    print(f"Installed labbook settings at {config_path}")
    print("Restart your agent and test a Drive artifact from the private checkout.")


TOOLKIT_URL = "https://github.com/MoissanClub/labbook-toolkit.git"
SKILLS = ("labbook", "labbook-install")
RECEIPT = ".labbook-install.json"


def settings_dir():
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "labbook"


@contextmanager
def operation_lock():
    settings_dir().mkdir(parents=True, exist_ok=True, mode=0o700)
    with (settings_dir() / "skills.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as handle:
        temporary = Path(handle.name)
        try:
            json.dump(data, handle, indent=2)
            handle.write("\n")
            handle.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def agent_roots(agent):
    roots = {
        "codex": Path(os.environ.get("CODEX_HOME") or Path.home() / ".codex"),
        "claude": Path(os.environ.get("CLAUDE_CONFIG_DIR") or Path.home() / ".claude"),
    }
    if agent in roots:
        roots = {agent: roots[agent]}
    roots = {name: path.expanduser().resolve() for name, path in roots.items()}
    if agent == "auto":
        roots = {
            name: path for name, path in roots.items()
            if any(present(path / "skills" / skill) for skill in SKILLS)
        }
    if not roots:
        raise ValueError("No installed labbook skills found. Run install or specify --agent.")
    if len(set(roots.values())) != len(roots):
        raise ValueError("The selected agents share a skills directory. Select one with --agent.")
    return roots


def present(path):
    return path.exists() or path.is_symlink()


def skill_files(directory):
    if not directory.is_dir():
        return {}
    return {
        path.relative_to(directory).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(directory.rglob("*"))
        if path.is_file() and path.name != RECEIPT and "__pycache__" not in path.parts
    }


def receipt(path):
    try:
        data = json.loads((path / RECEIPT).read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def describe(path):
    if not present(path):
        return "missing"
    data = receipt(path)
    revision = data.get("revision") or "legacy or unversioned"
    if data and (path.is_symlink() or data.get("files") != skill_files(path)):
        revision += " (local changes)"
    return revision


def checkout_revision(root):
    if not present(root / ".git"):
        return None
    if command("git", "-C", str(root), "status", "--porcelain", "--untracked-files=all"):
        return None
    return command("git", "-C", str(root), "rev-parse", "HEAD")


def activate(changes):
    """Stage all replacements, then move existing skills to durable backups."""
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + "-" + uuid.uuid4().hex[:8]
    staged = []
    moved = []
    backups = {}
    # Stage each replacement on its destination filesystem.
    with ExitStack() as stack:
        for root, dest, source, metadata in changes:
            dest.parent.mkdir(parents=True, exist_ok=True)
            temporary = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix=".labbook-stage-", dir=root)))
            stage = temporary / dest.name
            if source is not None:
                if source.is_symlink():
                    stage.symlink_to(os.readlink(source))
                elif source.is_dir():
                    shutil.copytree(source, stage, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
                else:
                    shutil.copy2(source, stage)
                if metadata is not None:
                    write_json(stage / RECEIPT, metadata)
            backup = root / "labbook-backups" / stamp
            backups.setdefault(backup, {})[dest.name] = present(dest)
            staged.append((stage, dest, backup / dest.name))
        try:
            for stage, dest, previous in staged:
                previous.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                changed = {"saved": False, "published": False}
                moved.append((stage, dest, previous, changed))
                if present(dest):
                    dest.rename(previous)
                    changed["saved"] = True
                if present(stage):
                    stage.rename(dest)
                    changed["published"] = True
            for backup, previous_skills in backups.items():
                write_json(backup / "snapshot.json", {"skills": previous_skills})
        except BaseException:
            for stage, dest, previous, changed in reversed(moved):
                if changed["published"]:
                    dest.rename(stage)
                if changed["saved"]:
                    previous.rename(dest)
            for backup in backups:
                if backup.exists() and not any(present(backup / skill) for skill in SKILLS):
                    shutil.rmtree(backup)
            raise
    return list(backups)


def install_skills(source, targets, revision, *, replace):
    changes = []
    for root in targets.values():
        for skill in SKILLS:
            payload = source / skill
            dest = root / "skills" / skill
            if not (payload / "SKILL.md").is_file():
                raise ValueError(f"Skill source is missing: {payload}")
            files = skill_files(payload)
            metadata = {"revision": revision, "files": files}
            if payload == dest or (
                dest.is_dir() and not dest.is_symlink() and skill_files(dest) == files
                and (not replace or receipt(dest) == metadata)
            ):
                continue
            if not replace and present(dest):
                raise ValueError(f"Existing skill at {dest}. Run upgrade to back it up and replace it.")
            changes.append((root, dest, payload, metadata))
    return activate(changes) if changes else []


def remote_revision(ref):
    if ref:
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._/-]*", ref):
            raise ValueError("Use a release tag, branch, or full commit SHA.")
        if re.fullmatch(r"[0-9a-f]{40}", ref):
            return ref, ref
        refs = command("git", "ls-remote", "--", TOOLKIT_URL, f"refs/tags/{ref}", f"refs/tags/{ref}^{{}}", f"refs/heads/{ref}")
    else:
        refs = command("git", "ls-remote", "--", TOOLKIT_URL, "refs/heads/main", "refs/tags/v*")
    found = {name: sha for sha, name in (line.split() for line in refs.splitlines())}
    if not ref:
        tags = [name for name in found if re.fullmatch(r"refs/tags/v\d+\.\d+\.\d+", name)]
        selected = max(tags, key=lambda name: tuple(map(int, name.removeprefix("refs/tags/v").split(".")))) if tags else "refs/heads/main"
    else:
        selected = f"refs/tags/{ref}" if f"refs/tags/{ref}" in found else f"refs/heads/{ref}"
    if selected not in found:
        raise ValueError(f"Toolkit revision not found: {ref or 'main'}")
    return found.get(selected + "^{}", found[selected]), selected.removeprefix("refs/tags/").removeprefix("refs/heads/")


def show_status(targets, revision, label):
    print(f"Available toolkit revision: {label} ({revision})")
    needs_update = False
    for agent, root in targets.items():
        for skill in SKILLS:
            path = root / "skills" / skill
            current = describe(path)
            print(f"{agent} {skill}: {current}")
            needs_update |= current != revision
    print("An upgrade is available." if needs_update else "Skills are up to date.")
    return needs_update


def upgrade(targets, revision, label):
    if not show_status(targets, revision, label):
        return
    if input("Replace the listed skills and save their current copies? [y/N]: ").strip().lower() != "y":
        print("Upgrade cancelled.")
        return
    with tempfile.TemporaryDirectory(prefix="labbook-toolkit-") as directory:
        subprocess.run(["git", "init", "-q", directory], check=True)
        subprocess.run(["git", "-C", directory, "fetch", "-q", "--depth=1", "--", TOOLKIT_URL, revision], check=True)
        subprocess.run(["git", "-C", directory, "checkout", "-q", "--detach", "FETCH_HEAD"], check=True)
        if command("git", "-C", directory, "rev-parse", "HEAD") != revision:
            raise ValueError("Fetched toolkit revision does not match the requested revision.")
        for path in install_skills(Path(directory) / "skills", targets, revision, replace=True):
            print(f"Saved previous skills at {path}")
    print("Upgrade complete. Restart the agent to load the new skills.")


def rollback(targets):
    changes = []
    for root in targets.values():
        candidates = sorted((root / "labbook-backups").glob("*/snapshot.json"), reverse=True)
        if not candidates:
            raise ValueError(f"No previous labbook skill snapshot at {root}.")
        snapshot = candidates[0]
        previous_skills = json.loads(snapshot.read_text()).get("skills")
        if not isinstance(previous_skills, dict) or not previous_skills or not set(previous_skills).issubset(SKILLS):
            raise ValueError(f"Invalid labbook backup manifest: {snapshot}")
        for skill, existed in previous_skills.items():
            previous = snapshot.parent / skill
            if not isinstance(existed, bool) or existed != present(previous):
                raise ValueError(f"Incomplete labbook backup: {snapshot.parent}")
            dest = root / "skills" / skill
            print(f"{dest} → {describe(previous)}")
            changes.append((root, dest, previous if present(previous) else None, None))
    if input("Restore the previous skills? [y/N]: ").strip().lower() != "y":
        print("Rollback cancelled.")
        return
    for path in activate(changes):
        print(f"Saved the replaced skills at {path}")
    print("Rollback complete. Restart the agent to load the restored skills.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", default="install", choices=("install", "check", "upgrade", "rollback"))
    parser.add_argument("--agent", default="auto", choices=("auto", "codex", "claude", "both"),
                        help="Select agent installations to inspect or change")
    parser.add_argument("--ref", help="Toolkit release tag, branch, or full commit SHA for check or upgrade")
    args = parser.parse_args()
    if args.action == "install":
        if args.ref or args.agent != "auto":
            parser.error("Install uses the current checkout and prompts for the agent.")
        install()
        return
    if args.action == "rollback" and args.ref:
        parser.error("Rollback restores the previous backup. Use upgrade --ref to select a revision.")
    targets = agent_roots(args.agent)
    if args.action == "check":
        show_status(targets, *remote_revision(args.ref))
        return
    with operation_lock():
        if args.action == "rollback":
            rollback(targets)
        else:
            upgrade(targets, *remote_revision(args.ref))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError, EOFError, KeyboardInterrupt) as error:
        sys.exit(f"Installation stopped: {error}")
