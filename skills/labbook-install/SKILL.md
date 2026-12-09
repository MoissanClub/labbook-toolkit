---
name: labbook-install
description: Install or reconfigure the labbook skills for Codex or Claude Code and connect the local installation to a private GitHub notebook, a public results repository, and a restricted Google Drive evidence folder.
---

# Install the labbook

Run `python3 scripts/install.py` from this skill directory in an interactive
terminal. The installer prompts for the private notebook, public results
repository, notebook path, Drive folder and optional local Drive path, and
which agent skills to install. It can clone an existing private notebook.

For agent-assisted installation, collect settings through the installer's
terminal prompts. GitHub credentials go through `gh auth login` or the
operator's Git credential helper. Drive credentials go through the
operator's browser or Drive for desktop. Ask the operator to complete
sign-in in the provider UI. Keep passwords, tokens and keys out of chat,
command arguments, and labbook configuration.

After setup, open the private notebook in a fresh agent session and check
that an existing manifest resolves to a Drive file. For a new notebook,
perform that check after capturing the first run. The installer checks
GitHub visibility and records Drive settings. The operator verifies that
the Drive folder is restricted and accessible to the intended account.
