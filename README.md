# Labbook Toolkit

Installable Codex and Claude Code skills for robotics research. Keep
research records in a private GitHub notebook and original evidence in a
restricted Google Drive folder. Use a separate public repository for
reviewed results.

## Install

Clone this repository at the revision you want to install. With Python 3,
Git, and an authenticated GitHub CLI on your machine, run:

```sh
python3 skills/labbook-install/scripts/install.py
```

The installer asks for an existing private GitHub repository, an optional
public results repository, and the restricted Drive folder. Create the
private repo and Drive folder in their respective services if needed.
Sign into Drive in the browser or Drive for desktop. For GitHub CLI setup,
run `gh auth login` if requested. Choose the same HTTPS or SSH approach
you use for Git.

The installer copies the skills and records machine settings under
`${XDG_CONFIG_HOME:-~/.config}/labbook/config.json`. It preserves existing
skill directories. Review and move aside a conflicting installation before
rerunning. Restart the agent to discover the installed skills.

During a pilot, check that a fresh session can open an original video and
its telemetry from the same run's manifest. A Drive manifest can store a
file ID and viewing link alongside an artifact ID and SHA-256 digest.
Provider credentials stay with the operator's sign-in tools.

Licensed under MIT.
