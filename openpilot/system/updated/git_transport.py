"""Public opc4 transport. Mirrors supply objects, never the trusted branch head."""
import json
import os
import re
import subprocess
import sys
from urllib.parse import quote

ORIGIN = "https://github.com/83066/openpilot.git"
MIRRORS = ("https://hk.gh-proxy.com/", "https://gh-proxy.com/", "https://ghfast.top/", "https://ghproxy.net/")
SHA = re.compile(r"[0-9a-f]{40}")
ENV = {"GIT_TERMINAL_PROMPT": "0", "GIT_LFS_SKIP_SMUDGE": "1"}
SHALLOW_FETCH_TIMEOUT = 45
FULL_FETCH_TIMEOUT = 120


def command(args, cwd, timeout):
  # A timed-out git process can leave git-remote-https running. On AGNOS
  # give network git commands their own deadline covering the entire child group.
  if any(op in args for op in ("ls-remote", "fetch")) and sys.platform == "linux" and os.path.exists("/usr/bin/timeout"):
    args = ["/usr/bin/timeout", "-k", "2", str(max(1, timeout - 2)), *args]
  return subprocess.run(args, cwd=cwd, env={**os.environ, **ENV}, timeout=timeout, check=True,
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True).stdout.strip()


def public_origin(cwd):
  url = command(["git", "remote", "get-url", "origin"], cwd, 4)
  return url.rstrip("/") in (ORIGIN, ORIGIN.removesuffix(".git"))


def remote_heads(cwd, target):
  command(["git", "check-ref-format", "--branch", target], cwd, 4)
  try:
    out = command(["git", "-c", "protocol.version=2", "ls-remote", "--heads", "origin"], cwd, 9)
    heads = {}
    for line in out.splitlines():
      sha, _, ref = line.partition("\t")
      if SHA.fullmatch(sha) and ref.startswith("refs/heads/"):
        heads[ref[11:]] = sha
    if target not in heads:
      raise ValueError("Remote branch missing")
    return heads
  except (subprocess.SubprocessError, ValueError):
    if not public_origin(cwd):
      raise
  # Independent official endpoint when Git smart HTTP is blocked.
  api = "https://api.github.com/repos/83066/openpilot/branches/" + quote(target, safe="")
  raw = command(["curl", "-q", "-fsS", "--connect-timeout", "4", "--max-time", "8", api], cwd, 10)
  data = json.loads(raw)
  sha = data["commit"]["sha"]
  if data["name"] != target or not SHA.fullmatch(sha):
    raise ValueError("Invalid GitHub branch response")
  return {target: sha}


def git_endpoint_ready(cwd, url):
  # git lowSpeedTime does not bound a stalled TCP/TLS handshake.
  try:
    kind = command(["curl", "-q", "-fsS", "--connect-timeout", "4", "--max-time", "6",
                    "-o", os.devnull, "-w", "%{content_type}", url + "/info/refs?service=git-upload-pack"], cwd, 7)
    return kind.split(";")[0].lower() == "application/x-git-upload-pack-advertisement"
  except subprocess.SubprocessError:
    return False


def fetch_verified(cwd, branch, expected, progress):
  if not SHA.fullmatch(expected):
    raise ValueError("Missing verified branch head")
  command(["git", "check-ref-format", "--branch", branch], cwd, 4)
  sources = ["origin"]
  if public_origin(cwd) and branch == "opc4":
    sources.extend(prefix + ORIGIN for prefix in MIRRORS)
  shallow = command(["git", "rev-parse", "--is-shallow-repository"], cwd, 4) == "true"
  failures = []
  for index, source in enumerate(sources):
    progress(index)
    if len(sources) > 1 and not git_endpoint_ready(cwd, source if index else ORIGIN):
      failures.append(f"{index}: Git endpoint unavailable")
      continue
    args = ["git", "-c", "http.lowSpeedLimit=16384", "-c", "http.lowSpeedTime=8",
            "-c", "fetch.fsckObjects=true", "-c", "protocol.version=2"]
    if index:
      args += ["-c", "credential.helper=", "-c", "http.extraHeader=", "-c", "http.followRedirects=false"]
    args += ["fetch", "--no-tags", "--no-recurse-submodules"]
    if shallow:
      args.append("--depth=1")
    fetch_timeout = SHALLOW_FETCH_TIMEOUT if shallow else FULL_FETCH_TIMEOUT
    try:
      command(args + [source, "refs/heads/" + branch], cwd, fetch_timeout)
      got = command(["git", "rev-parse", "--verify", "FETCH_HEAD^{commit}"], cwd, 5)
      if got != expected:
        failures.append(f"{index}: stale or inconsistent")
        continue
      command(["git", "update-ref", "refs/remotes/origin/" + branch, expected], cwd, 5)
      return
    except subprocess.SubprocessError as exc:
      failures.append(f"{index}: {type(exc).__name__}")
  raise RuntimeError("Update download failed: " + ", ".join(failures))
