#!/usr/bin/env python3
"""Pre-push governance audit for dev-sp-npu: AGENTS.md rules A1, C0, C1 and A6. The data lives in docs/sp-npu/.

  .venv/bin/python tools/sp_tesla_e2e/audit_governance.py              # working tree (tracked files)
  .venv/bin/python tools/sp_tesla_e2e/audit_governance.py --rev HEAD   # one commit, as the pre-push hook runs it
  .venv/bin/python tools/sp_tesla_e2e/audit_governance.py --self-test  # synthetic inputs only

Exit 1 on any violation.
A1  The UPSTREAM paths modified or deleted vs `sync-base` are exactly the Ledger rows of upstream.md.
C0  The UPSTREAM .py files outside tests whose fork-added lines name a Tesla/fork module are exactly the rows of the
    tesla.md "C0 seam allowlist".
C1  The non-test openpilot/**/*.py files holding a raw CH CAN address as a hex literal in code (comments, strings and
    docstrings do not count) are exactly the rows of the tesla.md "C1 raw CH address allowlist".
A6  No first-parent, non-merge commit after `a6-since` cites an upstream PR (#NNN, 3+ digits) without git's
    "cherry picked from commit" line or a "Fork-only:" trailer.
"""
import argparse
import io
import re
import subprocess
import sys
import tokenize
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
UPSTREAM_MD, TESLA_MD = 'docs/sp-npu/upstream.md', 'docs/sp-npu/tesla.md'
FORK_REF = re.compile(r'car\.tesla|tesla\.|ch_lane_gate|ch_frames|turn_signal_arbiter|nav_maneuver|traffic_control|longitudinal_backends')
CH_ADDRESSES = {0x24A, 0x238, 0x239, 0x247, 0x389, 0x399, 0x5D9, 0x2F8, 0x309}
CH_GREP = '0x(24a|238|239|247|389|399|5d9|2f8|309)'  # git grep -i prefilter; the tokenizer decides
TEST = re.compile(r'(^|/)tests?/|(^|/)test_[^/]*\.py$')
PR_REF = re.compile(r'#\d{3,}\b')  # upstream PR numbers have 4-5 digits; "#1"-style list numbers are not PRs
DIFF = ('--no-color', '--no-ext-diff', '--no-renames', '--src-prefix=a/', '--dst-prefix=b/')


def git(*args, ok=(0,)):
  r = subprocess.run(['git', '-c', 'core.quotePath=false', *args], cwd=ROOT, capture_output=True, encoding='utf-8', errors='replace')
  if r.returncode not in ok:
    raise SystemExit(f'audit_governance: git {" ".join(args)}: {r.stderr.strip()}')
  return r.stdout


def read(rev, path):
  if rev:
    return git('show', f'{rev}:{path}')
  try:
    return (ROOT / path).read_text(encoding='utf-8', errors='replace')
  except FileNotFoundError:
    raise SystemExit(f'audit_governance: {path} is missing') from None


def section(md, title):
  m = re.search(rf'^## {re.escape(title)}[ \t]*\n(.*?)(?=^## |\Z)', md, re.M | re.S)
  if m is None:
    raise SystemExit(f'audit_governance: no "## {title}" section')
  return m.group(1)


def key(text, name):
  m = re.search(rf'{name}:\s*([0-9a-f]{{7,40}})\b', text)
  if m is None:
    raise SystemExit(f'audit_governance: no "{name}: <sha>" line')
  return m.group(1)


def table_paths(text):
  """First-column `code` cells of the markdown table rows in text."""
  return set(re.findall(r'^\|\s*`([^`]+)`', text, re.M))


def name_status(z):
  """`git diff --name-status -z` output -> {path: status letter}."""
  f = z.split('\0')
  return {f[i + 1]: f[i][0] for i in range(0, len(f) - 1, 2)}


def fork_ref_files(diff):
  """Files of a `git diff -U0` whose added lines name a Tesla/fork module."""
  out, cur, head = set(), None, False
  for line in diff.splitlines():
    if line.startswith('diff --git '):
      cur, head = None, True
    elif head and line.startswith('+++ '):
      cur = line[6:] if line.startswith('+++ b/') else None
    elif line.startswith('@@'):
      head = False
    elif not head and cur and line.startswith('+') and FORK_REF.search(line):
      out.add(cur)
  return out


def has_ch_literal(source):
  return any(t.type == tokenize.NUMBER and t.string[:2].lower() == '0x' and int(t.string, 16) in CH_ADDRESSES
             for t in tokenize.generate_tokens(io.StringIO(source).readline))


def a6_violation(msg):
  return bool(PR_REF.search(msg)) and 'cherry picked from commit' not in msg and re.search(r'^Fork-only:', msg, re.M | re.I) is None


def exact(rule, found, listed, missing, stale):
  return [f'{rule} {missing}: {p}' for p in sorted(found - listed)] + [f'{rule} {stale}: {p}' for p in sorted(listed - found)]


def audit(rev):
  up, te = read(rev, UPSTREAM_MD), read(rev, TESLA_MD)
  sync = section(up, 'Sync base')
  base, since = key(sync, 'sync-base'), key(sync, 'a6-since')
  ends = (base, rev) if rev else (base,)

  status = name_status(git('diff', '--name-status', '-z', *DIFF, *ends))
  diverged = {p for p, s in status.items() if s in 'MDT'}
  v = exact('A1', diverged, table_paths(section(up, 'Ledger')),
            'UPSTREAM path differs from the sync base but has no upstream.md ledger row',
            'ledger row no longer differs from the sync base (delete the row)')

  c0 = {p for p in fork_ref_files(git('diff', '-U0', '--diff-filter=M', *DIFF, *ends, '--', 'openpilot/*.py')) if not TEST.search(p)}
  v += exact('C0', c0, table_paths(section(te, 'C0 seam allowlist')),
             'UPSTREAM file references a Tesla/fork module outside the tesla.md C0 allowlist',
             'C0 row has no fork-added Tesla/fork reference left (delete the row)')

  c1 = set()
  for hit in git('grep', '-l', '-I', '-i', '-E', CH_GREP, *([rev] if rev else []), '--', 'openpilot/*.py', ok=(0, 1)).splitlines():
    path = hit.removeprefix(f'{rev}:') if rev else hit
    if TEST.search(path):
      continue
    try:
      if has_ch_literal(read(rev, path)):
        c1.add(path)
    except (tokenize.TokenError, SyntaxError) as e:
      v.append(f'C1 cannot tokenize {path}: {e}')
  v += exact('C1', c1, table_paths(section(te, 'C1 raw CH address allowlist')),
             'raw CH address literal outside the tesla.md C1 allowlist (import it from ch_frames)',
             'C1 row has no raw CH address literal left (delete the row)')

  log = git('log', '--first-parent', '--no-merges', '--format=%h%x00%B%x01', f'{since}..{rev or "HEAD"}')
  commits = [rec.strip('\n').partition('\0') for rec in log.split('\x01') if rec.strip()]
  v += [f'A6 {sha}: cites an upstream PR without "cherry picked from commit" or a Fork-only: trailer'
        for sha, _, msg in commits if a6_violation(msg)]
  summary = f'A1 {len(diverged)} ledger paths, C0 {len(c0)} importers, C1 {len(c1)} literal files, A6 {len(commits)} commits since {since}'
  return v, f'{summary}; sync base {base}, {rev or "working tree"}'


def self_test():
  md = '# t\n## Ledger\n| Path | St |\n|---|---|\n| `a/b.py` | M |\nprose `c.py`\n### sub\n| `d.py` | D |\n## Next\n| `x.py` | M |\n'
  assert table_paths(section(md, 'Ledger')) == {'a/b.py', 'd.py'}
  assert key('- `sync-base: 26b8501e7`\n', 'sync-base') == '26b8501e7'
  assert name_status('M\0a.py\0D\0b c.py\0') == {'a.py': 'M', 'b c.py': 'D'}
  diff = '\n'.join([
    'diff --git a/u.py b/u.py', '--- a/u.py', '+++ b/u.py', '@@ -1 +1 @@', '-from x import ch_frames',
    '+from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action',
    'diff --git a/v.py b/v.py', '--- a/v.py', '+++ b/v.py', '@@ -1,0 +1 @@', '+P("t", "openpilot.sunnypilot.selfdrive.traffic_control.d")',
    'diff --git a/w.py b/w.py', '--- a/w.py', '+++ b/w.py', '@@ -1 +0,0 @@', '-from x import nav_maneuver',
  ])
  assert fork_ref_files(diff) == {'u.py', 'v.py'}  # a module named in a string counts; a removed line does not
  assert has_ch_literal('X = 0x5D9\n') and has_ch_literal('if a == 0x24a:\n  pass\n')
  assert not has_ch_literal('# 0x5D9\nS = "0x5D9 label"\n"""0x238 doc"""\nY = 0x5D90\nZ = 1497\n')
  assert TEST.search('openpilot/a/tests/b.py') and TEST.search('openpilot/a/test_b.py') and not TEST.search('openpilot/latest/contest.py')
  assert a6_violation('Use lead trajectories (sync #39445)') and a6_violation('locationd: GPS fuser (sunnypilot#2112)')
  assert not a6_violation('selfdrived: fix (#39384)\n\n(cherry picked from commit 0123456789abcdef)')
  assert not a6_violation('docs: link onemiless issue #123\n\nFork-only: fork tracker, not upstream')
  assert not a6_violation('Must-Fix #1 and #2, color #123abc')
  assert exact('X', {'a', 'b'}, {'b', 'c'}, 'missing', 'stale') == ['X missing: a', 'X stale: c']
  print('audit_governance self-test: OK')


def main():
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument('--rev', help='audit this commit instead of the working tree (pre-push hook: the pushed sha)')
  ap.add_argument('--self-test', action='store_true', help='check the parsers on synthetic inputs and exit')
  args = ap.parse_args()
  if args.self_test:
    return self_test()
  violations, summary = audit(args.rev)
  print('\n'.join(violations + [f'audit_governance: {len(violations)} violations ({summary})']))
  sys.exit(1 if violations else 0)


if __name__ == '__main__':
  main()
