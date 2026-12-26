#!/usr/bin/env python3
"""Read-only audit of one ordered batch of explicitly authorized cherry-picks."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys


class Git:
    def __init__(self, repo):
        self.repo = Path(repo).resolve()

    def run(self, *args, check=True):
        result = subprocess.run(
            ["git", "--no-optional-locks", "--literal-pathspecs", "-C", str(self.repo), *args],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )
        if check and result.returncode:
            raise ValueError(os.fsdecode(result.stderr).strip())
        return result

    def text(self, *args):
        return os.fsdecode(self.run(*args).stdout).strip()

    def commit(self, ref):
        return self.text("rev-parse", "--verify", "--end-of-options", ref + "^{commit}")

    def paths(self, commit, parent=None):
        if parent is not None:
            data = self.run(
                "diff", "--no-ext-diff", "--no-textconv", "--no-color",
                "--no-renames", "--name-only", "-z", parent, commit,
            ).stdout
        else:
            data = self.run("diff-tree", "--no-commit-id", "--no-renames", "--name-only", "-r", "-z", commit).stdout
        return {os.fsdecode(item) for item in data.split(b"\0") if item}

    def parents(self, commit):
        return self.text("show", "-s", "--format=%P", commit).split()

    def ancestor(self, before, after):
        result = self.run("merge-base", "--is-ancestor", before, after, check=False)
        if result.returncode not in (0, 1):
            raise ValueError(os.fsdecode(result.stderr).strip())
        return result.returncode == 0

    def delta(self, parent, commit, path):
        patch = self.run(
            "diff", "--no-ext-diff", "--no-textconv", "--no-color", "--no-renames",
            "--unified=0", parent, commit, "--", path,
        ).stdout.splitlines()
        changes, in_hunk, binary = [], False, False
        for line in patch:
            if line.startswith(b"@@ "):
                in_hunk = True
            elif in_hunk and line[:1] in (b"+", b"-"):
                changes.append(line)
            elif line.startswith((b"old mode ", b"new mode ", b"new file mode ", b"deleted file mode ")):
                changes.append(line)
            elif line.startswith((b"Binary files ", b"GIT binary patch")):
                binary = True
        if binary:
            return tuple(self.run("ls-tree", "-z", ref, "--", path).stdout for ref in (parent, commit))
        return tuple(changes)


def parse_mainlines(git, specs):
    mapping = {}
    for spec in specs:
        if "=" not in spec:
            raise ValueError("Invalid --mainline format (expected COMMIT=N): " + spec)
        ref, raw_index = spec.rsplit("=", 1)
        try:
            index = int(raw_index)
        except ValueError as exc:
            raise ValueError("Invalid --mainline parent index: " + spec) from exc
        if index < 1:
            raise ValueError("--mainline parent index must be >= 1: " + spec)
        commit = git.commit(ref)
        if commit in mapping and mapping[commit] != index:
            raise ValueError("Conflicting --mainline entries for commit: " + commit)
        mapping[commit] = index
    return mapping


def audit(args):
    git = Git(args.repo)
    base, head = git.commit(args.base), git.commit("HEAD")
    source_tip = git.commit(args.source_ref)
    sources = [git.commit(ref) for ref in args.sources]
    mainlines = parse_mainlines(git, args.mainline)
    branch_result = git.run("symbolic-ref", "--quiet", "--short", "HEAD", check=False)
    branch = os.fsdecode(branch_result.stdout).strip() or None
    report = dict(status="passed", base=base, head=head, branch=branch,
                  commits=[], errors=[], warnings=[], untracked_files=[])
    errors, warnings = report["errors"], report["warnings"]
    if branch != args.target_branch:
        errors.append("Current branch does not match --target-branch")
    if len(set(sources)) != len(sources):
        errors.append("Duplicate source commits")
    if not git.ancestor(base, head):
        errors.append("Base is not an ancestor of HEAD")
    targets = git.text("rev-list", "--reverse", base + ".." + head).split()
    if len(targets) != len(sources):
        errors.append("New commit count does not match authorized source count")
    previous = base
    for source, target in zip(sources, targets):
        parents, source_parents = git.parents(target), git.parents(source)
        included = git.ancestor(source, source_tip)
        if not included:
            errors.append("Source is outside --source-ref: " + source)
        if parents != [previous]:
            errors.append("Target history is not the expected linear chain: " + target)
        message = git.text("show", "-s", "--format=%B", target)
        trailers = re.findall(r"^\(cherry picked from commit ([0-9a-f]+)\)$", message, re.M)
        if trailers != [source]:
            errors.append("Missing or incorrect source trailer: " + target)
        source_base = None
        mainline_index = mainlines.get(source)
        if len(source_parents) == 1:
            if mainline_index is not None and mainline_index != 1:
                errors.append("Invalid --mainline index for non-merge commit: " + source)
            else:
                source_base = source_parents[0]
        elif len(source_parents) > 1:
            if mainline_index is None:
                errors.append("Source merge commit requires --mainline or separate mainline audit: " + source)
            elif mainline_index > len(source_parents):
                errors.append("Out-of-range --mainline index for merge commit: " + source)
            else:
                source_base = source_parents[mainline_index - 1]
        else:
            errors.append("Source root commit requires separate audit: " + source)
        allowed = git.paths(source, source_base) if source_base is not None else git.paths(source)
        actual = git.paths(target)
        unexpected, omitted = sorted(actual - allowed), sorted(allowed - actual)
        review = []
        if unexpected:
            errors.append("Changes outside source paths: " + target)
        if len(parents) == 1 and source_base is not None:
            review = sorted(path for path in actual & allowed
                            if git.delta(source_base, source, path) != git.delta(parents[0], target, path))
        if omitted or review:
            warnings.append("Review source omissions or conflict adaptations: " + target)
        commit_entry = dict(
            source=source, target=target, source_in_ref=included, source_trailer=trailers,
            changed_files=len(actual), unexpected_paths=unexpected,
            omitted_paths=omitted, review_paths=review,
        )
        if len(source_parents) > 1 and source_base is not None:
            commit_entry["mainline_parent"] = source_base
        report["commits"].append(commit_entry)
        previous = target
    records = git.run("status", "--porcelain=v1", "-z", "--untracked-files=all").stdout.split(b"\0")
    index = 0
    while index < len(records):
        record = records[index]
        index += 1
        if not record:
            continue
        state, path = record[:2], os.fsdecode(record[3:])
        if state == b"??":
            report["untracked_files"].append(path)
        elif state != b"!!":
            errors.append("Tracked workspace/index is not clean: " + path)
        if b"R" in state or b"C" in state:
            index += 1
    for name in ("CHERRY_PICK_HEAD", "MERGE_HEAD", "REVERT_HEAD", "rebase-merge", "rebase-apply", "sequencer"):
        path = Path(git.text("rev-parse", "--git-path", name))
        if not path.is_absolute():
            path = git.repo / path
        if path.exists():
            errors.append("Unfinished Git operation: " + name)
    report["status"] = "failed" if errors else "needs_review" if warnings else "passed"
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", default=".")
    parser.add_argument("--base", required=True)
    parser.add_argument("--source-ref", default="develop")
    parser.add_argument("--target-branch", required=True)
    parser.add_argument("--sources", nargs="+", required=True)
    parser.add_argument("--mainline", action="append", default=[],
                        help="1-based mainline parent index for merge commit, format COMMIT=N")
    args = parser.parse_args()
    try:
        report = audit(args)
    except (ValueError, OSError) as exc:
        report = dict(status="failed", errors=[str(exc)])
    print(json.dumps(report, ensure_ascii=True, indent=2))
    return {"passed": 0, "needs_review": 2, "failed": 1}[report["status"]]


if __name__ == "__main__":
    sys.exit(main())
