"""Scan publishable UTF-8 files without logging matched values."""
import argparse
from pathlib import Path
import re
import subprocess

# Match labeled values, not arbitrary numbers, emails, or strings in prose.
ASSIGNMENT = re.compile(
    r"""^\s*(?:(?:[-*]\s+)|(?://|#)\s*)?(?:export\s+)?"""
    r"""(?:(?P<define>#\s*define\s+)|(?:const\s+char\s*\*|constexpr\s+auto|(?:const|let|var|char|static)\s+)\s*)?"""
    r"""[`"']?(?P<key>WIFI_SSID|SSID|WIFI_PASSWORD|(?:MAIXCAM_)?AUTH_TOKEN|STUDENT[_ -]?ID|学号|"""
    r"""(?:PERSONAL[_ -]?)?EMAIL|个人邮箱)[`"']?(?(define)\s+|\s*[:：=]\s*)"""
    r"""(?:"(?P<double>[^"]*)"|'(?P<single>[^']*)'|`(?P<tick>[^`]+)`|(?P<bare>[^\s,;#]+))""",
    re.IGNORECASE,
)
TABLE = re.compile(
    r"""^\s*\|\s*(?P<key>学号|真实 SSID|个人邮箱|Student ID|Wi-Fi SSID|Personal email)"""
    r"""\s*\|\s*`?(?P<value>[^`|]+)""",
    re.IGNORECASE,
)
PLACEHOLDERS = {
    "YOUR_WIFI_SSID", "YOUR_SSID", "YOUR_WIFI_PASSWORD", "YOUR_PASSWORD",
    "YOUR_AUTH_TOKEN", "YOUR_TOKEN", "YOUR_STUDENT_ID", "YOUR_EMAIL",
    "YOUR_PERSONAL_EMAIL",
}
CONFIG_NAMES = {"secrets.h", ".env"}
CONFIG_EXTERNAL_ASSIGNS = re.compile(r"^(?:os\.environ(?:\.get)?[.(\[]|\$\{)")


def value_category(key, value, *, bare=False):
    key = key.upper()
    value = value.strip()
    if not value or value.strip("<>") in PLACEHOLDERS:
        return None
    if key.startswith("STUDENT") or key == "学号":
        return "student-id" if re.fullmatch(r"[A-Za-z0-9-]{6,}", value) and any(c.isdigit() for c in value) else None
    if "EMAIL" in key or key == "个人邮箱":
        return "email" if re.fullmatch(r"[^\s@]+@[^\s@]+\.[^\s@]+", value) else None
    # Do not confuse an environment expression or a C macro reference with a literal.
    if bare and (CONFIG_EXTERNAL_ASSIGNS.match(value) or value.startswith("$")):
        return None
    return "wifi-name" if "SSID" in key else "credential"


def structural_category(line):
    m = TABLE.match(line)
    if m:
        return value_category(m["key"], m["value"])
    m = ASSIGNMENT.match(line)
    if not m:
        return None
    value = next(m[k] for k in ("double", "single", "tick", "bare") if m[k] is not None)
    return value_category(m["key"], value, bare=m["bare"] is not None)


def git(root, *args):
    return subprocess.run(["git", "-C", str(root), *args], capture_output=True)


def scan_repository(root, argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--denylist", type=Path, help="UTF-8 file outside this repo, one exact value per line")
    args = parser.parse_args(argv)
    root = root.resolve()
    exact = ()
    if args.denylist is not None:
        try:
            path = args.denylist.resolve()
            if path == root or root in path.parents:
                return 0, ["denylist must be outside the repository"]
            exact = tuple(dict.fromkeys(line.strip() for line in path.read_text(encoding="utf-8").splitlines() if line.strip()))
        except (OSError, UnicodeError):
            return 0, ["could not read external denylist"]

    found = []
    count = 0
    try:
        listed = git(root, "ls-files", "-z", "--cached", "--others", "--exclude-standard")
    except OSError:
        return 0, ["Git is needed to enumerate publishable files"]
    if listed.returncode != 0:
        return 0, ["could not enumerate Git worktree files"]

    for name in sorted(set(listed.stdout.decode("utf-8", "surrogateescape").split("\0")) - {""}):
        path = root / name
        safe = name
        if any(token in name for token in exact):
            for token in sorted(exact, key=len, reverse=True):
                safe = safe.replace(token, "[redacted]")
        safe = safe.encode("unicode_escape").decode() if not safe.isprintable() else safe
        if any(token in name for token in exact):
            found.append(f"{safe}: [local-denylist] path")
        if path.name in CONFIG_NAMES:
            found.append(f"{safe}: [local-config] do not track this file")
            continue
        if path.is_symlink() or not path.is_file():
            continue
        try:
            raw = path.read_bytes()
            if b"\0" in raw:
                continue
            body = raw.decode("utf-8-sig")
        except UnicodeError:
            continue
        except OSError:
            found.append(f"{safe}: [read-error]")
            continue
        count += 1
        for lineno, line in enumerate(body.splitlines(), 1):
            category = structural_category(line)
            if category:
                found.append(f"{safe}:{lineno} [{category}]")
            if any(token in line for token in exact):
                found.append(f"{safe}:{lineno} [local-denylist]")
    return count, found
