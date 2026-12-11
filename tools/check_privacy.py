#!/usr/bin/env python3
"""项目仓隐私检查。规则与本地精确扫描用法见 docs/PRIVACY.md。"""
from pathlib import Path
import sys

from privacy_scan import scan_repository

ROOT = Path(__file__).resolve().parent.parent

scanned, errors = scan_repository(ROOT)
patterns = set((ROOT / ".gitignore").read_text(encoding="utf-8").splitlines())
if "secrets.h" not in patterns or not patterns.intersection({".env", "*.env"}):
    errors.append(".gitignore 必须忽略 secrets.h 和 .env")
if errors:
    for error in errors:
        print(f"[check_privacy] FAIL: {error}")
    sys.exit(1)
print(f"[check_privacy] OK：扫描 {scanned} 个文本文件，未触发已配置的隐私规则")
