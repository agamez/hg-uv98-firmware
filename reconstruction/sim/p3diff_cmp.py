#!/usr/bin/env python3
"""p3diff_cmp.py ORIG.stream REC.stream — the p3diff postfix comparator.

Byte-counts both streams (the final trailing newline dropped), computes the
longest matching line-prefix, prints the counts + the first divergence
context, exits 0 when 100.00% (both full) else 1.
"""
import sys

with open(sys.argv[1], 'rb') as f:
    a = f.read().decode('utf-8', 'replace').split('\n')
with open(sys.argv[2], 'rb') as f:
    b = f.read().decode('utf-8', 'replace').split('\n')
if a and a[-1] == '':
    a.pop()
if b and b[-1] == '':
    b.pop()
n = min(len(a), len(b))
prefix = n
for i in range(n):
    if a[i] != b[i]:
        prefix = i
        break
longer = max(len(a), len(b))
print(f"orig={len(a)} rec={len(b)} prefix={prefix} ({100.0*prefix/longer:.2f}% of the longer stream)")
ctx = 0
i = prefix
while i < max(len(a), len(b)) and ctx < 20:
    x = a[i] if i < len(a) else '<end>'
    y = b[i] if i < len(b) else '<end>'
    print(f"  ev{i+1}: orig {x}  |  rec {y}")
    ctx += 1
    i += 1
sys.exit(0 if prefix == len(a) == len(b) else 1)
