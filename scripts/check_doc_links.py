#!/usr/bin/env python3
"""Check the relative links in the tracked Markdown files.

A link must point to a file or folder that git tracks, so it also works on
another machine, and a ``#section`` must be a heading of the target (GitHub's
naming). Web links, code blocks and ``_upstream`` copies are not checked.
Prints each broken link and exits with status 1 if there is one.
"""
import os
import re
import subprocess
import sys
from pathlib import Path


def without_code(text):
    """Return *text* without fenced blocks and inline code."""
    text = re.sub(r'^ *```.*?^ *```', '', text, flags=re.S | re.M)
    return re.sub(r'`[^`\n]*`', '', text)


def anchors(text):
    """Return the section names GitHub gives the headings of *text*."""
    names, seen = set(re.findall(r'(?:id|name)="([^"]+)"', text)), {}
    for heading in re.findall(r'^#{1,6}\s+(.*)', re.sub(r'^ *```.*?^ *```', '', text, flags=re.S | re.M), flags=re.M):
        name = re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', heading).strip().lower()
        name = re.sub(r'[^\w\- ]', '', name).replace(' ', '-')
        names.add(name if name not in seen else '%s-%d' % (name, seen[name]))
        seen[name] = seen.get(name, 0) + 1
    return names


def broken_links(root, tracked):
    """Return (number of links, [(file, link, reason)]) for the tracked Markdown files below *root*."""
    root, files, count, broken = Path(root), set(tracked), 0, []
    folders = {str(parent) for name in files for parent in Path(name).parents}
    for name in sorted(files):
        if not name.endswith('.md') or '_upstream' in name or not (root/name).exists():
            continue
        for link in re.findall(r'\]\(([^)\s]+)\)', without_code((root/name).read_text())):
            if re.match(r'[a-z]+:', link):
                continue
            count += 1
            path, _, section = link.partition('#')
            target = os.path.normpath(os.path.join(os.path.dirname(name), path)) if path else name
            if target not in files and target not in folders:
                broken.append((name, link, 'not in git' if (root/target).exists() else 'missing'))
            elif section and target.endswith('.md') and section.lower() not in anchors((root/target).read_text()):
                broken.append((name, link, 'no such heading'))
    return count, broken


def main():
    root = Path(__file__).resolve().parent.parent
    tracked = subprocess.check_output(['git', '-C', str(root), 'ls-files', '-z'], text=True).split('\0')
    count, broken = broken_links(root, [name for name in tracked if name])
    for name, link, reason in broken:
        print('%s: %s (%s)' % (name, link, reason))
    print('%d links, %d broken' % (count, len(broken)))
    return bool(broken)


if __name__ == '__main__':
    sys.exit(main())
