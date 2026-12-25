#!/usr/bin/env python3
"""Check the commands in the documentation against the source at this revision.

Every ``bash``/``sh``/``console`` block in README.md, docs/*.md and
docs/tutorials/ is split into commands, and each command is checked
statically against the source tree it would run:

- ``ros2 launch PKG FILE name:=value``: the package and launch file exist and
  every argument name occurs in that launch file or a launch file it includes;
- ``ros2 run PKG EXE``: the executable is installed by the package's setup.py
  or CMakeLists.txt, and its ``--flags`` occur in the entry module;
- ``python3 -m MODULE``, ``python3 FILE``, ``bash FILE`` and ``./FILE`` (also
  behind ``xvfb-run``, ``timeout`` or ``VAR=value`` prefixes): the module or file
  exists and its ``--flags`` occur in its source;
- console scripts such as ``robot-lab-concurrent``: as ``ros2 run``;
- ``source FILE`` and ``colcon build --packages-select``: the file or packages exist.

A package outside ``src`` (an apt or provisioned overlay) is looked up on
``AMENT_PREFIX_PATH``: its launch file or executable must be installed there;
its arguments are not checked.  Run this from a shell that sourced
``scripts/ssd_env.sh`` to see the overlays the GUI sees.

Commands that need a running graph or the host (``ros2 topic``, ``git``,
``docker``, ...) are listed as runtime and not checked.  Values (paths,
placeholders such as ``<dir>``, variables) are never checked, only names.
A pass therefore means the documented names still exist at this revision; it
does not mean the command was run or that its mission works.
"""
import argparse
import ast
import json
import os
import re
import shlex
import subprocess
import sys
from pathlib import Path

SHELL_BLOCKS = ('bash', 'sh', 'shell', 'console')
SEPARATORS = {'&&', '||', ';', '|', '&'}
WRAPPERS = {'xvfb-run': {'-a', '--auto-servernum'}, 'timeout': set(), 'env': set(), 'nohup': set(),
            'setsid': set(), 'time': set(), 'exec': set(), 'sudo': set(), 'flock': set()}
RUNTIME = {'ros2 topic', 'ros2 service', 'ros2 param', 'ros2 action', 'ros2 bag', 'ros2 node', 'ros2 pkg',
           'ros2 doctor', 'ros2 interface', 'ros2 lifecycle', 'ros2 control', 'ros2 daemon'}
PLAIN = {'cd', 'export', 'mkdir', 'git', 'docker', 'pip', 'pip3', 'sudo', 'apt', 'apt-get', 'ls', 'cat', 'echo',
         'rm', 'cp', 'mv', 'ln', 'tail', 'head', 'grep', 'kill', 'pkill', 'pgrep', 'wget', 'curl', 'tar',
         'unzip', 'chmod', 'df', 'du', 'nvidia-smi', 'rviz2', 'gz', 'ign', 'xhost', 'rosdep', 'vcs', 'code',
         'jq', 'watch', 'sleep', 'wait', 'unset', 'set', 'read', 'for', 'do', 'done', 'if', 'then', 'fi',
         'while', 'test', 'true', 'false', 'printf', 'find', 'sed', 'awk', 'sort', 'touch', 'tee', 'xdg-open',
         'robot-lab', 'cmake', 'make', 'blender', 'nproc', 'free', 'id', 'which', 'mount', 'umount', 'python3',
         'python', 'ros2', 'colcon', 'source', '.', 'bash', 'sh'}


def shell_blocks(text):
    """(first line number, body) of every shell code block."""
    for match in re.finditer(r'^```([\w-]*)[^\n]*\n(.*?)^```', text, re.S | re.M):
        if match.group(1) in SHELL_BLOCKS:
            yield text.count('\n', 0, match.start(2)) + 1, match.group(2)


def block_commands(start, body):
    """(line, command text) per logical line: continuations joined, comments, prompts and heredocs dropped."""
    lines = body.split('\n')
    index, heredoc = 0, None
    while index < len(lines):
        number, line = start + index, lines[index]
        while line.endswith('\\') and index + 1 < len(lines):
            index += 1
            line = line[:-1] + ' ' + lines[index].strip()
        index += 1
        stripped = line.strip()
        if heredoc:
            if stripped == heredoc:
                heredoc = None
            continue
        marker = re.search(r"<<-?\s*['\"]?(\w+)['\"]?", stripped)
        if marker:
            heredoc = marker.group(1)
            stripped = stripped[:marker.start()]
        stripped = re.sub(r'^\$\s+', '', stripped)
        if not stripped or stripped.startswith('#'):
            continue
        yield number, stripped


def split_commands(text):
    """Simple commands of one line; None when the shell syntax cannot be tokenised."""
    lexer = shlex.shlex(text, posix=True, punctuation_chars=';&|<>')
    lexer.whitespace_split = True
    lexer.commenters = '#'
    try:
        tokens = list(lexer)
    except ValueError:
        return None
    commands, current, skip = [], [], False
    for token in tokens:
        if skip:
            skip = False
            continue
        if token in SEPARATORS:
            if current:
                commands.append(current)
            current = []
        elif token.startswith(('>', '<', '&>')):
            # A redirection: drop its file descriptor (the 2 of 2>&1) and its target.
            if current and current[-1].isdigit():
                current.pop()
            skip = True
        else:
            current.append(token)
    if current:
        commands.append(current)
    return commands


def unwrap(tokens):
    """Drop VAR=value prefixes and wrappers such as xvfb-run -a or timeout 600."""
    tokens = list(tokens)
    while tokens:
        head = tokens[0]
        if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*=.*', head):
            tokens.pop(0)
        elif head in WRAPPERS:
            tokens.pop(0)
            while tokens and (tokens[0].startswith('-') or tokens[0] in WRAPPERS[head]
                              or re.fullmatch(r'[\d.]+[smh]?', tokens[0])):
                tokens.pop(0)
        else:
            break
    return tokens


class Source:
    """Packages, launch files and executables of one source tree."""

    def __init__(self, root):
        self.root = Path(root)
        self.packages = {}
        for manifest in (self.root / 'src').rglob('package.xml'):
            if any(part in ('build', 'install', 'log') or part.startswith('.') for part in manifest.relative_to(self.root).parts):
                continue
            name = re.search(r'<name>\s*([^<\s]+)\s*</name>', manifest.read_text(errors='replace'))
            if name:
                self.packages.setdefault(name.group(1), manifest.parent)
        self.launch_files = {}
        for package in self.packages.values():
            for path in sorted(package.rglob('*.launch.py')) + sorted(package.rglob('*.launch.xml')):
                self.launch_files.setdefault(path.name, path)
        self._closure = {}
        self.console_scripts = {}
        for package, directory in self.packages.items():
            setup = directory / 'setup.py'
            if setup.is_file():
                for name in re.findall(r"['\"]\s*([\w-]+)\s*=\s*[\w.]+\s*:\s*\w+\s*['\"]", setup.read_text(errors='replace')):
                    self.console_scripts.setdefault(name, package)
        self.external = {}
        for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
            if prefix and (Path(prefix) / 'share').is_dir():
                for share in (Path(prefix) / 'share').iterdir():
                    if share.name not in self.packages and (share / 'package.xml').is_file():
                        self.external.setdefault(share.name, Path(prefix))

    def launch_closure(self, path):
        """The launch file and every launch file it names, recursively, as one text."""
        if path not in self._closure:
            seen, pending, texts = set(), [path], []
            while pending:
                current = pending.pop()
                if current in seen:
                    continue
                seen.add(current)
                text = current.read_text(errors='replace')
                texts.append(text)
                for name in re.findall(r"['\"]([\w-]+\.launch\.(?:py|xml))['\"]", text):
                    if name in self.launch_files:
                        pending.append(self.launch_files[name])
            self._closure[path] = '\n'.join(texts)
        return self._closure[path]

    def executable(self, package, name):
        """(source file or None, problem or None) of `ros2 run package name`."""
        directory = self.packages[package]
        setup = directory / 'setup.py'
        if setup.is_file():
            match = re.search(r"['\"]\s*%s\s*=\s*([\w.]+)\s*:" % re.escape(name), setup.read_text())
            if match:
                module = directory.joinpath(*match.group(1).split('.'))
                for candidate in (module.with_suffix('.py'), module / '__init__.py'):
                    if candidate.is_file():
                        return candidate, None
                return None, None
        cmake = directory / 'CMakeLists.txt'
        if cmake.is_file() and re.search(r'\b%s\b' % re.escape(name), cmake.read_text()):
            found = [path for path in directory.rglob(name) if path.is_file()]
            return (found[0] if found else None), None
        scripts = [path for path in (directory / 'scripts').glob(name)] if (directory / 'scripts').is_dir() else []
        if scripts and setup.is_file() and 'scripts' in setup.read_text():
            return scripts[0], None
        return None, 'package %s installs no executable %s' % (package, name)

    def module_file(self, module):
        parts = module.split('.')
        for package in self.packages.values():
            for base in (package, package / 'python'):
                path = base.joinpath(*parts)
                for candidate in (path.with_suffix('.py'), path / '__main__.py', path / '__init__.py'):
                    if candidate.is_file():
                        return candidate
        return None


def flags(tokens):
    """--long flags given to a program (up to a bare -- or ros2 --ros-args)."""
    found = []
    for token in tokens:
        if token in ('--', '--ros-args'):
            break
        if re.fullmatch(r'--[A-Za-z][\w-]*(=.*)?', token):
            found.append(token.split('=', 1)[0])
    return found


def missing_flags(path, given, extra=()):
    if path is None:
        return []
    texts = [path.read_text(errors='replace')] + [Path(item).read_text(errors='replace') for item in extra]

    def defined(flag, text):
        if flag in text:
            return True
        # Options built in a loop: parser.add_argument('--' + key.replace('_', '-')) over quoted keys.
        key = flag[2:].replace('-', '_')
        return bool(re.search(r"['\"]--['\"]\s*\+", text) and re.search(r"['\"]%s['\"]" % re.escape(key), text))
    return [flag for flag in given if flag != '--help' and not any(defined(flag, text) for text in texts)]


def local_imports(path, source):
    """Source files of robot_lab modules a Python file imports (option parsers are often shared)."""
    if path is None or path.suffix != '.py':
        return []
    try:
        tree = ast.parse(path.read_text(errors='replace'))
    except SyntaxError:
        return []
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            names.add(node.module)
            names.update(node.module + '.' + alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level:
            base = path.parent
            for _ in range(node.level - 1):
                base = base.parent
            for alias in node.names:
                for name in ((node.module or '') + '.' + alias.name, node.module or alias.name):
                    candidate = base.joinpath(*name.strip('.').split('.')).with_suffix('.py')
                    if candidate.is_file():
                        names.add(str(candidate))
        elif isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
    files = []
    for name in names:
        sibling = path.parent / (name.split('.')[0] + '.py')
        if name.endswith('.py'):
            files.append(name)
        elif sibling.is_file() and sibling != path:
            files.append(str(sibling))
        elif name.startswith('robot_lab'):
            found = source.module_file(name)
            if found:
                files.append(str(found))
    return files


def is_value(token):
    return any(mark in token for mark in ('$', '<', '>', '*', '{', '`')) or token.startswith('~')


def check(tokens, source):
    """(kind, problems) of one simple command; problems None when it is not checked."""
    tokens = unwrap(tokens)
    if not tokens:
        return 'assignment', None
    head = tokens[0]
    if head == 'ros2' and len(tokens) > 1:
        verb = 'ros2 ' + tokens[1]
        if verb == 'ros2 launch':
            if len(tokens) < 4 or is_value(tokens[2]) or is_value(tokens[3]):
                return verb, None
            package, launch = tokens[2], tokens[3]
            if package not in source.packages:
                return verb, external(source, package, 'share', launch)
            path = source.launch_files.get(launch)
            if path is None or source.packages[package] not in path.parents:
                return verb, ['package %s has no launch file %s' % (package, launch)]
            closure = source.launch_closure(path)
            problems = []
            for argument in tokens[4:]:
                name = argument.split(':=', 1)[0]
                if ':=' in argument and not is_value(name) and not re.search(r"['\"]%s['\"]" % re.escape(name), closure):
                    problems.append('argument %s is not used by %s or its includes' % (name, launch))
            return verb, problems
        if verb == 'ros2 run':
            if len(tokens) < 4 or is_value(tokens[2]) or is_value(tokens[3]):
                return verb, None
            package = tokens[2]
            if package not in source.packages:
                return verb, external(source, package, 'lib', tokens[3])
            path, problem = source.executable(package, tokens[3])
            if problem:
                return verb, [problem]
            return verb, ['flag %s not in %s' % (flag, path.relative_to(source.root))
                          for flag in missing_flags(path, flags(tokens[4:]), local_imports(path, source))]
        return verb, None
    if head in ('python3', 'python'):
        if len(tokens) > 2 and tokens[1] == '-m':
            module = tokens[2]
            path = None if is_value(module) else source.module_file(module)
            if path is None:
                # Modules of other installs (pytest, venv) are not checked.
                return 'python3 -m', ['no module %s' % module] if module.startswith('robot_lab') else None
            return 'python3 -m', ['flag %s not in %s' % (flag, path.relative_to(source.root))
                                  for flag in missing_flags(path, flags(tokens[3:]), local_imports(path, source))]
        if len(tokens) > 1 and not tokens[1].startswith('-'):
            return script(tokens[1], tokens[2:], source)
        return 'python3', None
    if head in ('bash', 'sh') and len(tokens) > 1 and not tokens[1].startswith('-'):
        return script(tokens[1], tokens[2:], source)
    if '/' in head and not head.startswith(('/', '~', '$')):
        return script(head, tokens[1:], source)
    if head in source.console_scripts:
        path, problem = source.executable(source.console_scripts[head], head)
        if problem:
            return 'console script', [problem]
        return 'console script', ['flag %s not in %s' % (flag, path.relative_to(source.root))
                                  for flag in missing_flags(path, flags(tokens[1:]), local_imports(path, source))]
    if head in ('source', '.') and len(tokens) > 1:
        target = tokens[1]
        if is_value(target) or target.startswith(('/', 'install/', '../')):
            return 'source', None
        return 'source', [] if (source.root / target).is_file() else ['no file %s' % target]
    if head == 'colcon':
        packages = []
        if '--packages-select' in tokens:
            for token in tokens[tokens.index('--packages-select') + 1:]:
                if token.startswith('-'):
                    break
                packages.append(token)
        return 'colcon', [('no package %s' % name) for name in packages if not is_value(name) and name not in source.packages]
    return head if head in PLAIN else 'other', None


def external(source, package, folder, name):
    """Problems of a launch file or executable of a package installed outside src."""
    prefix = source.external.get(package)
    if prefix is None:
        return ['no package %s in src or on AMENT_PREFIX_PATH' % package]
    if not any(path.is_file() for path in (prefix / folder / package).rglob(name)):
        return ['%s (%s) installs no %s' % (package, prefix, name)]
    return []


def script(target, arguments, source):
    if is_value(target) or target.startswith(('/', '~')):
        return 'script', None
    path = source.root / target
    if not path.is_file():
        return 'script', ['no file %s' % target]
    return 'script', ['flag %s not in %s' % (flag, target)
                      for flag in missing_flags(path, flags(arguments), local_imports(path, source))]


def documents(root):
    root = Path(root)
    return [path for path in [root / 'README.md', *sorted((root / 'docs').glob('*.md')),
                              *sorted((root / 'docs' / 'tutorials').rglob('*.md'))] if path.is_file()]


def revision(root):
    def git(*arguments):
        return subprocess.check_output(['git', *arguments], cwd=root, text=True, timeout=30,
                                       stderr=subprocess.DEVNULL).rstrip()
    try:
        return dict(revision=git('rev-parse', 'HEAD'),
                    modified_documents=sorted(line[3:] for line in git('status', '--porcelain', '--', 'README.md', 'docs').splitlines()
                                              if line[3:].endswith('.md') and '/status/' not in line))
    except (OSError, subprocess.SubprocessError) as exc:
        return dict(revision=None, error=str(exc))


def run(root):
    root = Path(root).resolve()
    source = Source(root)
    records = []
    for document in documents(root):
        name = str(document.relative_to(root))
        for start, body in shell_blocks(document.read_text(errors='replace')):
            for line, text in block_commands(start, body):
                commands = None if '$(' in text or '`' in text else split_commands(text)
                if commands is None:
                    records.append(dict(document=name, line=line, command=text, kind='substitution' if '$(' in text or '`' in text else 'unparsed', status='unchecked'))
                    continue
                for tokens in commands:
                    kind, problems = check(tokens, source)
                    records.append(dict(document=name, line=line, command=shlex.join(tokens), kind=kind,
                                        status='unchecked' if problems is None else 'failed' if problems else 'ok',
                                        **(dict(problems=problems) if problems else {})))
    summary = {}
    for record in records:
        summary.setdefault(record['status'], 0)
        summary[record['status']] += 1
    kinds = {}
    for record in records:
        kinds.setdefault(record['kind'], dict(ok=0, failed=0, unchecked=0))[record['status']] += 1
    return dict(schema='robot_lab.documented_commands.v1', root=str(root), **revision(root),
                documents=len(documents(root)), summary=summary, kinds=kinds, commands=records)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--root', default=Path(__file__).resolve().parents[1], type=Path)
    parser.add_argument('--output', type=Path, help='write the full JSON report here')
    options = parser.parse_args(argv)
    report = run(options.root)
    if options.output:
        options.output.write_text(json.dumps(report, indent=1) + '\n')
    for record in report['commands']:
        if record['status'] == 'failed':
            print('%s:%d: %s' % (record['document'], record['line'], '; '.join(record['problems'])))
    print('revision %s, %d documents: %s' % (report.get('revision'), report['documents'],
                                             ', '.join('%s %d' % item for item in sorted(report['summary'].items()))))
    return 1 if report['summary'].get('failed') else 0


if __name__ == '__main__':
    sys.exit(main())
