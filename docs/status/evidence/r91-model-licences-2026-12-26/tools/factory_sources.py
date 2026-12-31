"""Trace every factory model file (and HOSPI) to candidate repositories by git blob hash, over their whole history."""
import collections, glob, hashlib, json, os, subprocess, sys, zipfile
W, OUT = sys.argv[1:3]
sha = lambda b: hashlib.sha1(b'blob %d\0' % len(b) + b).hexdigest()
blobs = {}
for repo in sys.argv[3:]:
    log = subprocess.run(['git', '-C', repo, 'log', '--all', '--raw', '--no-abbrev', '--no-renames', '--format='],
                         capture_output=True, text=True, errors='replace').stdout
    name = os.path.basename(repo).replace('.git', '').replace('__', '/')
    for line in log.splitlines():
        if line.startswith(':'):
            head, path = line.split('\t', 1)
            blobs.setdefault(head.split()[3], {}).setdefault(name, path)
files = collections.defaultdict(list)
root = os.path.join(W, 'worlds/factory')
for folder, _, names in os.walk(root):
    parts = os.path.relpath(folder, root).split('/')
    model = next((parts[i + 1] for i, p in enumerate(parts[:-1]) if p.startswith('models')), '(world files)')
    for n in names:
        data = open(os.path.join(folder, n), 'rb').read()
        if data:
            files[model].append((os.path.relpath(os.path.join(folder, n), root), data))
for z in glob.glob(W + '/worlds/hospital/*.zip'):
    with zipfile.ZipFile(z) as archive:
        for i in archive.infolist():
            if '/HOSPI/' in i.filename and i.file_size:
                files['HOSPI'].append((i.filename, archive.read(i)))
result = {}
for model, rows in sorted(files.items()):
    count, missing, where = collections.Counter(), [], {}
    for path, data in rows:
        # The dataset may have changed the line endings, so both spellings are tried.
        found = blobs.get(sha(data)) or blobs.get(sha(data.replace(b'\r\n', b'\n'))) or {}
        count.update(found.keys())
        if not found:
            missing.append(path)
        for repo, source in found.items():
            where.setdefault(repo, source)
    result[model] = dict(files=len(rows), matched=dict(count), unmatched=missing, example=where)
    print(model, len(rows), dict(count), 'unmatched', len(missing))
json.dump(result, open(OUT, 'w'), indent=1)
