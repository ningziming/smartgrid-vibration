"""Write a read-only recording inventory; do not infer experimental validity."""
import argparse
import hashlib
import json
from pathlib import Path


def main():
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=root / 'docs' / 'recordings-index.json')
    args = parser.parse_args()
    layout = json.loads((root / 'tools' / 'layout.json').read_text(encoding='utf-8-sig'))
    directories = [root / layout[key] for key in ('recordings', 'legacyRecordings')]
    groups = []
    for directory in directories:
        for session in sorted(directory.iterdir()) if directory.is_dir() else []:
            if not session.is_dir():
                continue
            files = []
            for file in sorted(session.rglob('*')):
                if file.is_file():
                    with file.open('rb') as stream:
                        digest = hashlib.file_digest(stream, 'sha256').hexdigest()
                    files.append({
                        'path': file.relative_to(root).as_posix(),
                        'bytes': file.stat().st_size,
                        'sha256': digest,
                    })
            if files:
                groups.append({'session': session.relative_to(root).as_posix(), 'classification': 'imported-unverified', 'files': files})
    result = {'schema': 1, 'note': 'File identity only; not proof of hardware version or valid measurements.', 'sessions': groups}
    output = args.output.resolve()
    if any(output == directory.resolve() or directory.resolve() in output.parents for directory in directories):
        raise ValueError('Inventory output must not be written into an original recording directory.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'INVENTORY_OK: {len(groups)} sessions -> {args.output}')


if __name__ == '__main__':
    main()
