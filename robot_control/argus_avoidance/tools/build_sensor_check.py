"""Build a repeatable, source-only ZIP application for the passive sensor check."""

import argparse
import hashlib
from io import BytesIO
from pathlib import Path
import stat
from zipfile import ZIP_STORED, ZipFile, ZipInfo


SOURCE_ROOT = Path(__file__).resolve().parents[1]
ENTRY_POINT = b'from argus_avoidance.v33.sensor_check import main\n\nmain()\n'
# Explicit import closure, including lazily loaded camera and registration probes.
# NumPy and OpenCV come from the target Python environment.
SOURCES = (
    'argus_avoidance/__init__.py',
    'argus_avoidance/core.py',
    'argus_avoidance/heading_replay.py',
    'argus_avoidance/line_preview.py',
    'argus_avoidance/straight_escape.py',
    'argus_avoidance/v3/__init__.py',
    'argus_avoidance/v3/relative.py',
    'argus_avoidance/v33/__init__.py',
    'argus_avoidance/v33/camera_health.py',
    'argus_avoidance/v33/camera_motion.py',
    'argus_avoidance/v33/passive_preflight.py',
    'argus_avoidance/v33/point_observer.py',
    'argus_avoidance/v33/relative_observer.py',
    'argus_avoidance/v33/sensor_check.py',
)


def source_bytes(path):
    # Universal newline reading keeps CRLF and LF worktrees equivalent.
    source = path.read_text(encoding='utf-8')
    if source and not source.endswith('\n'):
        source += '\n'
    return source.encode('utf-8')


def build(destination):
    payload = BytesIO()
    with ZipFile(payload, 'w', compression=ZIP_STORED) as archive:
        for name in sorted(('__main__.py', *SOURCES)):
            if name == '__main__.py':
                contents = ENTRY_POINT
            else:
                source = SOURCE_ROOT / name
                if source.resolve(strict=True) != source or not source.is_file():
                    raise ValueError(f'Expected a regular allowlisted source: {name}')
                contents = source_bytes(source)
            member = ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            member.create_system = 3
            member.external_attr = (stat.S_IFREG | 0o644) << 16
            archive.writestr(member, contents)

    binary = payload.getvalue()
    with destination.open('xb') as output:
        output.write(binary)
    return hashlib.sha256(binary).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path, help='New path for the .pyz archive')
    args = parser.parse_args()
    try:
        checksum = build(args.destination)
    except FileExistsError:
        parser.error('The destination already exists.')
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f'{checksum}  {args.destination}')


if __name__ == '__main__':
    main()
