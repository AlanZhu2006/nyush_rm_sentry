"""Publish a validated map generation while retaining the preceding files."""

from __future__ import annotations

from datetime import datetime, timezone
import errno
import fcntl
import os
from pathlib import Path
import re
import shutil
import stat
import tempfile


MAP_SUFFIXES = ('.pcd', '.pgm', '.lidar-mode', '.yaml')
READY_SUFFIXES = ('.pcd', '.pgm', '.yaml')
MAP_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9._-]{0,63}')
HARD_LINK_FALLBACK = {errno.EXDEV, errno.EPERM, errno.EOPNOTSUPP, errno.EMLINK}


def map_files_exist(directory: Path, name: str) -> bool:
    """Keep legacy readiness semantics, including saved maps without a mode file."""
    if not MAP_NAME.fullmatch(name):
        return False
    paths = [directory / (name + suffix) for suffix in READY_SUFFIXES]
    try:
        return all(path.is_file() and path.stat().st_size > 0 for path in paths)
    except OSError:
        return False


def _validate_staged_files(staging: Path, name: str) -> tuple[Path, ...]:
    paths = tuple(staging / (name + suffix) for suffix in MAP_SUFFIXES)
    for path in paths:
        try:
            entry = path.lstat()
        except FileNotFoundError:
            raise ValueError(f'Staged map file is missing: {path.name}') from None
        if not stat.S_ISREG(entry.st_mode) or entry.st_size <= 0:
            raise ValueError(f'Staged map file must be a nonempty regular file: {path.name}')

    mode = paths[2].read_text(encoding='utf-8').strip()
    if mode not in {'dual', 'primary'}:
        raise ValueError('Staged map has an invalid LiDAR mode')

    image_lines = re.findall(r'^image[ \t]*:[ \t]*(.*)$', paths[3].read_text(encoding='utf-8'), re.MULTILINE)
    image = re.escape(name + '.pgm')
    value = rf'''(?:{image}|'{image}'|"{image}")[ \t]*(?:[ \t]+#.*)?'''
    if len(image_lines) != 1 or re.fullmatch(value, image_lines[0]) is None:
        raise ValueError(f'Staged map YAML must reference {name}.pgm by relative basename')
    return paths


def _previous_files(destinations: tuple[Path, ...]) -> tuple[Path, ...]:
    old = []
    for path in destinations:
        try:
            entry = path.lstat()
        except FileNotFoundError:
            continue
        if not (stat.S_ISREG(entry.st_mode) or stat.S_ISLNK(entry.st_mode)):
            raise ValueError(f'Map destination must be a regular file or symlink: {path.name}')
        old.append(path)
    return tuple(old)


def _archive_file(path: Path, archived: Path) -> None:
    if path.is_symlink():
        archived.symlink_to(os.readlink(path))
        return
    try:
        os.link(path, archived, follow_symlinks=False)
    except OSError as error:
        if error.errno not in HARD_LINK_FALLBACK:
            raise
        shutil.copy2(path, archived, follow_symlinks=False)


def _restore_previous(
    installed: list[Path], old: tuple[Path, ...], archive: Path | None,
) -> list[str]:
    failed = []
    for path in reversed(installed):
        try:
            if path in old and archive is not None:
                os.replace(archive / path.name, path)
            else:
                path.unlink(missing_ok=True)
        except OSError:
            failed.append(path.name)
    return failed


def _ensure_archive_directory(path: Path) -> bool:
    try:
        path.mkdir(mode=0o700)
    except FileExistsError:
        if not stat.S_ISDIR(path.lstat().st_mode):
            raise ValueError('Map backup path must be a real directory') from None
        return False
    return True


def _sync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def publish_map(staging: Path, maps_dir: Path, name: str) -> Path | None:
    """Publish staged files in order, keeping an old set if present.

    The staging files are consumed. The backup records the original link text
    for any symlink destinations. A process loss during the series of renames
    may require restoring from that backup.
    """
    if not MAP_NAME.fullmatch(name):
        raise ValueError('Invalid map name')
    staging = staging.resolve(strict=True)
    maps_dir = maps_dir.resolve(strict=True)
    if staging.parent != maps_dir:
        raise ValueError('Map staging must be a direct child of the saved directory')

    descriptor = os.open(maps_dir, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another map save is in progress. Retry when it finishes') from None

        sources = _validate_staged_files(staging, name)
        destinations = tuple(maps_dir / path.name for path in sources)
        old = _previous_files(destinations)
        for source in sources:
            with source.open('rb') as opened:
                os.fsync(opened.fileno())

        archive_root = maps_dir / '.foxglove-map-backups'
        history = archive_root / name
        archive = None
        created: list[Path] = []
        keep_archive = False
        try:
            if old:
                for path in (archive_root, history):
                    if _ensure_archive_directory(path):
                        created.append(path)
                timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
                archive = Path(tempfile.mkdtemp(prefix=f'{timestamp}-', dir=history))
                for path in old:
                    _archive_file(path, archive / path.name)
                for path in (archive, history, archive_root):
                    _sync_directory(path)
                os.fsync(descriptor)

            installed: list[Path] = []
            try:
                for source, destination in zip(sources, destinations, strict=True):
                    os.replace(source, destination)
                    installed.append(destination)
                os.fsync(descriptor)
            except BaseException as error:
                failed = _restore_previous(installed, old, archive)
                if failed:
                    keep_archive = archive is not None
                    message = 'Map publication failed and could not restore: ' + ', '.join(failed)
                    if archive is not None:
                        message += f'. Remaining backup files are in {archive}'
                    raise RuntimeError(message) from error
                raise

            keep_archive = archive is not None
            return archive
        finally:
            if not keep_archive:
                if archive is not None:
                    shutil.rmtree(archive, ignore_errors=True)
                for path in reversed(created):
                    try:
                        path.rmdir()
                    except OSError:
                        pass
    finally:
        os.close(descriptor)
