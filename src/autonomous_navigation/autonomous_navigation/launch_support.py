"""Shared startup checks for the two public simulation entry points."""
from pathlib import Path


def ensure_no_running_stack(context):
    """Refuse conflicting worlds/controllers without terminating user processes."""
    conflicts=[]
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            fields=path.joinpath('cmdline').read_bytes().split(b'\0')
            executable=fields[0].decode(errors='replace').strip()
        except (OSError,IndexError):
            continue
        if executable=='gz sim server' or executable.endswith(('/markov_localizer','/task1_localizer')):
            conflicts.append((path.name,executable))
    if conflicts:
        detail=', '.join(f'{pid}: {name}' for pid,name in conflicts)
        raise RuntimeError('A simulation/localizer is already running. Stop the old launch with Ctrl+C before starting another task. '+detail)
    return []
