"""Run the camera-aware drone follower on the lane-change route."""
import argparse
from datetime import datetime
from pathlib import Path
import uuid

from drone_following.parameters import load_config
from drone_following.simulation import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--duration', type=float, help='Simulation duration in multiples of 0.1 s')
    args = parser.parse_args()
    cfg = load_config(args.config)
    if args.duration is not None:
        import numpy as np
        if not np.isfinite(args.duration) or args.duration < cfg['dt'] or not np.isclose(args.duration/cfg['dt'], round(args.duration/cfg['dt'])):
            parser.error('Duration must be a positive multiple of 0.1 s')
        cfg['duration_s'] = args.duration
    output = args.output or Path('outputs')/(datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])

    def progress(step, total, decision):
        if step == 1 or step % 10 == 0 or step == total:
            print(f'{step}/{total} steps; solve {decision["solve_ms"]:.0f} ms', flush=True)

    summary = run(cfg, output, progress)
    print(f'{"Completed" if summary["completed"] else "Stopped"}: {output.resolve()}', flush=True)
    return 0 if summary['completed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
