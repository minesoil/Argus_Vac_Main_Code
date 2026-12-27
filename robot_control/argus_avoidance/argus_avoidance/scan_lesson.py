"""Show how the offline V3.6 simulator responds to missing LiDAR scans."""

import argparse

from .closed_loop_v2 import run
from .rooms_v2 import ROOMS


def simulate(miss):
    # The simulator takes one scan every 0.2 s. Tick 10 is at 2.0 s.
    return run(ROOMS['lounge'], seconds=5, seed=17, policy='v36',
               stress='combined', delay_aware=True, dropout=range(10, 10 + miss))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--miss', type=int, choices=range(7), default=1,
                        help='consecutive missing scans starting at 2.0 s (default: 1)')
    trial = simulate(parser.parse_args().miss)
    print(f"{'t (s)':>5}  {'registration_fresh':18}  {'state':10}  {'direction':9}  queued")
    for row in trial['trace']:
        if 1.8 <= row['t'] <= 3.4:
            queued = ', '.join(command or '-' for command in row['queued'])
            print(f"{row['t']:5.1f}  {str(row['registration_fresh']):18}  "
                  f"{row['state']:10}  {row['direction'] or '-':9}  [{queued}]")
    result = trial['result']
    print(f"Outcome {result['outcome']} at {result['elapsed']:.1f} s")


if __name__ == '__main__':
    main()
