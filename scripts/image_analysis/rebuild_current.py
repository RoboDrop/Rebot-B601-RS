"""Rebuild the current J2–J4 analysis tabs from preserved reviewed evidence.

Run with /Users/fio/.venvs/cad/bin/python. Does not access hardware, modify source
photos/reviews, or install dependencies. Outputs default to .runtime/analysis/j2-j4.
"""
import argparse
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    project = Path(__file__).resolve().parents[2]
    parser.add_argument('--analysis-root', type=Path, default=project/'.runtime/analysis')
    args = parser.parse_args()
    root = args.analysis_root.resolve(); output = root/'j2-j4'; shared = output/'shared-plane'
    scripts = Path(__file__).resolve().parent
    evidence = root/'bolt-boundaries/reviewed-with-hex.json'
    partial = root/'bolt-boundaries/partial-edge-diagnostics.json'
    ellipses = root/'bolt-patterns/ellipse-selections.json'
    review = root/'bolt-patterns/review'
    def run(name, *arguments):
        subprocess.run([sys.executable, str(scripts/name), *map(str,arguments)], check=True)
    run('rectify_joint_plane.py', '--boundaries', evidence, '--ellipses', ellipses, '--output', shared)
    run('build_boundary_comparison.py', partial if partial.exists() else evidence, '--ellipses', ellipses,
        '--review', review, '--rectification', shared/'analysis.json', '--output', output/'comparison')
    run('plot_boundary_comparison.py', output/'comparison')
    run('projective_outlier_sensitivity.py', shared/'analysis.json', '--output', shared/'outlier-sensitivity')
    run('closeup_plane_correction.py', '--analysis', shared/'analysis.json', '--boundaries', evidence,
        '--ellipses', ellipses, '--review', review, '--output', shared/'closeups-5x')


if __name__ == '__main__':
    main()
