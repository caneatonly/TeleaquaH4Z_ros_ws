#!/usr/bin/env python3
"""
BatchTestRunner.py
Automated batch testing script for Teleh4z dynamics validation experiment.

Runs multiple trials across different sea conditions and organizes output data.

Usage:
    python3 BatchTestRunner.py [options]

Options:
    --trials <num>       Number of trials per condition (default: 3)
    --duration <sec>     Duration per trial in seconds (default: 60)
    --rate <hz>          Sampling rate in Hz (default: 20)
    --output <dir>       Output directory (default: ./dynamics_data)
    --build              Build the executable before running
    --headless           Run without graphics
    --conditions <list>  Sea conditions to test (default: all)
                         Options: calm, light, moderate, heavy, all
    --help               Show this help message
"""

import os
import sys
import subprocess
import argparse
import datetime
import json
import signal
import time
from pathlib import Path


# Sea condition presets
SEA_CONDITIONS = {
    'calm': {'wave': 0.0, 'current': 0.0, 'description': 'Calm water'},
    'light': {'wave': 0.2, 'current': 0.0, 'description': 'Light waves'},
    'moderate': {'wave': 0.3, 'current': 0.0, 'description': 'Moderate waves'},
    'heavy': {'wave': 0.5, 'current': 0.0, 'description': 'Heavy waves'},
}


def parse_args():
    parser = argparse.ArgumentParser(
        description='Batch test runner for Teleh4z dynamics validation'
    )
    parser.add_argument('--trials', type=int, default=3,
                        help='Number of trials per condition')
    parser.add_argument('--duration', type=float, default=60.0,
                        help='Duration per trial in seconds')
    parser.add_argument('--rate', type=float, default=20.0,
                        help='Sampling rate in Hz')
    parser.add_argument('--output', type=str, default='/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data',
                        help='Output directory')
    parser.add_argument('--build', action='store_true',
                        help='Build executable before running')
    parser.add_argument('--headless', action='store_true', default=False,
                        help='Run without graphics (default: True for batch testing)')
    parser.add_argument('--conditions', type=str, default='all',
                        choices=['calm', 'light', 'moderate', 'heavy', 'all'],
                        help='Sea conditions to test')
    return parser.parse_args()


def build_executable():
    """Build the Teleh4zDynamicsValidation executable."""
    print("=" * 50)
    print("Building Teleh4zDynamicsValidation...")
    print("=" * 50)

    # Find the build directory
    script_dir = Path(__file__).parent
    project_root = script_dir.parent
    build_dir = project_root / 'build'

    if not build_dir.exists():
        print(f"Creating build directory: {build_dir}")
        build_dir.mkdir()

    # Run cmake and make
    os.chdir(build_dir)

    # Configure
    result = subprocess.run(['cmake', '..'], capture_output=True, text=True)
    if result.returncode != 0:
        print("CMake configuration failed:")
        print(result.stderr)
        return False

    # Build
    result = subprocess.run(['make', 'Teleh4zDynamicsValidation', '-j4'],
                          capture_output=True, text=True)
    if result.returncode != 0:
        print("Build failed:")
        print(result.stderr)
        return False

    print("Build successful!")
    return True


def find_executable():
    """Find the Teleh4zDynamicsValidation executable."""
    script_dir = Path(__file__).parent
    project_root = script_dir.parent

    # Check common build locations
    possible_paths = [
        project_root / 'build' / 'Tests' / 'Teleh4zDynamicsValidation',
        project_root / 'build' / 'Teleh4zDynamicsValidation',
        project_root / 'Tests' / 'Teleh4zDynamicsValidation',
    ]

    for path in possible_paths:
        if path.exists() and os.access(path, os.X_OK):
            return str(path)

    return None


def run_trial(executable, condition_name, condition_params, trial_num,
              duration, rate, output_dir, headless):
    """Run a single trial."""
    output_subdir = Path(output_dir) / condition_name
    output_subdir.mkdir(parents=True, exist_ok=True)

    cmd = [
        executable,
        '--wave', str(condition_params['wave']),
        '--current', str(condition_params['current']),
        '--duration', str(duration),
        '--trial', str(trial_num),
        '--rate', str(rate),
        '--output', str(output_subdir),
    ]

    if headless:
        cmd.append('--headless')

    print(f"\n{'='*50}")
    print(f"Running: {condition_name} - Trial {trial_num}")
    print(f"Wave: {condition_params['wave']}m, Current: {condition_params['current']}m/s")
    print(f"Command: {' '.join(cmd)}")
    print(f"{'='*50}\n")

    start_time = datetime.datetime.now()

    if headless:
        # Run with timeout - use setsid to create new process group for clean kill
        # Add extra time for simulation initialization and cleanup
        timeout_seconds = duration + 30

        # Start process in new process group
        process = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            preexec_fn=os.setsid if hasattr(os, 'setsid') else None
        )

        try:
            # Wait for process with timeout
            stdout, stderr = process.communicate(timeout=timeout_seconds)

            # Print output
            if stdout:
                print(stdout)
            if stderr:
                print(stderr, file=sys.stderr)

            success = process.returncode == 0

        except subprocess.TimeoutExpired:
            print(f"\nTimeout expired, killing process group...")
            # Kill entire process group
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGINT)
                time.sleep(2)
                # If still running, force kill
                if process.poll() is None:
                    os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            except (ProcessLookupError, OSError):
                pass
            process.wait()
            success = False
            print("Trial terminated due to timeout")

        except KeyboardInterrupt:
            print("\nInterrupted by user")
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGINT)
            except (ProcessLookupError, OSError):
                pass
            process.wait()
            raise

    else:
        # Graphics mode - just run normally
        result = subprocess.run(cmd, capture_output=False, text=True)
        success = result.returncode == 0

    end_time = datetime.datetime.now()
    elapsed = (end_time - start_time).total_seconds()

    print(f"\nTrial completed in {elapsed:.1f} seconds")
    return success


def save_experiment_metadata(output_dir, args, results):
    """Save experiment metadata to JSON file."""
    metadata = {
        'timestamp': datetime.datetime.now().isoformat(),
        'configuration': {
            'trials_per_condition': args.trials,
            'duration_seconds': args.duration,
            'sampling_rate_hz': args.rate,
            'conditions_tested': list(results.keys()),
        },
        'results': results,
    }

    metadata_path = Path(output_dir) / 'experiment_metadata.json'
    with open(metadata_path, 'w') as f:
        json.dump(metadata, f, indent=2)

    print(f"\nMetadata saved to: {metadata_path}")


def main():
    args = parse_args()

    print("=" * 60)
    print("Teleh4z Dynamics Validation - Batch Test Runner")
    print("=" * 60)
    print(f"Trials per condition: {args.trials}")
    print(f"Duration per trial:   {args.duration} s")
    print(f"Sampling rate:        {args.rate} Hz")
    print(f"Output directory:     {args.output}")
    print(f"Headless mode:        {args.headless}")
    print("=" * 60)

    # Build if requested
    if args.build:
        if not build_executable():
            print("Build failed. Exiting.")
            sys.exit(1)

    # Find executable
    executable = find_executable()
    if not executable:
        print("ERROR: Could not find Teleh4zDynamicsValidation executable")
        print("Please build the project first or use --build option")
        sys.exit(1)

    print(f"Found executable: {executable}")

    # Determine which conditions to test
    if args.conditions == 'all':
        conditions_to_test = list(SEA_CONDITIONS.keys())
    else:
        conditions_to_test = [args.conditions]

    print(f"\nConditions to test: {', '.join(conditions_to_test)}")

    # Create output directory
    Path(args.output).mkdir(parents=True, exist_ok=True)

    # Run trials
    results = {}

    for condition_name in conditions_to_test:
        condition_params = SEA_CONDITIONS[condition_name]
        results[condition_name] = {'trials': [], 'success_count': 0, 'fail_count': 0}

        for trial in range(1, args.trials + 1):
            success = run_trial(
                executable, condition_name, condition_params, trial,
                args.duration, args.rate, args.output, args.headless
            )

            trial_result = {
                'trial_number': trial,
                'success': success,
                'wave_height': condition_params['wave'],
                'current_velocity': condition_params['current'],
            }

            results[condition_name]['trials'].append(trial_result)

            if success:
                results[condition_name]['success_count'] += 1
            else:
                results[condition_name]['fail_count'] += 1

    # Save metadata
    save_experiment_metadata(args.output, args, results)

    # Print summary
    print("\n" + "=" * 60)
    print("EXPERIMENT SUMMARY")
    print("=" * 60)

    total_success = 0
    total_fail = 0

    for condition_name, condition_results in results.items():
        print(f"\n{condition_name.upper()}:")
        print(f"  Success: {condition_results['success_count']}/{args.trials}")
        print(f"  Failed:  {condition_results['fail_count']}/{args.trials}")
        total_success += condition_results['success_count']
        total_fail += condition_results['fail_count']

    print(f"\nTOTAL: {total_success} successful, {total_fail} failed")
    print(f"\nData saved to: {args.output}")
    print("=" * 60)


if __name__ == '__main__':
    main()
