"""Run AivisSpeech Engine in docker (ghcr.io/aivis-project/aivisspeech-engine).

  run_aivisspeech_docker [--port 10101] [--use_gpu true] [--data_dir DIR] [-- ...]

Models and settings are kept in DATA_DIR (default ~/.local/share/AivisSpeech-Engine,
put extra .aivmx models in DATA_DIR/Models). The first start pulls the image and
downloads the default models (~1 GB), which takes a while.
"""

import argparse
import os
import signal
import subprocess
import sys


def main():
    argv = sys.argv[1:]
    if '--' in argv:  # like run-voicevox: ignore what follows (ROS arguments)
        argv = argv[:argv.index('--')]
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='localhost', help='unused, for voicevox compatibility')
    parser.add_argument('--port', type=int, default=10101)
    parser.add_argument('--use_gpu', default='false')
    parser.add_argument('--cpu_num_threads', default='', help='unused')
    parser.add_argument('--data_dir',
                        default=os.path.expanduser('~/.local/share/AivisSpeech-Engine'))
    parser.add_argument('--image', default='')
    args, _ = parser.parse_known_args(argv)

    gpu = args.use_gpu.lower() in ('1', 'true', 'yes')
    image = args.image or 'ghcr.io/aivis-project/aivisspeech-engine:{}-latest'.format(
        'nvidia' if gpu else 'cpu')
    # the container runs as a non-root user (uid 1000): the dir must exist and be ours
    os.makedirs(args.data_dir, exist_ok=True)
    name = 'aivisspeech_engine_{}'.format(args.port)
    subprocess.run(['docker', 'rm', '-f', name],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    cmd = ['docker', 'run', '--rm', '--name', name,
           '-p', '{}:10101'.format(args.port),
           '-v', '{}:/home/user/.local/share/AivisSpeech-Engine-Dev'.format(args.data_dir)]
    if gpu:
        cmd += ['--gpus', 'all']
    cmd.append(image)
    print(' '.join(cmd), flush=True)
    proc = subprocess.Popen(cmd)

    def stop(*_):
        subprocess.run(['docker', 'stop', '-t', '5', name],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    return proc.wait()


if __name__ == '__main__':
    sys.exit(main())
