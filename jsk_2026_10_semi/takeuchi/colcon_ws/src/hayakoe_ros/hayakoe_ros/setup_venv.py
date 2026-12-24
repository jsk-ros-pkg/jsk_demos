"""Make the venv with HayaKoe for the server (system python, no ROS packages).

  ros2 run hayakoe_ros setup_venv          # CPU (ONNX Runtime, no torch)
  ros2 run hayakoe_ros setup_venv --gpu    # + torch (CUDA 12.6 wheel) and hayakoe[gpu]
"""

import argparse
import os
import subprocess
import sys

from hayakoe_ros.run_server import DEFAULT_VENV


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--venv', default=os.environ.get('HAYAKOE_ROS_VENV', DEFAULT_VENV))
    parser.add_argument('--gpu', action='store_true')
    parser.add_argument('--cuda', default='cu126', help='torch wheel index (with --gpu)')
    args = parser.parse_args()
    env = dict(os.environ)
    env.pop('PYTHONPATH', None)
    py = os.path.join(args.venv, 'bin', 'python')

    def run(cmd):
        print('+ ' + ' '.join(cmd), flush=True)
        subprocess.run(cmd, check=True, env=env)

    if not os.path.exists(py):
        run(['/usr/bin/python3', '-m', 'venv', args.venv])
    run([py, '-m', 'pip', 'install', '-U', 'pip'])
    if args.gpu:
        run([py, '-m', 'pip', 'install', 'torch', '--index-url',
             'https://download.pytorch.org/whl/' + args.cuda])
        run([py, '-m', 'pip', 'install', '-U', 'hayakoe[gpu]'])
    else:
        run([py, '-m', 'pip', 'install', '-U', 'hayakoe'])
    print('done: {}'.format(args.venv))


if __name__ == '__main__':
    sys.exit(main())
