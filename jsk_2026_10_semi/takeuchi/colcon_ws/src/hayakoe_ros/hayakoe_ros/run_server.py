"""Start hayakoe_ros/server.py with the python of the HayaKoe venv.

  run_hayakoe_server [--port 50022] [--speakers jvnv-F1-jp,...] [--use_gpu true]
                     [--cpu_num_threads N] [-- ROS args (ignored)]

venv: $HAYAKOE_ROS_VENV (default ~/.local/share/hayakoe_ros/venv),
made by `ros2 run hayakoe_ros setup_venv`.
"""

import os
import sys

DEFAULT_VENV = os.path.expanduser('~/.local/share/hayakoe_ros/venv')


def venv_python():
    return os.path.join(os.environ.get('HAYAKOE_ROS_VENV', DEFAULT_VENV), 'bin', 'python')


def main():
    argv = sys.argv[1:]
    if '--' in argv:  # like run-voicevox: ignore what follows (ROS arguments)
        argv = argv[:argv.index('--')]
    # --use_gpu true|false -> --device cuda|cpu
    out, it = [], iter(argv)
    for a in it:
        if a == '--use_gpu':
            gpu = next(it, 'false').lower() in ('1', 'true', 'yes')
            out += ['--device', 'cuda' if gpu else 'cpu']
        else:
            out.append(a)
    python = venv_python()
    if not os.path.exists(python):
        sys.exit('HayaKoe venv not found at {}: run `ros2 run hayakoe_ros setup_venv` '
                 '(or set HAYAKOE_ROS_VENV)'.format(os.path.dirname(os.path.dirname(python))))
    env = dict(os.environ)
    env.pop('PYTHONPATH', None)  # keep ROS python packages out of the venv
    env.setdefault('PYTHONIOENCODING', 'utf-8')
    server = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'server.py')
    os.execve(python, [python, server] + out, env)


if __name__ == '__main__':
    main()
