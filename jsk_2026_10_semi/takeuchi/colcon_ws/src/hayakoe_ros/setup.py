from glob import glob

from setuptools import setup

package_name = 'hayakoe_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='uamea',
    description='HayaKoe text-to-speech (voicevox compatible ROS interface)',
    license='AGPL-3.0-only',
    entry_points={
        'console_scripts': [
            'request_synthesis = hayakoe_ros.request_synthesis:main',
            # sound_play (output_type:=wav) runs `text2wave` found on PATH
            'text2wave = hayakoe_ros.request_synthesis:text2wave_main',
            'text_to_sound_request = hayakoe_ros.text_to_sound_request:main',
            'list_speakers = hayakoe_ros.client:list_speakers_main',
            'run_hayakoe_server = hayakoe_ros.run_server:main',
            'setup_venv = hayakoe_ros.setup_venv:main',
        ],
    },
)
